//! The Bluetooth LE way to the rig, next to TCP: byte streams to the nodes'
//! TLS ports, as frames over one GATT service. The other end and the frame
//! format are in interface_package/src/hil_interface/nodes/bluetooth.py. TLS
//! runs on top (link::tls), so Bluetooth itself needs no pairing.

use std::collections::HashMap;
use std::io;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use blec::models::{AdapterState, BleDevice, ScanFilter, WriteType};
use blec::{Connection, OnDisconnectHandler};
use tokio::io::{AsyncReadExt, AsyncWriteExt, DuplexStream};
use tokio::sync::{mpsc, oneshot, Notify};
use tokio::time::timeout;
use uuid::{uuid, Uuid};

const SERVICE: Uuid = uuid!("6d1f0001-5e0b-4b0e-9d5c-4e4152495448");
const RX: Uuid = uuid!("6d1f0002-5e0b-4b0e-9d5c-4e4152495448");
const TX: Uuid = uuid!("6d1f0003-5e0b-4b0e-9d5c-4e4152495448");
const VERSION: u8 = 2;

const HELLO: u8 = 1;
const WELCOME: u8 = 2;
const BUSY: u8 = 3;
const OPEN: u8 = 4;
const OPENED: u8 = 5;
const CLOSE: u8 = 6;
const DATA: u8 = 7;
const ACK: u8 = 8;

const HEADER: usize = 5;
/// the rig stops at 1024 bytes that are not acknowledged on a slow link
const ACK_BYTES: u32 = 512;
/// the rig drops an app it did not hear for 3 s
const HEARTBEAT: Duration = Duration::from_secs(1);
const SCAN: Duration = Duration::from_secs(10);
const CONNECT: Duration = Duration::from_secs(20);
const ANSWER: Duration = Duration::from_secs(4);
/// a failed connect is not tried again at once: the three nodes ask together
const RETRY: Duration = Duration::from_secs(3);

fn error(text: impl Into<String>) -> io::Error {
    io::Error::other(text.into())
}

fn lost() -> io::Error {
    error("the Bluetooth connection to the rig was lost")
}

struct Frame {
    kind: u8,
    stream: u8,
    payload: Vec<u8>,
}

struct StreamEnd {
    opened: Option<oneshot::Sender<()>>,
    /// bytes from the rig, on their way to the DuplexStream
    data: mpsc::UnboundedSender<Vec<u8>>,
}

/// What the tasks of one session share
struct Shared {
    streams: Mutex<HashMap<u8, StreamEnd>>,
    /// DATA bytes received, for the ACK
    received: AtomicU32,
    acked: AtomicU32,
    ack: Notify,
    dead: AtomicBool,
    closed: Notify,
}

impl Shared {
    /// Ends the session: every stream closes
    fn close(&self) {
        self.dead.store(true, Ordering::SeqCst);
        self.streams.lock().unwrap().clear();
        // notify_one keeps a permit for a writer that does not wait yet
        self.closed.notify_one();
    }

    fn is_dead(&self) -> bool {
        self.dead.load(Ordering::SeqCst)
    }
}

/// One session with the rig: frames over a pair of channels
struct Session {
    shared: Arc<Shared>,
    frames: mpsc::Sender<Frame>,
    /// longest DATA payload
    chunk: usize,
    next: Mutex<u8>,
}

impl Drop for Session {
    fn drop(&mut self) {
        self.shared.close();
    }
}

impl Session {
    /// Says hello and starts the tasks. `write` takes whole frames, one at a
    /// time; dropping its receiver ends the session. `read` gives the rig's.
    async fn start(
        write: mpsc::Sender<Vec<u8>>,
        mut read: mpsc::UnboundedReceiver<Vec<u8>>,
    ) -> io::Result<Session> {
        let mut number = [0u8; 2];
        ring::rand::SecureRandom::fill(&ring::rand::SystemRandom::new(), &mut number)
            .map_err(|_| error("no random numbers"))?;
        let hello = vec![number[0], number[1], 0, HELLO, 0, VERSION];
        write.send(hello).await.map_err(|_| lost())?;
        let answer = async {
            // frames of an older session may still arrive
            while let Some(frame) = read.recv().await {
                if frame.len() >= HEADER && frame[..2] == number {
                    return Some(frame);
                }
            }
            None
        };
        let answer = timeout(ANSWER, answer)
            .await
            .map_err(|_| error("the rig does not answer over Bluetooth"))?
            .ok_or_else(lost)?;
        let size = match (answer[3], &answer[HEADER..]) {
            (WELCOME, &[a, b]) => usize::from(u16::from_le_bytes([a, b])),
            (BUSY, _) => {
                return Err(error(
                    "another device is connected to the rig over Bluetooth",
                ))
            }
            _ => {
                return Err(error(
                    "the rig's Bluetooth node has another version than this app",
                ))
            }
        };
        if size <= HEADER {
            return Err(error("the Bluetooth connection carries no data"));
        }

        let shared = Arc::new(Shared {
            streams: Mutex::default(),
            received: AtomicU32::new(0),
            acked: AtomicU32::new(0),
            ack: Notify::new(),
            dead: AtomicBool::new(false),
            closed: Notify::new(),
        });
        // short, so an ACK does not wait behind many frames
        let (frames, queue) = mpsc::channel(1);
        tokio::spawn(write_frames(shared.clone(), number, queue, write));
        tokio::spawn(read_frames(shared.clone(), number, read));
        Ok(Session {
            shared,
            frames,
            chunk: size - HEADER,
            next: Mutex::new(1),
        })
    }

    /// A connection to the TLS port of node `index` (0 hardware, 1 RW, 2 AMB)
    async fn open(&self, index: u8) -> io::Result<DuplexStream> {
        let (opened, wait) = oneshot::channel();
        let (data, from_rig) = mpsc::unbounded_channel();
        let id = {
            let mut streams = self.shared.streams.lock().unwrap();
            if self.shared.is_dead() {
                return Err(lost());
            }
            let mut next = self.next.lock().unwrap();
            while streams.contains_key(&next) {
                *next = next.checked_add(1).unwrap_or(1);
            }
            let id = *next;
            *next = next.checked_add(1).unwrap_or(1);
            let opened = Some(opened);
            streams.insert(id, StreamEnd { opened, data });
            id
        };
        let close = CloseGuard {
            shared: self.shared.clone(),
            frames: self.frames.clone(),
            id,
        };
        self.frames
            .send(Frame {
                kind: OPEN,
                stream: id,
                payload: vec![index],
            })
            .await
            .map_err(|_| lost())?;
        match timeout(ANSWER, wait).await {
            Ok(Ok(())) => {}
            Ok(Err(_)) if self.shared.is_dead() => return Err(lost()),
            Ok(Err(_)) => return Err(io::ErrorKind::ConnectionRefused.into()),
            Err(_) => return Err(error("the rig does not answer over Bluetooth")),
        }
        let (app, inner) = tokio::io::duplex(4096);
        tokio::spawn(pump(
            inner,
            from_rig,
            self.frames.clone(),
            self.chunk,
            close,
        ));
        Ok(app)
    }
}

/// Forgets a stream and tells the rig, also when `open` is cancelled
struct CloseGuard {
    shared: Arc<Shared>,
    frames: mpsc::Sender<Frame>,
    id: u8,
}

impl Drop for CloseGuard {
    fn drop(&mut self) {
        // gone already: the rig closed it
        if self
            .shared
            .streams
            .lock()
            .unwrap()
            .remove(&self.id)
            .is_none()
        {
            return;
        }
        let (frames, stream) = (self.frames.clone(), self.id);
        if let Ok(runtime) = tokio::runtime::Handle::try_current() {
            runtime.spawn(async move {
                let _ = frames
                    .send(Frame {
                        kind: CLOSE,
                        stream,
                        payload: vec![],
                    })
                    .await;
            });
        }
    }
}

/// Moves the bytes of one stream until either end closes it
async fn pump(
    inner: DuplexStream,
    mut from_rig: mpsc::UnboundedReceiver<Vec<u8>>,
    frames: mpsc::Sender<Frame>,
    chunk: usize,
    close: CloseGuard,
) {
    let (mut reader, mut writer) = tokio::io::split(inner);
    let up = async {
        let mut buffer = vec![0; chunk];
        while let Ok(n @ 1..) = reader.read(&mut buffer).await {
            let payload = buffer[..n].to_vec();
            if frames
                .send(Frame {
                    kind: DATA,
                    stream: close.id,
                    payload,
                })
                .await
                .is_err()
            {
                break;
            }
        }
    };
    let down = async {
        while let Some(data) = from_rig.recv().await {
            if writer.write_all(&data).await.is_err() {
                break;
            }
        }
    };
    tokio::select! { () = up => {}, () = down => {} }
}

/// Numbers and writes the frames, and the ACKs in between
async fn write_frames(
    shared: Arc<Shared>,
    number: [u8; 2],
    mut queue: mpsc::Receiver<Frame>,
    write: mpsc::Sender<Vec<u8>>,
) {
    let mut seq = 1u8; // HELLO was 0
    let mut ack_last = false; // then a waiting frame, a Stop, goes before the next ACK
    loop {
        let frame = tokio::select! {
            biased;
            () = shared.closed.notified() => break,
            // the heartbeat runs from the last frame of any kind
            () = shared.ack.notified(), if !ack_last => None,
            frame = queue.recv() => match frame {
                Some(frame) => Some(frame),
                None => break,
            },
            () = shared.ack.notified() => None,
            () = tokio::time::sleep(HEARTBEAT) => None,
        };
        ack_last = frame.is_none();
        let frame = frame.unwrap_or_else(|| {
            let received = shared.received.load(Ordering::SeqCst);
            shared.acked.store(received, Ordering::SeqCst);
            Frame {
                kind: ACK,
                stream: 0,
                payload: received.to_le_bytes().to_vec(),
            }
        });
        let mut bytes = vec![number[0], number[1], seq, frame.kind, frame.stream];
        bytes.extend(frame.payload);
        seq = seq.wrapping_add(1);
        if write.send(bytes).await.is_err() {
            break;
        }
    }
    shared.close();
}

/// Sorts the rig's frames to their streams
async fn read_frames(
    shared: Arc<Shared>,
    number: [u8; 2],
    mut read: mpsc::UnboundedReceiver<Vec<u8>>,
) {
    let mut seq = 1u8; // WELCOME was 0
    while let Some(frame) = read.recv().await {
        if shared.is_dead() {
            break;
        }
        if frame.len() < HEADER || frame[..2] != number {
            continue;
        }
        if frame[2] != seq {
            break; // a frame was lost
        }
        seq = seq.wrapping_add(1);
        let (stream, payload) = (frame[4], &frame[HEADER..]);
        let mut streams = shared.streams.lock().unwrap();
        match frame[3] {
            OPENED => {
                if let Some(opened) = streams.get_mut(&stream).and_then(|s| s.opened.take()) {
                    let _ = opened.send(());
                }
            }
            CLOSE => {
                streams.remove(&stream);
            }
            DATA => {
                if let Some(end) = streams.get(&stream) {
                    let _ = end.data.send(payload.to_vec());
                }
                // also the bytes of a stream closed meanwhile: the rig counts them
                let n = payload.len() as u32;
                let received = shared
                    .received
                    .fetch_add(n, Ordering::SeqCst)
                    .wrapping_add(n);
                if received.wrapping_sub(shared.acked.load(Ordering::SeqCst)) >= ACK_BYTES {
                    shared.ack.notify_one();
                }
            }
            _ => {}
        }
    }
    shared.close();
}

/// The first rig in range. The scan task of blec panics when the receiver of
/// its channel is gone, so a task of its own keeps that until the scan ends.
async fn find(handler: &'static blec::Handler) -> io::Result<String> {
    let (tx, mut rx) = mpsc::channel::<Vec<BleDevice>>(4);
    let (found, first) = oneshot::channel();
    tokio::spawn(async move {
        let mut found = Some(found);
        while let Some(devices) = rx.recv().await {
            let nearest = devices
                .into_iter()
                .max_by_key(|d| d.rssi.unwrap_or(i16::MIN));
            if let (Some(device), Some(found)) = (nearest, found.take()) {
                let _ = found.send(device.address);
            }
        }
    });
    handler
        .discover(
            Some(tx),
            SCAN.as_millis() as u64,
            ScanFilter::Service(SERVICE),
            false,
        )
        .await
        .map_err(|e| error(format!("Bluetooth scan: {e}")))?;
    let first = timeout(SCAN + Duration::from_secs(1), first).await;
    let _ = handler.stop_scan().await;
    match first {
        Ok(Ok(address)) => Ok(address),
        _ => Err(error(
            "no rig found over Bluetooth: is it on and near, and may this app use Bluetooth?",
        )),
    }
}

/// Finds the rig, connects and starts a session
async fn dial() -> io::Result<Session> {
    // Android starts it with the app (lib.rs), the others at the first use:
    // the system asks the operator for the permission then
    #[cfg(not(target_os = "android"))]
    blec::init()
        .await
        .map_err(|e| error(format!("no Bluetooth on this device: {e}")))?;
    let handler = blec::get_handler().map_err(|e| error(format!("Bluetooth: {e}")))?;
    if !blec::check_permissions(true).await.unwrap_or(false) {
        return Err(error("allow this app to use Bluetooth, then connect again"));
    }
    if matches!(handler.get_adapter_state().await, AdapterState::Off) {
        return Err(error("Bluetooth is off, turn it on"));
    }
    if handler.is_connected() {
        // the last session may still be on its way out
        let _ = handler.disconnect_all().await;
    }
    let address = find(handler).await?;
    let (notified, read) = mpsc::unbounded_channel();
    let connection = timeout(
        CONNECT,
        handler.connect(&address, OnDisconnectHandler::None, false),
    )
    .await
    .map_err(|_| error("the rig does not answer over Bluetooth"))?
    .map_err(|e| error(format!("Bluetooth connect: {e}")))?;
    let (write, writes) = mpsc::channel(1);
    // owns the connection from here on: it disconnects when `write` is dropped
    tokio::spawn(write_radio(connection.clone(), writes));
    connection
        .subscribe(TX, Some(SERVICE), move |data: Vec<u8>| {
            let _ = notified.send(data);
        })
        .await
        .map_err(|e| error(format!("Bluetooth: {e}")))?;
    Session::start(write, read).await
}

/// Writes with response: the next frame waits until the rig has this one
async fn write_radio(connection: Connection, mut frames: mpsc::Receiver<Vec<u8>>) {
    while let Some(frame) = frames.recv().await {
        let write = connection.send_data(RX, Some(SERVICE), &frame, WriteType::WithResponse);
        if write.await.is_err() {
            break;
        }
    }
    let _ = connection.disconnect().await;
}

#[derive(Default)]
struct State {
    session: Option<Arc<Session>>,
    failed: Option<(Instant, String)>,
}

/// The rig over Bluetooth. Connects at the first `open`, and again after a
/// lost connection. Cheap to clone.
#[derive(Clone, Default)]
pub struct Ble {
    /// locked for a whole connect
    state: Arc<tokio::sync::Mutex<State>>,
    /// the operator disconnected: no reconnect for a late call
    closed: Arc<AtomicBool>,
}

impl Ble {
    pub async fn open(&self, index: u8) -> io::Result<DuplexStream> {
        let (state, closed) = (self.state.clone(), self.closed.clone());
        // a task of its own: a caller that gives up does not stop a connect halfway
        let session = tokio::spawn(async move {
            let mut state = state.lock().await;
            if closed.load(Ordering::SeqCst) {
                return Err(error("not connected"));
            }
            if let Some(session) = state.session.as_ref().filter(|s| !s.shared.is_dead()) {
                return Ok(session.clone());
            }
            state.session = None;
            if let Some((_, text)) = state.failed.as_ref().filter(|(at, _)| at.elapsed() < RETRY) {
                return Err(error(text.clone()));
            }
            match dial().await {
                Ok(_) if closed.load(Ordering::SeqCst) => Err(error("not connected")),
                Ok(session) => {
                    let session = Arc::new(session);
                    state.failed = None;
                    state.session = Some(session.clone());
                    Ok(session)
                }
                Err(e) => {
                    state.failed = Some((Instant::now(), e.to_string()));
                    Err(e)
                }
            }
        })
        .await
        .map_err(|e| error(e.to_string()))??;
        session.open(index).await
    }

    /// Disconnects for good. A connect under way is not waited for, it ends
    /// itself
    pub fn close(&self) {
        self.closed.store(true, Ordering::SeqCst);
        if let Ok(mut state) = self.state.try_lock() {
            if let Some(session) = state.session.take() {
                session.shared.close();
            }
        }
    }
}

/// Frees the rig for the next device when the app ends
pub fn disconnect_at_exit() {
    if let Ok(handler) = blec::get_handler() {
        if handler.is_connected() {
            let _ = tauri::async_runtime::block_on(timeout(
                Duration::from_secs(2),
                handler.disconnect_all(),
            ));
        }
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use tokio::net::TcpStream;

    /// A rig that welcomes the app and echoes; node 1 refuses
    fn echo_rig(size: u16) -> (mpsc::Sender<Vec<u8>>, mpsc::UnboundedReceiver<Vec<u8>>) {
        let (write, mut from_app) = mpsc::channel::<Vec<u8>>(1);
        let (to_app, read) = mpsc::unbounded_channel();
        tokio::spawn(async move {
            let mut seq = 0u8;
            let mut expected = 0u8;
            while let Some(f) = from_app.recv().await {
                assert_eq!(f[2], expected);
                assert!(f.len() <= usize::from(size));
                expected = expected.wrapping_add(1);
                let (kind, payload) = match (f[3], f.get(HEADER)) {
                    (HELLO, _) => (WELCOME, size.to_le_bytes().to_vec()),
                    (OPEN, Some(1)) => (CLOSE, vec![]),
                    (OPEN, _) => (OPENED, vec![]),
                    (DATA, _) => (DATA, f[HEADER..].to_vec()),
                    _ => continue,
                };
                let mut answer = vec![f[0], f[1], seq, kind, f[4]];
                answer.extend(payload);
                seq = seq.wrapping_add(1);
                if to_app.send(answer).is_err() {
                    break;
                }
            }
        });
        (write, read)
    }

    #[tokio::test]
    async fn bytes_come_back_in_order() {
        let (write, read) = echo_rig(20);
        let session = Session::start(write, read).await.unwrap();
        let (mut a, mut b) = (
            session.open(0).await.unwrap(),
            session.open(2).await.unwrap(),
        );
        let sent: Vec<u8> = (0..3000u32).map(|n| n as u8).collect();
        a.write_all(&sent).await.unwrap();
        b.write_all(b"other").await.unwrap();
        let (mut from_a, mut from_b) = (vec![0; 3000], [0; 5]);
        a.read_exact(&mut from_a).await.unwrap();
        b.read_exact(&mut from_b).await.unwrap();
        assert_eq!(from_a, sent);
        assert_eq!(&from_b, b"other");
    }

    #[tokio::test]
    async fn a_node_that_is_off_is_refused() {
        let (write, read) = echo_rig(100);
        let session = Session::start(write, read).await.unwrap();
        let e = session.open(1).await.unwrap_err();
        assert_eq!(e.kind(), io::ErrorKind::ConnectionRefused);
        assert!(session.open(0).await.is_ok());
    }

    #[tokio::test]
    async fn closing_ends_the_streams_and_the_radio() {
        let (write, read) = echo_rig(100);
        let session = Session::start(write.clone(), read).await.unwrap();
        let mut stream = session.open(0).await.unwrap();
        session.shared.close();
        assert_eq!(stream.read(&mut [0; 8]).await.unwrap(), 0);
        assert!(session.open(0).await.is_err());
        // the writer task let go of its sender: only this one is left
        timeout(Duration::from_secs(1), async {
            while write.strong_count() > 1 {
                tokio::task::yield_now().await;
            }
        })
        .await
        .unwrap();
    }

    #[tokio::test]
    async fn closing_does_not_wait_for_a_connect() {
        let ble = Ble::default();
        let connecting = ble.state.clone().lock_owned().await;
        ble.close();
        drop(connecting);
        assert!(ble
            .open(0)
            .await
            .unwrap_err()
            .to_string()
            .contains("not connected"));
    }

    #[tokio::test]
    async fn busy_rig() {
        let (write, mut from_app) = mpsc::channel::<Vec<u8>>(1);
        let (to_app, read) = mpsc::unbounded_channel();
        tokio::spawn(async move {
            let f = from_app.recv().await.unwrap();
            to_app.send(vec![f[0], f[1], 0, BUSY, 0]).unwrap();
        });
        let e = Session::start(write, read).await.err().unwrap();
        assert!(e.to_string().contains("another device"));
    }

    /// A session over TCP with tests/bluetooth_bridge.py in place of the radio:
    /// frames with a u16 length in front
    pub async fn over_tcp(address: &str) -> Ble {
        let (mut reader, mut writer) = TcpStream::connect(address).await.unwrap().into_split();
        let (write, mut writes) = mpsc::channel::<Vec<u8>>(1);
        let (notified, read) = mpsc::unbounded_channel();
        tokio::spawn(async move {
            while let Some(frame) = writes.recv().await {
                writer.write_u16_le(frame.len() as u16).await.unwrap();
                writer.write_all(&frame).await.unwrap();
            }
        });
        tokio::spawn(async move {
            while let Ok(n) = reader.read_u16_le().await {
                let mut frame = vec![0; usize::from(n)];
                reader.read_exact(&mut frame).await.unwrap();
                let _ = notified.send(frame);
            }
        });
        let session = Session::start(write, read).await.unwrap();
        let ble = Ble::default();
        ble.state.lock().await.session = Some(Arc::new(session));
        ble
    }
}
