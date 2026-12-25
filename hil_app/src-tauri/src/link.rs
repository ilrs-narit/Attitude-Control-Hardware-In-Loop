//! Connect / disconnect, and the `Rig` state every command uses: the TLS
//! link with its gRPC clients, and the goal streams the page follows (one
//! per control node, RW and AMB can run together).

pub mod ble;
pub mod gate;
mod tls;

use std::future::Future;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::Serialize;
use tauri::async_runtime::JoinHandle;
use tauri::ipc::Channel;
use tauri::{AppHandle, Manager, State};
use tonic::service::interceptor::InterceptedService;
use tonic::transport::Channel as GrpcChannel;
use tonic::Streaming;

use crate::pb::amb::amb_control_service_client::AmbControlServiceClient;
use crate::pb::hardware::hardware_service_client::HardwareServiceClient;
use crate::pb::hardware::AttitudeSubscribeRequest;
use crate::pb::rw::rw_control_service_client::RwControlServiceClient;
use crate::status_text;
use gate::{Gate, SHOW_PERIOD};
use tls::{OpenError, Tls, Token};

const HW_PORT: u16 = 50051; // nodes.hardware.GRPC_PORT
const RW_PORT: u16 = 50052; // nodes.rw_control.GRPC_PORT
const AMB_PORT: u16 = 50053; // nodes.amb_control.GRPC_PORT
pub const COMMAND_TIMEOUT: Duration = Duration::from_secs(2);

type Grpc = InterceptedService<GrpcChannel, Token>;
pub type HwClient = HardwareServiceClient<Grpc>;
pub type RwClient = RwControlServiceClient<Grpc>;
pub type AmbClient = AmbControlServiceClient<Grpc>;

/// The control node a goal runs on
#[derive(Clone, Copy)]
pub enum Slot {
    Rw = 0,
    Amb = 1,
}

struct Link {
    tls: Tls,
    hw: HwClient,
    rw: RwClient,
    amb: AmbClient,
}

#[derive(Default)]
pub struct Rig {
    link: tokio::sync::Mutex<Option<Link>>,
    /// reader task of the goal stream the page follows, per Slot
    goals: Mutex<[Option<JoinHandle<()>>; 2]>,
    /// last sign of life of a held Manual button (rw.rs deadman)
    pub manual_alive: Mutex<Option<Instant>>,
    pub mass_alive: Mutex<Option<Instant>>,
    pub mass_task: Mutex<Option<JoinHandle<()>>>,
    /// roll, pitch, yaw (rad) of the last Hover or MoveTo the RW node took
    /// from this app, None after a Manual one: the setpoint the recorder
    /// writes, the RW status does not carry it
    pub rw_setpoint: Arc<Mutex<Option<[f64; 3]>>>,
}

impl Rig {
    /// Something of the link, cloned out so the lock is not held over a call
    async fn take<T>(&self, pick: impl FnOnce(&Link) -> T) -> Result<T, String> {
        let link = self.link.lock().await;
        Ok(pick(link.as_ref().ok_or("not connected")?))
    }

    pub async fn hw(&self) -> Result<HwClient, String> {
        self.take(|link| link.hw.clone()).await
    }

    pub async fn rw(&self) -> Result<RwClient, String> {
        self.take(|link| link.rw.clone()).await
    }

    pub async fn amb(&self) -> Result<AmbClient, String> {
        self.take(|link| link.amb.clone()).await
    }

    /// Cancels the goal stream of `slot`: the node stops
    pub fn cancel_goal(&self, slot: Slot) {
        if let Some(task) = self.goals.lock().unwrap()[slot as usize].take() {
            task.abort();
        }
    }

    fn cancel_goals(&self) {
        *self.mass_alive.lock().unwrap() = None;
        if let Some(task) = self.mass_task.lock().unwrap().take() {
            task.abort();
        }
        self.cancel_goal(Slot::Rw);
        self.cancel_goal(Slot::Amb);
    }

    /// Follows a new goal stream of `slot` and sends its statuses to the page,
    /// thinned by `key` (a change of key always passes). The old reader is
    /// not aborted, it goes on until the node ends its stream: cancelling it
    /// first would stop the node in between.
    pub fn follow_goal<M, O, K>(
        &self,
        slot: Slot,
        mut stream: Streaming<M>,
        on_event: Channel<GoalEvent<O>>,
        key: fn(&M) -> K,
    ) where
        M: Send + 'static,
        O: Serialize + From<M> + Send + Clone + 'static,
        K: PartialEq + Send + 'static,
    {
        let task = tauri::async_runtime::spawn(async move {
            let mut gate = Gate::new(SHOW_PERIOD);
            let error = loop {
                match stream.message().await {
                    Ok(Some(s)) => {
                        if gate.pass(Instant::now(), key(&s)) {
                            // a gone page keeps the stream: it is the goal
                            let _ = on_event.send(GoalEvent::Status(O::from(s)));
                        }
                    }
                    Ok(None) => break None,
                    Err(e) => break Some(status_text(e)),
                }
            };
            let _ = on_event.send(GoalEvent::Ended { error });
        });
        self.goals.lock().unwrap()[slot as usize] = Some(task);
    }

    /// A Stop RPC within COMMAND_TIMEOUT; without an answer the goal stream
    /// of `slot` is cancelled, which stops the node too
    pub async fn stop<T>(
        &self,
        slot: Slot,
        call: impl Future<Output = Result<T, tonic::Status>>,
    ) -> Result<(), String> {
        let error = match tokio::time::timeout(COMMAND_TIMEOUT, call).await {
            Ok(Ok(_)) => return Ok(()),
            Ok(Err(e)) => status_text(e),
            Err(_) => "no answer in 2 s".into(),
        };
        self.cancel_goal(slot);
        Err(format!("{error}, goal stream cancelled"))
    }
}

/// What the page gets from a goal stream
#[derive(Serialize, Clone)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum GoalEvent<O> {
    Status(O),
    /// the stream is over: after the stop status, replaced by a new goal, or broken
    Ended {
        error: Option<String>,
    },
}

/// The app's files: the token and the pinned certificates, readable by the app only
fn token_file(app: &AppHandle) -> Result<std::path::PathBuf, String> {
    Ok(app
        .path()
        .app_data_dir()
        .map_err(|e| e.to_string())?
        .join("token"))
}

fn pins_file(app: &AppHandle) -> Result<std::path::PathBuf, String> {
    Ok(app
        .path()
        .app_data_dir()
        .map_err(|e| e.to_string())?
        .join("pinned_certs"))
}

/// A token is saved from an earlier connect
#[tauri::command]
pub fn has_token(app: AppHandle) -> bool {
    token_file(&app).is_ok_and(|f| f.exists())
}

/// Forgets the pinned certificate of `host` (the rig made new TLS files)
#[tauri::command]
pub fn forget_rig(app: AppHandle, host: String) -> Result<(), String> {
    tls::set_pin(&pins_file(&app)?, host.trim(), None)
}

#[derive(Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ConnectResult {
    Connected,
    /// first connect to this rig: show the fingerprint, connect again with
    /// `trust` set to it
    UnknownHost {
        fingerprint: String,
    },
}

/// Connects to the rig at `host`. `token`: empty uses the saved one, a new
/// one is saved once the rig took it. `trust`: the fingerprint the operator
/// checked, pinned once the connect works. `host` is "bluetooth" for the rig
/// in Bluetooth range.
#[tauri::command]
pub async fn connect(
    app: AppHandle,
    rig: State<'_, Rig>,
    host: String,
    token: String,
    trust: Option<String>,
) -> Result<ConnectResult, String> {
    let host = host.trim();
    let token_file = token_file(&app)?;
    let pins_file = pins_file(&app)?;
    let token = match token.trim() {
        "" => std::fs::read_to_string(&token_file)
            .map_err(|_| "enter the rig's token (tools/tls_setup.sh on the rig prints it)")?,
        new => new.to_owned(),
    };
    let interceptor = Token::new(&token, host)?;
    // the lock is not held while connecting: a Stop meanwhile finds no link
    // and cancels the goal streams at once
    let old = rig.link.lock().await.take();
    if let Some(old) = old {
        rig.cancel_goals();
        old.tls.close();
    }
    let pin = tls::pin_of(&pins_file, host).or(trust.clone());
    let tls = Tls::new(host, pin)?;
    // the certificate first: no token goes to a rig that is not pinned
    match tls.open(HW_PORT, "hardware node").await {
        Ok(_) => {}
        Err(OpenError::NotPinned(seen))
            if tls::pin_of(&pins_file, host).is_none() && trust.is_none() =>
        {
            tls.close();
            return Ok(ConnectResult::UnknownHost { fingerprint: seen })
        }
        Err(e) => {
            tls.close();
            return Err(match e {
                OpenError::NotPinned(seen) => tls::changed(&seen),
                OpenError::Other(text) => text,
            });
        }
    }
    let channel = |port, node| tls.grpc(port, node);
    let mut hw = HardwareServiceClient::with_interceptor(
        channel(HW_PORT, "hardware node"),
        interceptor.clone(),
    );
    // the token: a read-only stream, opened and dropped. A wrong token is
    // refused at once; a stream that sends nothing yet (no IMU data) took it
    let first = hw.subscribe_attitude(AttitudeSubscribeRequest {});
    if let Ok(Err(e)) = tokio::time::timeout(Duration::from_secs(1), first).await {
        tls.close();
        return Err(status_text(e));
    }
    if trust.is_some() {
        tls::set_pin(&pins_file, host, tls.seen().as_deref())?;
    }
    tls::write_private(&token_file, token.trim())?;
    *rig.link.lock().await = Some(Link {
        hw,
        rw: RwControlServiceClient::with_interceptor(
            channel(RW_PORT, "RW control node"),
            interceptor.clone(),
        ),
        amb: AmbControlServiceClient::with_interceptor(
            channel(AMB_PORT, "AMB control node"),
            interceptor,
        ),
        tls,
    });
    Ok(ConnectResult::Connected)
}

#[tauri::command]
pub async fn disconnect(rig: State<'_, Rig>) -> Result<(), String> {
    rig.cancel_goals();
    // dropping the clients closes their connections
    let link = rig.link.lock().await.take();
    if let Some(link) = link {
        link.tls.close();
    }
    Ok(())
}

/// Which nodes answer, for the dots on top
#[derive(Serialize, Default)]
pub struct LinkState {
    hardware: bool,
    rw: bool,
    amb: bool,
}

#[tauri::command]
pub async fn link_state(rig: State<'_, Rig>) -> Result<LinkState, String> {
    let Ok(tls) = rig.take(|link| link.tls.clone()).await else {
        return Ok(LinkState::default());
    };
    let (hardware, rw, amb) =
        tokio::join!(tls.probe(HW_PORT), tls.probe(RW_PORT), tls.probe(AMB_PORT));
    Ok(LinkState { hardware, rw, amb })
}
