//! The link to the rig: every node has a TLS gRPC port (its port +
//! TLS_PORT_OFFSET) where each call needs the token; tools/tls_setup.sh on
//! the rig makes the certificate and the token. The certificate is
//! self-signed, so the app pins its SHA-256 fingerprint on the first connect,
//! after the operator compared it: a changed one is refused, and the token is
//! only ever sent to a pinned certificate.

use std::fs;
use std::io::{self, Write};
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use hyper_util::rt::TokioIo;
use rustls::client::danger::{HandshakeSignatureValid, ServerCertVerified, ServerCertVerifier};
use rustls::crypto::{verify_tls12_signature, verify_tls13_signature, WebPkiSupportedAlgorithms};
use rustls::pki_types::{CertificateDer, ServerName, UnixTime};
use rustls::{ClientConfig, DigitallySignedStruct, SignatureScheme};
use tokio::io::{AsyncRead, AsyncWrite};
use tokio::net::TcpStream;
use tokio_rustls::client::TlsStream;
use tokio_rustls::TlsConnector;
use tonic::metadata::{Ascii, MetadataValue};
use tonic::service::Interceptor;
use tonic::transport::{Channel, Endpoint};
use tower::service_fn;

use super::ble::Ble;

/// common.TLS_PORT_OFFSET of the nodes: 50061 hardware, 50062 RW, 50063 AMB
pub const TLS_PORT_OFFSET: u16 = 10;
const OPEN_TIMEOUT: Duration = Duration::from_secs(5);
/// the host name that means the rig in Bluetooth range
pub const BLUETOOTH: &str = "bluetooth";
/// Bytes of one gRPC stream on their way over Bluetooth. The default 64 KB
/// take seconds there: old telemetry, and pings that come too late.
const BLUETOOTH_WINDOW: u32 = 1024;

/// SHA-256 of a certificate as `openssl x509 -fingerprint -sha256` prints it
pub fn fingerprint(der: &[u8]) -> String {
    let digest = ring::digest::digest(&ring::digest::SHA256, der);
    let hex: Vec<String> = digest.as_ref().iter().map(|b| format!("{b:02X}")).collect();
    hex.join(":")
}

/// Accepts only the certificate with the pinned fingerprint, and records the
/// one the rig showed. Handshake signatures are checked as usual, so a copy
/// of the (public) certificate without its key does not pass.
#[derive(Debug)]
struct Pinned {
    pin: Option<String>,
    seen: Mutex<Option<String>>,
    algorithms: WebPkiSupportedAlgorithms,
}

impl ServerCertVerifier for Pinned {
    fn verify_server_cert(
        &self,
        end_entity: &CertificateDer<'_>,
        _intermediates: &[CertificateDer<'_>],
        _server_name: &ServerName<'_>,
        _ocsp_response: &[u8],
        _now: UnixTime,
    ) -> Result<ServerCertVerified, rustls::Error> {
        let seen = fingerprint(end_entity);
        let pinned = self.pin.as_deref() == Some(seen.as_str());
        *self.seen.lock().unwrap() = Some(seen);
        if pinned {
            Ok(ServerCertVerified::assertion())
        } else {
            Err(rustls::Error::General(
                "the rig's certificate is not the pinned one".into(),
            ))
        }
    }

    fn verify_tls12_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        verify_tls12_signature(message, cert, dss, &self.algorithms)
    }

    fn verify_tls13_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        verify_tls13_signature(message, cert, dss, &self.algorithms)
    }

    fn supported_verify_schemes(&self) -> Vec<SignatureScheme> {
        self.algorithms.supported_schemes()
    }
}

/// Adds the token to every call, and over Bluetooth asks the nodes for fewer
/// messages (common.SlowLink)
#[derive(Clone)]
pub struct Token {
    value: MetadataValue<Ascii>,
    slow_link: bool,
}

impl Token {
    /// `host` as in Tls::new
    pub fn new(token: &str, host: &str) -> Result<Token, String> {
        format!("Bearer {}", token.trim())
            .parse()
            .map(|value| Token {
                value,
                slow_link: host == BLUETOOTH,
            })
            .map_err(|_| "the token has characters a gRPC header cannot carry".into())
    }
}

impl Interceptor for Token {
    fn call(
        &mut self,
        mut request: tonic::Request<()>,
    ) -> Result<tonic::Request<()>, tonic::Status> {
        request
            .metadata_mut()
            .insert("authorization", self.value.clone());
        if self.slow_link {
            request
                .metadata_mut()
                .insert("hil-slow-link", MetadataValue::from_static("1"));
        }
        Ok(request)
    }
}

/// Why opening a TLS connection to a node failed
#[derive(Debug)]
pub enum OpenError {
    /// the handshake reached the rig, its certificate is not the pinned one
    NotPinned(String),
    Other(String),
}

/// A TCP connection or a stream over Bluetooth
pub trait Stream: AsyncRead + AsyncWrite + Send + Unpin {}
impl<T: AsyncRead + AsyncWrite + Send + Unpin> Stream for T {}

/// TLS connections to the nodes of one rig. Cheap to clone.
#[derive(Clone)]
pub struct Tls {
    host: String,
    server_name: ServerName<'static>,
    connector: TlsConnector,
    verifier: Arc<Pinned>,
    /// None over TCP
    ble: Option<Ble>,
}

impl Tls {
    /// `host`: a name, an address or BLUETOOTH.
    /// `pin`: the fingerprint to accept, None to only read the rig's one
    pub fn new(host: &str, pin: Option<String>) -> Result<Tls, String> {
        let server_name = ServerName::try_from(host.to_owned())
            .map_err(|_| format!("{host} is not a host name or address"))?;
        let provider = Arc::new(rustls::crypto::ring::default_provider());
        let verifier = Arc::new(Pinned {
            pin,
            seen: Mutex::new(None),
            algorithms: provider.signature_verification_algorithms,
        });
        let mut config = ClientConfig::builder_with_provider(provider)
            .with_safe_default_protocol_versions()
            .map_err(|e| e.to_string())?
            .dangerous()
            .with_custom_certificate_verifier(verifier.clone())
            .with_no_client_auth();
        // gRPC over TLS is HTTP/2 negotiated by ALPN
        config.alpn_protocols = vec![b"h2".to_vec()];
        Ok(Tls {
            host: host.to_owned(),
            server_name,
            connector: TlsConnector::from(Arc::new(config)),
            verifier,
            ble: (host == BLUETOOTH).then(Ble::default),
        })
    }

    /// A connection to the TLS port of the node on `port` (its plain port)
    async fn dial(&self, port: u16, node: &str) -> Result<Box<dyn Stream>, OpenError> {
        let other = |text: String| OpenError::Other(text);
        let off = |port: u16| {
            other(format!("{node} does not answer on port {port}: not running, or its TLS port is off (HIL_TLS_DIR)"))
        };
        if let Some(ble) = &self.ble {
            let index = (port - super::HW_PORT) as u8;
            return match ble.open(index).await {
                Ok(stream) => Ok(Box::new(stream)),
                Err(e) if e.kind() == io::ErrorKind::ConnectionRefused => {
                    Err(off(port + TLS_PORT_OFFSET))
                }
                Err(e) => Err(other(e.to_string())),
            };
        }
        let port = port + TLS_PORT_OFFSET;
        let tcp =
            tokio::time::timeout(OPEN_TIMEOUT, TcpStream::connect((self.host.as_str(), port)))
                .await
                .map_err(|_| {
                    other(format!(
                        "no answer from {}:{port}, is this device on the rig's WiFi?",
                        self.host
                    ))
                })?
                .map_err(|e| match e.kind() {
                    io::ErrorKind::ConnectionRefused => off(port),
                    _ => other(format!("{}:{port}: {e}", self.host)),
                })?;
        let _ = tcp.set_nodelay(true);
        Ok(Box::new(tcp))
    }

    /// A TLS connection to the node on `port` (its plain port)
    pub async fn open(
        &self,
        port: u16,
        node: &str,
    ) -> Result<TlsStream<Box<dyn Stream>>, OpenError> {
        let other = |text: String| OpenError::Other(text);
        let tcp = self.dial(port, node).await?;
        let handshake = self.connector.connect(self.server_name.clone(), tcp);
        match tokio::time::timeout(OPEN_TIMEOUT, handshake).await {
            Ok(Ok(stream)) => Ok(stream),
            Ok(Err(e)) => Err(match self.seen() {
                Some(seen) if self.verifier.pin.as_deref() != Some(seen.as_str()) => {
                    OpenError::NotPinned(seen)
                }
                _ => other(format!("TLS to {node}: {e}")),
            }),
            Err(_) => Err(other(format!("TLS to {node}: no handshake in 5 s"))),
        }
    }

    /// Ends the Bluetooth connection, which frees the rig for another device
    pub fn close(&self) {
        if let Some(ble) = &self.ble {
            ble.close();
        }
    }

    /// The fingerprint the rig showed on the last handshake
    pub fn seen(&self) -> Option<String> {
        self.verifier.seen.lock().unwrap().clone()
    }

    /// A gRPC channel to the node on `port`. It connects on the first call,
    /// and again after a broken connection.
    pub fn grpc(&self, port: u16, node: &'static str) -> Channel {
        let tls = self.clone();
        let mut endpoint = Endpoint::from_static("http://rig");
        if self.ble.is_some() {
            endpoint = endpoint.initial_stream_window_size(BLUETOOTH_WINDOW);
        }
        endpoint.connect_with_connector_lazy(service_fn(move |_| {
            let tls = tls.clone();
            async move {
                match tls.open(port, node).await {
                    Ok(stream) => Ok(TokioIo::new(stream)),
                    Err(OpenError::NotPinned(seen)) => Err(io::Error::other(changed(&seen))),
                    Err(OpenError::Other(text)) => Err(io::Error::other(text)),
                }
            }
        }))
    }

    /// The node on `port` answers a TLS handshake. Over Bluetooth its port
    /// being open is enough, a handshake every 2 s would slow the rest down
    pub async fn probe(&self, port: u16) -> bool {
        if self.ble.is_some() {
            return self.dial(port, "").await.is_ok();
        }
        self.open(port, "").await.is_ok()
    }
}

/// The error for a certificate other than the pinned one
pub fn changed(seen: &str) -> String {
    format!("the rig's certificate changed (now {seen}), refused. If the rig made new TLS files, tap Forget rig in Settings")
}

/// Pinned fingerprints, one `host fingerprint` line per host
pub fn pin_of(file: &Path, host: &str) -> Option<String> {
    let text = fs::read_to_string(file).ok()?;
    text.lines().find_map(|line| {
        let (h, fp) = line.split_once(' ')?;
        (h == host).then(|| fp.to_owned())
    })
}

/// Sets (Some) or removes (None) the pin of `host`
pub fn set_pin(file: &Path, host: &str, fingerprint: Option<&str>) -> Result<(), String> {
    let text = fs::read_to_string(file).unwrap_or_default();
    let mut lines: Vec<String> = text
        .lines()
        .filter(|line| line.split_once(' ').is_some_and(|(h, _)| h != host))
        .map(str::to_owned)
        .collect();
    if let Some(fp) = fingerprint {
        lines.push(format!("{host} {fp}"));
    }
    write_private(file, &(lines.join("\n") + "\n"))
}

/// Writes a file only the app can read (the token, the pins)
pub fn write_private(file: &Path, text: &str) -> Result<(), String> {
    if let Some(dir) = file.parent() {
        fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    let mut options = fs::OpenOptions::new();
    options.write(true).create(true).truncate(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut options, 0o600);
    options
        .open(file)
        .and_then(|mut f| f.write_all(text.as_bytes()))
        .map_err(|e| format!("{}: {e}", file.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fingerprint_as_openssl_prints_it() {
        // SHA-256 of nothing
        assert!(fingerprint(b"").starts_with("E3:B0:C4:42:98:FC:1C:14:"));
        assert_eq!(fingerprint(b"").len(), 32 * 3 - 1);
    }

    #[test]
    fn only_the_pinned_certificate_passes() {
        let cert = CertificateDer::from(b"the rig".to_vec());
        let check = |pin: Option<String>| {
            let tls = Tls::new("192.168.68.65", pin).unwrap();
            let name = ServerName::try_from("rig").unwrap();
            let ok = tls
                .verifier
                .verify_server_cert(&cert, &[], &name, &[], UnixTime::now())
                .is_ok();
            (ok, tls.seen())
        };
        let fp = fingerprint(b"the rig");
        assert_eq!(check(None), (false, Some(fp.clone())));
        assert_eq!(check(Some(fp.clone())), (true, Some(fp.clone())));
        assert_eq!(check(Some(fingerprint(b"another"))), (false, Some(fp)));
    }

    #[test]
    fn pins_per_host() {
        let dir = std::env::temp_dir().join(format!("hil_app_pins_{}", std::process::id()));
        let file = dir.join("pinned_certs");
        assert_eq!(pin_of(&file, "rig"), None);
        set_pin(&file, "rig", Some("AA")).unwrap();
        set_pin(&file, "other", Some("BB")).unwrap();
        set_pin(&file, "rig", Some("CC")).unwrap();
        assert_eq!(pin_of(&file, "rig").as_deref(), Some("CC"));
        assert_eq!(pin_of(&file, "other").as_deref(), Some("BB"));
        set_pin(&file, "rig", None).unwrap();
        assert_eq!(pin_of(&file, "rig"), None);
        fs::remove_dir_all(&dir).unwrap();
    }

    /// The streams of a running goal over a link as slow as the Bluetooth of
    /// the LattePanda: no node drops the app, and no status is stale.
    /// Needs `python tests/bluetooth_bridge.py` in interface_package, which
    /// prints the HIL_BRIDGE to set:
    /// HIL_BRIDGE=... cargo test over_a_slow_link -- --ignored --nocapture
    #[tokio::test(flavor = "multi_thread")]
    #[ignore]
    async fn over_a_slow_link() {
        use crate::pb::amb::amb_control_service_client::AmbControlServiceClient;
        use crate::pb::amb::AmbStatusRequest;
        use crate::pb::hardware::hardware_service_client::HardwareServiceClient;
        use crate::pb::hardware::{
            AttitudeSubscribeRequest, MassDistSubscribeRequest, RwTeleSubscribeRequest,
        };
        use crate::pb::rw::rw_control_service_client::RwControlServiceClient;
        use crate::pb::rw::{RwGoal, RwStatusRequest, RwStopRequest};
        use std::time::{Instant, SystemTime, UNIX_EPOCH};

        const RUN: Duration = Duration::from_secs(20);
        const SETTLE: Duration = Duration::from_secs(4);

        let bridge = std::env::var("HIL_BRIDGE").unwrap();
        let parts: Vec<&str> = bridge.split(',').collect();
        let mut tls = Tls::new(BLUETOOTH, Some(parts[1].into())).unwrap();
        tls.ble = Some(super::super::ble::tests::over_tcp(parts[0]).await);
        let token = Token::new(parts[2], BLUETOOTH).unwrap();
        let mut hw = HardwareServiceClient::with_interceptor(
            tls.grpc(super::super::HW_PORT, "hardware node"),
            token.clone(),
        );
        let mut rw = RwControlServiceClient::with_interceptor(
            tls.grpc(super::super::RW_PORT, "RW node"),
            token.clone(),
        );
        let mut amb = AmbControlServiceClient::with_interceptor(
            tls.grpc(super::super::AMB_PORT, "AMB node"),
            token,
        );

        // (messages, oldest, longest gap) of a stream once it settled
        macro_rules! read {
            ($call:expr) => {{
                let mut stream = $call.await.unwrap().into_inner();
                tokio::spawn(async move {
                    let start = Instant::now();
                    let (mut count, mut oldest, mut gap) = (0, 0.0f64, 0.0f64);
                    let mut last = start;
                    while start.elapsed() < RUN {
                        let message = stream.message().await?;
                        let stamp = message.unwrap().header.unwrap().stamp.unwrap();
                        let sent = stamp.seconds as f64 + f64::from(stamp.nanos) * 1e-9;
                        let now = SystemTime::now().duration_since(UNIX_EPOCH).unwrap();
                        if start.elapsed() > SETTLE {
                            oldest = oldest.max(now.as_secs_f64() - sent);
                            gap = gap.max(last.elapsed().as_secs_f64());
                            count += 1;
                        }
                        last = Instant::now();
                    }
                    Ok::<_, tonic::Status>((count, oldest, gap))
                })
            }};
        }
        let readers = [
            (
                "attitude",
                read!(hw.subscribe_attitude(AttitudeSubscribeRequest {})),
            ),
            (
                "wheels",
                read!(hw.subscribe_rw_tele(RwTeleSubscribeRequest {})),
            ),
            (
                "masses",
                read!(hw.subscribe_mass_dist(MassDistSubscribeRequest {})),
            ),
            ("RW status", read!(rw.subscribe_status(RwStatusRequest {}))),
            ("RW goal", read!(rw.execute(RwGoal::default()))),
            (
                "AMB status",
                read!(amb.subscribe_status(AmbStatusRequest {})),
            ),
        ];
        tokio::time::sleep(SETTLE).await;
        let mut slowest_stop = Duration::ZERO;
        for _ in 0..10 {
            let start = Instant::now();
            let stopped = rw.stop(RwStopRequest {}).await;
            println!(
                "stop {:?} {:?}",
                start.elapsed(),
                stopped.err().map(|e| e.code())
            );
            slowest_stop = slowest_stop.max(start.elapsed());
            tokio::time::sleep(Duration::from_secs(1)).await;
        }
        let mut failed = slowest_stop > Duration::from_secs(1);
        for (name, reader) in readers {
            match reader.await.unwrap() {
                Ok((count, oldest, gap)) => {
                    let hz = f64::from(count) / (RUN - SETTLE).as_secs_f64();
                    println!("{name}: {hz:.1} Hz, oldest {oldest:.2} s, longest gap {gap:.2} s");
                    // 0.5 s without a status is stale in the page
                    let limit = if name == "RW goal" { 0.5 } else { 1.0 };
                    failed |= gap > limit || oldest > 0.5;
                }
                Err(e) => {
                    println!("{name}: dropped, {e}");
                    failed = true;
                }
            }
        }
        assert!(!failed);
    }

    #[test]
    fn token_header() {
        assert!(Token::new(" 0123abcd \n", "rig").is_ok());
        assert!(Token::new("bad\u{7}", "rig").is_err());
    }
}
