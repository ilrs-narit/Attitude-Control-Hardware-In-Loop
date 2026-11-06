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
use tokio::net::TcpStream;
use tokio_rustls::client::TlsStream;
use tokio_rustls::TlsConnector;
use tonic::metadata::{Ascii, MetadataValue};
use tonic::service::Interceptor;
use tonic::transport::{Channel, Endpoint};
use tower::service_fn;

/// common.TLS_PORT_OFFSET of the nodes: 50061 hardware, 50062 RW, 50063 AMB
pub const TLS_PORT_OFFSET: u16 = 10;
const OPEN_TIMEOUT: Duration = Duration::from_secs(5);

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

/// Adds the token to every call
#[derive(Clone)]
pub struct Token(MetadataValue<Ascii>);

impl Token {
    pub fn new(token: &str) -> Result<Token, String> {
        format!("Bearer {}", token.trim())
            .parse()
            .map(Token)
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
            .insert("authorization", self.0.clone());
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

/// TLS connections to the nodes of one rig. Cheap to clone.
#[derive(Clone)]
pub struct Tls {
    host: String,
    server_name: ServerName<'static>,
    connector: TlsConnector,
    verifier: Arc<Pinned>,
}

impl Tls {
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
        })
    }

    /// A TLS connection to the node on `port` (its plain port)
    pub async fn open(&self, port: u16, node: &str) -> Result<TlsStream<TcpStream>, OpenError> {
        let port = port + TLS_PORT_OFFSET;
        let other = |text: String| OpenError::Other(text);
        let tcp = tokio::time::timeout(OPEN_TIMEOUT, TcpStream::connect((self.host.as_str(), port)))
            .await
            .map_err(|_| other(format!("no answer from {}:{port}, is the phone on the rig's WiFi?", self.host)))?
            .map_err(|e| match e.kind() {
                io::ErrorKind::ConnectionRefused => other(format!(
                    "{node} does not answer on port {port}: not running, or its TLS port is off (HIL_TLS_DIR)"
                )),
                _ => other(format!("{}:{port}: {e}", self.host)),
            })?;
        let _ = tcp.set_nodelay(true);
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

    /// The fingerprint the rig showed on the last handshake
    pub fn seen(&self) -> Option<String> {
        self.verifier.seen.lock().unwrap().clone()
    }

    /// A gRPC channel to the node on `port`. It connects on the first call,
    /// and again after a broken connection.
    pub fn grpc(&self, port: u16, node: &'static str) -> Channel {
        let tls = self.clone();
        Endpoint::from_static("http://rig").connect_with_connector_lazy(service_fn(move |_| {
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

    /// The node on `port` answers a TLS handshake
    pub async fn probe(&self, port: u16) -> bool {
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

    #[test]
    fn token_header() {
        assert!(Token::new(" 0123abcd \n").is_ok());
        assert!(Token::new("bad\u{7}").is_err());
    }
}
