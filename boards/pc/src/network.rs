use std::collections::VecDeque;
use std::sync::Arc;

use core_interface::proto::MqttBrokerConnection as Status;
use core_interface::{MqttBroker, MqttCertBytes, MqttClientIdentity, MqttTrust};
use rust_mqtt::{
    Bytes,
    buffer::AllocBuffer,
    client::Client,
    client::MqttError,
    client::event::Event,
    client::options::{
        ConnectOptions, DisconnectOptions, PublicationOptions, SubscriptionOptions, TopicReference,
    },
    types::{MqttBinary, MqttString, ReasonCode, TopicFilter, TopicName},
};
use rustls::client::danger::{HandshakeSignatureValid, ServerCertVerified, ServerCertVerifier};
use rustls::pki_types::pem::PemObject;
use rustls::pki_types::{CertificateDer, PrivateKeyDer, ServerName, UnixTime};
use rustls::{DigitallySignedStruct, SignatureScheme};

/// Adapts a non-blocking stream (a `std::net::TcpStream`, or TLS over one) to
/// `embedded_io_async`'s `Read` and `Write` traits by polling every 1 ms via Embassy
/// timer when the socket would block. This mirrors the pattern used by `socket_can_task`.
pub(crate) struct NonBlockingTcpStream<S = std::net::TcpStream>(pub(crate) S);

impl<S> embedded_io_async::ErrorType for NonBlockingTcpStream<S> {
    type Error = embedded_io_async::ErrorKind;
}

impl<S: std::io::Read + std::io::Write> embedded_io_async::Read for NonBlockingTcpStream<S> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        loop {
            match self.0.read(buf) {
                Ok(n) => return Ok(n),
                Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    embassy_time::Timer::after(embassy_time::Duration::from_millis(1)).await;
                }
                Err(_) => return Err(embedded_io_async::ErrorKind::Other),
            }
        }
    }
}

impl<S: std::io::Read + std::io::Write> embedded_io_async::Write for NonBlockingTcpStream<S> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        loop {
            match self.0.write(buf) {
                Ok(n) => return Ok(n),
                Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    embassy_time::Timer::after(embassy_time::Duration::from_millis(1)).await;
                }
                Err(_) => return Err(embedded_io_async::ErrorKind::Other),
            }
        }
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        loop {
            match self.0.flush() {
                Ok(()) => return Ok(()),
                Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    embassy_time::Timer::after(embassy_time::Duration::from_millis(1)).await;
                }
                Err(_) => return Err(embedded_io_async::ErrorKind::Other),
            }
        }
    }
}

/// How long the driver waits for an inbound packet before it checks for frames to send.
const POLL_MS: u64 = 100;

/// How many frames wait for the broker to acknowledge earlier ones. A stalled uplink
/// fills it; what doesn't fit is dropped and the client handshakes again.
const MAX_PENDING_FRAMES: usize = 8;

/// One session with the broker for the relay (docs/mqtt-relay.md in the contracts):
/// connects with the device's client ID, subscribes to its device topics, then moves
/// secure channel frames both ways until an error, at which point it returns why, for the
/// app (`MqttBrokerState.connection`), so the caller reconnects. Nothing but frames is sent
/// or accepted.
async fn run_mqtt_session<S: std::io::Read + std::io::Write>(
    transport: NonBlockingTcpStream<S>,
    username: &str,
    password: &str,
) -> Status {
    match mqtt_session(transport, username, password).await {
        Ok(()) => Status::Unreachable,
        Err(status) => status,
    }
}

async fn mqtt_session<S: std::io::Read + std::io::Write>(
    transport: NonBlockingTcpStream<S>,
    username: &str,
    password: &str,
) -> Result<(), Status> {
    use embassy_time::{Duration, Instant};

    let (Some(client_id), Some(filter)) = (
        core_interface::relay_client_id(),
        core_interface::relay_subscribe_filter(),
    ) else {
        log::warn!("MQTT: no device identity yet");
        return Err(Status::Connecting);
    };

    let mut buffer = AllocBuffer;
    let mut client = Client::<_, _, 1, 4, 4, 0>::new(&mut buffer);

    let mut connect_opts = ConnectOptions::new().clean_start();
    if !username.is_empty() {
        connect_opts = connect_opts
            .user_name(MqttString::from_str_unchecked(username))
            .password(MqttBinary::from_slice_unchecked(password.as_bytes()));
    }

    client
        .connect(
            transport,
            &connect_opts,
            Some(MqttString::from_str_unchecked(&client_id)),
        )
        .await
        .map_err(|e| {
            log::warn!("MQTT: connect failed: {:?}", e);
            connect_failure(&e)
        })?;

    log::info!("MQTT: connected as '{client_id}', subscribing to '{filter}'");

    let topic_filter = TopicFilter::new_unchecked(MqttString::from_str_unchecked(&filter));
    client
        .subscribe(topic_filter, SubscriptionOptions::new().at_least_once())
        .await
        .map_err(|e| {
            log::warn!("MQTT: subscribe failed: {:?}", e);
            Status::Unreachable
        })?;

    // The broker may refuse the subscription (its ACL) and keep the connection open.
    // A cancelled poll is fine here: the session ends.
    let subscribed = embassy_time::with_timeout(Duration::from_secs(15), async {
        loop {
            match client.poll().await {
                Ok(Event::Suback(suback)) => return Ok(suback.reason_code),
                Ok(_) => {}
                Err(e) => return Err(e),
            }
        }
    })
    .await;
    match subscribed {
        Ok(Ok(reason)) if reason.is_success() => {}
        Ok(Ok(reason)) => {
            log::warn!(
                "MQTT: the broker refused the subscription to '{}' ({:?}): check its ACL; retrying in 60s",
                filter,
                reason
            );
            let _ = client.disconnect(&DisconnectOptions::new()).await;
            // Retrying can't help until the broker's settings change: save mobile data.
            // The caller waits 5 s more.
            core_interface::set_mqtt_broker_connection(Status::Refused);
            embassy_time::Timer::after(Duration::from_secs(55)).await;
            return Err(Status::Refused);
        }
        Ok(Err(e)) => {
            log::warn!("MQTT: subscribe failed: {:?}", e);
            return Err(Status::Unreachable);
        }
        Err(_timeout) => {
            log::warn!("MQTT: the broker didn't answer the subscription");
            return Err(Status::Unreachable);
        }
    }

    let Some(relay) = core_interface::relay_connect() else {
        return Err(Status::Connecting);
    };
    // Ends the relay's sessions however this one ends, also when the driver drops it for
    // new broker settings.
    let _relay = RelayGuard(relay);
    core_interface::set_mqtt_broker_connection(Status::Connected);
    log::info!("MQTT: relay ready");

    let result = async {
        let keepalive = Duration::from_secs(55);
        let mut last_ping = Instant::now();
        // Frames the client couldn't take yet (too many publications waiting for their
        // PUBACK), oldest first: sent once the broker acknowledges one.
        let mut pending: VecDeque<core_interface::RelayFrame> = VecDeque::new();
        let mut rejection_logged = false;
        loop {
            // Publish what is ready before polling inbound: responses and system state
            // first, then the vehicle state, as the relay decides.
            loop {
                let Some(frame) = pending.pop_front().or_else(|| {
                    core_interface::relay_try_next_frame(relay, Instant::now().as_millis())
                }) else {
                    break;
                };
                let topic = TopicName::new_unchecked(MqttString::from_str_unchecked(&frame.topic));
                let mut pub_opts =
                    PublicationOptions::new(TopicReference::Name(topic)).at_least_once();
                // Only the sealed retained state, which the broker keeps for clients that
                // connect later (docs/sealed-state.md in the contracts).
                if frame.retain {
                    pub_opts = pub_opts.retain();
                }
                match client
                    .publish(&pub_opts, Bytes::Borrowed(frame.frame.as_slice()))
                    .await
                {
                    Ok(_) => {}
                    Err(MqttError::SendQuotaExceeded | MqttError::SessionBuffer) => {
                        pending.push_front(frame);
                        break;
                    }
                    Err(e) => {
                        log::warn!("MQTT: publish failed: {:?}", e);
                        return Err(Status::Unreachable);
                    }
                }
            }

            if last_ping.elapsed() >= keepalive {
                client.ping().await.map_err(|e| {
                    log::warn!("MQTT: ping failed: {:?}", e);
                    Status::Unreachable
                })?;
                last_ping = Instant::now();
            }

            // Only the wait for a packet to start may time out. poll_body isn't cancel-safe:
            // it acknowledges a publication before returning it, so cancelling it there
            // loses the message.
            let poll_result = match embassy_time::with_timeout(
                Duration::from_millis(POLL_MS),
                client.poll_header(),
            )
            .await
            {
                Err(timeout) => Err(timeout),
                Ok(Ok(header)) => Ok(client.poll_body(header).await),
                Ok(Err(e)) => Ok(Err(e)),
            };

            match poll_result {
                Err(_timeout) => continue,
                Ok(Err(e)) => {
                    log::warn!("MQTT: poll error: {:?}", e);
                    // abort() panics if the broker sent a clean DISCONNECT
                    // (e.g. SessionTakenOver) because the network is still in
                    // Ok state. Only call it for IO/protocol errors.
                    if !matches!(e, MqttError::Disconnect { .. }) {
                        client.abort().await;
                    }
                    return Err(Status::Unreachable);
                }
                Ok(Ok(Event::Publish(p))) => {
                    // Never blocks on a downstream queue: the dispatcher answers through
                    // the session's queue with try_send (see docs/architecture.md).
                    let topic = String::from(p.topic.as_ref().as_str());
                    let payload = p.message.as_bytes().to_vec();
                    drop(p);
                    let reply = core_interface::relay_receive_frame(relay, &topic, &payload).await;
                    if let Some(reply) = reply {
                        let name =
                            TopicName::new_unchecked(MqttString::from_str_unchecked(&reply.topic));
                        let pub_opts =
                            PublicationOptions::new(TopicReference::Name(name)).at_least_once();
                        match client
                            .publish(&pub_opts, Bytes::Borrowed(reply.frame.as_slice()))
                            .await
                        {
                            Ok(_) => {}
                            // Sent before anything newer, so a handshake response still
                            // comes before its session's first frames.
                            Err(MqttError::SendQuotaExceeded | MqttError::SessionBuffer) => {
                                if pending.len() < MAX_PENDING_FRAMES {
                                    pending.push_back(reply);
                                } else {
                                    log::warn!(
                                        "MQTT: too many publications in flight, reply dropped"
                                    );
                                }
                            }
                            Err(e) => {
                                log::warn!("MQTT: publish failed: {:?}", e);
                                return Err(Status::Unreachable);
                            }
                        }
                    }
                }
                Ok(Ok(Event::PublishRejected(rejected))) => {
                    // Once per session: it would repeat for every frame.
                    if !rejection_logged {
                        rejection_logged = true;
                        log::warn!(
                            "MQTT: the broker rejected a publication ({:?}): check that its ACL lets the device write to its client topics",
                            rejected.reason_code
                        );
                    }
                }
                Ok(Ok(_)) => {}
            }
        }
    }
    .await;
    result
}

/// Ends the relay's broker session when dropped.
struct RelayGuard(core_interface::RelayConnection);

impl Drop for RelayGuard {
    fn drop(&mut self) {
        core_interface::relay_disconnect(self.0);
    }
}

/// Why the broker refused the connection, for the app.
fn connect_failure(e: &MqttError<'_>) -> Status {
    match e {
        MqttError::Disconnect {
            reason: ReasonCode::BadUserNameOrPassword | ReasonCode::NotAuthorized,
            ..
        } => Status::LoginRefused,
        MqttError::Disconnect { .. } => Status::Refused,
        _ => Status::Unreachable,
    }
}

/// Accepts the broker's certificate only if its public key is the pinned one
/// (`MqttTrust::PinnedKey`): neither the chain nor the name is checked, the key is. The
/// handshake's signatures are still verified, so the broker must hold that key.
#[derive(Debug)]
struct PinnedKeyVerifier {
    pinned: [u8; 32],
    algorithms: rustls::crypto::WebPkiSupportedAlgorithms,
}

impl ServerCertVerifier for PinnedKeyVerifier {
    fn verify_server_cert(
        &self,
        end_entity: &CertificateDer<'_>,
        _intermediates: &[CertificateDer<'_>],
        _server_name: &ServerName<'_>,
        _ocsp_response: &[u8],
        _now: UnixTime,
    ) -> Result<ServerCertVerified, rustls::Error> {
        match core_interface::certificate_public_key_sha256(end_entity.as_ref()) {
            Some(hash) if hash == self.pinned => Ok(ServerCertVerified::assertion()),
            Some(_) => Err(rustls::Error::InvalidCertificate(
                rustls::CertificateError::ApplicationVerificationFailure,
            )),
            None => Err(rustls::Error::InvalidCertificate(
                rustls::CertificateError::BadEncoding,
            )),
        }
    }

    fn verify_tls12_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        rustls::crypto::verify_tls12_signature(message, cert, dss, &self.algorithms)
    }

    fn verify_tls13_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        rustls::crypto::verify_tls13_signature(message, cert, dss, &self.algorithms)
    }

    fn supported_verify_schemes(&self) -> Vec<SignatureScheme> {
        self.algorithms.supported_schemes()
    }
}

fn certificates(bytes: &MqttCertBytes, what: &str) -> Result<Vec<CertificateDer<'static>>, String> {
    let certs = match bytes {
        MqttCertBytes::Pem(pem) => CertificateDer::pem_slice_iter(pem)
            .collect::<Result<Vec<_>, _>>()
            .map_err(|e| format!("{what}: {e}"))?,
        MqttCertBytes::Der(der) => vec![CertificateDer::from(der.clone())],
    };
    if certs.is_empty() {
        return Err(format!("{what}: no certificate"));
    }
    Ok(certs)
}

/// The rustls client configuration for a `mqtts://` broker: its certificate checked
/// against `trust`, and with a client certificate the device presents it (mTLS). There is
/// no configuration without verification.
fn tls_client_config(
    trust: &MqttTrust,
    client: Option<&MqttClientIdentity>,
) -> Result<Arc<rustls::ClientConfig>, String> {
    let provider = Arc::new(rustls::crypto::ring::default_provider());
    let builder = rustls::ClientConfig::builder_with_provider(provider.clone())
        .with_safe_default_protocol_versions()
        .map_err(|e| e.to_string())?;
    let builder = match trust {
        MqttTrust::PublicRoots => {
            let mut roots = rustls::RootCertStore::empty();
            roots.extend(webpki_roots::TLS_SERVER_ROOTS.iter().cloned());
            builder.with_root_certificates(roots)
        }
        MqttTrust::Ca(ca) => {
            let mut roots = rustls::RootCertStore::empty();
            for cert in certificates(ca, "CA certificate")? {
                roots
                    .add(cert)
                    .map_err(|e| format!("CA certificate: {e}"))?;
            }
            builder.with_root_certificates(roots)
        }
        MqttTrust::PinnedKey(pinned) => {
            builder
                .dangerous()
                .with_custom_certificate_verifier(Arc::new(PinnedKeyVerifier {
                    pinned: *pinned,
                    algorithms: provider.signature_verification_algorithms,
                }))
        }
    };
    let config = match client {
        Some(client) => {
            let chain = certificates(&client.certificate, "client certificate")?;
            let key =
                match &client.private_key {
                    MqttCertBytes::Pem(pem) => PrivateKeyDer::from_pem_slice(pem)
                        .map_err(|e| format!("client key: {e}"))?,
                    MqttCertBytes::Der(der) => PrivateKeyDer::try_from(der.clone())
                        .map_err(|e| format!("client key: {e}"))?,
                };
            builder
                .with_client_auth_cert(chain, key)
                .map_err(|e| format!("client certificate: {e}"))?
        }
        None => builder.with_no_client_auth(),
    };
    Ok(Arc::new(config))
}

/// Why a TLS handshake failed, for the app.
fn tls_failure(e: &std::io::Error) -> Status {
    match e
        .get_ref()
        .and_then(|inner| inner.downcast_ref::<rustls::Error>())
    {
        Some(rustls::Error::InvalidCertificate(_)) => Status::CertificateNotTrusted,
        _ => Status::TlsFailed,
    }
}

/// Runs the TLS handshake on a non-blocking `stream`, verifying the broker's
/// certificate against `broker_host`.
async fn tls_handshake(
    config: &Arc<rustls::ClientConfig>,
    broker_host: &str,
    mut stream: std::net::TcpStream,
) -> Result<rustls::StreamOwned<rustls::ClientConnection, std::net::TcpStream>, Status> {
    let name = ServerName::try_from(broker_host.to_string()).map_err(|e| {
        log::warn!("MQTT: broker host '{broker_host}': {e}");
        Status::TlsFailed
    })?;
    let mut conn = rustls::ClientConnection::new(config.clone(), name).map_err(|e| {
        log::warn!("MQTT: TLS: {e}");
        Status::TlsFailed
    })?;
    let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_secs(30);
    while conn.is_handshaking() {
        match conn.complete_io(&mut stream) {
            Ok(_) => {}
            Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                if embassy_time::Instant::now() > deadline {
                    log::warn!("MQTT: TLS handshake timed out");
                    return Err(Status::Unreachable);
                }
                embassy_time::Timer::after(embassy_time::Duration::from_millis(1)).await;
            }
            Err(e) => {
                log::warn!("MQTT: TLS handshake failed: {e}");
                return Err(tls_failure(&e));
            }
        }
    }
    Ok(rustls::StreamOwned::new(conn, stream))
}

/// Connects to `broker` (TCP, then TLS for `mqtts://`) and runs a session until it ends.
/// Returns why it ended, for the app.
async fn connect_and_run(broker: &MqttBroker) -> Status {
    let tls_config = match &broker.trust {
        None => None,
        Some(trust) => match tls_client_config(trust, broker.client.as_ref()) {
            Ok(config) => Some(config),
            Err(e) => {
                // Never falls back to plain TCP.
                log::error!("MQTT: TLS settings rejected ({e})");
                return Status::TlsFailed;
            }
        },
    };
    let addr = format!("{}:{}", broker.host, broker.port);
    log::info!("MQTT: connecting to {}", addr);
    let stream = match std::net::TcpStream::connect(&addr) {
        Ok(s) => s,
        Err(e) => {
            log::warn!("MQTT: TCP connect failed: {}", e);
            return Status::Unreachable;
        }
    };
    stream
        .set_nonblocking(true)
        .expect("set_nonblocking failed");
    match &tls_config {
        None => {
            run_mqtt_session(
                NonBlockingTcpStream(stream),
                &broker.username,
                &broker.password,
            )
            .await
        }
        Some(config) => match tls_handshake(config, &broker.host, stream).await {
            Ok(tls_stream) => {
                log::info!("MQTT: TLS established");
                run_mqtt_session(
                    NonBlockingTcpStream(tls_stream),
                    &broker.username,
                    &broker.password,
                )
                .await
            }
            Err(status) => status,
        },
    }
}

/// Returns once the broker settings differ from `generation`.
async fn broker_changed_since(generation: u32) {
    while core_interface::mqtt_broker_generation() == generation {
        core_interface::mqtt_broker_changed().await;
    }
}

/// Public MQTT driver task. Connects to the broker of `core_interface::mqtt_broker` (set
/// over BLE, or the built-in one), runs the session, reports how it went, and reconnects
/// on any failure, or at once when the settings change.
#[embassy_executor::task]
pub async fn mqtt_driver_task() {
    use embassy_futures::select::{Either, select};
    use embassy_time::{Duration, Timer};

    core_interface::mqtt_broker_ready().await;
    loop {
        let generation = core_interface::mqtt_broker_generation();
        let Some(broker) = core_interface::mqtt_broker() else {
            log::info!("MQTT: no broker set, the relay is off");
            core_interface::set_mqtt_broker_connection(Status::NotConfigured);
            broker_changed_since(generation).await;
            core_interface::mqtt_broker_settled().await;
            continue;
        };
        core_interface::set_mqtt_broker_connection(Status::Connecting);
        let ended = select(connect_and_run(&broker), broker_changed_since(generation)).await;
        let Either::First(status) = ended else {
            log::info!("MQTT: broker settings changed, reconnecting");
            core_interface::mqtt_broker_settled().await;
            continue;
        };
        core_interface::set_mqtt_broker_connection(status);
        log::info!("MQTT: session ended, reconnecting in 5s");
        // New settings don't wait.
        let _ = select(
            Timer::after(Duration::from_secs(5)),
            broker_changed_since(generation),
        )
        .await;
    }
}
