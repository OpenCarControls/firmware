use std::collections::VecDeque;
use std::sync::Arc;

use core_interface::MqttTls;
use rust_mqtt::{
    Bytes,
    buffer::AllocBuffer,
    client::Client,
    client::MqttError,
    client::event::Event,
    client::options::{
        ConnectOptions, DisconnectOptions, PublicationOptions, SubscriptionOptions, TopicReference,
    },
    types::{MqttBinary, MqttString, TopicFilter, TopicName},
};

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
/// secure channel frames both ways until an error, at which point it returns `Err(())`
/// so the caller reconnects. Nothing but frames is sent or accepted.
async fn run_mqtt_session<S: std::io::Read + std::io::Write>(
    transport: NonBlockingTcpStream<S>,
    username: &'static str,
    password: &'static str,
) -> Result<(), ()> {
    use embassy_time::{Duration, Instant};

    let (Some(client_id), Some(filter)) = (
        core_interface::relay_client_id(),
        core_interface::relay_subscribe_filter(),
    ) else {
        log::warn!("MQTT: no device identity yet");
        return Err(());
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
        })?;

    log::info!("MQTT: connected as '{client_id}', subscribing to '{filter}'");

    let topic_filter = TopicFilter::new_unchecked(MqttString::from_str_unchecked(&filter));
    client
        .subscribe(topic_filter, SubscriptionOptions::new().at_least_once())
        .await
        .map_err(|e| {
            log::warn!("MQTT: subscribe failed: {:?}", e);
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
            embassy_time::Timer::after(Duration::from_secs(55)).await;
            return Err(());
        }
        Ok(Err(e)) => {
            log::warn!("MQTT: subscribe failed: {:?}", e);
            return Err(());
        }
        Err(_timeout) => {
            log::warn!("MQTT: the broker didn't answer the subscription");
            return Err(());
        }
    }

    let Some(relay) = core_interface::relay_connect() else {
        return Err(());
    };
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
                let pub_opts = PublicationOptions::new(TopicReference::Name(topic)).at_least_once();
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
                        return Err(());
                    }
                }
            }

            if last_ping.elapsed() >= keepalive {
                client.ping().await.map_err(|e| {
                    log::warn!("MQTT: ping failed: {:?}", e);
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
                    return Err(());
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
                                return Err(());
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
    core_interface::relay_disconnect(relay);
    result
}

/// The rustls client configuration for `tls`: the broker must chain to `ca_pem`;
/// with a client certificate the device presents it (mTLS).
fn tls_client_config(tls: &MqttTls) -> Result<Arc<rustls::ClientConfig>, String> {
    use rustls::pki_types::pem::PemObject;
    use rustls::pki_types::{CertificateDer, PrivateKeyDer};

    let mut roots = rustls::RootCertStore::empty();
    for cert in CertificateDer::pem_slice_iter(tls.ca_pem) {
        let cert = cert.map_err(|e| format!("CA certificate: {e}"))?;
        roots
            .add(cert)
            .map_err(|e| format!("CA certificate: {e}"))?;
    }
    if roots.is_empty() {
        return Err("CA certificate: no certificate in the PEM".into());
    }
    let builder = rustls::ClientConfig::builder_with_provider(Arc::new(
        rustls::crypto::ring::default_provider(),
    ))
    .with_safe_default_protocol_versions()
    .map_err(|e| e.to_string())?
    .with_root_certificates(roots);
    let config = match &tls.client {
        Some(client) => {
            let chain = CertificateDer::pem_slice_iter(client.cert_pem)
                .collect::<Result<Vec<_>, _>>()
                .map_err(|e| format!("client certificate: {e}"))?;
            let key = PrivateKeyDer::from_pem_slice(client.key_pem)
                .map_err(|e| format!("client key: {e}"))?;
            builder
                .with_client_auth_cert(chain, key)
                .map_err(|e| format!("client certificate: {e}"))?
        }
        None => builder.with_no_client_auth(),
    };
    Ok(Arc::new(config))
}

/// Runs the TLS handshake on a non-blocking `stream`, verifying the broker's
/// certificate against `broker_host`.
async fn tls_handshake(
    config: &Arc<rustls::ClientConfig>,
    broker_host: &'static str,
    mut stream: std::net::TcpStream,
) -> Result<rustls::StreamOwned<rustls::ClientConnection, std::net::TcpStream>, String> {
    let name = rustls::pki_types::ServerName::try_from(broker_host)
        .map_err(|e| format!("broker host '{broker_host}': {e}"))?;
    let mut conn =
        rustls::ClientConnection::new(config.clone(), name).map_err(|e| e.to_string())?;
    let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_secs(30);
    while conn.is_handshaking() {
        match conn.complete_io(&mut stream) {
            Ok(_) => {}
            Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                if embassy_time::Instant::now() > deadline {
                    return Err("handshake timed out".into());
                }
                embassy_time::Timer::after(embassy_time::Duration::from_millis(1)).await;
            }
            Err(e) => return Err(e.to_string()),
        }
    }
    Ok(rustls::StreamOwned::new(conn, stream))
}

/// Public MQTT driver task. Opens a non-blocking TCP connection to the broker (with
/// TLS when `tls` is set), runs the session, and reconnects on any failure.
#[embassy_executor::task]
pub async fn mqtt_driver_task(
    broker_host: &'static str,
    broker_port: u16,
    username: &'static str,
    password: &'static str,
    tls: Option<MqttTls>,
) {
    use embassy_time::{Duration, Timer};

    let tls_config = match tls.as_ref().map(tls_client_config).transpose() {
        Ok(config) => config,
        Err(e) => {
            // A bad certificate won't fix itself: stay offline rather than fall back
            // to plain TCP.
            log::error!("MQTT: TLS settings rejected ({e}); MQTT stays off");
            return;
        }
    };

    loop {
        let addr = format!("{}:{}", broker_host, broker_port);
        log::info!("MQTT: connecting to {}", addr);

        let stream = match std::net::TcpStream::connect(&addr) {
            Ok(s) => s,
            Err(e) => {
                log::warn!("MQTT: TCP connect failed: {}, retrying in 5s", e);
                Timer::after(Duration::from_secs(5)).await;
                continue;
            }
        };
        stream
            .set_nonblocking(true)
            .expect("set_nonblocking failed");

        let result = match &tls_config {
            None => run_mqtt_session(NonBlockingTcpStream(stream), username, password).await,
            Some(config) => match tls_handshake(config, broker_host, stream).await {
                Ok(tls_stream) => {
                    log::info!("MQTT: TLS established");
                    run_mqtt_session(NonBlockingTcpStream(tls_stream), username, password).await
                }
                Err(e) => {
                    log::warn!("MQTT: TLS handshake failed: {e}");
                    Err(())
                }
            },
        };
        if result.is_err() {
            log::info!("MQTT: session ended, reconnecting in 5s");
        }
        Timer::after(Duration::from_secs(5)).await;
    }
}
