//! WiFi stack initialisation and MQTT driver for the ESP32 board.
//!
//! `init_wifi` brings up the ESP radio WiFi peripheral and creates the `embassy-net` stack,
//! spawning an internal connection-management task that reconnects automatically. The
//! LTE uplink (`modem::init_lte`) creates the same kind of stack over PPP instead. LAN
//! direct (`lan.rs`) runs on the WiFi stack.
//!
//! `mqtt_driver_task` connects to the MQTT broker over TCP (with TLS through MbedTLS for
//! `mqtts://`, see `docs/mqtt-relay.md`), on WiFi when a build has both uplinks and WiFi
//! is up, on LTE otherwise. It subscribes to the device's relay topics and moves secure
//! channel frames between the broker and `core_interface`'s relay, and reconnects from
//! scratch on any session failure.

#[cfg(feature = "hardware")]
mod hardware {
    use alloc::collections::VecDeque;
    use alloc::string::String;
    use core::cell::Cell;

    use crate::uplink::WifiUplink;
    use core_interface::MqttTls;
    use embassy_net::{Runner, Stack, StackResources, dns::DnsQueryType, tcp::TcpSocket};
    use esp_radio::wifi::sta::StationConfig;
    use esp_radio::wifi::{
        Config as WifiModeConfig, ControllerConfig as WifiControllerConfig,
        Interface as WifiInterface, WifiController,
    };
    use rust_mqtt::{
        Bytes,
        buffer::AllocBuffer,
        client::Client,
        client::MqttError,
        client::event::Event,
        client::options::{
            ConnectOptions, DisconnectOptions, PublicationOptions, SubscriptionOptions,
            TopicReference,
        },
        types::{MqttBinary, MqttString, TopicFilter, TopicName},
    };

    // 1 socket for the MQTT TCP connection + 1 to check the broker over WiFi while the
    // relay runs on LTE + 1 for the SavvyCAN CAN logger + 1 for DNS + 2 for smoltcp
    // internals (DHCP, ARP), and LAN direct's when it is built in.
    #[cfg(not(feature = "lan"))]
    pub(crate) const NET_RESOURCES_SOCKETS: usize = 6;
    #[cfg(feature = "lan")]
    pub(crate) const NET_RESOURCES_SOCKETS: usize = 6 + crate::lan::LAN_SOCKETS;

    /// A network stack, over WiFi (`init_wifi`) or LTE (`init_lte`).
    pub type NetStack = Stack<'static>;

    /// Internal task: drives the smoltcp network stack.
    #[embassy_executor::task]
    async fn net_task(mut runner: Runner<'static, WifiInterface<'static>>) {
        runner.run().await;
    }

    /// Internal task: manages WiFi association with automatic reconnect.
    #[embassy_executor::task]
    async fn wifi_connection_task(
        mut controller: WifiController<'static>,
        ssid: &'static str,
        password: &'static str,
    ) {
        use embassy_time::{Duration, Timer};

        controller
            .set_config(&WifiModeConfig::Station(
                StationConfig::default()
                    .with_ssid(String::from(ssid))
                    .with_password(String::from(password).into()),
            ))
            .unwrap();

        log::info!("WiFi: started");

        loop {
            log::info!("WiFi: connecting to '{}'", ssid);
            match controller.connect_async().await {
                Ok(_) => {
                    log::info!("WiFi: connected");
                    crate::status_leds::set_flag(crate::status_leds::FLAG_WIFI, true);
                    let _ = controller.wait_for_disconnect_async().await;
                    crate::status_leds::set_flag(crate::status_leds::FLAG_WIFI, false);
                    log::warn!("WiFi: disconnected, reconnecting in 5s");
                }
                Err(e) => {
                    crate::status_leds::set_flag(crate::status_leds::FLAG_WIFI, false);
                    log::warn!("WiFi: connect failed: {:?}, retrying in 5s", e);
                }
            }
            Timer::after(Duration::from_secs(5)).await;
        }
    }

    /// Initialises the WiFi peripheral, creates the `embassy-net` stack, and
    /// spawns the network runner and connection tasks. Returns a reference to
    /// the stack that can be passed to `mqtt_driver_task`.
    pub fn init_wifi(
        spawner: &embassy_executor::Spawner,
        wifi_peri: esp_hal::peripherals::WIFI<'static>,
        ssid: &'static str,
        password: &'static str,
    ) -> &'static NetStack {
        use static_cell::StaticCell;

        static RESOURCES: StaticCell<StackResources<NET_RESOURCES_SOCKETS>> = StaticCell::new();
        static STACK: StaticCell<NetStack> = StaticCell::new();

        let (controller, interfaces) =
            esp_radio::wifi::new(wifi_peri, WifiControllerConfig::default())
                .expect("WiFi init failed");

        let net_config = embassy_net::Config::dhcpv4(Default::default());
        // Seeds TCP sequence numbers and ephemeral ports: a fixed seed would make them
        // predictable after every boot.
        let mut seed = [0u8; 8];
        esp_hal::rng::Rng::new().read(&mut seed);
        let (stack, runner) = embassy_net::new(
            interfaces.station,
            net_config,
            RESOURCES.init(StackResources::new()),
            u64::from_le_bytes(seed),
        );
        let stack_ref = STACK.init(stack);

        spawner.spawn(net_task(runner).unwrap());
        spawner.spawn(wifi_connection_task(controller, ssid, password).unwrap());

        stack_ref
    }

    // ─── TLS ──────────────────────────────────────────────────────────────────

    /// TLS through MbedTLS, only in builds for a mqtts:// broker.
    #[cfg(feature = "mqtt-tls")]
    mod tls {
        use alloc::ffi::CString;
        use core::ffi::CStr;

        use core_interface::MqttTls;

        /// MbedTLS's random source: the hardware RNG, a true random source while the radio
        /// runs (BLE always does).
        struct TlsRng;

        impl rand_core_010::TryRng for TlsRng {
            type Error = core::convert::Infallible;
            fn try_next_u32(&mut self) -> Result<u32, Self::Error> {
                Ok(esp_hal::rng::Rng::new().random())
            }
            fn try_next_u64(&mut self) -> Result<u64, Self::Error> {
                let mut bytes = [0u8; 8];
                esp_hal::rng::Rng::new().read(&mut bytes);
                Ok(u64::from_le_bytes(bytes))
            }
            fn try_fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), Self::Error> {
                esp_hal::rng::Rng::new().read(dest);
                Ok(())
            }
        }

        impl rand_core_010::TryCryptoRng for TlsRng {}

        /// The parsed TLS settings, built once per boot.
        pub(super) struct TlsSetup {
            pub(super) tls: mbedtls_rs::Tls<'static>,
            pub(super) config: mbedtls_rs::ClientSessionConfig<'static>,
        }

        /// MbedTLS parses PEM from a NUL-terminated string.
        fn pem_cstr(pem: &[u8]) -> Option<CString> {
            let pem = pem.strip_suffix(&[0]).unwrap_or(pem);
            CString::new(pem).ok()
        }

        /// Parses the CA, the device certificate and key, and pins the broker's name for
        /// hostname verification.
        pub(super) fn tls_setup(
            tls: &MqttTls,
            broker_host: &'static str,
        ) -> Result<TlsSetup, &'static str> {
            use mbedtls_rs::{
                AuthMode, Certificate, ClientSessionConfig, Credentials, PrivateKey, X509,
            };
            use static_cell::StaticCell;

            static RNG: StaticCell<TlsRng> = StaticCell::new();

            let ca = pem_cstr(tls.ca_pem).ok_or("CA certificate isn't PEM text")?;
            let ca_chain = Certificate::new(X509::PEM(&ca)).map_err(|_| "CA certificate")?;
            let creds = match &tls.client {
                Some(client) => {
                    let cert =
                        pem_cstr(client.cert_pem).ok_or("client certificate isn't PEM text")?;
                    let key = pem_cstr(client.key_pem).ok_or("client key isn't PEM text")?;
                    Some(Credentials {
                        certificate: Certificate::new(X509::PEM(&cert))
                            .map_err(|_| "client certificate")?,
                        private_key: PrivateKey::new(X509::PEM(&key), None)
                            .map_err(|_| "client key")?,
                    })
                }
                None => None,
            };
            // Lives for the whole boot, like the session config that points to it.
            let server_name: &'static CStr = alloc::boxed::Box::leak(
                CString::new(broker_host)
                    .map_err(|_| "broker host")?
                    .into_boxed_c_str(),
            );
            let mut config = ClientSessionConfig::new();
            config.ca_chain = Some(ca_chain);
            config.creds = creds;
            config.server_name = Some(server_name);
            config.auth_mode = AuthMode::Required;
            let tls = mbedtls_rs::Tls::new(RNG.init(TlsRng)).map_err(|_| "TLS already started")?;
            Ok(TlsSetup { tls, config })
        }
    }

    /// How many frames wait for the broker to acknowledge earlier ones. A stalled uplink
    /// fills it; what doesn't fit is dropped and the client handshakes again.
    const MAX_PENDING_FRAMES: usize = 8;

    /// One session with the broker for the relay (docs/mqtt-relay.md in the contracts):
    /// connects with the device's client ID, subscribes to its device topics, then moves
    /// secure channel frames both ways until an error, at which point it returns
    /// `Err(())` so the caller reconnects. Nothing but frames is sent or accepted.
    ///
    /// It can be stuck for long in a write to a dead connection, so it doesn't watch the
    /// uplink itself: the driver does, with what `link` says, and drops it.
    async fn run_mqtt_session<N: embedded_io_async::Read + embedded_io_async::Write>(
        network: N,
        username: &'static str,
        password: &'static str,
        link: &SessionLink,
    ) -> Result<(), ()> {
        use embassy_time::{Duration, Instant};

        let (Some(client_id), Some(filter)) = (
            core_interface::relay_client_id(),
            core_interface::relay_subscribe_filter(),
        ) else {
            log::warn!("MQTT: no device identity yet");
            return Err(());
        };

        link.sent();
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
                network,
                &connect_opts,
                Some(MqttString::from_str_unchecked(&client_id)),
            )
            .await
            .map_err(|e| {
                log::warn!("MQTT: connect failed: {:?}", e);
            })?;

        log::info!(
            "MQTT: connected as '{}', subscribing to '{}'",
            client_id,
            filter
        );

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
        // Also when the driver drops the session.
        let _relay_end = RelayEnd(relay);
        link.received();
        link.ready.set(true);
        log::info!("MQTT: relay ready");

        let keepalive = Duration::from_secs(55);
        let mut last_ping = Instant::now();
        // Frames the client couldn't take yet (too many publications waiting for their
        // PUBACK), oldest first: sent once the broker acknowledges one.
        let mut pending: VecDeque<core_interface::RelayFrame> = VecDeque::new();
        let mut rejection_logged = false;
        loop {
            // Publish what is ready before polling inbound: responses and system
            // state first, then the vehicle state, as the relay decides.
            loop {
                let Some(frame) = pending.pop_front().or_else(|| {
                    core_interface::relay_try_next_frame(relay, Instant::now().as_millis())
                }) else {
                    break;
                };
                let topic = TopicName::new_unchecked(MqttString::from_str_unchecked(&frame.topic));
                let pub_opts = PublicationOptions::new(TopicReference::Name(topic)).at_least_once();
                link.sent();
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
                link.sent();
                client.ping().await.map_err(|e| {
                    log::warn!("MQTT: ping failed: {:?}", e);
                })?;
                last_ping = Instant::now();
            }

            // Only the wait for a packet to start may time out. poll_body isn't cancel-safe:
            // it acknowledges a publication before returning it, so cancelling it there
            // loses the message.
            let poll_result =
                match embassy_time::with_timeout(Duration::from_millis(100), client.poll_header())
                    .await
                {
                    Err(timeout) => Err(timeout),
                    Ok(Ok(header)) => {
                        // It may have to write an acknowledgement.
                        link.received();
                        link.sent();
                        let event = client.poll_body(header).await;
                        link.received();
                        Ok(event)
                    }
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
                    // Never blocks on a downstream queue: the dispatcher answers
                    // through the session's queue with try_send (see
                    // docs/architecture.md).
                    let topic = String::from(p.topic.as_ref().as_str());
                    let payload = p.message.as_bytes().to_vec();
                    drop(p);
                    let reply = core_interface::relay_receive_frame(relay, &topic, &payload).await;
                    if let Some(reply) = reply {
                        let name =
                            TopicName::new_unchecked(MqttString::from_str_unchecked(&reply.topic));
                        let pub_opts =
                            PublicationOptions::new(TopicReference::Name(name)).at_least_once();
                        link.sent();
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

    /// What a broker session tells the driver.
    #[derive(Default)]
    struct SessionLink {
        /// The broker accepted the device and its subscription.
        ready: Cell<bool>,
        /// Since when something sent has had no sign of life from the broker.
        waiting_since: Cell<Option<embassy_time::Instant>>,
    }

    impl SessionLink {
        fn sent(&self) {
            if self.waiting_since.get().is_none() {
                self.waiting_since.set(Some(embassy_time::Instant::now()));
            }
        }

        fn received(&self) {
            self.waiting_since.set(None);
        }
    }

    /// Ends the relay's broker session when dropped.
    struct RelayEnd(core_interface::RelayConnection);

    impl Drop for RelayEnd {
        fn drop(&mut self) {
            core_interface::relay_disconnect(self.0);
        }
    }

    /// How long the broker may leave something unanswered before the connection is taken
    /// for dead. TCP alone needs minutes, and a carrier or a router can forget a connection
    /// without telling either end.
    const BROKER_SILENCE: embassy_time::Duration = embassy_time::Duration::from_secs(30);

    /// Returns why the session on `uplink` has to be dropped, once it has to be.
    async fn watch_session(uplink: &'static NetStack, link: &SessionLink) -> &'static str {
        loop {
            embassy_time::Timer::after(embassy_time::Duration::from_millis(250)).await;
            if !uplink.is_config_up() {
                return "the uplink went down";
            }
            if link
                .waiting_since
                .get()
                .is_some_and(|since| since.elapsed() >= BROKER_SILENCE)
            {
                return "the broker stopped answering";
            }
        }
    }

    /// How long the broker may take to answer over WiFi when there is LTE to use instead.
    const WIFI_CONNECT_TIMEOUT: embassy_time::Duration = embassy_time::Duration::from_secs(10);

    /// Resolves the broker on `stack` and connects `socket` to it. Logs why it can't.
    async fn connect_broker(
        stack: &NetStack,
        socket: &mut TcpSocket<'_>,
        host: &str,
        port: u16,
    ) -> Result<(), ()> {
        // Numeric addresses are returned as they are, without a query.
        let addr = match stack.dns_query(host, DnsQueryType::A).await {
            Ok(addrs) if !addrs.is_empty() => addrs[0],
            Ok(_) | Err(_) => {
                log::warn!("MQTT: can't resolve '{}'", host);
                return Err(());
            }
        };
        socket.connect((addr, port)).await.map_err(|e| {
            log::warn!("MQTT: TCP connect to {}:{} failed: {:?}", addr, port, e);
        })
    }

    /// While the relay runs on LTE: returns once WiFi has settled and the broker answers
    /// over it, for the driver to leave LTE.
    async fn watch_wifi(stack: &'static NetStack, wifi: &mut WifiUplink, host: &str, port: u16) {
        use embassy_time::{Duration, Instant, Timer};

        loop {
            Timer::after(Duration::from_millis(500)).await;
            if !wifi.should_check(stack.is_config_up(), Instant::now().as_millis()) {
                continue;
            }
            let mut rx = [0u8; 64];
            let mut tx = [0u8; 64];
            let mut socket = TcpSocket::new(*stack, &mut rx, &mut tx);
            let answered = matches!(
                embassy_time::with_timeout(
                    WIFI_CONNECT_TIMEOUT,
                    connect_broker(stack, &mut socket, host, port),
                )
                .await,
                Ok(Ok(()))
            );
            socket.abort();
            let _ = embassy_time::with_timeout(Duration::from_secs(1), socket.flush()).await;
            if answered {
                return;
            }
            let wait_ms = wifi.failed(Instant::now().as_millis());
            log::warn!(
                "MQTT: no broker over WiFi, staying on LTE; checking again in {}s",
                wait_ms / 1000
            );
        }
    }

    /// The stack to connect on: `stack` when it is up, else `fallback` when it is up,
    /// waiting for either. With `avoid_stack`, `fallback` goes first. Also whether it is
    /// the fallback.
    async fn pick_uplink(
        stack: &'static NetStack,
        fallback: Option<&'static NetStack>,
        avoid_stack: bool,
    ) -> (&'static NetStack, bool) {
        loop {
            let fallback_up = fallback.is_some_and(|f| f.is_config_up());
            if stack.is_config_up() && !(avoid_stack && fallback_up) {
                return (stack, false);
            }
            if let Some(fallback) = fallback
                && fallback.is_config_up()
            {
                return (fallback, true);
            }
            log::debug!("MQTT: waiting for network...");
            match fallback {
                None => stack.wait_config_up().await,
                Some(fallback) => {
                    embassy_futures::select::select(
                        stack.wait_config_up(),
                        fallback.wait_config_up(),
                    )
                    .await;
                }
            }
        }
    }

    /// Public MQTT driver task. Waits for the network, resolves the broker, opens a TCP connection to the
    /// broker, runs the session, and reconnects on any failure.
    ///
    /// `stack` is the preferred uplink (WiFi, or the build's only one). A build with WiFi
    /// and LTE passes the LTE stack as `fallback`: the relay runs on WiFi while the broker
    /// can be reached through it, on LTE otherwise (see `uplink.rs`).
    #[embassy_executor::task]
    pub async fn mqtt_driver_task(
        stack: &'static NetStack,
        fallback: Option<&'static NetStack>,
        broker_host: &'static str,
        broker_port: u16,
        username: &'static str,
        password: &'static str,
        tls: Option<MqttTls>,
    ) {
        use embassy_futures::select::{Either3, select3};
        use embassy_time::{Duration, Instant, Timer};

        #[cfg(not(feature = "mqtt-tls"))]
        if tls.is_some() {
            log::error!("MQTT: built without TLS (the mqtt-tls feature); MQTT stays off");
            return;
        }
        #[cfg(feature = "mqtt-tls")]
        let tls = match tls.map(|t| tls::tls_setup(&t, broker_host)).transpose() {
            Ok(tls) => tls,
            Err(e) => {
                // A bad certificate won't fix itself: stay offline rather than fall
                // back to plain TCP.
                log::error!("MQTT: TLS settings rejected ({}); MQTT stays off", e);
                return;
            }
        };

        const TCP_RX: usize = 4096;
        const TCP_TX: usize = 4096;

        let mut rx_buffer = [0u8; TCP_RX];
        let mut tx_buffer = [0u8; TCP_TX];

        let mut wifi = WifiUplink::new();
        loop {
            let avoid_wifi = !wifi.may_try(Instant::now().as_millis());
            let (uplink, on_fallback) = pick_uplink(stack, fallback, avoid_wifi).await;
            if fallback.is_some() {
                log::info!("MQTT: using {}", if on_fallback { "LTE" } else { "WiFi" });
            }
            let link = SessionLink::default();

            let session = async {
                let mut socket = TcpSocket::new(*uplink, &mut rx_buffer, &mut tx_buffer);
                // Longer than the MQTT ping interval (55 s): without a relay session the
                // pings are the only traffic. TCP keepalives would cost more mobile data.
                socket.set_timeout(Some(Duration::from_secs(90)));

                log::info!("MQTT: connecting to {}:{}", broker_host, broker_port);
                let connect = connect_broker(uplink, &mut socket, broker_host, broker_port);
                if fallback.is_some() && !on_fallback {
                    embassy_time::with_timeout(WIFI_CONNECT_TIMEOUT, connect)
                        .await
                        .map_err(|_| log::warn!("MQTT: the broker doesn't answer over WiFi"))??;
                } else {
                    connect.await?;
                }

                #[cfg(not(feature = "mqtt-tls"))]
                let result = run_mqtt_session(socket, username, password, &link).await;
                #[cfg(feature = "mqtt-tls")]
                let result = match &tls {
                    None => run_mqtt_session(socket, username, password, &link).await,
                    Some(setup) => {
                        let mut session = mbedtls_rs::Session::new(
                            setup.tls.reference(),
                            socket,
                            &mbedtls_rs::SessionConfig::Client(setup.config.clone()),
                        )
                        .map_err(|e| log::warn!("MQTT: TLS session setup failed: {:?}", e))?;
                        if let Err(e) = session.connect().await {
                            log::warn!(
                                "MQTT: TLS handshake failed: {:?} (verify flags {:#x})",
                                e,
                                session.tls_verification_details()
                            );
                            return Err(());
                        }
                        log::info!(
                            "MQTT: TLS established, {} B heap free",
                            esp_alloc::HEAP.free()
                        );
                        run_mqtt_session(session, username, password, &link).await
                    }
                };
                result
            };
            let wifi_back = async {
                if on_fallback {
                    watch_wifi(stack, &mut wifi, broker_host, broker_port).await;
                } else {
                    core::future::pending::<()>().await;
                }
            };
            // Dropping the session is safe at any point: its connection goes with it.
            let retry_now = match select3(session, watch_session(uplink, &link), wifi_back).await {
                Either3::First(Ok(()) | Err(())) => false,
                Either3::Second(reason) => {
                    log::warn!("MQTT: {}, reconnecting", reason);
                    true
                }
                Either3::Third(()) => {
                    log::info!("MQTT: the broker answers over WiFi, moving the relay to it");
                    true
                }
            };

            if fallback.is_some() && !on_fallback {
                if link.ready.get() {
                    wifi.worked();
                } else if stack.is_config_up() {
                    let wait_ms = wifi.failed(Instant::now().as_millis());
                    log::warn!(
                        "MQTT: no relay over WiFi, trying it again in {}s",
                        wait_ms / 1000
                    );
                    if fallback.is_some_and(|f| f.is_config_up()) {
                        continue;
                    }
                }
            }
            if !retry_now {
                log::info!("MQTT: session ended, reconnecting in 5s");
                Timer::after(Duration::from_secs(5)).await;
            }
        }
    }

    /// SavvyCAN network logger: accepts one client at a time on `port` and streams the
    /// CAN buses to it until it disconnects. The protocol and session logic live in
    /// `core-interface`.
    #[embassy_executor::task]
    pub async fn can_logger_task(stack: &'static NetStack, port: u16, num_buses: u8) {
        use embassy_time::{Duration, Timer};

        let mut rx_buffer = [0u8; 1024];
        // The send buffer bounds the bytes in flight, so throughput is at most its size
        // per round trip. A busy bus needs ~42 KB/s, and WiFi round trips (with BLE
        // coexistence) reach ~100 ms: 2 KB lost three quarters of the frames.
        let mut tx_buffer = [0u8; 16 * 1024];

        loop {
            if !stack.is_config_up() {
                stack.wait_config_up().await;
            }

            let mut socket = TcpSocket::new(*stack, &mut rx_buffer, &mut tx_buffer);
            // Notice a SavvyCAN that vanished (laptop slept, left WiFi) even when the
            // bus is silent, so the buses are handed back to the vehicle.
            socket.set_timeout(Some(Duration::from_secs(30)));
            socket.set_keep_alive(Some(Duration::from_secs(10)));

            log::info!("CAN logger: waiting for SavvyCAN on port {}", port);
            if socket.accept(port).await.is_err() {
                Timer::after(Duration::from_secs(1)).await;
                continue;
            }
            log::info!("CAN logger: SavvyCAN connected");

            let end = core_interface::run_can_log_session(&mut socket, num_buses).await;
            log::info!(
                "CAN logger: SavvyCAN disconnected ({} frame(s) dropped, {} transmit request(s) ignored)",
                end.dropped,
                end.tx_requests_ignored
            );
            socket.abort();
            let _ = socket.flush().await;
        }
    }
}

#[cfg(feature = "hardware")]
pub use hardware::*;
