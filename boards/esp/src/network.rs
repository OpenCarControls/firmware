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

/// TLS handshakes in a row that failed for lack of memory. On the ESP32-C3 a fragmented
/// heap was seen to fail every later handshake until a reset, whichever the broker, so
/// the driver restarts the device after [`TlsMemoryStreak::RESTART_AFTER`] of them.
///
/// Only a handshake that went through ends the streak, however its session ends later
/// (broker gone, settings changed, moved to WiFi): it proves the heap had the memory.
/// A failure for another reason ends it too, as those aren't "in a row".
#[derive(Debug, Default)]
#[cfg_attr(not(feature = "hardware"), allow(dead_code))]
struct TlsMemoryStreak {
    failures: u8,
}

#[cfg_attr(not(feature = "hardware"), allow(dead_code))]
impl TlsMemoryStreak {
    const RESTART_AFTER: u8 = 3;

    /// A TLS handshake succeeded.
    fn handshake_done(&mut self) {
        self.failures = 0;
    }

    /// A session failed before its handshake went through; `out_of_memory` when it
    /// failed for lack of memory. Returns whether to restart the device.
    fn failed(&mut self, out_of_memory: bool) -> bool {
        if out_of_memory {
            self.failures = self.failures.saturating_add(1);
        } else {
            self.failures = 0;
        }
        self.failures >= Self::RESTART_AFTER
    }

    fn failures(&self) -> u8 {
        self.failures
    }
}

#[cfg(test)]
mod tests {
    use super::TlsMemoryStreak;

    #[test]
    fn three_out_of_memory_failures_in_a_row_restart() {
        let mut streak = TlsMemoryStreak::default();
        assert!(!streak.failed(true));
        assert!(!streak.failed(true));
        assert!(streak.failed(true));
        assert_eq!(streak.failures(), 3);
    }

    #[test]
    fn another_failure_breaks_the_streak() {
        let mut streak = TlsMemoryStreak::default();
        streak.failed(true);
        streak.failed(true);
        assert!(!streak.failed(false));
        assert!(!streak.failed(true));
        assert!(!streak.failed(true));
        assert!(streak.failed(true));
    }

    /// firmware#148: two failures, a working session that ended through a settings
    /// change, then one failure restarted the device.
    #[test]
    fn a_successful_handshake_ends_the_streak() {
        let mut streak = TlsMemoryStreak::default();
        streak.failed(true);
        streak.failed(true);
        streak.handshake_done();
        assert!(!streak.failed(true));
        assert!(!streak.failed(true));
        assert!(streak.failed(true));
    }
}

#[cfg(feature = "hardware")]
mod hardware {
    use alloc::collections::VecDeque;
    use alloc::string::String;
    use core::cell::Cell;

    use crate::uplink::WifiUplink;
    use core_interface::proto::MqttBrokerConnection as Status;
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
        types::{MqttBinary, MqttString, ReasonCode, TopicFilter, TopicName},
    };

    // 1 socket for the MQTT TCP connection + 1 to check the broker over WiFi while the
    // relay runs on LTE + 1 for the SavvyCAN CAN logger + 1 for DNS + 1 for SNTP + 2 for
    // smoltcp internals (DHCP, ARP), and LAN direct's when it is built in.
    #[cfg(not(feature = "lan"))]
    pub(crate) const NET_RESOURCES_SOCKETS: usize = 7;
    #[cfg(feature = "lan")]
    pub(crate) const NET_RESOURCES_SOCKETS: usize = 7 + crate::lan::LAN_SOCKETS;

    /// A network stack, over WiFi (`init_wifi`) or LTE (`init_lte`).
    pub type NetStack = Stack<'static>;

    /// Internal task: drives the smoltcp network stack.
    #[embassy_executor::task]
    async fn net_task(mut runner: Runner<'static, WifiInterface<'static>>) {
        runner.run().await;
    }

    /// How long the WiFi task waits before joining again after a failure or a drop.
    const WIFI_RETRY: embassy_time::Duration = embassy_time::Duration::from_secs(5);
    /// How long it waits for a DHCP address after joining before it counts as a failure.
    const WIFI_DHCP_TIMEOUT: embassy_time::Duration = embassy_time::Duration::from_secs(20);
    /// How often the signal is reported again while connected.
    const WIFI_RSSI_REFRESH: embassy_time::Duration = embassy_time::Duration::from_secs(30);
    /// How long a scan may take before it is answered as a failure.
    const WIFI_SCAN_TIMEOUT: embassy_time::Duration = embassy_time::Duration::from_secs(10);
    /// Most access points read from one scan, before `core_interface` keeps one per SSID.
    const WIFI_SCAN_MAX_APS: usize = 40;

    /// What a failed join means for the app (`WifiState.connection`), on a network with a
    /// password (`secured`) or an open one.
    fn wifi_failure(reason: esp_radio::wifi::DisconnectReason, secured: bool) -> WifiStatus {
        use esp_radio::wifi::DisconnectReason as R;
        match reason {
            R::NoAccessPointFound | R::NoAccessPointFoundInRssiThreshold | R::BeaconTimeout => {
                WifiStatus::NotFound
            }
            // How access points answer a wrong password: WPA2 times out the 4-way handshake,
            // WPA3 fails the authentication.
            R::AuthenticationFailed
            | R::FourWayHandshakeTimeout
            | R::HandshakeTimeout
            | R::MicFailure => WifiStatus::WrongPassword,
            // An Android hotspot answers some of the attempts with these instead.
            R::AuthenticationLeave | R::AuthenticationExpired if secured => {
                WifiStatus::WrongPassword
            }
            _ => WifiStatus::Failed,
        }
    }

    type WifiStatus = core_interface::proto::WifiConnection;

    /// The station config for `network`: an open network accepts any security, a
    /// password needs at least WPA.
    fn station_config(network: &core_interface::WifiNetwork) -> WifiModeConfig {
        use esp_radio::wifi::AuthenticationMethod;
        let auth = if network.password.is_empty() {
            AuthenticationMethod::None
        } else {
            AuthenticationMethod::Wpa
        };
        WifiModeConfig::Station(
            StationConfig::default()
                .with_ssid(network.ssid.clone())
                .with_password(network.password.clone().into())
                .with_auth_method(auth),
        )
    }

    /// Scans for networks and answers every phone that asked (`ScanWifiNetworksCommand`).
    async fn wifi_scan(controller: &mut WifiController<'static>) {
        use core_interface::ScannedWifiNetwork;
        use esp_radio::wifi::AuthenticationMethod as A;
        use esp_radio::wifi::scan::ScanConfig;

        log::info!("WiFi: scanning");
        let config = ScanConfig::default().with_max(WIFI_SCAN_MAX_APS);
        let scan = embassy_time::with_timeout(WIFI_SCAN_TIMEOUT, controller.scan_async(&config));
        let found: Option<alloc::vec::Vec<ScannedWifiNetwork>> = match scan.await {
            Ok(Ok(aps)) => Some(
                aps.iter()
                    .map(|ap| {
                        let (secured, unsupported) = match ap.auth_method {
                            None | Some(A::None) => (false, false),
                            Some(
                                A::Wpa
                                | A::Wpa2Personal
                                | A::WpaWpa2Personal
                                | A::Wpa3Personal
                                | A::Wpa2Wpa3Personal,
                            ) => (true, false),
                            // WEP, Enterprise, WAPI, OWE and newer modes.
                            Some(_) => (true, true),
                        };
                        ScannedWifiNetwork {
                            ssid: String::from(ap.ssid.as_str()),
                            rssi_dbm: ap.signal_strength.into(),
                            secured,
                            unsupported,
                        }
                    })
                    .collect(),
            ),
            Ok(Err(e)) => {
                log::warn!("WiFi: scan failed: {:?}", e);
                None
            }
            Err(_) => {
                log::warn!("WiFi: scan timed out");
                None
            }
        };
        if let Some(found) = &found {
            log::info!("WiFi: scan found {} access point(s)", found.len());
        }
        core_interface::finish_wifi_scan(found.as_deref()).await;
    }

    /// What ended a wait of the WiFi task.
    enum WifiWake {
        /// The network set over BLE changed.
        Changed,
        /// A phone asked for a scan.
        Scan,
        /// The thing waited for happened (a timer, a drop).
        Done,
    }

    /// Waits for `done`, a change of the network, or a scan request.
    async fn wifi_wait(done: impl core::future::Future) -> WifiWake {
        use embassy_futures::select::{Either3, select3};
        match select3(
            done,
            core_interface::wifi_network_changed(),
            core_interface::wifi_scan_requested(),
        )
        .await
        {
            Either3::First(_) => WifiWake::Done,
            Either3::Second(()) => WifiWake::Changed,
            Either3::Third(()) => WifiWake::Scan,
        }
    }

    /// Internal task: joins the WiFi network a phone set over BLE (docs/wifi.md), rejoins
    /// after a drop, joins the new one when it changes, and scans when a phone asks. With
    /// no network set, WiFi stays off but still scans.
    #[embassy_executor::task]
    async fn wifi_connection_task(mut controller: WifiController<'static>, stack: NetStack) {
        use embassy_time::{Instant, Timer};

        // The station must run to scan, joined or not.
        if let Err(e) = controller.set_config(&WifiModeConfig::Station(StationConfig::default())) {
            log::error!("WiFi: start failed: {:?}", e);
        }
        log::info!("WiFi: started");
        core_interface::wifi_network_ready().await;

        loop {
            crate::status_leds::set_flag(crate::status_leds::FLAG_WIFI, false);
            let (network, generation) = core_interface::take_wifi_network();
            let Some(network) = network else {
                core_interface::set_wifi_connection(WifiStatus::NotConfigured, None, None);
                log::info!("WiFi: no network set");
                if let WifiWake::Scan = wifi_wait(core::future::pending::<()>()).await {
                    wifi_scan(&mut controller).await;
                }
                continue;
            };
            if let Err(e) = controller.set_config(&station_config(&network)) {
                log::warn!("WiFi: config refused: {:?}", e);
                core_interface::set_wifi_connection(WifiStatus::Failed, None, None);
                if let WifiWake::Scan = wifi_wait(core::future::pending::<()>()).await {
                    wifi_scan(&mut controller).await;
                }
                continue;
            }

            log::info!("WiFi: connecting to '{}'", network.ssid);
            // A join isn't interrupted: it ends within seconds, and a scan can't run
            // during it anyway.
            let joined = controller.connect_async().await;
            if core_interface::wifi_network_generation() != generation {
                // The network changed during the join: what it ended with is about the old
                // one, so don't report it; join the new one at once.
                log::info!("WiFi: network changed while joining");
                if controller.is_connected() {
                    let _ = controller.disconnect_async().await;
                }
                continue;
            }
            let failure = match joined {
                Ok(_) => {
                    let dhcp =
                        embassy_time::with_timeout(WIFI_DHCP_TIMEOUT, stack.wait_config_up());
                    match wifi_wait(dhcp).await {
                        WifiWake::Done if stack.is_config_up() => None,
                        WifiWake::Done => {
                            log::warn!("WiFi: joined, but no address from DHCP");
                            Some(WifiStatus::Failed)
                        }
                        WifiWake::Changed => {
                            let _ = controller.disconnect_async().await;
                            continue;
                        }
                        WifiWake::Scan => {
                            // Answered at once; the address is checked again below.
                            wifi_scan(&mut controller).await;
                            if stack.is_config_up() {
                                None
                            } else {
                                let _ = embassy_time::with_timeout(
                                    WIFI_DHCP_TIMEOUT,
                                    stack.wait_config_up(),
                                )
                                .await;
                                (!stack.is_config_up()).then_some(WifiStatus::Failed)
                            }
                        }
                    }
                }
                Err(esp_radio::wifi::WifiError::Disconnected(info)) => {
                    log::warn!("WiFi: connect failed: {:?}", info.reason);
                    Some(wifi_failure(info.reason, !network.password.is_empty()))
                }
                Err(e) => {
                    log::warn!("WiFi: connect failed: {:?}", e);
                    Some(WifiStatus::Failed)
                }
            };

            if failure.is_none() {
                crate::status_leds::set_flag(crate::status_leds::FLAG_WIFI, true);
                log::info!("WiFi: connected");
                // Connected: report the address and the signal until the link drops or the
                // network changes, scanning when asked.
                let mut next_rssi = Instant::now();
                let ended = loop {
                    if Instant::now() >= next_rssi {
                        let ip = stack
                            .config_v4()
                            .map(|c| alloc::format!("{}", c.address.address()));
                        core_interface::set_wifi_connection(
                            WifiStatus::Connected,
                            controller.rssi().ok(),
                            ip.as_deref(),
                        );
                        next_rssi = Instant::now() + WIFI_RSSI_REFRESH;
                    }
                    let drop = embassy_futures::select::select(
                        controller.wait_for_disconnect_async(),
                        Timer::at(next_rssi),
                    );
                    match wifi_wait(drop).await {
                        WifiWake::Done => {
                            if !controller.is_connected() {
                                break None;
                            }
                        }
                        WifiWake::Changed => break Some(()),
                        WifiWake::Scan => wifi_scan(&mut controller).await,
                    }
                };
                crate::status_leds::set_flag(crate::status_leds::FLAG_WIFI, false);
                if ended.is_some() {
                    log::info!("WiFi: network changed, leaving");
                    let _ = controller.disconnect_async().await;
                    continue;
                }
                log::warn!("WiFi: disconnected, reconnecting in 5s");
                core_interface::set_wifi_connection(WifiStatus::Connecting, None, None);
            } else if let Some(status) = failure {
                core_interface::set_wifi_connection(status, None, None);
                if controller.is_connected() {
                    let _ = controller.disconnect_async().await;
                }
                log::warn!("WiFi: retrying in 5s");
            }

            // Wait before joining again; scan meanwhile, and join a new network at once.
            let retry_at = Instant::now() + WIFI_RETRY;
            loop {
                match wifi_wait(Timer::at(retry_at)).await {
                    WifiWake::Scan => wifi_scan(&mut controller).await,
                    WifiWake::Changed | WifiWake::Done => break,
                }
            }
        }
    }

    /// Initialises the WiFi peripheral, creates the `embassy-net` stack, and spawns the
    /// network runner and the WiFi task, which joins the network a phone set over BLE
    /// (none is compiled in). Returns the stack, for `mqtt_driver_task` and LAN direct.
    pub fn init_wifi(
        spawner: &embassy_executor::Spawner,
        wifi_peri: esp_hal::peripherals::WIFI<'static>,
    ) -> &'static NetStack {
        use static_cell::StaticCell;

        static RESOURCES: StaticCell<StackResources<NET_RESOURCES_SOCKETS>> = StaticCell::new();
        static STACK: StaticCell<NetStack> = StaticCell::new();

        // Before the BLE task restores the stored network, so the state never says "no
        // WiFi" on a board that has it.
        core_interface::set_wifi_supported(true);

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
        spawner.spawn(wifi_connection_task(controller, *stack_ref).unwrap());
        // The wall clock, for the sealed retained state (docs/mqtt-relay.md).
        spawner.spawn(crate::sntp::sntp_task(*stack_ref).unwrap());

        stack_ref
    }

    // ─── TLS ──────────────────────────────────────────────────────────────────

    /// TLS through MbedTLS, in builds with the `mqtt-tls` feature.
    #[cfg(feature = "mqtt-tls")]
    mod tls {
        use alloc::ffi::CString;
        use core::ffi::{c_int, c_void};

        use super::Status;
        use core::sync::atomic::{AtomicBool, Ordering};
        use core_interface::{MqttBroker, MqttTrust};
        use mbedtls_rs::sys;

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

        /// Starts MbedTLS. Once per boot: the MQTT driver keeps it.
        pub(super) fn start() -> Result<mbedtls_rs::Tls<'static>, &'static str> {
            use static_cell::StaticCell;
            static RNG: StaticCell<TlsRng> = StaticCell::new();
            mbedtls_rs::Tls::new(RNG.init(TlsRng)).map_err(|_| "TLS already started")
        }

        /// `MBEDTLS_ERR_SSL_ALLOC_FAILED`: no memory for a buffer.
        const ALLOC_FAILED: i32 = -0x7f00;

        /// The broker status for a failed TLS session setup or handshake, from its error
        /// and the certificate verification flags.
        ///
        /// Any allocation that failed since `begin_handshake` makes it `OutOfMemory`, whatever
        /// MbedTLS reports: out of memory while it copies the broker's chain shows up as an
        /// untrusted certificate (verify flags 0x8), not as `ALLOC_FAILED`.
        pub(super) fn failure_status(error: &mbedtls_rs::SessionError, flags: u32) -> Status {
            if ALLOCATION_FAILED.load(Ordering::Relaxed) {
                return Status::OutOfMemory;
            }
            match error {
                mbedtls_rs::SessionError::MbedTls(e) if e.code() == ALLOC_FAILED => {
                    Status::OutOfMemory
                }
                _ if flags != 0 => Status::CertificateNotTrusted,
                _ => Status::TlsFailed,
            }
        }

        /// Set by the allocator hook below when an allocation fails, in any task. Cleared
        /// by `begin_handshake`. (A plain flag: the C3 has no atomic read-modify-write.)
        static ALLOCATION_FAILED: AtomicBool = AtomicBool::new(false);

        /// Call before setting up a TLS session, so `failure_status` sees only the
        /// allocations that failed during it.
        pub(super) fn begin_handshake() {
            ALLOCATION_FAILED.store(false, Ordering::Relaxed);
        }

        /// esp-alloc's `alloc-hooks`: called after every allocation, with a null `ptr`
        /// when it failed.
        #[unsafe(no_mangle)]
        fn _esp_alloc_alloc(
            _heap: &esp_alloc::EspHeap,
            _caps: esp_alloc::export::enumset::EnumSet<esp_alloc::MemoryCapability>,
            ptr: usize,
            _size: usize,
        ) {
            if ptr == 0 {
                ALLOCATION_FAILED.store(true, Ordering::Relaxed);
            }
        }

        /// esp-alloc's `alloc-hooks`: called before every deallocation. Nothing to do.
        #[unsafe(no_mangle)]
        fn _esp_alloc_dealloc(_heap: &esp_alloc::EspHeap, _ptr: usize, _size: usize) {}

        /// The largest block the heap can hand out now, to 256 B. Found by trying, since
        /// the allocator doesn't track it: only for the log.
        ///
        /// It calls the heap directly and passes each block through `black_box`: LLVM may
        /// drop an unused `alloc`/`dealloc` pair and treat it as a success. Its own failed
        /// tries don't count as running out of memory.
        pub(super) fn largest_free_block() -> usize {
            use core::alloc::{GlobalAlloc, Layout};
            const STEP: usize = 256;
            let failed_before = ALLOCATION_FAILED.load(Ordering::Relaxed);
            let (mut low, mut high) = (0usize, esp_alloc::HEAP.free() / STEP);
            while low < high {
                let mid = (low + high).div_ceil(2);
                let Ok(layout) = Layout::from_size_align(mid * STEP, 4) else {
                    break;
                };
                // SAFETY: the layout has a non-zero size, and the block is freed at once
                // with the same layout.
                let block = core::hint::black_box(unsafe { esp_alloc::HEAP.alloc(layout) });
                if block.is_null() {
                    high = mid - 1;
                } else {
                    // SAFETY: allocated just above with this layout.
                    unsafe { esp_alloc::HEAP.dealloc(block, layout) };
                    low = mid;
                }
            }
            ALLOCATION_FAILED.store(failed_before, Ordering::Relaxed);
            low * STEP
        }

        /// The public roots the firmware ships with (`MqttTrust::PublicRoots`, see
        /// `roots/README.md`), in DER, kept in flash. One is parsed only when a broker's
        /// chain names it as its issuer.
        static PUBLIC_ROOTS: &[&[u8]] = &[
            include_bytes!("../roots/isrg-root-x1.der"),
            include_bytes!("../roots/isrg-root-x2.der"),
            include_bytes!("../roots/gts-root-r1.der"),
            include_bytes!("../roots/gts-root-r4.der"),
            include_bytes!("../roots/amazon-root-ca-1.der"),
            include_bytes!("../roots/digicert-global-root-g2.der"),
            include_bytes!("../roots/usertrust-rsa.der"),
        ];

        /// The bytes an MbedTLS buffer points to.
        ///
        /// # Safety
        /// `buf` must point to `len` readable bytes that outlive the returned slice.
        unsafe fn buf_bytes<'a>(buf: &sys::mbedtls_x509_buf) -> &'a [u8] {
            if buf.p.is_null() {
                return &[];
            }
            unsafe { core::slice::from_raw_parts(buf.p, buf.len) }
        }

        /// Whether `cert` (a certificate of the broker's chain) is signed by `root` (DER).
        fn issued_by(cert: *mut sys::mbedtls_x509_crt, root: &'static [u8]) -> bool {
            // SAFETY: `root_crt` is initialised before use and freed after; the parse
            // doesn't copy `root`, which is in flash for the whole program; `cert` is a
            // certificate MbedTLS handed to the verify callback.
            unsafe {
                let mut root_crt: sys::mbedtls_x509_crt = core::mem::zeroed();
                sys::mbedtls_x509_crt_init(&mut root_crt);
                let parsed = sys::mbedtls_x509_crt_parse_der_nocopy(
                    &mut root_crt,
                    root.as_ptr(),
                    root.len(),
                ) == 0;
                let mut flags = 0u32;
                let verified = parsed
                    && sys::mbedtls_x509_crt_verify(
                        cert,
                        &mut root_crt,
                        core::ptr::null_mut(),
                        core::ptr::null(),
                        &mut flags,
                        None,
                        core::ptr::null_mut(),
                    ) == 0;
                sys::mbedtls_x509_crt_free(&mut root_crt);
                verified
            }
        }

        /// The verify callback for `MqttTrust::PublicRoots`: the CA chain is only a
        /// placeholder, so MbedTLS marks the top of the broker's chain not trusted. That
        /// mark is cleared if one of the public roots, found by the certificate's issuer
        /// name, signed it. Every other check (the name, the rest of the chain) stays.
        unsafe extern "C" fn verify_public_roots(
            _ctx: *mut c_void,
            crt: *mut sys::mbedtls_x509_crt,
            _depth: c_int,
            flags: *mut u32,
        ) -> c_int {
            // SAFETY: MbedTLS passes a valid certificate and flags for this call.
            unsafe {
                if *flags & sys::MBEDTLS_X509_BADCERT_NOT_TRUSTED == 0 {
                    return 0;
                }
                let issuer = buf_bytes(&(*crt).issuer_raw);
                let trusted = PUBLIC_ROOTS.iter().any(|root| {
                    core_interface::certificate_subject(root) == Some(issuer)
                        && issued_by(crt, root)
                });
                if trusted {
                    *flags &= !sys::MBEDTLS_X509_BADCERT_NOT_TRUSTED;
                }
            }
            0
        }

        /// The verify callback for `MqttTrust::PinnedKey`, with `ctx` pointing to the
        /// pinned SHA-256: the broker's certificate (depth 0) must have that public key.
        /// Neither the chain nor the name is checked. The callback sees the certificates
        /// from the top of the chain down to the broker's, so the verdict is the last one.
        unsafe extern "C" fn verify_pinned_key(
            ctx: *mut c_void,
            crt: *mut sys::mbedtls_x509_crt,
            depth: c_int,
            flags: *mut u32,
        ) -> c_int {
            // SAFETY: `ctx` is the `[u8; 32]` the session config was built with, which
            // outlives the session; MbedTLS passes a valid certificate and flags.
            unsafe {
                if depth > 0 {
                    *flags = 0;
                    return 0;
                }
                let pinned = &*(ctx as *const [u8; 32]);
                let spki = buf_bytes(&(*crt).pk_raw);
                if !spki.is_empty() && core_interface::public_key_sha256(spki) == *pinned {
                    *flags = 0;
                } else {
                    *flags |= sys::MBEDTLS_X509_BADCERT_NOT_TRUSTED;
                }
            }
            0
        }

        /// What a TLS session borrows for its whole life: the broker's name and the pinned
        /// key. Built before the session, in the same scope.
        pub(super) struct TlsInputs {
            server_name: CString,
            pinned: [u8; 32],
        }

        impl TlsInputs {
            pub(super) fn new(broker: &MqttBroker) -> Result<Self, &'static str> {
                Ok(Self {
                    server_name: CString::new(broker.host.as_str()).map_err(|_| "broker host")?,
                    pinned: match &broker.trust {
                        Some(MqttTrust::PinnedKey(hash)) => *hash,
                        _ => [0; 32],
                    },
                })
            }
        }

        fn certificate(der: &[u8]) -> Result<mbedtls_rs::Certificate<'static>, &'static str> {
            use mbedtls_rs::{Certificate, X509};
            Certificate::new(X509::DER(der)).map_err(|_| "certificate")
        }

        /// The session config for a `mqtts://` broker: its certificate checked against
        /// its trust, never without verification. The device presents no certificate of
        /// its own: it logs in with a username and password, or nothing.
        pub(super) fn client_config<'a>(
            broker: &MqttBroker,
            inputs: &'a TlsInputs,
        ) -> Result<mbedtls_rs::ClientSessionConfig<'a>, &'static str> {
            use mbedtls_rs::{AuthMode, ClientSessionConfig, VerifyCallback};
            let mut config = ClientSessionConfig::new();
            config.server_name = Some(inputs.server_name.as_c_str());
            config.auth_mode = AuthMode::Required;
            match broker.trust.as_ref().ok_or("not a mqtts:// broker")? {
                MqttTrust::PublicRoots => {
                    config.verify_callback = Some(VerifyCallback {
                        f: verify_public_roots,
                        p_ctx: core::ptr::null_mut(),
                    });
                }
                MqttTrust::Ca(ca) => config.ca_chain = Some(certificate(ca)?),
                MqttTrust::PinnedKey(_) => {
                    config.verify_callback = Some(VerifyCallback {
                        f: verify_pinned_key,
                        p_ctx: &inputs.pinned as *const [u8; 32] as *mut c_void,
                    });
                }
            }
            Ok(config)
        }
    }

    /// How many frames wait for the broker to acknowledge earlier ones. A stalled uplink
    /// fills it; what doesn't fit is dropped and the client handshakes again.
    const MAX_PENDING_FRAMES: usize = 8;

    /// One session with the broker for the relay (docs/mqtt-relay.md in the contracts):
    /// connects with the device's client ID, subscribes to its device topics, then moves
    /// secure channel frames both ways until an error, at which point it returns why
    /// (`MqttBrokerState.connection`) so the caller reconnects. Nothing but frames is sent
    /// or accepted.
    ///
    /// It can be stuck for long in a write to a dead connection, so it doesn't watch the
    /// uplink itself: the driver does, with what `link` says, and drops it.
    async fn run_mqtt_session<N: embedded_io_async::Read + embedded_io_async::Write>(
        network: N,
        username: &str,
        password: &str,
        link: &SessionLink,
    ) -> Status {
        use embassy_time::{Duration, Instant};

        let (Some(client_id), Some(filter)) = (
            core_interface::relay_client_id(),
            core_interface::relay_subscribe_filter(),
        ) else {
            log::warn!("MQTT: no device identity yet");
            return Status::Connecting;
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

        if let Err(e) = client
            .connect(
                network,
                &connect_opts,
                Some(MqttString::from_str_unchecked(&client_id)),
            )
            .await
        {
            log::warn!("MQTT: connect failed: {:?}", e);
            return connect_failure(&e);
        }

        log::info!(
            "MQTT: connected as '{}', subscribing to '{}'",
            client_id,
            filter
        );

        let topic_filter = TopicFilter::new_unchecked(MqttString::from_str_unchecked(&filter));
        if let Err(e) = client
            .subscribe(topic_filter, SubscriptionOptions::new().at_least_once())
            .await
        {
            log::warn!("MQTT: subscribe failed: {:?}", e);
            return Status::Unreachable;
        }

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
                return Status::Refused;
            }
            Ok(Err(e)) => {
                log::warn!("MQTT: subscribe failed: {:?}", e);
                return Status::Unreachable;
            }
            Err(_timeout) => {
                log::warn!("MQTT: the broker didn't answer the subscription");
                return Status::Unreachable;
            }
        }

        let Some(relay) = core_interface::relay_connect() else {
            return Status::Connecting;
        };
        // Also when the driver drops the session.
        let _relay_end = RelayEnd(relay);
        link.received();
        link.ready.set(true);
        core_interface::set_mqtt_broker_connection(Status::Connected);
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
                let mut pub_opts =
                    PublicationOptions::new(TopicReference::Name(topic)).at_least_once();
                // Only the sealed retained state, which the broker keeps for clients that
                // connect later (docs/sealed-state.md in the contracts).
                if frame.retain {
                    pub_opts = pub_opts.retain();
                }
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
                        return Status::Unreachable;
                    }
                }
            }

            if last_ping.elapsed() >= keepalive {
                link.sent();
                if let Err(e) = client.ping().await {
                    log::warn!("MQTT: ping failed: {:?}", e);
                    return Status::Unreachable;
                }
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
                    return Status::Unreachable;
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
                                return Status::Unreachable;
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
        /// The TLS handshake went through (`mqtts://` only).
        tls_established: Cell<bool>,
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

    /// Returns once the broker settings differ from `generation`.
    async fn broker_changed_since(generation: u32) {
        while core_interface::mqtt_broker_generation() == generation {
            core_interface::mqtt_broker_changed().await;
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

    /// Public MQTT driver task. Waits for the broker settings and the network, resolves the
    /// broker, opens a TCP connection to it (TLS for `mqtts://`), runs the session, reports
    /// how it went (`MqttBrokerState.connection`), and reconnects on any failure, or at once
    /// when the settings change over BLE.
    ///
    /// `stack` is the preferred uplink (WiFi, or the build's only one). A build with WiFi
    /// and LTE passes the LTE stack as `fallback`: the relay runs on WiFi while the broker
    /// can be reached through it, on LTE otherwise (see `uplink.rs`).
    #[embassy_executor::task]
    pub async fn mqtt_driver_task(stack: &'static NetStack, fallback: Option<&'static NetStack>) {
        use embassy_futures::select::{Either4, select, select4};
        use embassy_time::{Duration, Instant, Timer};

        #[cfg(feature = "mqtt-tls")]
        let tls_lib = match tls::start() {
            Ok(tls) => Some(tls),
            Err(e) => {
                log::error!("MQTT: {}; mqtts:// is off", e);
                None
            }
        };

        const TCP_RX: usize = 4096;
        const TCP_TX: usize = 4096;

        let mut rx_buffer = [0u8; TCP_RX];
        let mut tx_buffer = [0u8; TCP_TX];

        core_interface::mqtt_broker_ready().await;
        let mut wifi = WifiUplink::new();
        let mut tls_memory = super::TlsMemoryStreak::default();
        loop {
            let generation = core_interface::mqtt_broker_generation();
            let Some(broker) = core_interface::mqtt_broker() else {
                log::info!("MQTT: no broker set, the relay is off");
                core_interface::set_mqtt_broker_connection(Status::NotConfigured);
                broker_changed_since(generation).await;
                core_interface::mqtt_broker_settled().await;
                continue;
            };
            #[cfg(not(feature = "mqtt-tls"))]
            if broker.tls() {
                log::error!("MQTT: built without TLS (the mqtt-tls feature), can't use mqtts://");
                core_interface::set_mqtt_broker_connection(Status::TlsFailed);
                broker_changed_since(generation).await;
                continue;
            }
            let host = broker.host.as_str();
            let port = broker.port;

            if !stack.is_config_up() && !fallback.is_some_and(|f| f.is_config_up()) {
                core_interface::set_mqtt_broker_connection(Status::NoNetwork);
            }
            let avoid_wifi = !wifi.may_try(Instant::now().as_millis());
            let picked = select(
                pick_uplink(stack, fallback, avoid_wifi),
                broker_changed_since(generation),
            )
            .await;
            let embassy_futures::select::Either::First((uplink, on_fallback)) = picked else {
                continue;
            };
            if fallback.is_some() {
                log::info!("MQTT: using {}", if on_fallback { "LTE" } else { "WiFi" });
            }
            core_interface::set_mqtt_broker_connection(Status::Connecting);
            let link = SessionLink::default();

            let session = async {
                let mut socket = TcpSocket::new(*uplink, &mut rx_buffer, &mut tx_buffer);
                // Longer than the MQTT ping interval (55 s): without a relay session the
                // pings are the only traffic. TCP keepalives would cost more mobile data.
                socket.set_timeout(Some(Duration::from_secs(90)));

                log::info!("MQTT: connecting to {}:{}", host, port);
                let connect = connect_broker(uplink, &mut socket, host, port);
                let connected = if fallback.is_some() && !on_fallback {
                    match embassy_time::with_timeout(WIFI_CONNECT_TIMEOUT, connect).await {
                        Ok(result) => result,
                        Err(_) => {
                            log::warn!("MQTT: the broker doesn't answer over WiFi");
                            Err(())
                        }
                    }
                } else {
                    connect.await
                };
                if connected.is_err() {
                    return Status::Unreachable;
                }

                if !broker.tls() {
                    return run_mqtt_session(socket, &broker.username, &broker.password, &link)
                        .await;
                }
                #[cfg(not(feature = "mqtt-tls"))]
                return Status::TlsFailed;
                #[cfg(feature = "mqtt-tls")]
                {
                    let Some(tls_lib) = tls_lib.as_ref() else {
                        return Status::TlsFailed;
                    };
                    // The session borrows these for its whole life.
                    let inputs = match tls::TlsInputs::new(&broker) {
                        Ok(inputs) => inputs,
                        Err(e) => {
                            log::warn!("MQTT: TLS settings rejected ({})", e);
                            return Status::TlsFailed;
                        }
                    };
                    let config = match tls::client_config(&broker, &inputs) {
                        Ok(config) => config,
                        Err(e) => {
                            // Never falls back to plain TCP.
                            log::warn!("MQTT: TLS settings rejected ({})", e);
                            return Status::TlsFailed;
                        }
                    };
                    tls::begin_handshake();
                    let mut session = match mbedtls_rs::Session::new(
                        tls_lib.reference(),
                        socket,
                        &mbedtls_rs::SessionConfig::Client(config),
                    ) {
                        Ok(session) => session,
                        Err(e) => {
                            let status = tls::failure_status(&e, 0);
                            log::warn!(
                                "MQTT: TLS session setup failed: {:?} ({:?}), {} B heap free, {} B in one block",
                                e,
                                status,
                                esp_alloc::HEAP.free(),
                                tls::largest_free_block()
                            );
                            return status;
                        }
                    };
                    if let Err(e) = session.connect().await {
                        let flags = session.tls_verification_details();
                        let status = tls::failure_status(&e, flags);
                        // MbedTLS needs its record buffers in one piece each: a heap with
                        // enough free in total can still be too fragmented for them.
                        log::warn!(
                            "MQTT: TLS handshake failed: {:?} (verify flags {:#x}, {:?}), {} B heap free, {} B in one block",
                            e,
                            flags,
                            status,
                            esp_alloc::HEAP.free(),
                            tls::largest_free_block()
                        );
                        return status;
                    }
                    link.tls_established.set(true);
                    let (stack_peak, stack_size) = crate::main_stack::peak();
                    log::info!(
                        "MQTT: TLS established, {} B heap free, {} B in one block, main stack {} of {} B at most",
                        esp_alloc::HEAP.free(),
                        tls::largest_free_block(),
                        stack_peak,
                        stack_size
                    );
                    run_mqtt_session(session, &broker.username, &broker.password, &link).await
                }
            };
            let wifi_back = async {
                if on_fallback {
                    watch_wifi(stack, &mut wifi, host, port).await;
                } else {
                    core::future::pending::<()>().await;
                }
            };
            // Dropping the session is safe at any point: its connection goes with it.
            let ended = select4(
                session,
                watch_session(uplink, &link),
                wifi_back,
                broker_changed_since(generation),
            )
            .await;
            // However the session ended: a handshake that went through ends the streak.
            if link.tls_established.get() {
                tls_memory.handshake_done();
            }
            let retry_now = match ended {
                Either4::First(status) => {
                    core_interface::set_mqtt_broker_connection(status);
                    if !link.tls_established.get()
                        && tls_memory.failed(status == Status::OutOfMemory)
                    {
                        log::error!(
                            "MQTT: no memory for TLS {} times in a row, restarting",
                            tls_memory.failures()
                        );
                        let _ = crate::ble::bond_ops::BOND_OPS
                            .try_send(crate::ble::bond_ops::BondOp::Restart);
                    }
                    false
                }
                Either4::Second(reason) => {
                    log::warn!("MQTT: {}, reconnecting", reason);
                    core_interface::set_mqtt_broker_connection(Status::Unreachable);
                    true
                }
                Either4::Third(()) => {
                    log::info!("MQTT: the broker answers over WiFi, moving the relay to it");
                    true
                }
                Either4::Fourth(()) => {
                    log::info!("MQTT: broker settings changed, reconnecting");
                    core_interface::mqtt_broker_settled().await;
                    continue;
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
                // New settings don't wait.
                let _ = select(
                    Timer::after(Duration::from_secs(5)),
                    broker_changed_since(generation),
                )
                .await;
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
