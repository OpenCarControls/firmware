//! LAN direct on WiFi builds (docs/lan.md): the TCP connections, the UDP discovery probe
//! and the mDNS responder, on the WiFi `embassy-net` stack. The board only moves bytes:
//! `core-interface` gives connection slots, runs the secure channel, says what to send,
//! and builds the discovery and mDNS answers.
//!
//! One task per connection, plus one spare: when every connection is taken, the spare
//! accepts the next one, so that `lan_accept` can give it the slot of a connection that
//! has no session yet (or refuse it).

#[cfg(feature = "lan")]
mod hardware {
    use alloc::format;
    use alloc::vec::Vec;

    use core_interface::{
        FRAME_HANDSHAKE_INIT, LAN_MAX_CLIENTS, LAN_MDNS_GROUP, LAN_MDNS_PORT,
        LAN_UDP_DISCOVERY_PORT, LanConnection, MAX_FRAME_BYTES,
    };
    use embassy_futures::select::{Either, Either3, select, select3};
    use embassy_net::tcp::TcpSocket;
    use embassy_net::udp::{PacketMetadata, UdpSocket};
    use embassy_net::{IpEndpoint, Ipv4Address};
    use embassy_sync::blocking_mutex::raw::NoopRawMutex;
    use embassy_sync::channel::Channel;
    use embassy_time::{Duration, Instant, Timer};
    use embedded_io_async::Write as _;

    use crate::network::NetStack;

    /// Connection tasks: one per client, and the spare.
    const CONNECTION_TASKS: usize = LAN_MAX_CLIENTS + 1;
    /// Sockets LAN direct adds to the stack: the connections, discovery and mDNS.
    pub(crate) const LAN_SOCKETS: usize = CONNECTION_TASKS + 2;
    /// Room for one whole frame and its length prefix.
    const READ_BUFFER: usize = 2 + MAX_FRAME_BYTES;
    /// TCP buffers per connection. Sent frames are small (states, responses), and the
    /// writer waits for room, so a frame or two in flight is enough.
    const TCP_RX_BUFFER: usize = 1024;
    const TCP_TX_BUFFER: usize = 2048;
    /// Dead peers: TCP keepalives find them, the timeout drops them.
    const TCP_KEEP_ALIVE: Duration = Duration::from_secs(20);
    const TCP_TIMEOUT: Duration = Duration::from_secs(60);
    /// How often a connection checks that it still has a session.
    const SESSION_CHECK: Duration = Duration::from_secs(1);
    /// How often the address is checked (DHCP renewals, reconnections).
    const ADDRESS_CHECK: Duration = Duration::from_secs(5);

    fn now_ms() -> u64 {
        Instant::now().as_millis()
    }

    fn free_heap() -> usize {
        esp_alloc::HEAP.free()
    }

    /// Spawns LAN direct on `stack`: the connections on TCP `port`, the UDP discovery
    /// responder and, if `mdns`, the mDNS responder announcing the device as `name`. Also
    /// keeps `SystemState.lan_address` up to date.
    pub fn start_lan(
        spawner: &embassy_executor::Spawner,
        stack: &'static NetStack,
        port: u16,
        name: &'static str,
        mdns: bool,
    ) {
        for _ in 0..CONNECTION_TASKS {
            spawner.spawn(lan_connection_task(stack, port).unwrap());
        }
        spawner.spawn(lan_discovery_task(stack, port).unwrap());
        spawner.spawn(lan_address_task(stack, port, name, mdns).unwrap());
        log::info!(
            "LAN: TCP port {port}, up to {LAN_MAX_CLIENTS} clients, UDP discovery on {LAN_UDP_DISCOVERY_PORT}, mDNS {}",
            if mdns { "on" } else { "off" }
        );
    }

    // ── Connections ──────────────────────────────────────────────────────────────

    #[embassy_executor::task(pool_size = CONNECTION_TASKS)]
    async fn lan_connection_task(stack: &'static NetStack, port: u16) {
        let mut rx_buffer = [0u8; TCP_RX_BUFFER];
        let mut tx_buffer = [0u8; TCP_TX_BUFFER];
        loop {
            if !stack.is_config_up() {
                stack.wait_config_up().await;
            }
            let mut socket = TcpSocket::new(*stack, &mut rx_buffer, &mut tx_buffer);
            socket.set_timeout(Some(TCP_TIMEOUT));
            socket.set_keep_alive(Some(TCP_KEEP_ALIVE));
            socket.set_nagle_enabled(false);
            if socket.accept(port).await.is_err() {
                Timer::after(Duration::from_secs(1)).await;
                continue;
            }
            let peer = socket.remote_endpoint();
            match core_interface::lan_accept(now_ms()) {
                None => log::info!("LAN: refused {peer:?}: every connection has a session"),
                Some(conn) => {
                    log::info!(
                        "LAN: {peer:?} connected (slot {}), free heap {} B",
                        conn.slot,
                        free_heap()
                    );
                    let reason = serve(&mut socket, conn).await;
                    core_interface::lan_close(conn);
                    log::info!(
                        "LAN: {peer:?} disconnected ({reason}), free heap {} B",
                        free_heap()
                    );
                }
            }
            socket.abort();
            let _ = socket.flush().await;
        }
    }

    /// Runs one connection until it ends; returns why.
    async fn serve(socket: &mut TcpSocket<'_>, conn: LanConnection) -> &'static str {
        let (mut reader, mut writer) = socket.split();
        // Handshake responses, from the reader to the writer.
        let replies: Channel<NoopRawMutex, Vec<u8>, 2> = Channel::new();

        let read = async {
            let mut buf = [0u8; READ_BUFFER];
            let mut filled = 0;
            loop {
                match reader.read(&mut buf[filled..]).await {
                    Ok(0) => return "closed by the peer",
                    Ok(n) => filled += n,
                    Err(_) => return "read error",
                }
                while filled >= 2 {
                    let len = u16::from_be_bytes([buf[0], buf[1]]) as usize;
                    if !core_interface::lan_frame_length_ok(len) {
                        return "bad frame length";
                    }
                    if filled < 2 + len {
                        break;
                    }
                    let frame = buf[2..2 + len].to_vec();
                    buf.copy_within(2 + len..filled, 0);
                    filled -= 2 + len;
                    let started = Instant::now();
                    let reply = core_interface::lan_receive_frame(conn, &frame).await;
                    if frame[0] == FRAME_HANDSHAKE_INIT {
                        log::info!(
                            "LAN: handshake {} in {} ms",
                            if reply.is_some() {
                                "answered"
                            } else {
                                "dropped"
                            },
                            started.elapsed().as_millis()
                        );
                    }
                    if let Some(reply) = reply {
                        replies.send(reply).await;
                    }
                }
            }
        };

        let write = async {
            loop {
                let frame =
                    match select(replies.receive(), core_interface::lan_next_frame(conn)).await {
                        Either::First(frame) | Either::Second(Some(frame)) => frame,
                        Either::Second(None) => return "slot taken back",
                    };
                let length = (frame.len() as u16).to_be_bytes();
                if writer.write_all(&length).await.is_err()
                    || writer.write_all(&frame).await.is_err()
                {
                    return "write error";
                }
            }
        };

        let watch = async {
            loop {
                Timer::after(SESSION_CHECK).await;
                if core_interface::lan_should_close(conn, now_ms()) {
                    // A newer connection took the slot back between two checks.
                    if !core_interface::lan_is_open(conn) {
                        return "slot taken back";
                    }
                    return "no session";
                }
            }
        };

        match select3(read, write, watch).await {
            Either3::First(reason) | Either3::Second(reason) | Either3::Third(reason) => reason,
        }
    }

    // ── UDP discovery ────────────────────────────────────────────────────────────

    #[embassy_executor::task]
    async fn lan_discovery_task(stack: &'static NetStack, port: u16) {
        let mut rx_meta = [PacketMetadata::EMPTY; 4];
        let mut rx_buffer = [0u8; 256];
        let mut tx_meta = [PacketMetadata::EMPTY; 4];
        let mut tx_buffer = [0u8; 128];
        let mut socket = UdpSocket::new(
            *stack,
            &mut rx_meta,
            &mut rx_buffer,
            &mut tx_meta,
            &mut tx_buffer,
        );
        if let Err(e) = socket.bind(LAN_UDP_DISCOVERY_PORT) {
            log::warn!("LAN: no UDP discovery on port {LAN_UDP_DISCOVERY_PORT}: {e:?}");
            return;
        }
        let mut buf = [0u8; 64];
        loop {
            // A datagram too long for the buffer isn't a probe.
            let Ok((n, meta)) = socket.recv_from(&mut buf).await else {
                continue;
            };
            if let Some(reply) = core_interface::lan_discovery_reply(&buf[..n], port, now_ms()) {
                let _ = socket.send_to(&reply, meta.endpoint).await;
            }
        }
    }

    // ── Address and mDNS ─────────────────────────────────────────────────────────

    /// Reports the address in `SystemState.lan_address` whenever it changes and, if
    /// `mdns`, answers mDNS queries and announces the device on each new address.
    #[embassy_executor::task]
    async fn lan_address_task(stack: &'static NetStack, port: u16, name: &'static str, mdns: bool) {
        let mut rx_meta = [PacketMetadata::EMPTY; 4];
        let mut rx_buffer = [0u8; 1024];
        let mut tx_meta = [PacketMetadata::EMPTY; 4];
        let mut tx_buffer = [0u8; 1024];
        let mut socket = UdpSocket::new(
            *stack,
            &mut rx_meta,
            &mut rx_buffer,
            &mut tx_meta,
            &mut tx_buffer,
        );
        let mdns = mdns
            && match socket.bind(LAN_MDNS_PORT) {
                Ok(()) => true,
                Err(e) => {
                    log::warn!("LAN: no mDNS ({e:?}); the UDP probe still works");
                    false
                }
            };
        let group = IpEndpoint::new(Ipv4Address::from(LAN_MDNS_GROUP).into(), LAN_MDNS_PORT);

        let mut address: Option<Ipv4Address> = None;
        let mut buf = [0u8; 512];
        loop {
            let current = stack.config_v4().map(|config| config.address.address());
            if current != address {
                address = current;
                let reported = current.map(|ip| format!("{ip}:{port}"));
                log::info!("LAN: address {}", reported.as_deref().unwrap_or("none"));
                core_interface::set_lan_address(reported.as_deref());
                if let (true, Some(ip)) = (mdns, current) {
                    if let Err(e) = stack.join_multicast_group(Ipv4Address::from(LAN_MDNS_GROUP)) {
                        log::warn!("LAN: cannot join the mDNS group: {e:?}");
                    }
                    // Announced twice, a second apart (RFC 6762, section 8.3).
                    for i in 0..2 {
                        if i > 0 {
                            Timer::after(Duration::from_secs(1)).await;
                        }
                        if let Some(announcement) =
                            core_interface::lan_mdns_announcement(name, ip.octets(), port)
                        {
                            let _ = socket.send_to(&announcement, group).await;
                        }
                    }
                }
            }

            if !mdns {
                Timer::after(ADDRESS_CHECK).await;
                continue;
            }
            let received =
                match select(socket.recv_from(&mut buf), Timer::after(ADDRESS_CHECK)).await {
                    Either::First(Ok(received)) => received,
                    _ => continue,
                };
            let (n, meta) = received;
            let Some(ip) = address else {
                continue;
            };
            let legacy_unicast = meta.endpoint.port != LAN_MDNS_PORT;
            if let Some(answer) = core_interface::lan_mdns_response(
                &buf[..n],
                legacy_unicast,
                name,
                ip.octets(),
                port,
            ) {
                let to = if legacy_unicast { meta.endpoint } else { group };
                let _ = socket.send_to(&answer, to).await;
            }
        }
    }
}

#[cfg(feature = "lan")]
pub use hardware::*;
