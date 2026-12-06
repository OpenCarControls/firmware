//! LAN direct on the PC board (docs/lan.md): a TCP listener carrying the secure channel,
//! the UDP discovery responder and an mDNS announcement. The sockets are non-blocking and
//! polled from one Embassy task, so a slow or stuck client never blocks the executor
//! thread (#89). All the protocol and crypto are in `core-interface` (`lan.rs`).

use std::io::{Read as _, Write as _};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, TcpListener, TcpStream, UdpSocket};

use core_interface::LanConnection;
use embassy_time::{Duration, Instant, Timer};

/// How often the device's address is checked for a change.
const ADDRESS_CHECK: Duration = Duration::from_secs(30);
/// Outbound bytes buffered per connection before the device stops taking frames for it.
const MAX_PENDING_TX: usize = 16 * 1024;
/// Bytes read from one connection per pass, so one client can't starve the others.
const READ_CHUNK: usize = 4096;

struct Client {
    conn: LanConnection,
    stream: TcpStream,
    peer: SocketAddr,
    rx: Vec<u8>,
    tx: Vec<u8>,
}

fn now_ms() -> u64 {
    Instant::now().as_millis()
}

/// Appends `frame` with its 2-byte big-endian length prefix.
fn push_frame(out: &mut Vec<u8>, frame: &[u8]) {
    out.extend_from_slice(&(frame.len() as u16).to_be_bytes());
    out.extend_from_slice(frame);
}

/// The IPv4 address the host would use to reach other machines, without sending
/// anything (connecting a UDP socket only picks a route).
fn local_ipv4() -> Option<Ipv4Addr> {
    let socket = UdpSocket::bind(("0.0.0.0", 0)).ok()?;
    socket.connect(("192.0.2.1", 9)).ok()?;
    match socket.local_addr().ok()?.ip() {
        IpAddr::V4(ip) if !ip.is_unspecified() && !ip.is_loopback() => Some(ip),
        _ => None,
    }
}

/// The mDNS announcement, re-registered when the address changes.
struct Mdns {
    daemon: Option<mdns_sd::ServiceDaemon>,
    registered: Option<String>,
}

impl Mdns {
    fn new(enabled: bool) -> Self {
        let daemon = if enabled {
            match mdns_sd::ServiceDaemon::new() {
                Ok(daemon) => Some(daemon),
                Err(e) => {
                    log::warn!("LAN: mDNS unavailable ({e}); the UDP probe still works");
                    None
                }
            }
        } else {
            None
        };
        Self {
            daemon,
            registered: None,
        }
    }

    /// Announcing failed or had to wait (no identity yet) while there is an address.
    fn needs_retry(&self, ip: Option<Ipv4Addr>) -> bool {
        self.daemon.is_some() && self.registered.is_none() && ip.is_some()
    }

    fn announce(&mut self, name: &str, ip: Option<Ipv4Addr>, port: u16) {
        let Some(daemon) = &self.daemon else {
            return;
        };
        if let Some(fullname) = self.registered.take() {
            let _ = daemon.unregister(&fullname);
        }
        let (Some(ip), Some(txt), Some(instance)) = (
            ip,
            core_interface::lan_mdns_txt(),
            core_interface::lan_mdns_instance_name(name),
        ) else {
            return;
        };
        let service = format!("{}.local.", core_interface::LAN_MDNS_SERVICE);
        let host = format!("opencar-{}.local.", txt[0].1);
        let info =
            mdns_sd::ServiceInfo::new(&service, &instance, &host, IpAddr::V4(ip), port, &txt[..]);
        match info.and_then(|info| {
            let fullname = info.get_fullname().to_string();
            daemon.register(info).map(|()| fullname)
        }) {
            Ok(fullname) => {
                log::info!("LAN: announced over mDNS as '{instance}' ({service})");
                self.registered = Some(fullname);
            }
            Err(e) => log::warn!("LAN: mDNS announcement failed: {e}"),
        }
    }
}

/// Serves LAN direct on TCP `port` (and the UDP probe on the contract's discovery port),
/// announcing `name` over mDNS when `mdns` is set.
#[embassy_executor::task]
pub async fn lan_task(port: u16, name: &'static str, mdns: bool) {
    let listener = loop {
        match TcpListener::bind(("0.0.0.0", port)) {
            Ok(l) => break l,
            Err(e) => {
                log::warn!("LAN: cannot listen on TCP port {port}: {e}, retrying in 5s");
                Timer::after(Duration::from_secs(5)).await;
            }
        }
    };
    if let Err(e) = listener.set_nonblocking(true) {
        log::error!("LAN: set_nonblocking failed: {e}");
        return;
    }
    let udp_port = core_interface::LAN_UDP_DISCOVERY_PORT;
    let udp = match UdpSocket::bind(("0.0.0.0", udp_port)).and_then(|s| {
        s.set_nonblocking(true)?;
        Ok(s)
    }) {
        Ok(s) => Some(s),
        Err(e) => {
            log::warn!("LAN: no UDP discovery on port {udp_port}: {e}");
            None
        }
    };
    log::info!("LAN: listening on TCP port {port}, UDP discovery on {udp_port}");

    let mut mdns = Mdns::new(mdns);
    let mut address: Option<Ipv4Addr> = None;
    let mut address_checked: Option<Instant> = None;
    let mut clients: Vec<Client> = Vec::new();

    loop {
        // The address: reported in SystemState.lan_address and announced over mDNS.
        if address_checked.is_none_or(|at| at.elapsed() >= ADDRESS_CHECK) {
            address_checked = Some(Instant::now());
            let ip = local_ipv4();
            if ip != address || mdns.needs_retry(ip) {
                address = ip;
                let reported = ip.map(|ip| format!("{ip}:{port}"));
                log::info!("LAN: address {}", reported.as_deref().unwrap_or("none"));
                core_interface::set_lan_address(reported.as_deref());
                mdns.announce(name, ip, port);
            }
        }

        let mut busy = false;
        match listener.accept() {
            Ok((stream, peer)) => {
                busy = true;
                accept(&mut clients, stream, peer);
            }
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {}
            Err(e) => log::warn!("LAN: accept failed: {e}"),
        }

        let mut i = 0;
        while i < clients.len() {
            match serve(&mut clients[i]).await {
                Ok(moved) => {
                    busy |= moved;
                    i += 1;
                }
                Err(reason) => {
                    let client = clients.swap_remove(i);
                    log::info!("LAN: {} disconnected ({reason})", client.peer);
                    core_interface::lan_close(client.conn);
                }
            }
        }

        if let Some(udp) = &udp {
            let mut buf = [0u8; 64];
            while let Ok((n, from)) = udp.recv_from(&mut buf) {
                busy = true;
                if let Some(reply) = core_interface::lan_discovery_reply(&buf[..n], port, now_ms())
                {
                    let _ = udp.send_to(&reply, from);
                }
            }
        }

        if !busy {
            Timer::after(Duration::from_millis(5)).await;
        }
    }
}

fn accept(clients: &mut Vec<Client>, stream: TcpStream, peer: SocketAddr) {
    let Some(conn) = core_interface::lan_accept(now_ms()) else {
        log::info!("LAN: refused {peer}: every connection has a session");
        return;
    };
    // A slot taken back from a connection without a session: drop that one.
    if let Some(i) = clients.iter().position(|c| c.conn.slot == conn.slot) {
        let old = clients.swap_remove(i);
        log::info!("LAN: {} replaced before its handshake", old.peer);
    }
    if stream.set_nonblocking(true).is_err() {
        core_interface::lan_close(conn);
        return;
    }
    let _ = stream.set_nodelay(true);
    log::info!("LAN: {peer} connected (slot {})", conn.slot);
    clients.push(Client {
        conn,
        stream,
        peer,
        rx: Vec::new(),
        tx: Vec::new(),
    });
}

/// One pass over a connection: read, hand complete frames to core, queue what core has
/// to send, write. `Ok(true)` if anything moved, `Err` with the reason to close it.
async fn serve(client: &mut Client) -> Result<bool, &'static str> {
    let mut moved = false;
    if core_interface::lan_should_close(client.conn, now_ms()) {
        return Err("no session");
    }

    let mut buf = [0u8; READ_CHUNK];
    match client.stream.read(&mut buf) {
        Ok(0) => return Err("closed by the peer"),
        Ok(n) => {
            moved = true;
            client.rx.extend_from_slice(&buf[..n]);
        }
        Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {}
        Err(_) => return Err("read error"),
    }

    while client.rx.len() >= 2 {
        let len = u16::from_be_bytes([client.rx[0], client.rx[1]]) as usize;
        if !core_interface::lan_frame_length_ok(len) {
            return Err("bad frame length");
        }
        if client.rx.len() < 2 + len {
            break;
        }
        let frame: Vec<u8> = client.rx.drain(..2 + len).skip(2).collect();
        if let Some(reply) = core_interface::lan_receive_frame(client.conn, &frame).await {
            push_frame(&mut client.tx, &reply);
        }
    }

    while client.tx.len() < MAX_PENDING_TX {
        match core_interface::lan_try_next_frame(client.conn, now_ms()) {
            Some(frame) => push_frame(&mut client.tx, &frame),
            None => break,
        }
    }

    while !client.tx.is_empty() {
        match client.stream.write(&client.tx) {
            Ok(0) => return Err("write closed"),
            Ok(n) => {
                moved = true;
                client.tx.drain(..n);
            }
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
            Err(_) => return Err("write error"),
        }
    }
    Ok(moved)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_get_a_big_endian_length_prefix() {
        let mut out = Vec::new();
        push_frame(&mut out, &[1, 2, 3]);
        assert_eq!(out, vec![0, 3, 1, 2, 3]);
    }
}
