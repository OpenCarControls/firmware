//! The wall clock over WiFi: a minimal SNTP client (RFC 4330) on the WiFi stack, so the
//! device can stamp `DeviceToApp.wall_clock_ms` and publish the sealed retained state
//! (docs/sealed-state.md in the contracts). LTE builds read the cellular network's time
//! from the modem instead (`modem/`).
//!
//! The request carries 8 random bytes as its transmit timestamp, and a reply only counts
//! if it echoes them as its originate timestamp: someone off the path can't guess them.
//! SNTP isn't authenticated otherwise; a wrong time can only make the app ignore the
//! sealed state or show it as older than it is (see "Freshness" in the contracts doc).

/// The NTP server pool asked.
pub const SNTP_SERVER: &str = "pool.ntp.org";
pub const SNTP_PORT: u16 = 123;
/// Length of an SNTP packet without extensions.
pub const SNTP_PACKET_BYTES: usize = 48;
/// Seconds from 1900-01-01 (NTP's era 0) to 1970-01-01.
const NTP_UNIX_OFFSET_S: u64 = 2_208_988_800;

/// A client request (version 4, mode 3) whose transmit timestamp is `nonce`.
pub fn sntp_request(nonce: [u8; 8]) -> [u8; SNTP_PACKET_BYTES] {
    let mut packet = [0u8; SNTP_PACKET_BYTES];
    packet[0] = (4 << 3) | 3;
    packet[40..48].copy_from_slice(&nonce);
    packet
}

/// The Unix time in ms a server's reply gives, `None` if it isn't a valid answer to the
/// request with `nonce`: not a server reply (mode 4), an unsynchronised or "kiss of
/// death" server (leap indicator 3, stratum 0 or above 15), another request's originate
/// timestamp, or no transmit time.
pub fn sntp_reply_unix_ms(reply: &[u8], nonce: [u8; 8]) -> Option<u64> {
    if reply.len() < SNTP_PACKET_BYTES {
        return None;
    }
    let leap = reply[0] >> 6;
    let version = (reply[0] >> 3) & 0x07;
    let mode = reply[0] & 0x07;
    let stratum = reply[1];
    if leap == 3 || !(3..=4).contains(&version) || mode != 4 || !(1..=15).contains(&stratum) {
        return None;
    }
    if reply[24..32] != nonce {
        return None;
    }
    let seconds = u32::from_be_bytes(reply[40..44].try_into().ok()?) as u64;
    let fraction = u32::from_be_bytes(reply[44..48].try_into().ok()?) as u64;
    if seconds == 0 {
        return None;
    }
    // Era 1 starts in 2036: a seconds value below 1970's is past the wrap.
    let ntp_seconds = if seconds < NTP_UNIX_OFFSET_S {
        seconds + (1u64 << 32)
    } else {
        seconds
    };
    Some((ntp_seconds - NTP_UNIX_OFFSET_S) * 1_000 + ((fraction * 1_000) >> 32))
}

#[cfg(feature = "hardware")]
mod hardware {
    use super::*;
    use embassy_net::dns::DnsQueryType;
    use embassy_net::udp::{PacketMetadata, UdpSocket};
    use embassy_net::{IpEndpoint, Stack};
    use embassy_time::{Duration, Instant, Timer, with_timeout};

    /// Time between two readings once the time is known: the uptime clock drifts
    /// little, and the pool asks clients not to poll often.
    const RESYNC: Duration = Duration::from_secs(6 * 3600);
    /// Time between attempts while none worked yet.
    const RETRY: Duration = Duration::from_secs(60);
    const REPLY_TIMEOUT: Duration = Duration::from_secs(5);

    /// Keeps the wall clock set from SNTP while WiFi is up.
    #[embassy_executor::task]
    pub async fn sntp_task(stack: Stack<'static>) {
        let mut rx_meta = [PacketMetadata::EMPTY; 2];
        let mut rx_buffer = [0u8; 128];
        let mut tx_meta = [PacketMetadata::EMPTY; 2];
        let mut tx_buffer = [0u8; 128];
        loop {
            if !stack.is_config_up() {
                stack.wait_config_up().await;
            }
            let mut socket = UdpSocket::new(
                stack,
                &mut rx_meta,
                &mut rx_buffer,
                &mut tx_meta,
                &mut tx_buffer,
            );
            let next = match query(stack, &mut socket).await {
                Ok(unix_ms) => {
                    let first = !core_interface::has_wall_clock();
                    core_interface::set_wall_clock(unix_ms, Instant::now().as_millis());
                    if first {
                        log::info!("Wall clock: set from SNTP");
                    }
                    RESYNC
                }
                Err(reason) => {
                    log::warn!("Wall clock: SNTP failed ({reason}), retrying in 60s");
                    RETRY
                }
            };
            drop(socket);
            Timer::after(next).await;
        }
    }

    /// One exchange with the server: the Unix time in ms at the moment it returns.
    async fn query(stack: Stack<'static>, socket: &mut UdpSocket<'_>) -> Result<u64, &'static str> {
        let addresses = stack
            .dns_query(SNTP_SERVER, DnsQueryType::A)
            .await
            .map_err(|_| "DNS")?;
        let address = *addresses.first().ok_or("DNS")?;
        socket.bind(0).map_err(|_| "bind")?;
        let mut nonce = [0u8; 8];
        esp_hal::rng::Rng::new().read(&mut nonce);
        let sent = Instant::now();
        socket
            .send_to(&sntp_request(nonce), IpEndpoint::new(address, SNTP_PORT))
            .await
            .map_err(|_| "send")?;
        let mut buf = [0u8; SNTP_PACKET_BYTES];
        loop {
            let (n, _) = with_timeout(REPLY_TIMEOUT, socket.recv_from(&mut buf))
                .await
                .map_err(|_| "no answer")?
                .map_err(|_| "receive")?;
            if let Some(unix_ms) = sntp_reply_unix_ms(&buf[..n], nonce) {
                // The server's time is from about half the round trip ago.
                let half_rtt = sent.elapsed().as_millis() / 2;
                return Ok(unix_ms + half_rtt);
            }
        }
    }
}

#[cfg(feature = "hardware")]
pub use hardware::sntp_task;

#[cfg(test)]
mod tests {
    use super::*;

    fn reply(nonce: [u8; 8], seconds: u32, fraction: u32) -> [u8; SNTP_PACKET_BYTES] {
        let mut r = [0u8; SNTP_PACKET_BYTES];
        r[0] = (4 << 3) | 4;
        r[1] = 2;
        r[24..32].copy_from_slice(&nonce);
        r[40..44].copy_from_slice(&seconds.to_be_bytes());
        r[44..48].copy_from_slice(&fraction.to_be_bytes());
        r
    }

    const NONCE: [u8; 8] = [1, 2, 3, 4, 5, 6, 7, 8];
    /// 2026-01-01T00:00:00Z in NTP seconds.
    const NTP_2026: u32 = (1_767_225_600 + NTP_UNIX_OFFSET_S) as u32;

    #[test]
    fn the_request_is_a_version_4_client_packet_carrying_the_nonce() {
        let r = sntp_request(NONCE);
        assert_eq!(r[0], 0x23);
        assert_eq!(&r[40..48], &NONCE);
        assert!(r[1..40].iter().all(|b| *b == 0));
    }

    #[test]
    fn a_reply_gives_the_unix_time_in_ms() {
        assert_eq!(
            sntp_reply_unix_ms(&reply(NONCE, NTP_2026, 1 << 31), NONCE),
            Some(1_767_225_600_500)
        );
    }

    #[test]
    fn a_reply_to_another_request_is_ignored() {
        assert_eq!(sntp_reply_unix_ms(&reply([9; 8], NTP_2026, 0), NONCE), None);
    }

    #[test]
    fn unsynchronised_or_kiss_of_death_servers_are_ignored() {
        let mut r = reply(NONCE, NTP_2026, 0);
        r[1] = 0;
        assert_eq!(sntp_reply_unix_ms(&r, NONCE), None);
        let mut r = reply(NONCE, NTP_2026, 0);
        r[0] |= 3 << 6;
        assert_eq!(sntp_reply_unix_ms(&r, NONCE), None);
        let mut r = reply(NONCE, NTP_2026, 0);
        r[0] = (4 << 3) | 3;
        assert_eq!(sntp_reply_unix_ms(&r, NONCE), None);
        assert_eq!(sntp_reply_unix_ms(&reply(NONCE, 0, 0), NONCE), None);
        assert_eq!(
            sntp_reply_unix_ms(&reply(NONCE, NTP_2026, 0)[..47], NONCE),
            None
        );
    }

    #[test]
    fn times_after_the_2036_wrap_are_read_in_the_next_era() {
        // A time in 2040, past the end of NTP era 0 (2036-02-07).
        let unix_2040: u64 = 2_208_988_800;
        let era1 = (unix_2040 + NTP_UNIX_OFFSET_S - (1u64 << 32)) as u32;
        assert_eq!(
            sntp_reply_unix_ms(&reply(NONCE, era1, 0), NONCE),
            Some(unix_2040 * 1_000)
        );
    }
}
