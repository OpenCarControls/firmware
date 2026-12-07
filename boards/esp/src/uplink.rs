//! When the relay may use WiFi in a build that also has LTE. Being joined to a WiFi
//! network doesn't mean the broker can be reached through it (no internet, a login page,
//! a DNS that answers with another address), so WiFi has to prove itself: the relay only
//! leaves LTE once the broker answered over WiFi, and goes back to LTE when it doesn't.
//!
//! Pure logic, host-tested; `network.rs` does the connecting.

/// How long WiFi must stay up before the relay leaves LTE for it, so a flaky WiFi at the
/// edge of its range doesn't make the relay bounce between the two.
const SETTLE_MS: u64 = 20_000;

/// How long WiFi isn't tried again after the broker couldn't be reached through it. Doubles
/// with each failure in a row, up to [`MAX_RETRY_MS`].
const FIRST_RETRY_MS: u64 = 60_000;
const MAX_RETRY_MS: u64 = 15 * 60_000;

/// What is known about reaching the broker over WiFi.
#[derive(Debug, Default)]
pub struct WifiUplink {
    /// Since when WiFi has been up, while the relay runs on LTE.
    up_since_ms: Option<u64>,
    /// Failures in a row, and when WiFi may be tried again after the last one.
    failures: u32,
    retry_at_ms: u64,
}

impl WifiUplink {
    pub const fn new() -> Self {
        Self {
            up_since_ms: None,
            failures: 0,
            retry_at_ms: 0,
        }
    }

    /// Whether WiFi may be tried now, if it is up.
    pub fn may_try(&self, now_ms: u64) -> bool {
        now_ms >= self.retry_at_ms
    }

    /// The broker couldn't be reached over WiFi. Returns in how many ms to try again.
    pub fn failed(&mut self, now_ms: u64) -> u64 {
        let wait = (FIRST_RETRY_MS << self.failures.min(8)).min(MAX_RETRY_MS);
        self.failures = self.failures.saturating_add(1);
        self.retry_at_ms = now_ms + wait;
        wait
    }

    /// The relay ran over WiFi.
    pub fn worked(&mut self) {
        *self = Self::new();
    }

    /// Called regularly while the relay runs on LTE: whether to check now if the broker
    /// answers over WiFi. Losing WiFi forgets the failures, as the next network may be
    /// another one.
    pub fn should_check(&mut self, wifi_up: bool, now_ms: u64) -> bool {
        if !wifi_up {
            *self = Self::new();
            return false;
        }
        let since = *self.up_since_ms.get_or_insert(now_ms);
        now_ms.saturating_sub(since) >= SETTLE_MS && self.may_try(now_ms)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wifi_is_checked_once_it_has_settled() {
        let mut wifi = WifiUplink::new();
        assert!(!wifi.should_check(true, 1_000));
        assert!(!wifi.should_check(true, 20_999));
        assert!(wifi.should_check(true, 21_000));
    }

    #[test]
    fn a_drop_restarts_the_settling() {
        let mut wifi = WifiUplink::new();
        assert!(!wifi.should_check(true, 0));
        assert!(!wifi.should_check(false, 15_000));
        assert!(!wifi.should_check(true, 16_000));
        assert!(!wifi.should_check(true, 35_000));
        assert!(wifi.should_check(true, 36_000));
    }

    #[test]
    fn failures_wait_longer_each_time_up_to_a_limit() {
        let mut wifi = WifiUplink::new();
        let waits: Vec<u64> = (0..12).map(|_| wifi.failed(0) / 60_000).collect();
        assert_eq!(waits, [1, 2, 4, 8, 15, 15, 15, 15, 15, 15, 15, 15]);
    }

    #[test]
    fn a_failure_blocks_wifi_until_its_retry() {
        let mut wifi = WifiUplink::new();
        assert!(wifi.may_try(0));
        assert!(!wifi.should_check(true, 0));
        wifi.failed(30_000);
        assert!(!wifi.may_try(89_999));
        assert!(!wifi.should_check(true, 89_999));
        assert!(wifi.may_try(90_000));
        assert!(wifi.should_check(true, 90_000));
    }

    #[test]
    fn working_or_losing_wifi_forgets_the_failures() {
        let mut wifi = WifiUplink::new();
        wifi.failed(0);
        wifi.failed(0);
        wifi.worked();
        assert!(wifi.may_try(0));
        assert_eq!(wifi.failed(0), FIRST_RETRY_MS);

        wifi.should_check(false, 1_000);
        assert!(wifi.may_try(1_000));
        assert_eq!(wifi.failed(1_000), FIRST_RETRY_MS);
    }
}
