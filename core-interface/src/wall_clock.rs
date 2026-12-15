//! The device's wall clock: the Unix time, once the board learned it from the network
//! (SNTP on WiFi, the cellular network's time on LTE, the system clock on a PC).
//!
//! The board reports each reading with [`set_wall_clock`]; the time is then kept as an
//! offset from the uptime, so it runs on with `embassy_time` between readings. It stamps
//! `DeviceToApp.wall_clock_ms`, and the sealed retained state is only published while the
//! device knows it (docs/sealed-state.md in the contracts, "Freshness").

use core::cell::Cell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

/// Earliest time a reading may give: 2025-01-01T00:00:00Z. Anything before is a clock that
/// was never set (a modem without the network's time reports 1980 or 2000), not the time.
pub const WALL_CLOCK_MIN_UNIX_MS: u64 = 1_735_689_600_000;

/// Unix time minus uptime, in ms, once known.
static OFFSET_MS: Mutex<CriticalSectionRawMutex, Cell<Option<u64>>> = Mutex::new(Cell::new(None));

/// Reports that the Unix time was `unix_ms` at uptime `uptime_ms`. A reading before
/// [`WALL_CLOCK_MIN_UNIX_MS`] (a clock that was never set) is ignored. Returns whether it
/// was taken. A later reading replaces the earlier one.
pub fn set_wall_clock(unix_ms: u64, uptime_ms: u64) -> bool {
    if unix_ms < WALL_CLOCK_MIN_UNIX_MS || unix_ms < uptime_ms {
        return false;
    }
    let first = OFFSET_MS.lock(|offset| offset.replace(Some(unix_ms - uptime_ms)).is_none());
    if first {
        // The sealed state waits for the time.
        crate::relay::wake();
    }
    true
}

/// The Unix time in ms at uptime `uptime_ms`, `None` while the device doesn't know it.
pub fn wall_clock_ms_at(uptime_ms: u64) -> Option<u64> {
    OFFSET_MS.lock(|offset| offset.get().map(|offset| offset.saturating_add(uptime_ms)))
}

/// Whether the device knows the time.
pub fn has_wall_clock() -> bool {
    OFFSET_MS.lock(|offset| offset.get().is_some())
}

/// Forgets the time. For tests only.
pub fn reset_wall_clock_for_tests() {
    OFFSET_MS.lock(|offset| offset.set(None));
}
