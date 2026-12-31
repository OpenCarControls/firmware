//! Duplicate command detection.
//!
//! The app may resend a command that sets a target value with the same `message_id`
//! (after switching transport or reconnecting, see the contracts' `docs/commands.md`),
//! and the broker redelivers an MQTT QoS 1 message it didn't see acknowledged. A command
//! must not run twice because of that, so the dispatchers drop a command whose (source,
//! `message_id`) pair they saw recently, across both transports, without answering it:
//! the app then reports the result as unknown and re-reads the state.
//!
//! The source is the transport-verified one, never the app's: the BLE address, or the
//! secure channel client's ID, which for a phone is the same `ble:` ID. So a command
//! resent from BLE to the secure channel (or back) is caught.

use alloc::collections::VecDeque;
use alloc::vec::Vec;
use core::cell::RefCell;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

// `DEDUPE_CAPACITY` and `DEDUPE_WINDOW_MS`, from `[commands]` in `transport.toml`.
include!(concat!(env!("OUT_DIR"), "/commands.rs"));

struct Seen {
    source: Vec<u8>,
    message_id: u64,
    at_ms: u64,
}

/// The commands seen in the last [`DEDUPE_WINDOW_MS`], at most [`DEDUPE_CAPACITY`].
pub struct RecentCommands {
    seen: VecDeque<Seen>,
}

impl RecentCommands {
    pub const fn new() -> Self {
        Self {
            seen: VecDeque::new(),
        }
    }

    /// Whether (`source`, `message_id`) was seen in the last [`DEDUPE_WINDOW_MS`]
    /// before `now_ms`. If not, remembers it. `message_id` 0 is the proto default (not
    /// set, as in hand-written test payloads), so it is never treated as a duplicate.
    pub fn is_duplicate(&mut self, source: &[u8], message_id: u64, now_ms: u64) -> bool {
        if message_id == 0 {
            return false;
        }
        self.seen
            .retain(|seen| now_ms.saturating_sub(seen.at_ms) < DEDUPE_WINDOW_MS);
        if self
            .seen
            .iter()
            .any(|seen| seen.message_id == message_id && seen.source == source)
        {
            return true;
        }
        if self.seen.len() == DEDUPE_CAPACITY {
            self.seen.pop_front();
        }
        self.seen.push_back(Seen {
            source: Vec::from(source),
            message_id,
            at_ms: now_ms,
        });
        false
    }
}

impl Default for RecentCommands {
    fn default() -> Self {
        Self::new()
    }
}

static RECENT_COMMANDS: Mutex<CriticalSectionRawMutex, RefCell<RecentCommands>> =
    Mutex::new(RefCell::new(RecentCommands::new()));

/// [`RecentCommands::is_duplicate`] on the commands both dispatchers share, now.
pub(crate) fn is_duplicate_command(source: &[u8], message_id: u64) -> bool {
    let now_ms = embassy_time::Instant::now().as_millis();
    RECENT_COMMANDS.lock(|recent| recent.borrow_mut().is_duplicate(source, message_id, now_ms))
}

/// Forgets every command seen. For use in tests only.
pub fn reset_recent_commands_for_tests() {
    RECENT_COMMANDS.lock(|recent| *recent.borrow_mut() = RecentCommands::new());
}
