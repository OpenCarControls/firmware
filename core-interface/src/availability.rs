//! Which of the vehicle's commands the device accepts right now, for the app to grey out.
//!
//! The vehicle crate evaluates each command's requirements (`requirements.rs`) against its
//! state and reports the result with [`report_command_availability`], about once a second.
//! This module keeps the latest report and publishes it to the app over BLE like the CAN
//! access state: when it changes, repeated while unchanged (a message sent as the app
//! subscribes can be lost), and again on subscribe.
//!
//! The app must never see "available" for a command the device would reject, so what is
//! published is never more optimistic than what the device would answer:
//! - nothing is published until the vehicle has reported;
//! - while the device is read-only, every command is unavailable, whatever was reported;
//! - a report older than [`REPORT_MAX_AGE_MS`] (the vehicle stopped reporting) counts as
//!   unavailable too;
//! - over BLE, every command is unavailable while the connected phone isn't validated for
//!   this car (`phone_trust.rs`), since the device rejects its vehicle commands.
//!
//! Secure channel sessions (LAN, relay) are told too, about their own client, with the
//! advanced commands always unavailable ([`client_command_availability_at`]): `lan.rs` and
//! `relay.rs` send it when it changes and repeat it at their own rate.
//!
//! An unavailable command carries the vehicle's reason, the first requirement it doesn't
//! meet, for the app to show. When this module holds a command back instead, the reason is
//! left out: the app knows it from another state, and the vehicle's would be beside the point.
//!
//! Commands are identified by their field number in the vehicle's command oneof, so this
//! module stays vehicle-agnostic.

use alloc::collections::BTreeMap;
use alloc::string::String;
use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};

use crate::proto;
use crate::proto::CommandAvailabilityState as State;
use crate::requirements::Rejection;

/// How often the availability is sent again while unchanged, like
/// [`CAN_ACCESS_REPEAT_MS`](crate::CAN_ACCESS_REPEAT_MS).
pub const COMMAND_AVAILABILITY_REPEAT_MS: u64 = 5_000;

/// A report older than this is not trusted: the vehicle reports about once a second, so a
/// report this old means it stopped, and the commands count as unavailable.
pub const REPORT_MAX_AGE_MS: u64 = 5_000;

/// The two command sets of a vehicle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandKind {
    Basic,
    Advanced,
}

/// What a vehicle reports about one command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Availability {
    Available,
    /// Not right now, with what [`CommandRequirements::check`](crate::CommandRequirements::check)
    /// answered.
    Unavailable(Rejection),
    /// This car doesn't have it.
    Unsupported,
}

impl Availability {
    fn state(self) -> State {
        match self {
            Self::Available => State::Available,
            Self::Unavailable(_) => State::Unavailable,
            Self::Unsupported => State::Unsupported,
        }
    }

    fn reason(self) -> Option<String> {
        match self {
            Self::Unavailable(rejection) => rejection.unavailable_reason(),
            Self::Available | Self::Unsupported => None,
        }
    }
}

impl From<Result<(), Rejection>> for Availability {
    fn from(check: Result<(), Rejection>) -> Self {
        match check {
            Ok(()) => Self::Available,
            Err(rejection) => Self::Unavailable(rejection),
        }
    }
}

#[derive(Default)]
struct Report {
    basic: BTreeMap<u32, Availability>,
    advanced: BTreeMap<u32, Availability>,
    /// When the vehicle last reported, `None` until it has.
    at_ms: Option<u64>,
}

static REPORT: Mutex<CriticalSectionRawMutex, RefCell<Report>> = Mutex::new(RefCell::new(Report {
    basic: BTreeMap::new(),
    advanced: BTreeMap::new(),
    at_ms: None,
}));

static CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Publishes the availability again soon, e.g. when the connected phone's trust changed.
pub(crate) fn notify_availability_changed() {
    CHANGED.signal(());
}

/// Every command held back as unavailable, without a reason, except those a car doesn't have.
fn hold_back(availability: &mut proto::CommandAvailability) {
    hold_back_set(
        &mut availability.basic,
        &mut availability.basic_unavailable_reasons,
    );
    hold_back_advanced(availability);
}

/// [`hold_back`] for the advanced commands only.
fn hold_back_advanced(availability: &mut proto::CommandAvailability) {
    hold_back_set(
        &mut availability.advanced,
        &mut availability.advanced_unavailable_reasons,
    );
}

fn hold_back_set(states: &mut BTreeMap<u32, i32>, reasons: &mut BTreeMap<u32, String>) {
    for state in states.values_mut() {
        if *state != State::Unsupported as i32 {
            *state = State::Unavailable as i32;
        }
    }
    reasons.clear();
}

/// What the connected BLE phone is told at `now_ms`: [`command_availability_at`], with
/// every command unavailable while that phone isn't validated for this car (or no phone
/// is connected).
pub fn ble_command_availability_at(now_ms: u64) -> Option<proto::CommandAvailability> {
    let mut availability = command_availability_at(now_ms)?;
    if !crate::phone_trust::is_ble_peer_validated() {
        hold_back(&mut availability);
    }
    Some(availability)
}

/// What a secure channel session of `client_id` is told at `now_ms`: the basic commands
/// like BLE, with every one unavailable while that client isn't a phone validated for this
/// car, and the advanced commands always unavailable (they need Bluetooth: the channel is
/// the remote tier).
pub fn client_command_availability_at(
    client_id: &[u8],
    now_ms: u64,
) -> Option<proto::CommandAvailability> {
    let mut availability = command_availability_at(now_ms)?;
    if !crate::phone_trust::is_phone_validated(client_id) {
        hold_back(&mut availability);
    }
    hold_back_advanced(&mut availability);
    Some(availability)
}

/// The last state queued for the app and when, so unchanged states aren't sent more often
/// than every [`COMMAND_AVAILABILITY_REPEAT_MS`].
static LAST_PUBLISHED: Mutex<
    CriticalSectionRawMutex,
    RefCell<Option<(proto::CommandAvailability, u64)>>,
> = Mutex::new(RefCell::new(None));

/// Reports the availability of every command of `kind`, replacing the previous report for
/// that kind. `now_ms` is the report time (`Instant::now().as_millis()`).
pub fn report_command_availability_at(
    kind: CommandKind,
    entries: &[(u32, Availability)],
    now_ms: u64,
) {
    let changed = REPORT.lock(|report| {
        let mut report = report.borrow_mut();
        let map: BTreeMap<u32, Availability> = entries.iter().copied().collect();
        let target = match kind {
            CommandKind::Basic => &mut report.basic,
            CommandKind::Advanced => &mut report.advanced,
        };
        let changed = *target != map;
        *target = map;
        report.at_ms = Some(now_ms);
        changed
    });
    if changed {
        CHANGED.signal(());
    }
}

/// [`report_command_availability_at`] now.
pub fn report_command_availability(kind: CommandKind, entries: &[(u32, Availability)]) {
    report_command_availability_at(kind, entries, Instant::now().as_millis());
}

/// What the app is told at `now_ms`, or `None` while the vehicle has not reported.
pub fn command_availability_at(now_ms: u64) -> Option<proto::CommandAvailability> {
    let (basic, advanced, at_ms) = REPORT.lock(|report| {
        let report = report.borrow();
        (report.basic.clone(), report.advanced.clone(), report.at_ms)
    });
    let at_ms = at_ms?;
    let states = |set: &BTreeMap<u32, Availability>| {
        set.iter().map(|(&id, a)| (id, a.state() as i32)).collect()
    };
    let reasons = |set: &BTreeMap<u32, Availability>| {
        set.iter()
            .filter_map(|(&id, a)| Some((id, a.reason()?)))
            .collect()
    };
    let mut availability = proto::CommandAvailability {
        basic: states(&basic),
        advanced: states(&advanced),
        basic_unavailable_reasons: reasons(&basic),
        advanced_unavailable_reasons: reasons(&advanced),
    };
    let stale = now_ms.saturating_sub(at_ms) > REPORT_MAX_AGE_MS;
    if stale || crate::can::is_can_read_only() {
        hold_back(&mut availability);
    }
    Some(availability)
}

/// [`command_availability_at`] now.
pub fn command_availability() -> Option<proto::CommandAvailability> {
    command_availability_at(Instant::now().as_millis())
}

/// A BLE state update carrying only the system state with the availability.
pub fn command_availability_state_update(
    timestamp_ms: u64,
    availability: proto::CommandAvailability,
) -> proto::DeviceToApp {
    proto::DeviceToApp {
        timestamp_ms,
        wall_clock_ms: crate::wall_clock::wall_clock_ms_at(timestamp_ms),
        platform_id: crate::platform_id(),
        payload: Some(proto::device_to_app::Payload::StateUpdate(
            proto::StateUpdate {
                system_state: Some(proto::SystemState {
                    command_availability: Some(availability),
                    ..Default::default()
                }),
                vehicle_state: None,
            },
        )),
    }
}

/// Queues the availability on BLE if it changed since the last one queued, or if that was
/// [`COMMAND_AVAILABILITY_REPEAT_MS`] or more ago. `try_send`: never blocks; a full queue
/// or a BLE link that is down leaves it unsent, to retry on the next call. Returns whether a message was queued.
pub fn publish_command_availability(timestamp_ms: u64) -> bool {
    let Some(availability) = ble_command_availability_at(timestamp_ms) else {
        return false;
    };
    let due = LAST_PUBLISHED.lock(|last| match last.borrow().as_ref() {
        Some((sent, sent_at)) => {
            *sent != availability
                || timestamp_ms.saturating_sub(*sent_at) >= COMMAND_AVAILABILITY_REPEAT_MS
        }
        None => true,
    });
    if !due {
        return false;
    }
    let msg = command_availability_state_update(timestamp_ms, availability.clone());
    if !crate::routing::try_send_to(crate::types::Transport::Ble, msg) {
        return false;
    }
    LAST_PUBLISHED.lock(|last| *last.borrow_mut() = Some((availability, timestamp_ms)));
    true
}

/// Sends the availability again even if unchanged, e.g. when the app subscribes.
pub fn resend_command_availability() {
    LAST_PUBLISHED.lock(|last| *last.borrow_mut() = None);
    CHANGED.signal(());
}

/// Forgets the report and what was published. For use in tests only.
pub fn reset_command_availability_for_tests() {
    REPORT.lock(|report| *report.borrow_mut() = Report::default());
    LAST_PUBLISHED.lock(|last| *last.borrow_mut() = None);
    CHANGED.reset();
}

/// Publishes the availability over BLE, and tells the secure channel's sessions, whenever it changes, and every
/// [`COMMAND_AVAILABILITY_REPEAT_MS`] while it doesn't. Also checks once a second, which
/// retries a send that found the queue full and picks up a read-only flip or an expired
/// report.
#[embassy_executor::task]
pub async fn publish_command_availability_task() {
    loop {
        let now_ms = Instant::now().as_millis();
        publish_command_availability(now_ms);
        // Sessions compare with what they were last sent when they next send.
        crate::lan::notify_availability();
        crate::relay::notify_availability();
        let _ =
            embassy_futures::select::select(CHANGED.wait(), Timer::after(Duration::from_secs(1)))
                .await;
    }
}
