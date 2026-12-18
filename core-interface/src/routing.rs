use core::cell::RefCell;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::{Channel, TrySendError};
use portable_atomic::{AtomicBool, AtomicU32, Ordering};

use core::task::Poll;
use embassy_time::Instant;

use crate::channels::{BLE_STATE_TX, BLE_TX_CHANNEL, CMD_RESP_CHANNEL, VEHICLE_STATE_CHANNEL};
use crate::proto;
use crate::types::{StateAges, Transport, VehicleStatePayload};

// ── Transport links ───────────────────────────────────────────────────────────

/// Whether a transport can deliver messages right now: a phone is connected over
/// BLE. Boards report it with
/// [`set_link_up`]. A message for a transport whose link is down is dropped, and
/// whatever is queued when a link goes down is cleared: it was meant for the peer
/// that left, never the next one.
struct Link {
    up: AtomicBool,
    /// Bumped each time the link goes down, so a send that waited for room can
    /// tell the peer it was meant for is gone, even if another one connected since.
    generation: AtomicU32,
}

static BLE_LINK: Link = Link {
    up: AtomicBool::new(false),
    generation: AtomicU32::new(0),
};
/// The link of BLE. A secure channel session has no link of its own: it is open
/// while the session is (see `secure_channel.rs`).
fn link(transport: Transport) -> Option<&'static Link> {
    match transport {
        Transport::Ble => Some(&BLE_LINK),
        Transport::Secure(_) => None,
    }
}

fn tx_channel(
    transport: Transport,
) -> Option<&'static Channel<CriticalSectionRawMutex, proto::DeviceToApp, 4>> {
    match transport {
        Transport::Ble => Some(&BLE_TX_CHANNEL),
        Transport::Secure(_) => None,
    }
}

/// Called by the board's transport driver when its link comes up (a phone
/// connected) and when it goes down. Going down clears
/// that transport's TX queue. Ignored for a secure channel session, which opens and ends
/// with the channel.
pub fn set_link_up(transport: Transport, up: bool) {
    let (Some(link), Some(channel)) = (link(transport), tx_channel(transport)) else {
        return;
    };
    if up {
        link.up.store(true, Ordering::Relaxed);
    } else {
        link.up.store(false, Ordering::Relaxed);
        link.generation.fetch_add(1, Ordering::Relaxed);
        while channel.try_receive().is_ok() {}
        if matches!(transport, Transport::Ble) {
            crate::phone_trust::set_ble_peer(None);
        }
    }
}

/// Whether the board reported `transport`'s link as up.
pub fn is_link_up(transport: Transport) -> bool {
    match (transport, link(transport)) {
        (Transport::Secure(session), _) => crate::secure_channel::is_session_open(session),
        (_, Some(link)) => link.up.load(Ordering::Relaxed),
        (_, None) => false,
    }
}

/// Queues `msg` on `transport`'s TX queue without waiting. Dropped if the link is
/// down or the queue is full. Returns whether it was queued.
pub(crate) fn try_send_to(transport: Transport, msg: proto::DeviceToApp) -> bool {
    match (transport, tx_channel(transport)) {
        (Transport::Secure(session), _) => crate::secure_channel::try_queue(session, msg),
        (_, Some(channel)) => is_link_up(transport) && channel.try_send(msg).is_ok(),
        (_, None) => false,
    }
}

/// Queues `msg` on `transport`'s TX queue, waiting for room while the link stays
/// up. Dropped if the link is down, or goes down before there is room. Returns
/// whether it was queued. A waiting send is woken by any receive, including the
/// clear in [`set_link_up`], so it can never outlive the peer it was meant for.
///
/// A secure channel session never waits: its queue is drained by whichever transport
/// carries it, and a stalled one must not stall the dispatcher (see [`try_send_to`]).
pub(crate) async fn send_to(transport: Transport, msg: proto::DeviceToApp) -> bool {
    let (Some(link), Some(channel)) = (link(transport), tx_channel(transport)) else {
        return try_send_to(transport, msg);
    };
    let generation = link.generation.load(Ordering::Relaxed);
    let mut msg = Some(msg);
    core::future::poll_fn(|cx| {
        loop {
            if !link.up.load(Ordering::Relaxed)
                || link.generation.load(Ordering::Relaxed) != generation
            {
                return Poll::Ready(false);
            }
            let Some(next) = msg.take() else {
                return Poll::Ready(false);
            };
            match channel.try_send(next) {
                Ok(()) => return Poll::Ready(true),
                Err(TrySendError::Full(back)) => msg = Some(back),
            }
            if channel.poll_ready_to_send(cx).is_pending() {
                return Poll::Pending;
            }
        }
    })
    .await
}

/// Resets the BLE link to its boot state (down). For use in tests only.
pub fn reset_links_for_tests() {
    set_link_up(Transport::Ble, false);
}

// ── Response Router ───────────────────────────────────────────────────────────

/// Routes a single command response to BLE or a secure channel session based on the
/// transport tag.
/// The response goes back on the transport the command came in on; if that link is
/// down, or goes down while the response waits for room, it is dropped (the app
/// re-reads the state). `timestamp_ms` is passed explicitly so callers (and tests)
/// control the clock.
pub async fn route_single_response(
    transport: Transport,
    response: proto::CommandResponse,
    timestamp_ms: u64,
) {
    let msg = proto::DeviceToApp {
        timestamp_ms,
        wall_clock_ms: crate::wall_clock::wall_clock_ms_at(timestamp_ms),
        platform_id: crate::PLATFORM_ID.load(Ordering::Relaxed),
        payload: Some(proto::device_to_app::Payload::CommandResponse(response)),
    };
    send_to(transport, msg).await;
}

/// Reads command responses from `CMD_RESP_CHANNEL` and routes each as a
/// `DeviceToApp(command_response)` to BLE or a secure channel session based on the
/// transport tag.
///
/// `timestamp_ms` is the device uptime; `wall_clock_ms` the Unix time once the board set
/// the wall clock (`wall_clock.rs`).
#[embassy_executor::task]
pub async fn route_responses_task() {
    let receiver = CMD_RESP_CHANNEL.receiver();
    loop {
        let (transport, response) = receiver.receive().await;
        route_single_response(transport, response, Instant::now().as_millis()).await;
    }
}

// ── State Publisher ───────────────────────────────────────────────────────────

/// The BLE state message for one update: the full state (basic + advanced).
/// Public so vehicle crates can check their worst-case state still fits in
/// `ble::BLE_MAX_MESSAGE_BYTES` once reassembled.
pub fn ble_state_update(
    timestamp_ms: u64,
    platform_id: u32,
    payload: VehicleStatePayload,
    ages: StateAges,
) -> proto::DeviceToApp {
    proto::DeviceToApp {
        timestamp_ms,
        wall_clock_ms: crate::wall_clock::wall_clock_ms_at(timestamp_ms),
        platform_id,
        payload: Some(proto::device_to_app::Payload::StateUpdate(
            proto::StateUpdate {
                system_state: None,
                vehicle_state: Some(proto::VehicleState {
                    basic_state_bytes: payload.basic,
                    advanced_state_bytes: payload.advanced,
                    basic_state_unchanged_ms: ages.basic_state_unchanged_ms,
                    car_data_age_ms: ages.car_data_age_ms,
                }),
            },
        )),
    }
}

/// When (uptime, ms) the latest basic state last changed, and when the car last sent a
/// frame, for [`state_ages_at`].
#[derive(Clone, Copy, Default)]
struct StateTimes {
    basic_changed_at_ms: Option<u64>,
    car_data_at_ms: Option<u64>,
}

static STATE_TIMES: Mutex<CriticalSectionRawMutex, core::cell::Cell<StateTimes>> =
    Mutex::new(core::cell::Cell::new(StateTimes {
        basic_changed_at_ms: None,
        car_data_at_ms: None,
    }));

/// How old the latest basic state is at uptime `now_ms`: since when it is unchanged, and
/// since when the car is silent (docs/state-freshness.md in the contracts). A time after
/// `now_ms` counts as age 0.
pub fn state_ages_at(now_ms: u64) -> StateAges {
    let times = STATE_TIMES.lock(|times| times.get());
    StateAges {
        basic_state_unchanged_ms: times
            .basic_changed_at_ms
            .map(|at| now_ms.saturating_sub(at)),
        car_data_age_ms: times.car_data_at_ms.map(|at| now_ms.saturating_sub(at)),
    }
}

/// Records the times of a state published at `timestamp_ms`: it changed then unless its
/// basic state is the one published before.
fn record_state_times(payload: &VehicleStatePayload, timestamp_ms: u64) {
    let unchanged = LATEST_BLE_STATE.lock(|latest| {
        latest
            .borrow()
            .as_ref()
            .and_then(|msg| match &msg.payload {
                Some(proto::device_to_app::Payload::StateUpdate(update)) => {
                    update.vehicle_state.as_ref()
                }
                _ => None,
            })
            .is_some_and(|vehicle| vehicle.basic_state_bytes == payload.basic)
    });
    STATE_TIMES.lock(|times| {
        let mut next = times.get();
        if !unchanged || next.basic_changed_at_ms.is_none() {
            next.basic_changed_at_ms = Some(timestamp_ms);
        }
        next.car_data_at_ms = payload.car_data_at_ms;
        times.set(next);
    });
}

/// The last BLE state message published, so the BLE transport can resend it to
/// an app that subscribes after it was sent (`notify` drops it for an
/// unsubscribed peer).
static LATEST_BLE_STATE: Mutex<CriticalSectionRawMutex, RefCell<Option<proto::DeviceToApp>>> =
    Mutex::new(RefCell::new(None));

/// The most recent BLE state update (full state, original timestamp), or
/// `None` if the vehicle hasn't published one since boot.
pub fn latest_ble_state() -> Option<proto::DeviceToApp> {
    LATEST_BLE_STATE.lock(|latest| latest.borrow().clone())
}

/// Forgets the cached BLE state update. For use in tests only.
pub fn reset_latest_ble_state_for_tests() {
    LATEST_BLE_STATE.lock(|latest| *latest.borrow_mut() = None);
    STATE_TIMES.lock(|times| times.set(StateTimes::default()));
}

/// Publishes a single vehicle state update.
/// - BLE receives the full state (basic + advanced).
/// - The secure channel's sessions (LAN, relay) are told a new state is there, and send
///   the basic state only, when each is due (`lan.rs`, `relay.rs`).
///
/// `timestamp_ms` is passed explicitly so callers (and tests) control the clock.
///
/// State updates don't go through the TX queues: each transport has a single-value
/// slot (`BLE_STATE_TX`, and the latest state the sessions read) that the newest update
/// overwrites, since
/// the latest reading always supersedes older ones. This never blocks, so
/// `publish_state_task` can't stall `VEHICLE_STATE_CHANNEL` and every producer task
/// behind it (`state_update_task`, command handlers), and a state update can never
/// push a command response out of a queue.
pub async fn publish_single_state(payload: VehicleStatePayload, timestamp_ms: u64) {
    let pid = crate::PLATFORM_ID.load(Ordering::Relaxed);

    // BLE: full state (basic + advanced)
    record_state_times(&payload, timestamp_ms);
    let ble_msg = ble_state_update(timestamp_ms, pid, payload, state_ages_at(timestamp_ms));
    LATEST_BLE_STATE.lock(|latest| *latest.borrow_mut() = Some(ble_msg.clone()));
    BLE_STATE_TX.signal(ble_msg);
    // The secure channel's sessions: the basic state, sealed for each one when it is due.
    crate::lan::notify_state();
    crate::relay::notify_state();
}

/// Reads `VehicleStatePayload` from `VEHICLE_STATE_CHANNEL` and publishes
/// each update with [`publish_single_state`].
///
/// `timestamp_ms` is the device uptime; `wall_clock_ms` the Unix time once the board set
/// the wall clock (`wall_clock.rs`).
#[embassy_executor::task]
pub async fn publish_state_task() {
    let receiver = VEHICLE_STATE_CHANNEL.receiver();
    loop {
        let payload = receiver.receive().await;
        publish_single_state(payload, Instant::now().as_millis()).await;
    }
}
