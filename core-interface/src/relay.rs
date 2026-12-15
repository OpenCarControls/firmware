//! The MQTT relay (docs/mqtt-relay.md in the contracts): any MQTT broker carries secure
//! channel frames between the app and the device, one frame per MQTT message. The broker
//! is an untrusted pipe: nothing but secure channel frames is accepted from it.
//!
//! The board's MQTT driver stays dumb, like the LAN server: on each broker session it
//! calls [`relay_connect`], subscribes to [`relay_subscribe_filter`] with
//! [`relay_client_id`], hands every message to [`relay_receive_frame`] with its topic, and
//! publishes what that returns and what [`relay_try_next_frame`] gives it. When the broker
//! session ends it calls [`relay_disconnect`], which ends the relay's sessions: clients get
//! an unknown session frame and handshake again. All the crypto, and what each session is
//! sent, is here:
//! - command responses, from [`crate::SECURE_TX_CHANNEL`];
//! - the system state (command availability, LAN address) when a session starts, when it
//!   changes, and every [`RELAY_SYSTEM_STATE_REPEAT_MS`];
//! - the basic vehicle state, throttled for mobile data: at most every
//!   [`RELAY_MIN_STATE_INTERVAL_MS`] while the session is active (an inbound frame, such as
//!   the app's heartbeat, within [`RELAY_ACTIVITY_WINDOW_MS`]), every
//!   [`RELAY_IDLE_STATE_INTERVAL_MS`] otherwise.
//!
//! Each client has its own pair of topics, named by its key ID: the device answers on the
//! client topic of the topic a frame came in on, and the secure channel drops a handshake
//! whose key doesn't match it. State goes to each client's newest session only.
//!
//! The relay also keeps the sealed retained state on the broker (docs/sealed-state.md in
//! the contracts, `sealed_state.rs`): the basic state, sealed with the state key and
//! published retained on the state topic, with or without sessions. Right after the broker
//! session starts, when the state changed (at most every [`SEALED_STATE_MIN_INTERVAL_MS`]),
//! every [`SEALED_STATE_REFRESH_MS`] while unchanged, and at once when the key rotates.
//! Only while the device knows the time. With no client enrolled, it removes the retained
//! message instead (an empty retained publish).

use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use portable_atomic::{AtomicU32, Ordering};

use crate::proto;
use crate::sealed_state::{SEALED_STATE_MIN_INTERVAL_MS, SEALED_STATE_REFRESH_MS};
use crate::secure_channel::{
    ChannelLink, FRAME_HANDSHAKE_RESPONSE, FRAME_HEADER_BYTES, SECURE_TX_CHANNEL, SessionHandle,
};

include!(concat!(env!("OUT_DIR"), "/relay.rs"));

/// The device's session with the broker, given by [`relay_connect`]. Stale once the
/// session ended or another one started.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RelayConnection {
    generation: u32,
}

impl RelayConnection {
    /// The secure channel link of this broker session.
    pub fn link(self) -> ChannelLink {
        ChannelLink::relay(self.generation)
    }
}

/// A frame to publish: its topic and payload, and whether the broker keeps it (only the
/// sealed retained state, on the state topic). Every frame goes with QoS 1.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RelayFrame {
    pub topic: String,
    pub frame: Vec<u8>,
    pub retain: bool,
}

/// What the relay published on the state topic during this broker session.
#[derive(Default)]
struct SealedPublished {
    /// When, the epoch and the basic state of the last sealed state.
    last: Option<(u64, u32, Vec<u8>)>,
    /// The retained message was removed (no client enrolled).
    cleared: bool,
}

/// The newest session of one client on the relay, and what it was sent.
struct RelaySession {
    session: SessionHandle,
    client_key_id: String,
    client_id: Vec<u8>,
    /// A vehicle state newer than the last one sent is waiting.
    state_due: bool,
    last_state_ms: Option<u64>,
    /// The system state has to be sent even if unchanged.
    system_due: bool,
    /// The availability may have changed: compare it with the last one sent.
    availability_check: bool,
    last_system: Option<(proto::SystemState, u64)>,
}

struct Relay {
    /// 0 while there is no broker session.
    generation: u32,
    sessions: Vec<RelaySession>,
    sealed: SealedPublished,
}

static RELAY: Mutex<CriticalSectionRawMutex, RefCell<Relay>> = Mutex::new(RefCell::new(Relay {
    generation: 0,
    sessions: Vec::new(),
    sealed: SealedPublished {
        last: None,
        cleared: false,
    },
}));

static NEXT_GENERATION: AtomicU32 = AtomicU32::new(1);

/// Something may be ready to publish.
static RELAY_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

pub(crate) fn wake() {
    RELAY_WAKE.signal(());
}

/// Waits until something may be ready to publish (a response, a state), for a driver that
/// would rather not poll [`relay_try_next_frame`]. Spurious wake-ups are possible.
pub async fn relay_wait() {
    RELAY_WAKE.wait().await;
}

fn device_key_id() -> Option<String> {
    crate::identity::device_identity().map(|identity| identity.key_id)
}

/// The MQTT client ID the device connects with, `None` while it has no identity (the
/// relay can't run without one).
pub fn relay_client_id() -> Option<String> {
    Some(RELAY_DEVICE_CLIENT_ID_TEMPLATE.replace("{device_key_id}", &device_key_id()?))
}

/// The topic filter the device subscribes to: every client's device topic.
pub fn relay_subscribe_filter() -> Option<String> {
    Some(RELAY_DEVICE_TOPIC_FILTER.replace("{device_key_id}", &device_key_id()?))
}

fn client_topic(device_key_id: &str, client_key_id: &str) -> String {
    RELAY_CLIENT_TOPIC_TEMPLATE
        .replace("{device_key_id}", device_key_id)
        .replace("{client_key_id}", client_key_id)
}

/// The client key ID a device topic names, if `topic` is one of this device's: the
/// template's last level, `key_id_bytes` bytes in lowercase hex.
pub fn relay_client_key_id_from_topic(topic: &str) -> Option<&str> {
    let device = device_key_id()?;
    let prefix = RELAY_DEVICE_TOPIC_TEMPLATE
        .replace("{device_key_id}", &device)
        .replace("{client_key_id}", "");
    let id = topic.strip_prefix(prefix.as_str())?;
    let valid = id.len() == crate::secure_channel::DEVICE_KEY_ID_BYTES * 2
        && id.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'));
    valid.then_some(id)
}

fn is_current(conn: RelayConnection) -> bool {
    conn.generation != 0 && RELAY.lock(|relay| relay.borrow().generation == conn.generation)
}

/// Ends the current broker session's channel sessions, and forgets them.
fn end_current() {
    let previous = RELAY.lock(|relay| {
        let mut relay = relay.borrow_mut();
        relay.sessions.clear();
        relay.sealed = SealedPublished::default();
        core::mem::take(&mut relay.generation)
    });
    if previous != 0 {
        crate::secure_channel::close_link(ChannelLink::relay(previous));
    }
    while SECURE_TX_CHANNEL.try_receive().is_ok() {}
}

/// A broker session started (connected and subscribed): returns its handle, `None` while
/// the device has no identity. Ends what the previous broker session carried.
pub fn relay_connect() -> Option<RelayConnection> {
    device_key_id()?;
    end_current();
    let generation = NEXT_GENERATION.fetch_add(1, Ordering::Relaxed).max(1);
    RELAY.lock(|relay| relay.borrow_mut().generation = generation);
    Some(RelayConnection { generation })
}

/// The broker session ended: its channel sessions end with it. Nothing happens if `conn`
/// is already stale.
pub fn relay_disconnect(conn: RelayConnection) {
    if is_current(conn) {
        end_current();
    }
}

/// Whether `conn` is the current broker session.
pub fn relay_is_connected(conn: RelayConnection) -> bool {
    is_current(conn)
}

/// Hands one message received on `topic` to the secure channel and the dispatcher.
/// Returns the frame to publish back, if any. A message on a topic that isn't a device
/// topic of this device is ignored.
pub async fn relay_receive_frame(
    conn: RelayConnection,
    topic: &str,
    frame: &[u8],
) -> Option<RelayFrame> {
    if !is_current(conn) {
        return None;
    }
    let client_key_id = relay_client_key_id_from_topic(topic)?;
    let device = device_key_id()?;
    let reply =
        crate::secure_channel::process_secure_frame_from(conn.link(), frame, Some(client_key_id))
            .await?;
    if reply.first() == Some(&FRAME_HANDSHAKE_RESPONSE) && reply.len() >= FRAME_HEADER_BYTES {
        let session_id: [u8; 4] = reply[1..FRAME_HEADER_BYTES].try_into().ok()?;
        if let Some(session) = crate::secure_channel::session_by_id(conn.link(), &session_id)
            && let Some(client_id) = crate::secure_channel::session_client_id(session)
        {
            start_session(conn, session, client_key_id, client_id);
        }
    }
    Some(RelayFrame {
        topic: client_topic(&device, client_key_id),
        frame: reply,
        retain: false,
    })
}

/// A session started: it replaces that client's previous one for what isn't an answer.
fn start_session(
    conn: RelayConnection,
    session: SessionHandle,
    client_key_id: &str,
    client_id: Vec<u8>,
) {
    RELAY.lock(|relay| {
        let mut relay = relay.borrow_mut();
        if relay.generation != conn.generation {
            return;
        }
        relay.sessions.retain(|s| s.client_key_id != client_key_id);
        relay.sessions.push(RelaySession {
            session,
            client_key_id: String::from(client_key_id),
            client_id,
            state_due: true,
            last_state_ms: None,
            system_due: true,
            availability_check: false,
            last_system: None,
        });
    });
    wake();
}

/// Marks every session, and wakes the driver.
fn for_each_session(mut mark: impl FnMut(&mut RelaySession)) {
    let any = RELAY.lock(|relay| {
        let mut relay = relay.borrow_mut();
        relay.sessions.iter_mut().for_each(&mut mark);
        !relay.sessions.is_empty()
    });
    if any {
        wake();
    }
}

/// A new vehicle state was published (`routing.rs`). Wakes the driver even without a
/// session: the sealed state may be due.
pub(crate) fn notify_state() {
    for_each_session(|s| s.state_due = true);
    wake();
}

/// The command availability may have changed, or is due again (`availability.rs`).
pub(crate) fn notify_availability() {
    for_each_session(|s| s.availability_check = true);
}

/// The system state changed (the LAN address, the state key's epoch).
pub(crate) fn notify_system() {
    for_each_session(|s| s.system_due = true);
}

/// What to send a session next, decided under the lock.
enum Next {
    System(SessionHandle, String, proto::SystemState),
    State(SessionHandle, String),
}

/// The system state for a session of `client_id` at `now_ms`, `None` while there is
/// nothing to say.
fn system_state_for(client_id: &[u8], now_ms: u64) -> Option<proto::SystemState> {
    let state = proto::SystemState {
        command_availability: crate::availability::client_command_availability_at(
            client_id, now_ms,
        ),
        lan_address: crate::lan::lan_address(),
        state_key_epoch: crate::sealed_state::state_key_epoch(),
        ..Default::default()
    };
    (state.command_availability.is_some()
        || state.lan_address.is_some()
        || state.state_key_epoch.is_some())
    .then_some(state)
}

/// Picks what is due for the sessions at `now_ms`: a system state first, then a vehicle
/// state, one session after the other. Drops the sessions that ended.
fn next_due(conn: RelayConnection, now_ms: u64, has_state: bool) -> Option<Next> {
    RELAY.lock(|relay| {
        let mut relay = relay.borrow_mut();
        if relay.generation != conn.generation {
            return None;
        }
        relay
            .sessions
            .retain(|s| crate::secure_channel::is_session_open(s.session));
        for s in relay.sessions.iter_mut() {
            let (forced, check) = (s.system_due, s.availability_check);
            let repeat = s.last_system.as_ref().is_none_or(|(_, sent_at)| {
                now_ms.saturating_sub(*sent_at) >= RELAY_SYSTEM_STATE_REPEAT_MS
            });
            if forced || check || repeat {
                s.system_due = false;
                s.availability_check = false;
                if let Some(state) = system_state_for(&s.client_id, now_ms) {
                    let unchanged = s.last_system.as_ref().map(|(sent, _)| sent) == Some(&state);
                    if forced || repeat || !unchanged {
                        s.last_system = Some((state.clone(), now_ms));
                        return Some(Next::System(s.session, s.client_key_id.clone(), state));
                    }
                }
            }
        }
        if !has_state {
            return None;
        }
        for s in relay.sessions.iter_mut() {
            if !s.state_due {
                continue;
            }
            let active = crate::secure_channel::session_last_received_ms(s.session)
                .is_some_and(|at| now_ms.saturating_sub(at) <= RELAY_ACTIVITY_WINDOW_MS);
            let interval = if active {
                RELAY_MIN_STATE_INTERVAL_MS
            } else {
                RELAY_IDLE_STATE_INTERVAL_MS
            };
            if s.last_state_ms
                .is_none_or(|at| now_ms.saturating_sub(at) >= interval)
            {
                s.state_due = false;
                s.last_state_ms = Some(now_ms);
                return Some(Next::State(s.session, s.client_key_id.clone()));
            }
        }
        None
    })
}

/// `msg` without its advanced state: the relay gets the basic state only.
fn basic_only(mut msg: proto::DeviceToApp) -> proto::DeviceToApp {
    if let Some(proto::device_to_app::Payload::StateUpdate(update)) = &mut msg.payload
        && let Some(vehicle) = &mut update.vehicle_state
    {
        vehicle.advanced_state_bytes.clear();
    }
    msg
}

fn system_update(timestamp_ms: u64, state: proto::SystemState) -> proto::DeviceToApp {
    proto::DeviceToApp {
        timestamp_ms,
        wall_clock_ms: crate::wall_clock::wall_clock_ms_at(timestamp_ms),
        platform_id: crate::platform_id(),
        payload: Some(proto::device_to_app::Payload::StateUpdate(
            proto::StateUpdate {
                system_state: Some(state),
                vehicle_state: None,
            },
        )),
    }
}

/// The next frame to publish on `conn` at `now_ms`, without waiting: a command response
/// first, then a system state when due, then a vehicle state when due and allowed by the
/// throttle, then the sealed retained state when due (the only frame with `retain`).
/// `None` when there is nothing to send (or `conn` is stale). Call it at least every few
/// seconds even without a wake-up: the sealed state's refresh is driven by time.
pub fn relay_try_next_frame(conn: RelayConnection, now_ms: u64) -> Option<RelayFrame> {
    if !is_current(conn) {
        return None;
    }
    let device = device_key_id()?;
    while let Ok((session, msg)) = SECURE_TX_CHANNEL.try_receive() {
        let Some(client_key_id) = crate::secure_channel::session_client_key_id(session) else {
            continue;
        };
        if let Some((link, frame)) = crate::secure_channel::seal(session, &msg, now_ms)
            && link == conn.link()
        {
            return Some(RelayFrame {
                topic: client_topic(&device, &client_key_id),
                frame,
                retain: false,
            });
        }
    }
    let latest = crate::routing::latest_ble_state();
    loop {
        let Some(next) = next_due(conn, now_ms, latest.is_some()) else {
            return next_sealed_frame(conn, &device, latest.as_ref(), now_ms);
        };
        let (session, client_key_id, msg) = match next {
            Next::System(session, key, state) => (session, key, system_update(now_ms, state)),
            Next::State(session, key) => (session, key, basic_only(latest.clone()?)),
        };
        // A session that ended since: try the next one.
        if let Some((_, frame)) = crate::secure_channel::seal(session, &msg, now_ms) {
            return Some(RelayFrame {
                topic: client_topic(&device, &client_key_id),
                frame,
                retain: false,
            });
        }
    }
}

/// The basic state bytes of a state update.
fn basic_state_of(msg: &proto::DeviceToApp) -> Option<&[u8]> {
    match &msg.payload {
        Some(proto::device_to_app::Payload::StateUpdate(update)) => update
            .vehicle_state
            .as_ref()
            .map(|vehicle| vehicle.basic_state_bytes.as_slice()),
        _ => None,
    }
}

/// The sealed retained state, when one is due on `conn` at `now_ms` (see the module
/// docs), or the empty retained message that removes it when no client is enrolled.
fn next_sealed_frame(
    conn: RelayConnection,
    device_key_id: &str,
    latest: Option<&proto::DeviceToApp>,
    now_ms: u64,
) -> Option<RelayFrame> {
    let topic = crate::sealed_state::sealed_state_topic(device_key_id);
    if !crate::client_keys::has_client_keys() {
        let clear = RELAY.lock(|relay| {
            let mut relay = relay.borrow_mut();
            if relay.generation != conn.generation || relay.sealed.cleared {
                return false;
            }
            relay.sealed = SealedPublished {
                last: None,
                cleared: true,
            };
            true
        });
        return clear.then(|| RelayFrame {
            topic,
            frame: Vec::new(),
            retain: true,
        });
    }
    let basic = basic_state_of(latest?)?;
    crate::wall_clock::wall_clock_ms_at(now_ms)?;
    let epoch = crate::sealed_state::state_key_epoch();
    let due = RELAY.lock(|relay| {
        let relay = relay.borrow();
        if relay.generation != conn.generation {
            return false;
        }
        match &relay.sealed.last {
            None => true,
            Some((at, sent_epoch, sent_basic)) => {
                let elapsed = now_ms.saturating_sub(*at);
                Some(*sent_epoch) != epoch
                    || elapsed >= SEALED_STATE_REFRESH_MS
                    || (sent_basic.as_slice() != basic && elapsed >= SEALED_STATE_MIN_INTERVAL_MS)
            }
        }
    });
    if !due {
        return None;
    }
    let (frame, epoch) = crate::sealed_state::seal_state(basic, now_ms)?;
    RELAY.lock(|relay| {
        let mut relay = relay.borrow_mut();
        if relay.generation == conn.generation {
            relay.sealed = SealedPublished {
                last: Some((now_ms, epoch, basic.to_vec())),
                cleared: false,
            };
        }
    });
    Some(RelayFrame {
        topic,
        frame,
        retain: true,
    })
}

/// The number of sessions the relay sends state to (each client's newest). For tests and
/// logs.
pub fn relay_session_count() -> usize {
    RELAY.lock(|relay| relay.borrow().sessions.len())
}

/// Ends the broker session and forgets everything. For tests only.
pub fn reset_relay_for_tests() {
    end_current();
    RELAY_WAKE.reset();
}
