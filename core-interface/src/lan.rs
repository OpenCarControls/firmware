//! LAN direct (docs/lan.md in the contracts): the app connects to the device over TCP on
//! the local network and runs the secure channel (`secure_channel.rs`) on that connection.
//!
//! The board owns the sockets and stays dumb, like for BLE: it asks for a connection slot
//! with [`lan_accept`], strips the 2-byte length prefix and hands each frame to
//! [`lan_receive_frame`], writes back what that returns and what [`lan_next_frame`] (or
//! [`lan_try_next_frame`]) gives it, and closes the socket when [`lan_should_close`] says
//! so or the peer leaves ([`lan_close`]). All the crypto, and what each session is sent,
//! is here:
//! - command responses for a session, queued per connection (never waited on);
//! - the basic vehicle state only, like the relay (the newest one, overwritten while unsent): the
//!   LAN is the remote tier, being on the network is no proof of being at the car;
//! - a system state with the session's client's command availability and the device's
//!   LAN address, when the session starts, when either changes, and every
//!   [`LAN_SYSTEM_STATE_REPEAT_MS`] (the app's receive timeout relies on it).
//!
//! It also answers the UDP discovery probe ([`lan_discovery_reply`]) and keeps the address
//! the board reports ([`set_lan_address`]) for `SystemState.lan_address`.

use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use portable_atomic::{AtomicU32, Ordering};

use crate::proto;
use crate::secure_channel::{ChannelLink, FRAME_HANDSHAKE_RESPONSE, SessionHandle};

include!(concat!(env!("OUT_DIR"), "/lan.rs"));

/// The LAN connections this build serves at once: the contract's
/// [`LAN_MAX_CLIENTS`], or one with the `lan-one-client` feature, which boards short
/// on RAM (the ESP32-C3) enable to leave heap for a TLS broker.
pub const LAN_CLIENTS: usize = if cfg!(feature = "lan-one-client") {
    1
} else {
    LAN_MAX_CLIENTS
};

/// Length of a discovery probe: magic, version, device key ID.
pub const LAN_PROBE_BYTES: usize = 5 + crate::secure_channel::DEVICE_KEY_ID_BYTES;
/// Length of a discovery reply: magic, version, device key ID, TCP port.
pub const LAN_REPLY_BYTES: usize = LAN_PROBE_BYTES + 2;

/// A LAN connection slot given to the board by [`lan_accept`]. Stale once the slot is
/// closed or given to another connection, even if the board still holds it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LanConnection {
    pub slot: usize,
    generation: u32,
}

impl LanConnection {
    /// The secure channel link of this connection.
    pub fn link(self) -> ChannelLink {
        ChannelLink::lan(self.slot)
    }
}

#[derive(Clone, Default)]
struct Slot {
    /// 0 while the slot is free.
    generation: u32,
    opened_ms: u64,
    /// The newest vehicle state hasn't been sent yet.
    state_due: bool,
    /// The system state (availability, address) has to be sent even if unchanged.
    system_due: bool,
    /// The availability may have changed: compare it with the last one sent.
    availability_check: bool,
    /// What the last system state carried, the session it went to and when.
    last_system: Option<(SessionHandle, proto::SystemState, u64)>,
}

static SLOTS: Mutex<CriticalSectionRawMutex, RefCell<[Slot; LAN_CLIENTS]>> =
    Mutex::new(RefCell::new(
        [const {
            Slot {
                generation: 0,
                opened_ms: 0,
                state_due: false,
                system_due: false,
                availability_check: false,
                last_system: None,
            }
        }; LAN_CLIENTS],
    ));

static NEXT_GENERATION: AtomicU32 = AtomicU32::new(1);

/// Command responses for each connection's sessions, for [`lan_next_frame`] to seal.
static LAN_TX: [Channel<CriticalSectionRawMutex, (SessionHandle, proto::DeviceToApp), 4>;
    LAN_CLIENTS] = [const { Channel::new() }; LAN_CLIENTS];

/// Wakes a connection's [`lan_next_frame`]: something may be ready to send.
static LAN_WAKE: [Signal<CriticalSectionRawMutex, ()>; LAN_CLIENTS] =
    [const { Signal::new() }; LAN_CLIENTS];

static LAN_ADDRESS: Mutex<CriticalSectionRawMutex, RefCell<Option<String>>> =
    Mutex::new(RefCell::new(None));

fn is_current(conn: LanConnection) -> bool {
    conn.slot < LAN_CLIENTS
        && SLOTS.lock(|slots| slots.borrow()[conn.slot].generation == conn.generation)
}

/// Whether `conn` still holds its slot: `false` once it was closed or taken back for a new
/// connection. For the board's logs; [`lan_should_close`] is what decides.
pub fn lan_is_open(conn: LanConnection) -> bool {
    is_current(conn)
}

/// Ends whatever the slot held: its sessions, its queue, and the board's handle to it.
fn free_slot(slot: usize) {
    SLOTS.lock(|slots| slots.borrow_mut()[slot] = Slot::default());
    crate::secure_channel::close_link(ChannelLink::lan(slot));
    while LAN_TX[slot].try_receive().is_ok() {}
    LAN_WAKE[slot].signal(());
}

/// A slot for a new TCP connection at `now_ms`: a free one, else one whose connection has
/// no open session yet (that connection is closed: its [`LanConnection`] goes stale). `None`
/// when every connection has a session: refuse the new one, so nobody on the LAN can push
/// a connected phone off.
pub fn lan_accept(now_ms: u64) -> Option<LanConnection> {
    let free = SLOTS.lock(|slots| slots.borrow().iter().position(|s| s.generation == 0));
    let slot = match free {
        Some(slot) => slot,
        None => {
            let slot = (0..LAN_CLIENTS).find(|&slot| {
                !crate::secure_channel::has_open_session(ChannelLink::lan(slot), now_ms)
            })?;
            free_slot(slot);
            slot
        }
    };
    let generation = NEXT_GENERATION.fetch_add(1, Ordering::Relaxed).max(1);
    SLOTS.lock(|slots| {
        slots.borrow_mut()[slot] = Slot {
            generation,
            opened_ms: now_ms,
            ..Slot::default()
        }
    });
    Some(LanConnection { slot, generation })
}

/// The board closed the connection (the peer left, or [`lan_should_close`]): ends its
/// sessions and frees the slot. Nothing happens if the handle is already stale.
pub fn lan_close(conn: LanConnection) {
    if is_current(conn) {
        free_slot(conn.slot);
    }
}

/// Whether the board should close the connection at `now_ms`: its slot was taken back,
/// it hasn't completed a handshake within [`crate::HANDSHAKE_TIMEOUT_MS`], or its sessions
/// all ended (idle, expired, revoked).
pub fn lan_should_close(conn: LanConnection, now_ms: u64) -> bool {
    let Some(opened_ms) = SLOTS.lock(|slots| {
        let slots = slots.borrow();
        (slots[conn.slot].generation == conn.generation).then_some(slots[conn.slot].opened_ms)
    }) else {
        return true;
    };
    now_ms.saturating_sub(opened_ms) >= crate::secure_channel::HANDSHAKE_TIMEOUT_MS
        && !crate::secure_channel::has_open_session(conn.link(), now_ms)
}

/// Whether a frame with this length prefix is acceptable; anything else closes the
/// connection (docs/lan.md).
pub fn lan_frame_length_ok(length: usize) -> bool {
    (1..=crate::secure_channel::MAX_FRAME_BYTES).contains(&length)
}

/// Hands one frame received on `conn` (without its length prefix) to the secure channel
/// and the dispatcher. Returns the frame to send back, if any. A new session is sent the
/// system state and the latest vehicle state next.
pub async fn lan_receive_frame(conn: LanConnection, frame: &[u8]) -> Option<Vec<u8>> {
    if !is_current(conn) {
        return None;
    }
    let reply = crate::secure_channel::process_secure_frame(conn.link(), frame).await?;
    if reply.first() == Some(&FRAME_HANDSHAKE_RESPONSE) {
        SLOTS.lock(|slots| {
            let slot = &mut slots.borrow_mut()[conn.slot];
            slot.system_due = true;
            slot.state_due = true;
        });
        LAN_WAKE[conn.slot].signal(());
    }
    Some(reply)
}

/// Queues a message for `session` on LAN connection `slot`, from the router.
pub(crate) fn try_queue(slot: usize, session: SessionHandle, msg: proto::DeviceToApp) -> bool {
    let Some(channel) = LAN_TX.get(slot) else {
        return false;
    };
    let queued = channel.try_send((session, msg)).is_ok();
    if queued {
        LAN_WAKE[slot].signal(());
    }
    queued
}

/// Marks every open connection, and wakes it.
fn for_each_open(mut mark: impl FnMut(&mut Slot)) {
    let open = SLOTS.lock(|slots| {
        let mut open = [false; LAN_CLIENTS];
        for (i, slot) in slots.borrow_mut().iter_mut().enumerate() {
            if slot.generation != 0 {
                mark(slot);
                open[i] = true;
            }
        }
        open
    });
    for (i, open) in open.into_iter().enumerate() {
        if open {
            LAN_WAKE[i].signal(());
        }
    }
}

/// A new vehicle state was published (`routing.rs`).
pub(crate) fn notify_state() {
    for_each_open(|slot| slot.state_due = true);
}

/// The command availability may have changed, or is due again (`availability.rs`).
pub(crate) fn notify_availability() {
    for_each_open(|slot| slot.availability_check = true);
}

/// Sets the address the device accepts LAN connections on (`ip:port`), or `None` while it
/// has none (no listener, no IP). Reported in `SystemState.lan_address` over BLE and to
/// every session whenever it changes.
pub fn set_lan_address(address: Option<&str>) {
    let changed = LAN_ADDRESS.lock(|current| {
        let mut current = current.borrow_mut();
        if current.as_deref() == address {
            return false;
        }
        *current = address.map(String::from);
        true
    });
    if changed {
        crate::can_access::resend_can_access_state();
        for_each_open(|slot| slot.system_due = true);
        crate::relay::notify_system();
    }
}

/// The system state changed for every session (the state key's epoch): send it again.
pub(crate) fn notify_system() {
    for_each_open(|slot| slot.system_due = true);
}

/// The device's LAN address, as the board reported it.
pub fn lan_address() -> Option<String> {
    LAN_ADDRESS.lock(|current| current.borrow().clone())
}

/// The system state for a session of `client_id` at `now_ms`, `None` while there is
/// nothing to say (no availability report and no address).
fn system_state_for(client_id: &[u8], now_ms: u64) -> Option<proto::SystemState> {
    let state = proto::SystemState {
        command_availability: crate::availability::client_command_availability_at(
            client_id, now_ms,
        ),
        lan_address: lan_address(),
        state_key_epoch: crate::sealed_state::state_key_epoch(),
        ..Default::default()
    };
    (state.command_availability.is_some()
        || state.lan_address.is_some()
        || state.state_key_epoch.is_some())
    .then_some(state)
}

/// `msg` without its advanced state: the LAN gets the basic state only, like the relay.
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

/// The system state frame for `session` on `conn`, if one is due: when the session is
/// new or something asked for it, when it changed, and every
/// [`LAN_SYSTEM_STATE_REPEAT_MS`] while it doesn't.
fn next_system_frame(
    conn: LanConnection,
    session: SessionHandle,
    client_id: &[u8],
    now_ms: u64,
) -> Option<Vec<u8>> {
    let (forced, check, last) = SLOTS.lock(|slots| {
        let slot = &mut slots.borrow_mut()[conn.slot];
        let forced = core::mem::take(&mut slot.system_due);
        let check = core::mem::take(&mut slot.availability_check);
        (forced, check, slot.last_system.clone())
    });
    let (sent_to, sent, sent_at) = match &last {
        Some((sent_to, sent, sent_at)) => (Some(*sent_to), Some(sent), *sent_at),
        None => (None, None, 0),
    };
    let repeat =
        sent_to != Some(session) || now_ms.saturating_sub(sent_at) >= LAN_SYSTEM_STATE_REPEAT_MS;
    if !(forced || check || repeat) {
        return None;
    }
    let state = system_state_for(client_id, now_ms)?;
    if !(forced || repeat) && sent == Some(&state) {
        return None;
    }
    let (_, frame) =
        crate::secure_channel::seal(session, &system_update(now_ms, state.clone()), now_ms)?;
    SLOTS.lock(|slots| {
        let slot = &mut slots.borrow_mut()[conn.slot];
        if slot.generation == conn.generation {
            slot.last_system = Some((session, state, now_ms));
        }
    });
    Some(frame)
}

/// The next frame to send on `conn` at `now_ms`, without waiting: a command response
/// first, then the system state when due, then the newest vehicle state. `None` when there
/// is nothing to send (or the connection is stale).
pub fn lan_try_next_frame(conn: LanConnection, now_ms: u64) -> Option<Vec<u8>> {
    if !is_current(conn) {
        return None;
    }
    while let Ok((session, msg)) = LAN_TX[conn.slot].try_receive() {
        if let Some((_, frame)) = crate::secure_channel::seal(session, &msg, now_ms) {
            return Some(frame);
        }
    }
    let (session, client_id) = crate::secure_channel::newest_session(conn.link(), now_ms)?;

    if let Some(frame) = next_system_frame(conn, session, &client_id, now_ms) {
        return Some(frame);
    }

    let state_due =
        SLOTS.lock(|slots| core::mem::take(&mut slots.borrow_mut()[conn.slot].state_due));
    if state_due {
        let msg = basic_only(crate::routing::latest_ble_state()?);
        return crate::secure_channel::seal(session, &msg, now_ms).map(|(_, frame)| frame);
    }
    None
}

/// The next frame to send on `conn`, waiting until there is one. `None` once the
/// connection is stale: the board closes it.
pub async fn lan_next_frame(conn: LanConnection) -> Option<Vec<u8>> {
    loop {
        if !is_current(conn) {
            return None;
        }
        if let Some(frame) = lan_try_next_frame(conn, Instant::now().as_millis()) {
            return Some(frame);
        }
        // The timer catches what nothing signals: the availability's repeat, expiry.
        let _ = embassy_futures::select::select(
            LAN_WAKE[conn.slot].wait(),
            Timer::after(Duration::from_secs(1)),
        )
        .await;
    }
}

// ── UDP discovery ─────────────────────────────────────────────────────────────

/// The second (uptime / 1000) of the replies counted, and how many.
static REPLIES: Mutex<CriticalSectionRawMutex, RefCell<(u64, u32)>> =
    Mutex::new(RefCell::new((0, 0)));

fn device_key_id_bytes() -> Option<[u8; crate::secure_channel::DEVICE_KEY_ID_BYTES]> {
    let key_id = crate::identity::device_identity()?.key_id;
    let hex = key_id.as_bytes();
    let mut out = [0u8; crate::secure_channel::DEVICE_KEY_ID_BYTES];
    if hex.len() != out.len() * 2 {
        return None;
    }
    for (i, byte) in out.iter_mut().enumerate() {
        let digit = |c: u8| (c as char).to_digit(16);
        *byte = ((digit(hex[2 * i])? << 4) | digit(hex[2 * i + 1])?) as u8;
    }
    Some(out)
}

/// The reply to a UDP discovery probe received at `now_ms`, for a device listening on
/// `tcp_port`, or `None` to stay silent: a malformed probe, one for another device, no
/// identity yet, or more than [`LAN_MAX_REPLIES_PER_SECOND`] replies this second.
pub fn lan_discovery_reply(
    probe: &[u8],
    tcp_port: u16,
    now_ms: u64,
) -> Option<[u8; LAN_REPLY_BYTES]> {
    if probe.len() != LAN_PROBE_BYTES
        || &probe[..4] != LAN_PROBE_MAGIC
        || probe[4] != LAN_PROTOCOL_VERSION
    {
        return None;
    }
    let key_id = device_key_id_bytes()?;
    let wanted = &probe[5..];
    if wanted.iter().any(|&b| b != 0) && wanted != key_id {
        return None;
    }
    let allowed = REPLIES.lock(|replies| {
        let mut replies = replies.borrow_mut();
        let second = now_ms / 1_000;
        if replies.0 != second {
            *replies = (second, 0);
        }
        if replies.1 >= LAN_MAX_REPLIES_PER_SECOND {
            return false;
        }
        replies.1 += 1;
        true
    });
    if !allowed {
        return None;
    }
    let mut reply = [0u8; LAN_REPLY_BYTES];
    reply[..4].copy_from_slice(LAN_REPLY_MAGIC);
    reply[4] = LAN_PROTOCOL_VERSION;
    reply[5..LAN_PROBE_BYTES].copy_from_slice(&key_id);
    reply[LAN_PROBE_BYTES..].copy_from_slice(&tcp_port.to_be_bytes());
    Some(reply)
}

/// The mDNS TXT records the device announces (docs/lan.md): its key ID and the protocol
/// version. `None` while the device has no identity (it isn't reachable over the channel).
pub fn lan_mdns_txt() -> Option<[(&'static str, String); 2]> {
    let key_id = crate::identity::device_identity()?.key_id;
    Some([
        (LAN_MDNS_TXT_DEVICE_ID, key_id),
        (
            LAN_MDNS_TXT_VERSION,
            alloc::format!("{LAN_PROTOCOL_VERSION}"),
        ),
    ])
}

/// The mDNS instance label every board announces for a device named `name` (its BLE name):
/// the name and the key ID's first four characters, so two devices with the same name stay
/// apart, with dots made dashes and cut to one DNS label (63 bytes). `None` without an
/// identity.
pub fn lan_mdns_instance_name(name: &str) -> Option<String> {
    let key_id = crate::identity::device_identity()?.key_id;
    let short_id: String = key_id.chars().take(4).collect();
    let mut label: String = alloc::format!("{name}-{short_id}")
        .chars()
        .map(|c| if c == '.' { '-' } else { c })
        .collect();
    while label.len() > 63 {
        label.pop();
    }
    Some(label)
}

/// Frees every slot, forgets the address and the discovery rate. For tests only.
pub fn reset_lan_for_tests() {
    for slot in 0..LAN_CLIENTS {
        free_slot(slot);
        LAN_WAKE[slot].reset();
    }
    LAN_ADDRESS.lock(|current| *current.borrow_mut() = None);
    REPLIES.lock(|replies| *replies.borrow_mut() = (0, 0));
}
