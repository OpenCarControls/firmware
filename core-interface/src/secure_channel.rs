//! The device side of the secure channel (docs/secure-channel.md in the contracts): the
//! end-to-end encrypted, mutually authenticated link between an enrolled client and the
//! device, independent of the transport that carries its frames.
//!
//! Transports stay dumb: they hand every frame they receive to [`process_secure_frame`]
//! (or [`on_frame`] and the dispatcher) with the [`ChannelLink`] it came on, send back the
//! reply it returns on that link, and report a closed link with [`close_link`]. Messages for
//! a session go to its LAN connection's queue (`lan.rs`, which seals them), or to
//! [`SECURE_TX_CHANNEL`] for the relay to seal with [`seal`] and send. All the crypto is
//! here. Handshake inits are rate-limited ([`MAX_HANDSHAKE_INITS_PER_SECOND`]) before any
//! X25519 work.
//!
//! A session is keyed by its session ID and its link. It is RAM-only, ends after
//! [`SESSION_IDLE_TIMEOUT_MS`] idle, [`MAX_SESSION_MS`] or [`MAX_SESSION_MESSAGES`] frames,
//! when its link closes, and when its client's key leaves the registry (`client_keys.rs`).
//! Each message a session carries is stamped with its client's ID as `source_device_id`,
//! so the dispatcher applies the same rules as to that phone over BLE.

use alloc::vec::Vec;
use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use prost::Message as _;
use x25519_dalek::StaticSecret;

use crate::noise::{self, CipherState, TAG_LEN};
use crate::proto;

include!(concat!(env!("OUT_DIR"), "/secure_channel.rs"));

/// Frame types (byte 0).
pub const FRAME_HANDSHAKE_INIT: u8 = 1;
pub const FRAME_HANDSHAKE_RESPONSE: u8 = 2;
pub const FRAME_TRANSPORT: u8 = 3;
pub const FRAME_UNKNOWN_SESSION: u8 = 5;
/// Frame type and session ID.
pub const FRAME_HEADER_BYTES: usize = 5;
/// Header of a transport frame: type, session ID and counter.
pub const TRANSPORT_HEADER_BYTES: usize = FRAME_HEADER_BYTES + 8;
/// Largest frame on the wire.
pub const MAX_FRAME_BYTES: usize = TRANSPORT_HEADER_BYTES + MAX_PLAINTEXT_BYTES + TAG_LEN;
/// Handshake inits whose ephemeral key the device remembers, to refuse a replay.
const RECENT_EPHEMERALS: usize = 16;

/// The transport carrying a [`ChannelLink`]'s frames, which decides where messages for
/// its sessions go.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkKind {
    /// A TCP connection on the LAN (`lan.rs`): `connection` is its slot, below
    /// [`crate::LAN_MAX_CLIENTS`]. Its messages go to that slot's queue.
    Lan,
    /// The MQTT relay: its messages go to [`SECURE_TX_CHANNEL`].
    Relay,
}

/// A transport connection carrying frames: a TCP connection on the LAN, the session with
/// the broker for the relay. The transport picks the number and reports it closed with
/// [`close_link`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChannelLink {
    pub kind: LinkKind,
    pub connection: u32,
}

impl ChannelLink {
    /// The LAN connection in `slot`.
    pub const fn lan(slot: usize) -> Self {
        Self {
            kind: LinkKind::Lan,
            connection: slot as u32,
        }
    }

    /// A connection of the relay.
    pub const fn relay(connection: u32) -> Self {
        Self {
            kind: LinkKind::Relay,
            connection,
        }
    }
}

/// An open session, as routing knows it (`Transport::Secure`). Stale once the session
/// ends, even if its slot is reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SessionHandle {
    slot: u8,
    generation: u32,
}

/// Messages for a relay session (command responses, for now), for the relay to [`seal`]
/// and send. LAN sessions have a queue per connection instead (`lan.rs`). Never waited on:
/// a message for a session whose transport doesn't drain it in time is dropped, like on a
/// link that is down.
pub static SECURE_TX_CHANNEL: Channel<
    CriticalSectionRawMutex,
    (SessionHandle, proto::DeviceToApp),
    4,
> = Channel::new();

/// The receive side's replay window (as WireGuard's): the highest counter seen and a
/// bitmap of the [`REPLAY_WINDOW`] counters behind it.
#[derive(Default)]
struct ReplayWindow {
    highest: Option<u64>,
    bitmap: u64,
}

impl ReplayWindow {
    fn check(&self, counter: u64) -> bool {
        match self.highest {
            None => true,
            Some(highest) if counter > highest => true,
            Some(highest) => {
                let behind = highest - counter;
                behind < REPLAY_WINDOW && self.bitmap & (1 << behind) == 0
            }
        }
    }

    /// Records `counter`, which [`Self::check`] accepted and which decrypted.
    fn accept(&mut self, counter: u64) {
        match self.highest {
            Some(highest) if counter <= highest => self.bitmap |= 1 << (highest - counter),
            Some(highest) => {
                let shift = counter - highest;
                self.bitmap = if shift >= 64 { 0 } else { self.bitmap << shift };
                self.bitmap |= 1;
                self.highest = Some(counter);
            }
            None => {
                self.bitmap = 1;
                self.highest = Some(counter);
            }
        }
    }
}

struct Session {
    generation: u32,
    link: ChannelLink,
    session_id: [u8; 4],
    client_id: Vec<u8>,
    client_static: [u8; 32],
    receive: CipherState,
    send: CipherState,
    send_counter: u64,
    received: u64,
    window: ReplayWindow,
    created_ms: u64,
    last_active_ms: u64,
}

impl Session {
    fn expired(&self, now_ms: u64) -> bool {
        now_ms.saturating_sub(self.last_active_ms) >= SESSION_IDLE_TIMEOUT_MS
            || now_ms.saturating_sub(self.created_ms) >= MAX_SESSION_MS
            || self.received >= MAX_SESSION_MESSAGES
            || self.send_counter >= MAX_SESSION_MESSAGES
    }

    /// The client's key is still enrolled for the same client.
    fn key_still_enrolled(&self) -> bool {
        crate::client_keys::client_for_key(&self.client_static)
            .is_some_and(|(id, _)| id == self.client_id)
    }
}

struct Sessions {
    slots: [Option<Session>; MAX_SESSIONS],
    next_generation: u32,
    recent_ephemerals: [[u8; 32]; RECENT_EPHEMERALS],
    next_ephemeral: usize,
    /// The second (uptime / 1000) of the handshake inits counted in `inits_this_second`.
    inits_second: u64,
    inits_this_second: u32,
}

static SESSIONS: Mutex<CriticalSectionRawMutex, RefCell<Sessions>> =
    Mutex::new(RefCell::new(Sessions {
        slots: [const { None }; MAX_SESSIONS],
        next_generation: 1,
        recent_ephemerals: [[0; 32]; RECENT_EPHEMERALS],
        next_ephemeral: 0,
        inits_second: 0,
        inits_this_second: 0,
    }));

impl Sessions {
    fn find(&self, link: ChannelLink, session_id: &[u8; 4]) -> Option<usize> {
        self.slots.iter().position(|s| {
            s.as_ref()
                .is_some_and(|s| s.link == link && &s.session_id == session_id)
        })
    }

    fn get(&mut self, handle: SessionHandle) -> Option<&mut Session> {
        self.slots
            .get_mut(handle.slot as usize)?
            .as_mut()
            .filter(|s| s.generation == handle.generation)
    }

    /// Drops the sessions that expired or whose key left the registry.
    fn prune(&mut self, now_ms: u64) {
        for slot in self.slots.iter_mut() {
            if slot
                .as_ref()
                .is_some_and(|s| s.expired(now_ms) || !s.key_still_enrolled())
            {
                *slot = None;
            }
        }
    }

    /// The slot for a new session of `client_id` on `link` with `session_id`: the same
    /// session ID on that link, else a free slot, else the client's session idle the
    /// longest if it is at its limit, else the device's session idle the longest.
    fn slot_for(&self, link: ChannelLink, session_id: &[u8; 4], client_id: &[u8]) -> usize {
        if let Some(i) = self.find(link, session_id) {
            return i;
        }
        let idlest = |only_client: bool| {
            self.slots
                .iter()
                .enumerate()
                .filter_map(|(i, s)| s.as_ref().map(|s| (i, s)))
                .filter(|(_, s)| !only_client || s.client_id == client_id)
                .min_by_key(|(_, s)| s.last_active_ms)
                .map(|(i, _)| i)
        };
        let client_sessions = self
            .slots
            .iter()
            .flatten()
            .filter(|s| s.client_id == client_id)
            .count();
        if client_sessions >= MAX_SESSIONS_PER_CLIENT {
            return idlest(true).unwrap_or(0);
        }
        self.slots
            .iter()
            .position(Option::is_none)
            .or_else(|| idlest(false))
            .unwrap_or(0)
    }
}

/// What a received frame leads to.
#[derive(Debug, PartialEq)]
pub enum FrameOutcome {
    /// Nothing to answer: a malformed, replayed or unauthenticated frame, an unknown key,
    /// or a keepalive.
    Drop,
    /// Send these bytes back on the link: the handshake response, or an unknown session
    /// frame.
    Reply(Vec<u8>),
    /// A message from an authenticated client, stamped with its ID as `source_device_id`,
    /// for the dispatcher ([`crate::handle_secure_message`]).
    Message(SessionHandle, proto::AppToDevice),
}

/// The prologue for this device: the label, a 0x00 byte and the device key ID.
fn prologue(key_id: &str) -> Vec<u8> {
    let mut out = Vec::with_capacity(PROLOGUE_LABEL.len() + 1 + key_id.len());
    out.extend_from_slice(PROLOGUE_LABEL);
    out.push(0);
    out.extend_from_slice(key_id.as_bytes());
    out
}

fn unknown_session_frame(session_id: &[u8; 4]) -> Vec<u8> {
    let mut out = Vec::with_capacity(FRAME_HEADER_BYTES);
    out.push(FRAME_UNKNOWN_SESSION);
    out.extend_from_slice(session_id);
    out
}

/// Handles one frame received on `link` at `now_ms`.
pub fn on_frame(link: ChannelLink, frame: &[u8], now_ms: u64) -> FrameOutcome {
    on_frame_from(link, frame, now_ms, None)
}

/// Handles one frame received on `link` at `now_ms`, from a transport that names its
/// sender: the MQTT relay, whose topic carries the client's key ID. A handshake init whose
/// client key doesn't have `client_key_id` is dropped, like one for an unknown key.
pub fn on_frame_from(
    link: ChannelLink,
    frame: &[u8],
    now_ms: u64,
    client_key_id: Option<&str>,
) -> FrameOutcome {
    if frame.len() < FRAME_HEADER_BYTES || frame.len() > MAX_FRAME_BYTES {
        return FrameOutcome::Drop;
    }
    let session_id: [u8; 4] = frame[1..FRAME_HEADER_BYTES].try_into().unwrap_or_default();
    match frame[0] {
        FRAME_HANDSHAKE_INIT => on_handshake_init(
            link,
            session_id,
            &frame[FRAME_HEADER_BYTES..],
            now_ms,
            client_key_id,
        ),
        FRAME_TRANSPORT => on_transport(link, session_id, frame, now_ms),
        _ => FrameOutcome::Drop,
    }
}

fn on_handshake_init(
    link: ChannelLink,
    session_id: [u8; 4],
    message1: &[u8],
    now_ms: u64,
    client_key_id: Option<&str>,
) -> FrameOutcome {
    // Before any X25519 work: anyone who can reach a transport can send inits.
    if !take_handshake_budget(now_ms) {
        return FrameOutcome::Drop;
    }
    let Some(ephemeral) = fresh_ephemeral() else {
        return FrameOutcome::Drop;
    };
    on_handshake_init_with(link, session_id, message1, now_ms, ephemeral, client_key_id)
}

/// Counts a handshake init against [`MAX_HANDSHAKE_INITS_PER_SECOND`]: whether it may be
/// processed. Over the limit it is dropped unanswered, like one for an unknown key.
fn take_handshake_budget(now_ms: u64) -> bool {
    let second = now_ms / 1_000;
    SESSIONS.lock(|sessions| {
        let mut sessions = sessions.borrow_mut();
        if sessions.inits_second != second {
            sessions.inits_second = second;
            sessions.inits_this_second = 0;
        }
        if sessions.inits_this_second >= MAX_HANDSHAKE_INITS_PER_SECOND {
            return false;
        }
        sessions.inits_this_second += 1;
        true
    })
}

/// A new ephemeral key from the board's random source.
fn fresh_ephemeral() -> Option<StaticSecret> {
    let fill = crate::validation::random_source()?;
    let mut bytes = [0u8; 32];
    fill(&mut bytes);
    let secret = StaticSecret::from(bytes);
    zeroize::Zeroize::zeroize(&mut bytes);
    Some(secret)
}

fn on_handshake_init_with(
    link: ChannelLink,
    session_id: [u8; 4],
    message1: &[u8],
    now_ms: u64,
    device_ephemeral: StaticSecret,
    client_key_id: Option<&str>,
) -> FrameOutcome {
    let (Some(device_static), Some(identity)) = (
        crate::identity::device_static_secret(),
        crate::identity::device_identity(),
    ) else {
        return FrameOutcome::Drop;
    };
    let mut client = None;
    let result = noise::respond(
        &prologue(&identity.key_id),
        &device_static,
        &device_ephemeral,
        message1,
        |client_static| {
            // The relay's topic named a client: it must be this key's.
            if client_key_id.is_some_and(|id| crate::identity::device_key_id(client_static) != id) {
                return false;
            }
            client = crate::client_keys::client_for_key(client_static);
            // Only phones for now; hubs can't enroll yet.
            client
                .as_ref()
                .is_some_and(|(_, kind)| *kind == proto::ClientKind::Phone)
        },
    );
    // An unknown key, or a handshake that failed: no answer, so it doesn't reveal which
    // keys are enrolled.
    let (Ok(result), Some((client_id, _))) = (result, client) else {
        return FrameOutcome::Drop;
    };
    SESSIONS.lock(|sessions| {
        let mut sessions = sessions.borrow_mut();
        if sessions
            .recent_ephemerals
            .iter()
            .any(|e| e == &result.client_ephemeral)
        {
            return FrameOutcome::Drop;
        }
        let i = sessions.next_ephemeral;
        sessions.recent_ephemerals[i] = result.client_ephemeral;
        sessions.next_ephemeral = (i + 1) % RECENT_EPHEMERALS;

        sessions.prune(now_ms);
        let slot = sessions.slot_for(link, &session_id, &client_id);
        let generation = sessions.next_generation;
        sessions.next_generation = generation.wrapping_add(1).max(1);
        sessions.slots[slot] = Some(Session {
            generation,
            link,
            session_id,
            client_id,
            client_static: result.client_static,
            receive: result.receive,
            send: result.send,
            send_counter: 0,
            received: 0,
            window: ReplayWindow::default(),
            created_ms: now_ms,
            last_active_ms: now_ms,
        });
        let mut reply = Vec::with_capacity(FRAME_HEADER_BYTES + result.message2.len());
        reply.push(FRAME_HANDSHAKE_RESPONSE);
        reply.extend_from_slice(&session_id);
        reply.extend_from_slice(&result.message2);
        FrameOutcome::Reply(reply)
    })
}

fn on_transport(link: ChannelLink, session_id: [u8; 4], frame: &[u8], now_ms: u64) -> FrameOutcome {
    if frame.len() < TRANSPORT_HEADER_BYTES + TAG_LEN {
        return FrameOutcome::Drop;
    }
    let counter = u64::from_be_bytes(
        frame[FRAME_HEADER_BYTES..TRANSPORT_HEADER_BYTES]
            .try_into()
            .unwrap_or_default(),
    );
    let opened = SESSIONS.lock(|sessions| {
        let mut sessions = sessions.borrow_mut();
        sessions.prune(now_ms);
        let Some(slot) = sessions.find(link, &session_id) else {
            return Err(FrameOutcome::Reply(unknown_session_frame(&session_id)));
        };
        let session = sessions.slots[slot].as_mut().ok_or(FrameOutcome::Drop)?;
        if !session.window.check(counter) {
            return Err(FrameOutcome::Drop);
        }
        let plaintext = session
            .receive
            .decrypt_into_vec(counter, &frame[TRANSPORT_HEADER_BYTES..])
            .map_err(|_| FrameOutcome::Drop)?;
        session.window.accept(counter);
        session.received += 1;
        session.last_active_ms = now_ms;
        let handle = SessionHandle {
            slot: slot as u8,
            generation: session.generation,
        };
        Ok((handle, session.client_id.clone(), plaintext))
    });
    let (handle, client_id, plaintext) = match opened {
        Ok(opened) => opened,
        Err(outcome) => return outcome,
    };
    // An empty plaintext is a keepalive.
    if plaintext.is_empty() {
        return FrameOutcome::Drop;
    }
    match proto::AppToDevice::decode(plaintext.as_slice()) {
        Ok(mut message) => {
            // The client's authenticated identity, never what it put there.
            message.source_device_id = client_id;
            FrameOutcome::Message(handle, message)
        }
        Err(_) => FrameOutcome::Drop,
    }
}

/// Seals `message` for `session`: the transport frame and the link to send it on. `None`
/// if the session ended (or its key left the registry), or the message is too large.
pub fn seal(
    session: SessionHandle,
    message: &proto::DeviceToApp,
    now_ms: u64,
) -> Option<(ChannelLink, Vec<u8>)> {
    let len = message.encoded_len();
    if len > MAX_PLAINTEXT_BYTES {
        return None;
    }
    // One buffer for the whole frame, encrypted in place: the ESP's heap is small.
    let mut frame = Vec::with_capacity(TRANSPORT_HEADER_BYTES + len + TAG_LEN);
    frame.resize(TRANSPORT_HEADER_BYTES, 0);
    message.encode(&mut frame).ok()?;
    SESSIONS.lock(|sessions| {
        let mut sessions = sessions.borrow_mut();
        sessions.prune(now_ms);
        let s = sessions.get(session)?;
        let counter = s.send_counter;
        s.send_counter += 1;
        frame[0] = FRAME_TRANSPORT;
        frame[1..FRAME_HEADER_BYTES].copy_from_slice(&s.session_id);
        frame[FRAME_HEADER_BYTES..TRANSPORT_HEADER_BYTES].copy_from_slice(&counter.to_be_bytes());
        let tag = s
            .send
            .encrypt_in_place(counter, &mut frame[TRANSPORT_HEADER_BYTES..]);
        frame.extend_from_slice(&tag);
        Some((s.link, frame))
    })
}

/// Ends every session carried by `link`: the transport connection closed.
pub fn close_link(link: ChannelLink) {
    SESSIONS.lock(|sessions| {
        for slot in sessions.borrow_mut().slots.iter_mut() {
            if slot.as_ref().is_some_and(|s| s.link == link) {
                *slot = None;
            }
        }
    });
}

/// Ends the sessions that expired, or whose client's key was removed. Frames and [`seal`]
/// do it too; a transport may call it on a timer to free the memory sooner.
pub fn expire_secure_sessions(now_ms: u64) {
    SESSIONS.lock(|sessions| sessions.borrow_mut().prune(now_ms));
}

/// Whether `link` carries a session that is still open.
pub fn has_open_session(link: ChannelLink, now_ms: u64) -> bool {
    newest_session(link, now_ms).is_some()
}

/// The open session on `link` made last, and its client's ID: where a transport sends
/// what isn't an answer (state updates). A client that handshakes again on the same link
/// moves to its new session, and the old one idles out.
pub fn newest_session(link: ChannelLink, now_ms: u64) -> Option<(SessionHandle, Vec<u8>)> {
    SESSIONS.lock(|sessions| {
        let sessions = sessions.borrow();
        sessions
            .slots
            .iter()
            .enumerate()
            .filter_map(|(i, s)| s.as_ref().map(|s| (i, s)))
            .filter(|(_, s)| s.link == link && !s.expired(now_ms) && s.key_still_enrolled())
            .max_by_key(|(_, s)| (s.created_ms, s.generation))
            .map(|(i, s)| {
                (
                    SessionHandle {
                        slot: i as u8,
                        generation: s.generation,
                    },
                    s.client_id.clone(),
                )
            })
    })
}

/// The session with `session_id` on `link`, while it is open.
pub fn session_by_id(link: ChannelLink, session_id: &[u8; 4]) -> Option<SessionHandle> {
    let now_ms = embassy_time::Instant::now().as_millis();
    SESSIONS.lock(|sessions| {
        let sessions = sessions.borrow();
        let slot = sessions.find(link, session_id)?;
        let s = sessions.slots[slot].as_ref()?;
        (!s.expired(now_ms) && s.key_still_enrolled()).then_some(SessionHandle {
            slot: slot as u8,
            generation: s.generation,
        })
    })
}

/// When `session` last received a valid transport frame (or was made), while it is open.
pub fn session_last_received_ms(session: SessionHandle) -> Option<u64> {
    SESSIONS.lock(|sessions| sessions.borrow_mut().get(session).map(|s| s.last_active_ms))
}

/// The ID of `session`'s client (a phone's `ble:` ID), while it is open.
pub fn session_client_id(session: SessionHandle) -> Option<Vec<u8>> {
    SESSIONS.lock(|sessions| {
        sessions
            .borrow_mut()
            .get(session)
            .map(|s| s.client_id.clone())
    })
}

/// The key ID of `session`'s client (see [`crate::device_key_id`]), while it is open: it
/// names the client's topic on the relay.
pub fn session_client_key_id(session: SessionHandle) -> Option<alloc::string::String> {
    let client_static =
        SESSIONS.lock(|sessions| sessions.borrow_mut().get(session).map(|s| s.client_static))?;
    Some(crate::identity::device_key_id(&client_static))
}

/// The link carrying `session`, while it is open.
fn session_link(session: SessionHandle) -> Option<ChannelLink> {
    SESSIONS.lock(|sessions| sessions.borrow_mut().get(session).map(|s| s.link))
}

/// Whether `session` is still open, for routing.
pub fn is_session_open(session: SessionHandle) -> bool {
    let now_ms = embassy_time::Instant::now().as_millis();
    SESSIONS.lock(|sessions| {
        sessions
            .borrow_mut()
            .get(session)
            .is_some_and(|s| !s.expired(now_ms) && s.key_still_enrolled())
    })
}

/// The number of open sessions (expired ones included until they are pruned).
pub fn secure_session_count() -> usize {
    SESSIONS.lock(|sessions| sessions.borrow().slots.iter().flatten().count())
}

/// Hands one received frame to the channel and the dispatcher: returns the bytes to send
/// back on `link`, if any. The entry point for transports.
pub async fn process_secure_frame(link: ChannelLink, frame: &[u8]) -> Option<Vec<u8>> {
    process_secure_frame_from(link, frame, None).await
}

/// [`process_secure_frame`] for a transport that names the frame's sender (see
/// [`on_frame_from`]).
pub async fn process_secure_frame_from(
    link: ChannelLink,
    frame: &[u8],
    client_key_id: Option<&str>,
) -> Option<Vec<u8>> {
    let now_ms = embassy_time::Instant::now().as_millis();
    match on_frame_from(link, frame, now_ms, client_key_id) {
        FrameOutcome::Drop => None,
        FrameOutcome::Reply(reply) => Some(reply),
        FrameOutcome::Message(session, message) => {
            crate::dispatch::handle_secure_message(session, message).await;
            None
        }
    }
}

/// Queues `msg` for `session` without waiting: on its LAN connection's queue, or on
/// [`SECURE_TX_CHANNEL`] for the relay. Dropped if the session ended or the queue is full.
pub(crate) fn try_queue(session: SessionHandle, msg: proto::DeviceToApp) -> bool {
    if !is_session_open(session) {
        return false;
    }
    match session_link(session) {
        Some(ChannelLink {
            kind: LinkKind::Lan,
            connection,
        }) => crate::lan::try_queue(connection as usize, session, msg),
        Some(_) => {
            let queued = SECURE_TX_CHANNEL.try_send((session, msg)).is_ok();
            if queued {
                crate::relay::wake();
            }
            queued
        }
        None => false,
    }
}

/// Handles a handshake init with a given device ephemeral key, for the test vectors. For
/// tests only.
#[cfg(any(test, feature = "test-utils"))]
pub fn on_handshake_init_for_tests(
    link: ChannelLink,
    frame: &[u8],
    now_ms: u64,
    device_ephemeral: [u8; 32],
) -> FrameOutcome {
    if frame.len() < FRAME_HEADER_BYTES || frame[0] != FRAME_HANDSHAKE_INIT {
        return FrameOutcome::Drop;
    }
    let session_id: [u8; 4] = frame[1..FRAME_HEADER_BYTES].try_into().unwrap_or_default();
    on_handshake_init_with(
        link,
        session_id,
        &frame[FRAME_HEADER_BYTES..],
        now_ms,
        StaticSecret::from(device_ephemeral),
        None,
    )
}

/// Ends every session and forgets the handshakes seen. For tests only.
pub fn reset_secure_channel_for_tests() {
    SESSIONS.lock(|sessions| {
        let mut sessions = sessions.borrow_mut();
        sessions.slots = [const { None }; MAX_SESSIONS];
        sessions.recent_ephemerals = [[0; 32]; RECENT_EPHEMERALS];
        sessions.next_ephemeral = 0;
        sessions.inits_second = 0;
        sessions.inits_this_second = 0;
    });
    while SECURE_TX_CHANNEL.try_receive().is_ok() {}
}

/// Bytes of RAM one session takes in the table (its client ID is on the heap, ~10 bytes
/// more). For the heap budget.
pub const SESSION_BYTES: usize = core::mem::size_of::<Option<Session>>();
