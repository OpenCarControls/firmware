//! The sealed retained state (docs/sealed-state.md in the contracts): the device's basic
//! state, encrypted with a state key only enrolled clients get, kept as a retained message
//! on the relay's broker so the app can read a last-known state without a session.
//!
//! - **The state key:** 32 random bytes and an epoch. Made when the first client enrolls,
//!   rotated (new key, epoch + 1) whenever a client key is removed or replaced
//!   (`client_keys.rs`), and stored with the client keys, in the same blob the board
//!   already persists. An enrolled client gets it with `GetStateKeyCommand`
//!   (`dispatch.rs`), over BLE or through the secure channel.
//! - **The frame:** `type | epoch (BE) | nonce (24) | XChaCha20-Poly1305 ciphertext`, with
//!   the frame's first 5 bytes and the device key ID as associated data.
//! - **Publishing** is the relay's (`relay.rs`): it decides when, and asks [`seal_state`]
//!   for the frame.

use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;

use chacha20poly1305::aead::{Aead, KeyInit, Payload};
use chacha20poly1305::{XChaCha20Poly1305, XNonce};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use prost::Message as _;
use zeroize::Zeroizing;

use crate::proto;

include!(concat!(env!("OUT_DIR"), "/sealed_state.rs"));

/// Length of the state key.
pub const STATE_KEY_BYTES: usize = 32;
/// Length of the nonce.
pub const SEALED_STATE_NONCE_BYTES: usize = 24;
/// Bytes before the nonce: the frame type and the epoch.
pub const SEALED_STATE_HEADER_BYTES: usize = 5;
/// Length of the AEAD tag.
pub const SEALED_STATE_TAG_BYTES: usize = 16;
/// The shortest frame: header, nonce and tag (an empty plaintext).
pub const SEALED_STATE_MIN_FRAME_BYTES: usize =
    SEALED_STATE_HEADER_BYTES + SEALED_STATE_NONCE_BYTES + SEALED_STATE_TAG_BYTES;

struct StateKey {
    /// 0 until the first key is made; grows by one with each new key.
    epoch: u32,
    /// `None` before the first key, and between a rotation and the next key when there was
    /// no random source.
    key: Option<Zeroizing<[u8; STATE_KEY_BYTES]>>,
}

static STATE_KEY: Mutex<CriticalSectionRawMutex, RefCell<StateKey>> =
    Mutex::new(RefCell::new(StateKey {
        epoch: 0,
        key: None,
    }));

/// The state topic of the device `device_key_id`.
pub fn sealed_state_topic(device_key_id: &str) -> String {
    SEALED_STATE_TOPIC_TEMPLATE.replace("{device_key_id}", device_key_id)
}

/// The epoch changed: the clients that are connected learn it from the system state, and
/// the relay publishes the state under the new key.
fn notify_epoch_changed() {
    crate::can_access::resend_can_access_state();
    crate::lan::notify_system();
    crate::relay::notify_system();
    crate::relay::wake();
}

/// The current state key and its epoch, made from the board's random source if there is
/// none yet. `None` without a random source. A new key has to be stored: the caller in
/// `client_keys.rs` stores it with the registry, and so does this when it made one.
pub(crate) fn ensure_state_key() -> Option<(Zeroizing<[u8; STATE_KEY_BYTES]>, u32)> {
    if let Some(current) = current_state_key() {
        return Some(current);
    }
    let fill = crate::validation::random_source()?;
    let mut key = Zeroizing::new([0u8; STATE_KEY_BYTES]);
    fill(key.as_mut());
    let made = STATE_KEY.lock(|state| {
        let mut state = state.borrow_mut();
        // Another caller may have made one meanwhile: keep it.
        if let Some(existing) = &state.key {
            return (existing.clone(), state.epoch, false);
        }
        state.epoch = state.epoch.wrapping_add(1).max(1);
        state.key = Some(key.clone());
        (key, state.epoch, true)
    });
    if made.2 {
        crate::client_keys::store_client_keys();
        notify_epoch_changed();
    }
    Some((made.0, made.1))
}

/// Drops the current key, then makes the next one (epoch + 1) right away when there is a
/// random source. Called when a client key is removed or replaced, so a removed client
/// can't read what is published from now on. The caller stores the registry.
pub(crate) fn rotate_state_key() {
    let had = STATE_KEY.lock(|state| state.borrow_mut().key.take().is_some());
    if !had {
        return;
    }
    if crate::validation::random_source().is_some() {
        // Stores and notifies.
        let _ = ensure_state_key();
    } else {
        notify_epoch_changed();
    }
}

/// The current key and epoch, `None` while there is no key.
fn current_state_key() -> Option<(Zeroizing<[u8; STATE_KEY_BYTES]>, u32)> {
    STATE_KEY.lock(|state| {
        let state = state.borrow();
        state.key.as_ref().map(|key| (key.clone(), state.epoch))
    })
}

/// The epoch of the current state key, `None` while there is none. Reported in
/// `SystemState.state_key_epoch`.
pub fn state_key_epoch() -> Option<u32> {
    current_state_key().map(|(_, epoch)| epoch)
}

/// The key `GetStateKeyCommand` answers with.
pub(crate) fn state_key_answer() -> Option<proto::StateKey> {
    ensure_state_key().map(|(key, epoch)| proto::StateKey {
        key: key.to_vec(),
        epoch,
    })
}

// ── Persistence (with the client keys) ────────────────────────────────────────

/// Appends the state key to the client keys' blob: the epoch (4 bytes, big-endian), a flag
/// byte (1 with a key), then the key.
pub(crate) fn encode_state_key_into(out: &mut Vec<u8>) {
    STATE_KEY.lock(|state| {
        let state = state.borrow();
        out.extend_from_slice(&state.epoch.to_be_bytes());
        match &state.key {
            Some(key) => {
                out.push(1);
                out.extend_from_slice(key.as_ref());
            }
            None => out.push(0),
        }
    });
}

/// Whether there is anything to store: a key was ever made.
pub(crate) fn has_state_key_to_store() -> bool {
    STATE_KEY.lock(|state| state.borrow().epoch != 0)
}

/// Decodes what [`encode_state_key_into`] wrote: the epoch and the key, `None` if malformed.
pub(crate) fn decode_state_key(bytes: &[u8]) -> Option<(u32, Option<[u8; STATE_KEY_BYTES]>)> {
    let (epoch, rest) = bytes.split_first_chunk::<4>()?;
    let epoch = u32::from_be_bytes(*epoch);
    match rest.split_first()? {
        (0, []) => Some((epoch, None)),
        (1, key) => Some((epoch, Some(key.try_into().ok()?))),
        _ => None,
    }
}

/// Restores the stored key (or none).
pub(crate) fn restore_state_key(epoch: u32, key: Option<[u8; STATE_KEY_BYTES]>) {
    STATE_KEY.lock(|state| {
        *state.borrow_mut() = StateKey {
            epoch,
            key: key.map(Zeroizing::new),
        };
    });
}

// ── The frame ─────────────────────────────────────────────────────────────────

fn associated_data(header: &[u8], device_key_id: &str) -> Vec<u8> {
    let mut ad = Vec::with_capacity(header.len() + device_key_id.len());
    ad.extend_from_slice(header);
    ad.extend_from_slice(device_key_id.as_bytes());
    ad
}

/// Seals `plaintext` (an encoded `DeviceToApp`) into a sealed state frame, with `key` of
/// `epoch` and the given `nonce`.
pub fn seal_state_frame(
    key: &[u8; STATE_KEY_BYTES],
    epoch: u32,
    device_key_id: &str,
    nonce: &[u8; SEALED_STATE_NONCE_BYTES],
    plaintext: &[u8],
) -> Vec<u8> {
    let mut header = [0u8; SEALED_STATE_HEADER_BYTES];
    header[0] = FRAME_SEALED_STATE;
    header[1..].copy_from_slice(&epoch.to_be_bytes());
    let ad = associated_data(&header, device_key_id);
    let cipher = XChaCha20Poly1305::new(key.into());
    // Encrypting into a Vec only fails if it can't grow.
    let ciphertext = cipher
        .encrypt(
            XNonce::from_slice(nonce),
            Payload {
                msg: plaintext,
                aad: &ad,
            },
        )
        .unwrap_or_default();
    let mut frame = Vec::with_capacity(header.len() + nonce.len() + ciphertext.len());
    frame.extend_from_slice(&header);
    frame.extend_from_slice(nonce);
    frame.extend_from_slice(&ciphertext);
    frame
}

/// Opens a sealed state frame with `key`: its epoch and plaintext, `None` if it isn't a
/// sealed state frame, is too short, or doesn't decrypt (another key or epoch, another
/// device, tampered). The device never reads one; for tests and other clients.
pub fn open_state_frame(
    key: &[u8; STATE_KEY_BYTES],
    device_key_id: &str,
    frame: &[u8],
) -> Option<(u32, Vec<u8>)> {
    if frame.len() < SEALED_STATE_MIN_FRAME_BYTES || frame[0] != FRAME_SEALED_STATE {
        return None;
    }
    let (header, rest) = frame.split_at(SEALED_STATE_HEADER_BYTES);
    let (nonce, ciphertext) = rest.split_at(SEALED_STATE_NONCE_BYTES);
    let epoch = u32::from_be_bytes(header[1..].try_into().ok()?);
    let ad = associated_data(header, device_key_id);
    let plaintext = XChaCha20Poly1305::new(key.into())
        .decrypt(
            XNonce::from_slice(nonce),
            Payload {
                msg: ciphertext,
                aad: &ad,
            },
        )
        .ok()?;
    Some((epoch, plaintext))
}

/// The sealed state of `basic_state` (the latest one) at uptime `now_ms`, with its ages
/// counted to `now_ms`: the frame, sealed with the current state key and a random nonce,
/// and its epoch. `None` while the device lacks what it
/// takes: an identity, a state key, a random source, or the wall clock.
pub(crate) fn seal_state(basic_state: &[u8], now_ms: u64) -> Option<(Vec<u8>, u32)> {
    let device_key_id = crate::identity::device_identity()?.key_id;
    let wall_clock_ms = crate::wall_clock::wall_clock_ms_at(now_ms)?;
    let fill = crate::validation::random_source()?;
    let (key, epoch) = ensure_state_key()?;
    let ages = crate::routing::state_ages_at(now_ms);
    let msg = proto::DeviceToApp {
        timestamp_ms: now_ms,
        platform_id: crate::platform_id(),
        payload: Some(proto::device_to_app::Payload::StateUpdate(
            proto::StateUpdate {
                system_state: None,
                vehicle_state: Some(proto::VehicleState {
                    basic_state_bytes: basic_state.to_vec(),
                    advanced_state_bytes: Vec::new(),
                    basic_state_unchanged_ms: ages.basic_state_unchanged_ms,
                    car_data_age_ms: ages.car_data_age_ms,
                }),
            },
        )),
        wall_clock_ms: Some(wall_clock_ms),
    };
    let plaintext = msg.encode_to_vec();
    if plaintext.len() > SEALED_STATE_MAX_PLAINTEXT_BYTES {
        return None;
    }
    let mut nonce = [0u8; SEALED_STATE_NONCE_BYTES];
    fill(&mut nonce);
    Some((
        seal_state_frame(&key, epoch, &device_key_id, &nonce, &plaintext),
        epoch,
    ))
}

/// Forgets the state key. For tests only.
pub fn reset_state_key_for_tests() {
    restore_state_key(0, None);
}
