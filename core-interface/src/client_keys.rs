//! The client key registry: the X25519 static public keys clients enrolled for the secure
//! channel (see docs/secure-channel.md in the contracts, and docs/ble.md, "Client keys").
//!
//! A validated phone enrolls its own key over BLE (`EnrollClientKeyCommand`, handled by the
//! dispatcher). The registry keeps one key per phone, under the phone's `ble:` device ID,
//! which the channel stamps as `source_device_id` on what the phone sends through it.
//!
//! A phone's key goes away with its bond: when the phone is removed or pairs again
//! ([`crate::forget_phone_validation`]), when every phone is removed
//! ([`crate::clear_paired_phones`]) and when the bonds are reset (pruned at boot by
//! [`crate::prune_phone_validations`]). A phone that loses its validation (another car
//! approved) keeps its key: it just can't send vehicle commands, as over BLE.
//!
//! The registry stores a client kind so hubs (Home Assistant) can be enrolled later
//! without a BLE bond of their own. They are refused for now.

use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;

use crate::proto;

pub use crate::secure_channel::MAX_CLIENT_LABEL_BYTES;

/// Format version of [`encode_client_keys`]; an unknown one reads as no key. Version 1
/// had no state key after the clients; it is still read.
const CLIENT_KEYS_FORMAT_VERSION: u8 = 2;
const CLIENT_KEYS_FORMAT_VERSION_1: u8 = 1;

/// One enrolled client.
#[derive(Clone)]
struct ClientKey {
    /// The client's ID: a phone's `ble:` device ID.
    client_id: Vec<u8>,
    kind: proto::ClientKind,
    public_key: [u8; 32],
    label: String,
}

static CLIENT_KEYS: Mutex<CriticalSectionRawMutex, RefCell<Vec<ClientKey>>> =
    Mutex::new(RefCell::new(Vec::new()));

/// The keys the board has to persist, encoded ([`encode_client_keys`]); empty to erase
/// them. Only the latest value matters.
static CLIENT_KEYS_TO_STORE: Signal<CriticalSectionRawMutex, Vec<u8>> = Signal::new();

pub(crate) fn store_client_keys() {
    CLIENT_KEYS_TO_STORE.signal(encode_client_keys());
}

/// Why an enrollment was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum EnrollError {
    NotValidated,
    UnsupportedKind,
    BadKey,
    LabelTooLong,
    KeyInUse,
    NoIdentity,
}

impl EnrollError {
    pub(crate) fn message(self) -> &'static str {
        match self {
            Self::NotValidated => {
                "command rejected: only a phone validated in this car can enroll its key"
            }
            Self::UnsupportedKind => "command rejected: only a phone can enroll its own key",
            Self::BadKey => "command rejected: the key must be a 32-byte X25519 public key",
            Self::LabelTooLong => "command rejected: the label is too long",
            Self::KeyInUse => "command rejected: this key is enrolled for another client",
            Self::NoIdentity => "command rejected: the device has no identity key",
        }
    }
}

/// Enrolls `cmd`'s key for the sending phone, `source_device_id` (the one the BLE transport
/// stamped). Answers with the device identity. Replaces the phone's previous key.
pub(crate) fn enroll_client_key(
    source_device_id: &[u8],
    cmd: &proto::EnrollClientKeyCommand,
) -> Result<proto::DeviceIdentity, EnrollError> {
    if !crate::phone_trust::is_phone_validated(source_device_id) {
        return Err(EnrollError::NotValidated);
    }
    if cmd.kind != proto::ClientKind::Phone as i32 {
        return Err(EnrollError::UnsupportedKind);
    }
    let public_key: [u8; 32] = cmd
        .public_key
        .as_slice()
        .try_into()
        .map_err(|_| EnrollError::BadKey)?;
    // An all-zero key (or another low-order point) would make every DH output zero.
    if public_key == [0; 32] {
        return Err(EnrollError::BadKey);
    }
    if cmd.label.len() > MAX_CLIENT_LABEL_BYTES {
        return Err(EnrollError::LabelTooLong);
    }
    let identity = crate::identity::device_identity().ok_or(EnrollError::NoIdentity)?;
    let entry = ClientKey {
        client_id: source_device_id.to_vec(),
        kind: proto::ClientKind::Phone,
        public_key,
        label: cmd.label.clone(),
    };
    CLIENT_KEYS
        .lock(|keys| {
            let mut keys = keys.borrow_mut();
            // A key belongs to one client: the channel maps it back to that client.
            if keys
                .iter()
                .any(|k| k.public_key == entry.public_key && k.client_id != entry.client_id)
            {
                return Err(EnrollError::KeyInUse);
            }
            // Another key for the same phone: the old one is gone, so the state key rotates.
            let replaced = keys
                .iter()
                .any(|k| k.client_id == entry.client_id && k.public_key != entry.public_key);
            keys.retain(|k| k.client_id != entry.client_id);
            keys.push(entry);
            Ok(replaced)
        })
        .map(|replaced| {
            if replaced {
                crate::sealed_state::rotate_state_key();
            }
        })?;
    // The first client gets a state key to read the sealed state with.
    let _ = crate::sealed_state::ensure_state_key();
    store_client_keys();
    crate::phone_trust::notify_phone_access_changed();
    Ok(identity)
}

// ── Queries ───────────────────────────────────────────────────────────────────

/// `true` while `client_id` has a key enrolled.
pub fn is_client_key_enrolled(client_id: &[u8]) -> bool {
    CLIENT_KEYS.lock(|keys| keys.borrow().iter().any(|k| k.client_id == client_id))
}

/// The label `client_id` enrolled its key with, empty when it has none.
pub fn client_key_label(client_id: &[u8]) -> String {
    CLIENT_KEYS.lock(|keys| {
        keys.borrow()
            .iter()
            .find(|k| k.client_id == client_id)
            .map(|k| k.label.clone())
            .unwrap_or_default()
    })
}

/// Whether any client has a key enrolled.
pub fn has_client_keys() -> bool {
    CLIENT_KEYS.lock(|keys| !keys.borrow().is_empty())
}

/// The client a static public key belongs to: its ID and kind. For the secure channel's
/// handshake, and on every frame of a session (a removed key ends its sessions).
pub fn client_for_key(public_key: &[u8; 32]) -> Option<(Vec<u8>, proto::ClientKind)> {
    CLIENT_KEYS.lock(|keys| {
        keys.borrow()
            .iter()
            .find(|k| &k.public_key == public_key)
            .map(|k| (k.client_id.clone(), k.kind))
    })
}

// ── Revocation ────────────────────────────────────────────────────────────────

/// Drops `client_id`'s key. Called with its validation when a phone's bond goes away.
pub(crate) fn forget_client_key(client_id: &[u8]) {
    let changed = CLIENT_KEYS.lock(|keys| {
        let mut keys = keys.borrow_mut();
        let before = keys.len();
        keys.retain(|k| k.client_id != client_id);
        keys.len() != before
    });
    if changed {
        crate::sealed_state::rotate_state_key();
        store_client_keys();
    }
}

/// Drops every phone's key (every bond removed).
pub(crate) fn clear_phone_client_keys() {
    let changed = CLIENT_KEYS.lock(|keys| {
        let mut keys = keys.borrow_mut();
        let before = keys.len();
        keys.retain(|k| k.kind != proto::ClientKind::Phone);
        keys.len() != before
    });
    if changed {
        crate::sealed_state::rotate_state_key();
        store_client_keys();
    }
}

/// Drops the keys of phones that are no longer bonded (a bond reset, or bonds lost).
pub(crate) fn prune_client_keys() {
    let changed = CLIENT_KEYS.lock(|keys| {
        let mut keys = keys.borrow_mut();
        let before = keys.len();
        keys.retain(|k| {
            k.kind != proto::ClientKind::Phone || crate::pairing::is_paired(&k.client_id)
        });
        keys.len() != before
    });
    if changed {
        crate::sealed_state::rotate_state_key();
        store_client_keys();
    }
}

// ── Persistence ───────────────────────────────────────────────────────────────

/// The keys in the format the board stores: version, count, then for each client its
/// kind, its ID with its length, its key, and its label with its length, then the state
/// key of the sealed state (`sealed_state.rs`): its epoch, a flag and the key. The state
/// key stays when the last client goes, so its epoch never goes back. Empty when there is
/// neither.
pub fn encode_client_keys() -> Vec<u8> {
    if !crate::sealed_state::has_state_key_to_store() && !has_client_keys() {
        return Vec::new();
    }
    let mut out = CLIENT_KEYS.lock(|keys| {
        let keys = keys.borrow();
        let mut out = Vec::with_capacity(2 + keys.len() * 80);
        out.push(CLIENT_KEYS_FORMAT_VERSION);
        out.push(keys.len() as u8);
        for k in keys.iter() {
            out.push(k.kind as i32 as u8);
            out.push(k.client_id.len() as u8);
            out.extend_from_slice(&k.client_id);
            out.extend_from_slice(&k.public_key);
            out.push(k.label.len() as u8);
            out.extend_from_slice(k.label.as_bytes());
        }
        out
    });
    crate::sealed_state::encode_state_key_into(&mut out);
    out
}

fn take<'a>(rest: &mut &'a [u8], len: usize) -> Option<&'a [u8]> {
    if rest.len() < len {
        return None;
    }
    let (head, tail) = rest.split_at(len);
    *rest = tail;
    Some(head)
}

/// What the board stored: the clients, and the state key's epoch and key (version 2).
type Decoded = (Vec<ClientKey>, Option<(u32, Option<[u8; 32]>)>);

fn decode_client_keys(bytes: &[u8]) -> Option<Decoded> {
    let mut rest = bytes;
    let header = take(&mut rest, 2)?;
    let version = header[0];
    if version != CLIENT_KEYS_FORMAT_VERSION && version != CLIENT_KEYS_FORMAT_VERSION_1 {
        return None;
    }
    let count = header[1] as usize;
    let mut keys = Vec::with_capacity(count);
    for _ in 0..count {
        let kind = proto::ClientKind::try_from(take(&mut rest, 1)?[0] as i32).ok()?;
        let id_len = take(&mut rest, 1)?[0] as usize;
        if id_len == 0 {
            return None;
        }
        let client_id = take(&mut rest, id_len)?.to_vec();
        let public_key: [u8; 32] = take(&mut rest, 32)?.try_into().ok()?;
        let label_len = take(&mut rest, 1)?[0] as usize;
        let label = core::str::from_utf8(take(&mut rest, label_len)?)
            .ok()?
            .into();
        keys.push(ClientKey {
            client_id,
            kind,
            public_key,
            label,
        });
    }
    if version == CLIENT_KEYS_FORMAT_VERSION_1 {
        return (rest.is_empty() && !keys.is_empty()).then_some((keys, None));
    }
    let state_key = crate::sealed_state::decode_state_key(rest)?;
    Some((keys, Some(state_key)))
}

/// Loads the keys the board persisted ([`encode_client_keys`]). Called once at boot,
/// before the transports start; [`crate::prune_phone_validations`] then drops those of
/// phones no longer bonded. Anything malformed reads as no key: the phones enroll again.
/// Returns whether any key was restored.
///
/// Also restores the sealed state's key, stored with them. A key restored without its
/// clients' keys (malformed, or stored by an older firmware) is made again when needed.
pub fn restore_client_keys(bytes: &[u8]) -> bool {
    let (keys, state_key) = decode_client_keys(bytes).unwrap_or_default();
    let restored = !keys.is_empty();
    CLIENT_KEYS.lock(|k| *k.borrow_mut() = keys);
    let (epoch, key) = state_key.unwrap_or((0, None));
    crate::sealed_state::restore_state_key(epoch, key);
    restored
}

/// Waits for the next change the board has to persist: the encoded keys, empty to erase
/// them.
pub async fn client_keys_to_store() -> Vec<u8> {
    CLIENT_KEYS_TO_STORE.wait().await
}

/// Non-blocking [`client_keys_to_store`]: `None` if nothing is pending.
pub fn try_take_client_keys_to_store() -> Option<Vec<u8>> {
    CLIENT_KEYS_TO_STORE.try_take()
}

/// Clears the registry, the state key and any pending store. For tests only.
pub fn reset_client_keys_for_tests() {
    CLIENT_KEYS.lock(|k| k.borrow_mut().clear());
    CLIENT_KEYS_TO_STORE.reset();
    crate::sealed_state::restore_state_key(0, None);
}
