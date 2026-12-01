//! The device identity: the X25519 static key pair of the secure channel (see
//! docs/secure-channel.md in the contracts, and docs/ble.md, "Device identity").
//!
//! The device creates it once, from the board's random source, and keeps it until its
//! flash is erased: bond resets and `ClearPairedPhones` keep it, since it belongs to the
//! device, not to its owner. The app pins its public key over BLE, so a new key makes the
//! app treat the device as another one.
//!
//! The board persists it: it hands what it stored to [`restore_device_identity`] at boot,
//! and stores what that returns, if anything (a key created on the first boot).

use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;

use blake2::{Blake2s256, Digest};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use x25519_dalek::{PublicKey, StaticSecret};

use crate::proto;

/// Bytes of the device key ID, before hex: `secure_channel.key_id_bytes` (transport.toml).
pub const DEVICE_KEY_ID_BYTES: usize = 10;

/// Format version of the stored identity; an unknown one reads as no identity.
const IDENTITY_FORMAT_VERSION: u8 = 1;

/// Length of the stored identity: the version and the private key.
pub const DEVICE_IDENTITY_STORED_BYTES: usize = 33;

struct Identity {
    secret: StaticSecret,
    public: PublicKey,
    key_id: String,
}

static IDENTITY: Mutex<CriticalSectionRawMutex, RefCell<Option<Identity>>> =
    Mutex::new(RefCell::new(None));

/// The device key ID of `public_key`: the lowercase hex of the first
/// [`DEVICE_KEY_ID_BYTES`] bytes of its BLAKE2s-256 hash.
pub fn device_key_id(public_key: &[u8; 32]) -> String {
    let hash = Blake2s256::digest(public_key);
    let mut out = String::with_capacity(DEVICE_KEY_ID_BYTES * 2);
    for b in &hash[..DEVICE_KEY_ID_BYTES] {
        use core::fmt::Write as _;
        let _ = write!(out, "{b:02x}");
    }
    out
}

fn identity_from_secret(bytes: [u8; 32]) -> Identity {
    let secret = StaticSecret::from(bytes);
    let public = PublicKey::from(&secret);
    let key_id = device_key_id(public.as_bytes());
    Identity {
        secret,
        public,
        key_id,
    }
}

fn decode_identity(bytes: &[u8]) -> Option<[u8; 32]> {
    let (&version, key) = bytes.split_first()?;
    if version != IDENTITY_FORMAT_VERSION {
        return None;
    }
    key.try_into().ok()
}

fn encode_identity(secret: &[u8; 32]) -> Vec<u8> {
    let mut out = Vec::with_capacity(DEVICE_IDENTITY_STORED_BYTES);
    out.push(IDENTITY_FORMAT_VERSION);
    out.extend_from_slice(secret);
    out
}

/// Loads the identity the board stored (empty if none), or creates one from the board's
/// random source when there is none or it is malformed. Returns the encoded identity the
/// board must store when it created one, `None` otherwise. Without a random source the
/// device has no identity (and the secure channel is off) rather than a guessable key:
/// call it after `set_random_source`, and on the ESP once the radio runs.
pub fn restore_device_identity(stored: &[u8]) -> Option<Vec<u8>> {
    if let Some(secret) = decode_identity(stored) {
        IDENTITY.lock(|i| *i.borrow_mut() = Some(identity_from_secret(secret)));
        crate::phone_trust::notify_phone_access_changed();
        return None;
    }
    let Some(fill) = crate::validation::random_source() else {
        IDENTITY.lock(|i| *i.borrow_mut() = None);
        return None;
    };
    let mut secret = [0u8; 32];
    fill(&mut secret);
    let identity = identity_from_secret(secret);
    let encoded = encode_identity(&identity.secret.to_bytes());
    IDENTITY.lock(|i| *i.borrow_mut() = Some(identity));
    crate::phone_trust::notify_phone_access_changed();
    Some(encoded)
}

/// The encoded identity, as [`restore_device_identity`] returns it, for a board that
/// rewrites its storage. `None` while the device has no identity.
pub fn encode_device_identity() -> Option<Vec<u8>> {
    IDENTITY.lock(|i| {
        i.borrow()
            .as_ref()
            .map(|i| encode_identity(&i.secret.to_bytes()))
    })
}

/// The device's identity as the app sees it, `None` while it has none.
pub fn device_identity() -> Option<proto::DeviceIdentity> {
    IDENTITY.lock(|i| {
        i.borrow().as_ref().map(|i| proto::DeviceIdentity {
            public_key: i.public.as_bytes().to_vec(),
            key_id: i.key_id.clone(),
        })
    })
}

/// The device's static secret, for the secure channel's handshake.
#[allow(dead_code)]
pub(crate) fn device_static_secret() -> Option<StaticSecret> {
    IDENTITY.lock(|i| i.borrow().as_ref().map(|i| i.secret.clone()))
}

/// Forgets the identity. For tests only.
pub fn reset_device_identity_for_tests() {
    IDENTITY.lock(|i| *i.borrow_mut() = None);
}
