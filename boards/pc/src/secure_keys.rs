//! File-backed stores for the secure channel's keys (see docs/ble.md, "Device identity"
//! and "Client keys"): the device identity key and the clients' enrolled keys.
//!
//! Both files hold the bytes `core-interface` hands over, as hex, like the validations
//! file. A missing or malformed identity file makes a new identity (the app then sees
//! another device); a missing or malformed client keys file means no enrolled key.

use std::sync::OnceLock;

use crate::phone_validations::{format_validations as format_hex, parse_validations as parse_hex};

static CLIENT_KEYS_PATH: OnceLock<&'static str> = OnceLock::new();

fn read_hex(path: &str, what: &str) -> Option<Vec<u8>> {
    match std::fs::read_to_string(path) {
        Ok(content) => {
            let bytes = parse_hex(&content);
            if bytes.is_none() {
                log::warn!("{}: '{}' is malformed, ignoring it", what, path);
            }
            bytes
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => {
            log::warn!("{}: failed to read '{}': {:?}", what, path, e);
            None
        }
    }
}

/// Loads the device identity and the client keys into `core-interface`, creating the
/// identity (and writing it to `identity_path`) on the first boot. Called once from
/// `main`, after `start` set the random source and before any task runs; the system
/// command task prunes the keys to the bonded phones once it has restored those.
pub fn restore_secure_keys(identity_path: &'static str, client_keys_path: &'static str) {
    let stored = read_hex(identity_path, "Device identity").unwrap_or_default();
    if let Some(created) = core_interface::restore_device_identity(&stored) {
        match std::fs::write(identity_path, format_hex(&created)) {
            Ok(()) => log::info!("Device identity: created and saved to '{}'", identity_path),
            Err(e) => log::error!(
                "Device identity: failed to save '{}', it will change on restart: {:?}",
                identity_path,
                e
            ),
        }
    }
    match core_interface::device_identity() {
        Some(identity) => log::info!("Device identity: key ID {}", identity.key_id),
        None => log::error!("Device identity: none, the secure channel is off"),
    }

    let _ = CLIENT_KEYS_PATH.set(client_keys_path);
    let keys = read_hex(client_keys_path, "Client keys").unwrap_or_default();
    log::info!(
        "Client keys: {}",
        if core_interface::restore_client_keys(&keys) {
            "restored from file"
        } else {
            "none enrolled"
        }
    );
}

/// Writes each change of the client keys to the file set by [`restore_secure_keys`].
#[embassy_executor::task]
pub async fn client_keys_store_task() {
    let Some(path) = CLIENT_KEYS_PATH.get().copied() else {
        log::error!("Client keys: no file set, keys won't survive a restart");
        return;
    };
    loop {
        let bytes = core_interface::client_keys_to_store().await;
        write_client_keys(path, &bytes);
    }
}

/// Writes a change of the client keys that the store task hasn't taken yet. Called before
/// a restart.
pub(crate) fn flush_pending_client_keys() {
    if let (Some(path), Some(bytes)) = (
        CLIENT_KEYS_PATH.get().copied(),
        core_interface::try_take_client_keys_to_store(),
    ) {
        write_client_keys(path, &bytes);
    }
}

fn write_client_keys(path: &str, bytes: &[u8]) {
    let result = if bytes.is_empty() {
        match std::fs::remove_file(path) {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
            other => other,
        }
    } else {
        std::fs::write(path, format_hex(bytes))
    };
    if let Err(e) = result {
        log::error!("Client keys: failed to update '{}': {:?}", path, e);
    }
}
