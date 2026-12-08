//! The MQTT relay's broker settings on the PC board (docs/mqtt-relay.md, "Broker
//! settings"): the built-in broker from `[network.mqtt]`, and the settings a phone set over
//! BLE, kept in a file (the ESP keeps them in flash).
//!
//! The file holds the bytes `core-interface` hands over (`encode_mqtt_broker`), as hex,
//! like the validations file. It holds the broker's password and the client key: keep it
//! private. A missing or malformed file means no settings set over BLE.

use std::sync::OnceLock;

use crate::phone_validations::{format_validations as format_hex, parse_validations as parse_hex};

static MQTT_BROKER_PATH: OnceLock<&'static str> = OnceLock::new();

/// Gives `core-interface` the built-in broker and the settings stored in `path`, and lets
/// the MQTT driver start. Called once from `main`, before any task runs. The PC board
/// always has TLS and no LTE.
pub fn restore_mqtt_broker(
    url: &str,
    username: &str,
    password: &str,
    tls: Option<core_interface::MqttTls>,
    path: &'static str,
) {
    core_interface::set_mqtt_tls_support(true, false);
    if !core_interface::set_builtin_mqtt_broker(url, username, password, tls) {
        log::error!("MQTT: the built-in broker URL '{url}' is invalid, ignoring it");
    }
    let _ = MQTT_BROKER_PATH.set(path);
    let bytes = match std::fs::read_to_string(path) {
        Ok(content) => parse_hex(&content).unwrap_or_else(|| {
            log::warn!("MQTT broker settings: '{}' is malformed, ignoring it", path);
            Vec::new()
        }),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Vec::new(),
        Err(e) => {
            log::warn!("MQTT broker settings: failed to read '{}': {:?}", path, e);
            Vec::new()
        }
    };
    if core_interface::restore_mqtt_broker(&bytes) {
        log::info!("MQTT broker settings: restored from file");
    }
}

/// Writes each change of the broker settings to the file set by [`restore_mqtt_broker`].
#[embassy_executor::task]
pub async fn mqtt_broker_store_task() {
    let Some(path) = MQTT_BROKER_PATH.get().copied() else {
        log::error!("MQTT broker settings: no file set, they won't survive a restart");
        return;
    };
    loop {
        let bytes = core_interface::mqtt_broker_to_store().await;
        write_settings(path, &bytes);
    }
}

/// Writes a change the store task hasn't taken yet. Called before a restart.
pub(crate) fn flush_pending_mqtt_broker() {
    if let (Some(path), Some(bytes)) = (
        MQTT_BROKER_PATH.get().copied(),
        core_interface::try_take_mqtt_broker_to_store(),
    ) {
        write_settings(path, &bytes);
    }
}

fn write_settings(path: &str, bytes: &[u8]) {
    let result = if bytes.is_empty() {
        match std::fs::remove_file(path) {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
            other => other,
        }
    } else {
        write_private(path, &format_hex(bytes))
    };
    if let Err(e) = result {
        log::error!("MQTT broker settings: failed to update '{}': {:?}", path, e);
    }
}

/// Writes `content` readable by the owner only, since it holds the broker's password.
fn write_private(path: &str, content: &str) -> std::io::Result<()> {
    use std::io::Write;
    let mut options = std::fs::OpenOptions::new();
    options.write(true).create(true).truncate(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    options.open(path)?.write_all(content.as_bytes())
}
