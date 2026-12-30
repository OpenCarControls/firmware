#![cfg_attr(not(test), no_std)]
extern crate alloc;

pub mod proto {
    include!(concat!(env!("OUT_DIR"), "/opencar.core.v1.rs"));
}

mod availability;
mod can;
mod can_access;
mod can_health;
mod can_log;
mod can_probe;
mod can_tx;
mod channels;
mod client_keys;
mod dedupe;
mod dispatch;
mod firmware_update;
mod identity;
mod isotp;
mod lan;
mod lan_mdns;
mod lifecycle;
mod mqtt_broker;
mod noise;
mod pairing;
mod phone_trust;
mod relay;
mod requirements;
mod routing;
mod sealed_state;
mod secure_channel;
#[cfg(debug_assertions)]
mod simulation;
mod types;
mod validation;
mod wall_clock;
mod wifi;

pub mod ble;

use portable_atomic::{AtomicU32, Ordering};

// ── Platform ID ───────────────────────────────────────────────────────────────

pub(crate) static PLATFORM_ID: AtomicU32 = AtomicU32::new(0);

/// Must be called once at boot, before spawning any tasks, with the CRC32
/// platform_id from the vehicle's `meta.toml` (injected by xtask).
pub fn init(platform_id: u32) {
    PLATFORM_ID.store(platform_id, Ordering::Relaxed);
}

/// Returns the platform ID stored at boot. Useful for building outbound
/// `DeviceToApp` messages outside of `core-interface` (e.g. board-level BLE
/// transport tasks that need to emit system events).
pub fn platform_id() -> u32 {
    PLATFORM_ID.load(Ordering::Relaxed)
}

// ── Public re-exports ─────────────────────────────────────────────────────────

// Types
pub use mqtt_broker::{
    MQTT_BROKER_SETTLE, MQTT_MAX_CA_CERTIFICATE_BYTES, MQTT_MAX_PASSWORD_BYTES, MQTT_MAX_URL_BYTES,
    MQTT_MAX_USERNAME_BYTES, MqttBroker, MqttTrust, certificate_public_key_sha256,
    certificate_spki, certificate_subject, clear_mqtt_broker_settings, encode_mqtt_broker,
    mqtt_broker, mqtt_broker_changed, mqtt_broker_generation, mqtt_broker_ready,
    mqtt_broker_settled, mqtt_broker_state, mqtt_broker_to_store, parse_broker_url,
    public_key_sha256, reset_mqtt_broker_for_tests, restore_mqtt_broker,
    set_mqtt_broker_connection, set_mqtt_tls_support, try_take_mqtt_broker_to_store,
};
pub use types::{
    CanFilter, CanFrame, InboundCommand, StateAges, SystemRequest, Transport, VehicleStatePayload,
};
pub use wifi::{
    ScannedWifiNetwork, WIFI_MAX_PASSWORD_BYTES, WIFI_MAX_SCAN_RESULTS, WIFI_MAX_SSID_BYTES,
    WifiNetwork, clear_wifi_network_settings, encode_wifi_network, finish_wifi_scan, lte_state,
    reset_wifi_for_tests, restore_wifi_network, set_lte_connection, set_wifi_connection,
    set_wifi_supported, take_wifi_network, try_take_wifi_network_to_store, wifi_network,
    wifi_network_changed, wifi_network_generation, wifi_network_ready, wifi_network_to_store,
    wifi_scan_answer, wifi_scan_pending, wifi_scan_requested, wifi_state,
};

// Channels
pub use channels::{
    ADVANCED_CMD_CHANNEL, BASIC_CMD_CHANNEL, BLE_RX_CHANNEL, BLE_STATE_TX, BLE_TX_CHANNEL,
    CAN_RX_CHANNEL, CAN_TX_CHANNELS, CMD_RESP_CHANNEL, MAX_CAN_BUSES, RESTART_RESPONSE_GRACE,
    SYSTEM_COMMAND_CHANNEL, VEHICLE_STATE_CHANNEL, can_tx_channel, send_can_frame,
};

// CAN TX classes (platform frames, command frames)
pub use can_tx::{CanTxFrame, CommandAuthorization};

// CAN filter & read-only
pub use can::{
    CanReadOnlyReceiver, can_read_only_receiver, confirm_car_identity, declare_can_fd_bus,
    is_can_bus_read_only, is_can_fd_bus, is_can_read_only, is_car_identity_confirmed,
    passes_filter, revoke_car_identity, set_can_read_only, vin_matches,
};

// Identity probe (the one transmit before the car is identified) and its UDS client
pub use can_probe::{
    BUS_AWAKE_MS, IdentityProbe, MAX_PROBE_ATTEMPTS, MAX_PROBE_FRAMES, PROBE_SETTLE_MS,
    PROBE_WINDOW_MS, ProbeRefused, ProbeWindow, allow_can_tx, extended_id, is_can_bus_listen_only,
    open_identity_probe, reset_identity_probe_for_tests, standard_id,
};
pub use isotp::{
    ISO_TP_MAX_PAYLOAD, IsoTpSender, UDS_MAX_REQUEST, UDS_MAX_RESPONSE, UdsError, UdsRequest,
    UdsStep, iso_tp_flow_control, uds_single_frame,
};

// CAN read-write policy (car fingerprint, owner approval, dev lock)
pub use can_access::{
    CAN_ACCESS_REPEAT_MS, CanAccessError, CarDigest, approve_can_read_write, approved_car,
    can_access_state, can_access_state_update, can_read_only_reason, can_read_write_approval,
    can_read_write_approval_to_store, confirm_car_fingerprint, declare_production_build,
    has_can_dev_write_lock, is_can_dev_write_unlocked, is_car_fingerprint_confirmed,
    publish_can_access_state, publish_can_access_task, resend_can_access_state,
    reset_can_access_for_tests, restore_can_read_write_approval, revoke_can_read_write_approval,
    set_can_dev_write_unlocked, try_take_can_read_write_approval_to_store,
};

// CAN bus health (RX counters reported by the board drivers, published over BLE)
pub use can_health::{
    CAN_BUS_HEALTH_REPEAT_MS, CanRxCounts, can_bus_health, can_bus_health_state_update,
    can_bus_status, frames_per_second, publish_can_bus_health, publish_can_bus_health_task,
    report_can_bus_window, resend_can_bus_health, reset_can_bus_health_for_tests,
};

// CAN logging (SavvyCAN / GVRET)
pub use can_log::{
    CAN_LOG_CHANNEL, CanLogFrame, CanLogSession, GvretCommand, GvretParser, SessionEnd,
    can_log_dropped_count, encode_gvret_frame, is_can_logging, log_can_frame, run_can_log_session,
};

// Command availability
pub use availability::{
    Availability, COMMAND_AVAILABILITY_REPEAT_MS, CommandKind, REPORT_MAX_AGE_MS,
    ble_command_availability_at, client_command_availability_at, command_availability,
    command_availability_at, command_availability_state_update, publish_command_availability,
    publish_command_availability_task, report_command_availability, report_command_availability_at,
    resend_command_availability, reset_command_availability_for_tests,
};

// Command requirements
pub use requirements::{
    ActivityClock, CommandError, CommandRequirements, Rejection, RepeatGuard, Requirement,
    Snapshot, rejection_response, respond_to_command, try_send_response,
};

// Secure channel keys (the device identity, the clients' keys)
pub use client_keys::{
    MAX_CLIENT_LABEL_BYTES, client_for_key, client_key_label, client_keys_to_store,
    encode_client_keys, has_client_keys, is_client_key_enrolled, reset_client_keys_for_tests,
    restore_client_keys, try_take_client_keys_to_store,
};
pub use identity::{
    DEVICE_IDENTITY_STORED_BYTES, DEVICE_KEY_ID_BYTES, device_identity, device_key_id,
    encode_device_identity, reset_device_identity_for_tests, restore_device_identity,
};

// Secure channel (sessions over any transport)
pub use noise::NoiseError;
#[cfg(any(test, feature = "test-utils"))]
pub use noise::initiator::{Initiator, InitiatorSession};
#[cfg(any(test, feature = "test-utils"))]
pub use secure_channel::on_handshake_init_for_tests;
pub use secure_channel::{
    ChannelLink, FRAME_HANDSHAKE_INIT, FRAME_HANDSHAKE_RESPONSE, FRAME_HEADER_BYTES,
    FRAME_TRANSPORT, FRAME_UNKNOWN_SESSION, FrameOutcome, HANDSHAKE_TIMEOUT_MS, LinkKind,
    MAX_FRAME_BYTES, MAX_HANDSHAKE_INITS_PER_SECOND, MAX_PLAINTEXT_BYTES, MAX_SESSION_MESSAGES,
    MAX_SESSION_MS, MAX_SESSIONS, MAX_SESSIONS_PER_CLIENT, PROLOGUE_LABEL, REPLAY_WINDOW,
    SECURE_TX_CHANNEL, SESSION_BYTES, SESSION_IDLE_TIMEOUT_MS, SessionHandle,
    TRANSPORT_HEADER_BYTES, close_link, expire_secure_sessions, has_open_session, is_session_open,
    newest_session, on_frame, on_frame_from, process_secure_frame, process_secure_frame_from,
    reset_secure_channel_for_tests, seal, secure_session_count, session_by_id, session_client_id,
    session_client_key_id, session_last_received_ms,
};

// MQTT relay (the secure channel over any MQTT broker)
pub use relay::{
    RELAY_ACTIVITY_WINDOW_MS, RELAY_CLIENT_TOPIC_TEMPLATE, RELAY_DEVICE_CLIENT_ID_TEMPLATE,
    RELAY_DEVICE_TOPIC_FILTER, RELAY_DEVICE_TOPIC_TEMPLATE, RELAY_IDLE_STATE_INTERVAL_MS,
    RELAY_MIN_STATE_INTERVAL_MS, RELAY_SYSTEM_STATE_REPEAT_MS, RelayConnection, RelayFrame,
    relay_client_id, relay_client_key_id_from_topic, relay_connect, relay_disconnect,
    relay_is_connected, relay_receive_frame, relay_session_count, relay_subscribe_filter,
    relay_try_next_frame, relay_wait, reset_relay_for_tests,
};

// Sealed retained state (the last-known state on the relay's broker, and its key)
pub use sealed_state::{
    FRAME_SEALED_STATE, SEALED_STATE_MAX_PLAINTEXT_BYTES, SEALED_STATE_MIN_FRAME_BYTES,
    SEALED_STATE_MIN_INTERVAL_MS, SEALED_STATE_NONCE_BYTES, SEALED_STATE_REFRESH_MS,
    SEALED_STATE_TOPIC_TEMPLATE, STATE_KEY_BYTES, open_state_frame, reset_state_key_for_tests,
    seal_state_frame, sealed_state_topic, state_key_epoch,
};

// Wall clock (SNTP, the cellular network's time)
pub use wall_clock::{
    WALL_CLOCK_MIN_UNIX_MS, has_wall_clock, reset_wall_clock_for_tests, set_wall_clock,
    wall_clock_ms_at,
};

// LAN direct (the secure channel over TCP on the local network, UDP discovery)
pub use lan::{
    LAN_CLIENTS, LAN_MAX_CLIENTS, LAN_MAX_REPLIES_PER_SECOND, LAN_MDNS_SERVICE,
    LAN_MDNS_TXT_DEVICE_ID, LAN_MDNS_TXT_VERSION, LAN_PROBE_BYTES, LAN_PROBE_MAGIC,
    LAN_PROTOCOL_VERSION, LAN_REPLY_BYTES, LAN_REPLY_MAGIC, LAN_SYSTEM_STATE_REPEAT_MS,
    LAN_TCP_PORT, LAN_UDP_DISCOVERY_PORT, LanConnection, lan_accept, lan_address, lan_close,
    lan_discovery_reply, lan_frame_length_ok, lan_is_open, lan_mdns_instance_name, lan_mdns_txt,
    lan_next_frame, lan_receive_frame, lan_should_close, lan_try_next_frame, reset_lan_for_tests,
    set_lan_address,
};
pub use lan_mdns::{LAN_MDNS_GROUP, LAN_MDNS_PORT, lan_mdns_announcement, lan_mdns_response};

// Pairing registry
pub use pairing::{
    add_paired_phone, ble_max_bonded_phones, clear_paired_phones, is_phone_paired,
    list_paired_phones, paired_phone_count, remove_paired_phone, set_ble_max_bonded_phones,
};

// Phone trust (validated phones, the connected BLE phone)
#[cfg(any(test, feature = "test-utils"))]
pub use phone_trust::validate_phone_for_tests;
pub use phone_trust::{
    car_has_validated_phone, encode_phone_validations, forget_phone_validation, is_phone_validated,
    phone_access_state, phone_trust_level, phone_validations_to_store, prune_phone_validations,
    reset_phone_trust_for_tests, restore_phone_validations, set_ble_peer,
    try_take_phone_validations_to_store,
};

// Phone validation sessions
pub use validation::{
    CODE_LENGTH, MAX_CODE_ATTEMPTS, VALIDATION_COOLDOWN_MS, VALIDATION_RESULT_KEEP_MS,
    VALIDATION_SESSION_MS, ValidationChallenge, ValidationError, ValidationKind, ValidationMethod,
    complete_validation_action, complete_validation_action_at, current_validation_challenge,
    declare_validation_methods, reset_phone_validation_for_tests, set_random_source,
    tick_validation, validation_challenge_receiver,
};

// Firmware updates over BLE
pub use firmware_update::{
    FIRMWARE_IDLE_TIMEOUT_MS, FIRMWARE_MAX_DATA_BYTES, FIRMWARE_MAX_DATA_IN_FLIGHT,
    FIRMWARE_MAX_MANIFEST_BYTES, FIRMWARE_SIGNATURE_LABEL, FirmwareBuild, FirmwareOp,
    FirmwareOpError, FirmwareTicket, ImageHasher, declare_firmware_build, declare_firmware_slot,
    firmware_build, firmware_confirmed, firmware_op_done, firmware_state, may_activate_firmware,
    next_firmware_op, report_car_parked, reset_firmware_update_for_tests, try_next_firmware_op,
};

// Pairing lifecycle state
pub use lifecycle::{close_pairing_window, is_pairing_window_open, open_pairing_window_for};

// Duplicate commands
pub use dedupe::{
    DEDUPE_CAPACITY, DEDUPE_WINDOW_MS, RecentCommands, reset_recent_commands_for_tests,
};

// Dispatch tasks
pub use dispatch::{
    answer_system_request, handle_ble_message, handle_secure_message, process_ble_commands_task,
    reset_ble_controller_lease_for_tests, set_ble_controller_lease_ttl_s,
};

// Routing tasks
pub use routing::{
    ble_state_update, is_link_up, latest_ble_state, publish_single_state, publish_state_task,
    reset_latest_ble_state_for_tests, reset_links_for_tests, route_responses_task,
    route_single_response, set_link_up, state_ages_at,
};

// Simulation
#[cfg(debug_assertions)]
pub use simulation::{is_simulation_enabled, set_simulation_enabled};
