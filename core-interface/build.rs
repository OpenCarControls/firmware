use std::io::Result;

fn main() -> Result<()> {
    println!("cargo:rerun-if-changed=../contracts/opencar/core/v1/core.proto");
    println!("cargo:rerun-if-changed=../contracts/opencar/core/v1/system.proto");
    println!("cargo:rerun-if-changed=../contracts/opencar/core/v1/firmware.proto");
    println!("cargo:rerun-if-changed=../contracts/opencar/core/v1/transport.toml");

    // `BTreeMap` for proto maps: the default `HashMap` needs std, and this crate is no_std.
    prost_build::Config::new().btree_map(["."]).compile_protos(
        &["../contracts/opencar/core/v1/core.proto"],
        &["../contracts/"],
    )?;

    generate_ble_transport_constants()?;
    generate_phone_validation_constants()?;
    generate_secure_channel_constants()?;
    generate_lan_constants()?;
    generate_relay_constants()?;
    generate_broker_settings_constants()?;
    generate_wifi_constants()?;
    generate_sealed_state_constants()?;
    generate_firmware_update_constants()?;
    generate_command_constants()?;

    Ok(())
}

/// How long and how many commands are remembered to ignore repeats (`[commands]`, see the
/// contracts' `docs/commands.md`).
fn generate_command_constants() -> Result<()> {
    let toml_str = std::fs::read_to_string("../contracts/opencar/core/v1/transport.toml")
        .expect("Failed to read contracts/opencar/core/v1/transport.toml");
    let transport: toml::Value = toml::from_str(&toml_str).expect("Failed to parse transport.toml");
    let commands = transport
        .get("commands")
        .expect("transport.toml is missing [commands]; update the contracts submodule");
    let int = |table: &toml::Value, key: &str| {
        table
            .get(key)
            .and_then(|v| v.as_integer())
            .filter(|v| *v > 0)
            .unwrap_or_else(|| panic!("transport.toml is missing positive integer commands {key}"))
    };
    let window_ms = int(commands, "dedupe_window_seconds") * 1_000;
    let capacity = int(commands, "dedupe_capacity");
    let timeouts = commands
        .get("response_timeout_ms")
        .expect("transport.toml is missing [commands.response_timeout_ms]");
    for transport in ["ble", "lan", "mqtt"] {
        assert!(
            int(timeouts, transport) < window_ms,
            "transport.toml: the app may resend a command after {transport}'s response timeout, \
             when the device has already forgotten it"
        );
    }
    let out_dir = std::env::var("OUT_DIR").unwrap();
    std::fs::write(
        std::path::Path::new(&out_dir).join("commands.rs"),
        format!(
            "// @generated — do not edit. Source: contracts/opencar/core/v1/transport.toml\n\
             /// How many recent commands are remembered. The oldest is forgotten first.\n\
             pub const DEDUPE_CAPACITY: usize = {capacity};\n\
             /// How long a command is remembered: longer than the app waits for a response\n\
             /// before giving up on resending, and than the broker takes to redeliver after a\n\
             /// reconnect.\n\
             pub const DEDUPE_WINDOW_MS: u64 = {window_ms};\n"
        ),
    )?;
    Ok(())
}

fn generate_ble_transport_constants() -> Result<()> {
    let toml_str = std::fs::read_to_string("../contracts/opencar/core/v1/transport.toml")
        .expect("Failed to read contracts/opencar/core/v1/transport.toml");

    let transport: toml::Value = toml::from_str(&toml_str).expect("Failed to parse transport.toml");

    let service_uuid = parse_uuid(
        transport["ble"]["service"]["uuid"]
            .as_str()
            .expect("ble.service.uuid must be a string"),
        "ble.service.uuid",
    );
    let rx_uuid = parse_uuid(
        transport["ble"]["characteristics"]["app_to_device"]["uuid"]
            .as_str()
            .expect("ble.characteristics.app_to_device.uuid must be a string"),
        "ble.characteristics.app_to_device.uuid",
    );
    let tx_uuid = parse_uuid(
        transport["ble"]["characteristics"]["device_to_app"]["uuid"]
            .as_str()
            .expect("ble.characteristics.device_to_app.uuid must be a string"),
        "ble.characteristics.device_to_app.uuid",
    );
    let pairing_window_s = transport["ble"]["pairing"]["pairing_window_seconds"]
        .as_integer()
        .expect("ble.pairing.pairing_window_seconds must be an integer");
    // Added after the other keys: point at a stale contracts checkout rather
    // than failing with a bare "index not found".
    let payload_key = |key: &str| {
        transport["ble"]
            .get("payload")
            .and_then(|p| p.get(key))
            .and_then(|v| v.as_integer())
            .unwrap_or_else(|| {
                panic!("transport.toml is missing integer ble.payload.{key}; update the contracts submodule")
            })
    };
    let att_mtu = payload_key("att_mtu");
    let max_chunk_bytes = payload_key("max_chunk_bytes");
    let max_message_bytes = payload_key("max_message_bytes");
    // A notification or write carries the ATT MTU minus the 3-byte ATT header.
    assert!(
        max_chunk_bytes == att_mtu - 3,
        "transport.toml ble.payload.max_chunk_bytes ({max_chunk_bytes}) must be att_mtu - 3 ({})",
        att_mtu - 3
    );
    let frag_key = |key: &str| {
        transport["ble"]
            .get("fragmentation")
            .and_then(|p| p.get(key))
            .and_then(|v| v.as_integer())
            .unwrap_or_else(|| {
                panic!("transport.toml is missing integer ble.fragmentation.{key}; update the contracts submodule")
            })
    };
    let header_bytes = frag_key("header_bytes");
    let last_chunk_flag = frag_key("last_chunk_flag");
    let chunk_index_mask = frag_key("chunk_index_mask");
    let max_chunks = frag_key("max_chunks");
    let crc_bytes = frag_key("crc_bytes");
    let max_chunk_data_bytes = frag_key("max_chunk_data_bytes");
    let min_att_mtu = frag_key("min_att_mtu");
    let reassembly_timeout_ms = frag_key("reassembly_timeout_ms");
    assert!(
        header_bytes == 2
            && last_chunk_flag == 0x80
            && chunk_index_mask == 0x7f
            && max_chunks == chunk_index_mask + 1
            && crc_bytes == 4,
        "transport.toml ble.fragmentation header layout changed; update core_interface::ble"
    );
    assert!(
        max_chunk_data_bytes == max_chunk_bytes - header_bytes,
        "transport.toml ble.fragmentation.max_chunk_data_bytes must be max_chunk_bytes - header_bytes"
    );
    assert!(
        max_chunks * (min_att_mtu - 3 - header_bytes) >= max_message_bytes + crc_bytes,
        "transport.toml min_att_mtu cannot carry max_message_bytes and its CRC in max_chunks chunks"
    );

    let out_dir = std::env::var("OUT_DIR").unwrap();
    let out_path = std::path::Path::new(&out_dir).join("ble_transport.rs");
    std::fs::write(
        &out_path,
        format!(
            "// @generated — do not edit. Source: contracts/opencar/core/v1/transport.toml\n\
             pub const GATT_SERVICE_UUID: u128 = 0x{service_uuid:032x};\n\
             pub const GATT_RX_UUID: u128 = 0x{rx_uuid:032x};\n\
             pub const GATT_TX_UUID: u128 = 0x{tx_uuid:032x};\n\
             pub const BLE_PAIRING_WINDOW_SECONDS: u32 = {pairing_window_s};\n\
             /// ATT MTU the app requests; the BLE stack must support at least this.\n\
             pub const BLE_ATT_MTU: u16 = {att_mtu};\n\
             /// Largest encoded `AppToDevice`/`DeviceToApp` ATT value (one write or\n\
             /// notification): one chunk, header included.\n\
             pub const BLE_MAX_CHUNK_BYTES: usize = {max_chunk_bytes};\n\
             /// Largest reassembled `AppToDevice`/`DeviceToApp` message.\n\
             pub const BLE_MAX_MESSAGE_BYTES: usize = {max_message_bytes};\n\
             /// Chunk header size, in bytes.\n\
             pub const BLE_CHUNK_HEADER_BYTES: usize = {header_bytes};\n\
             /// Chunk header bit set on the last chunk of a message.\n\
             pub const BLE_CHUNK_LAST_FLAG: u8 = {last_chunk_flag};\n\
             /// Chunk header bits holding the chunk index.\n\
             pub const BLE_CHUNK_INDEX_MASK: u8 = {chunk_index_mask};\n\
             /// CRC-32 bytes after the message in the message stream.\n\
             pub const BLE_CRC_BYTES: usize = {crc_bytes};\n\
             /// Most chunks a message can have.\n\
             pub const BLE_MAX_CHUNKS: usize = {max_chunks};\n\
             /// Smallest negotiated ATT MTU that can carry `BLE_MAX_MESSAGE_BYTES`.\n\
             pub const BLE_MIN_ATT_MTU: u16 = {min_att_mtu};\n\
             /// A partial message is dropped if the next chunk is later than this.\n\
             pub const BLE_REASSEMBLY_TIMEOUT_MS: u64 = {reassembly_timeout_ms};\n"
        ),
    )?;

    Ok(())
}

/// `[ble.phone_validation]`: the session limits, shared with the app.
fn generate_phone_validation_constants() -> Result<()> {
    let toml_str = std::fs::read_to_string("../contracts/opencar/core/v1/transport.toml")
        .expect("Failed to read contracts/opencar/core/v1/transport.toml");
    let transport: toml::Value = toml::from_str(&toml_str).expect("Failed to parse transport.toml");
    let key = |key: &str| {
        transport["ble"]
            .get("phone_validation")
            .and_then(|p| p.get(key))
            .and_then(|v| v.as_integer())
            .unwrap_or_else(|| {
                panic!("transport.toml is missing integer ble.phone_validation.{key}; update the contracts submodule")
            })
    };
    let session_seconds = key("session_seconds");
    let code_length = key("code_length");
    let max_code_attempts = key("max_code_attempts");
    let cooldown_seconds = key("cooldown_seconds");
    let result_keep_seconds = key("result_keep_seconds");
    assert!(
        session_seconds > 0 && cooldown_seconds >= 0 && result_keep_seconds >= 0,
        "transport.toml ble.phone_validation durations must not be negative, and session_seconds > 0"
    );
    // The code is drawn from a u32, so at most 9 digits.
    assert!(
        (4..=9).contains(&code_length),
        "transport.toml ble.phone_validation.code_length must be 4 to 9 digits"
    );
    assert!(
        max_code_attempts > 0,
        "transport.toml ble.phone_validation.max_code_attempts must be > 0"
    );

    let out_dir = std::env::var("OUT_DIR").unwrap();
    std::fs::write(
        std::path::Path::new(&out_dir).join("phone_validation.rs"),
        format!(
            "// @generated — do not edit. Source: contracts/opencar/core/v1/transport.toml\n\
             /// Digits in a validation code.\n\
             pub const CODE_LENGTH: usize = {code_length};\n\
             /// Wrong codes a session accepts before it fails.\n\
             pub const MAX_CODE_ATTEMPTS: u32 = {max_code_attempts};\n\
             /// How long a session runs before it times out.\n\
             pub const VALIDATION_SESSION_MS: u64 = {session_seconds} * 1_000;\n\
             /// How long no session can start after one used all its attempts.\n\
             pub const VALIDATION_COOLDOWN_MS: u64 = {cooldown_seconds} * 1_000;\n\
             /// How long an ended session is still reported to its phone, so the app sees how\n\
             /// it ended.\n\
             pub const VALIDATION_RESULT_KEEP_MS: u64 = {result_keep_seconds} * 1_000;\n"
        ),
    )?;
    Ok(())
}

fn parse_uuid(uuid: &str, field: &str) -> u128 {
    let hex: String = uuid.chars().filter(|c| *c != '-').collect();
    assert!(
        hex.len() == 32,
        "transport.toml {field} must be a 128-bit UUID (32 hex digits), got: {uuid}"
    );
    u128::from_str_radix(&hex, 16)
        .unwrap_or_else(|_| panic!("transport.toml {field} is not valid hex: {uuid}"))
}

/// The secure channel's constants (`[secure_channel]`, docs/secure-channel.md), for
/// `secure_channel.rs`, `identity.rs` and `client_keys.rs`.
fn generate_secure_channel_constants() -> Result<()> {
    let toml_str = std::fs::read_to_string("../contracts/opencar/core/v1/transport.toml")
        .expect("Failed to read contracts/opencar/core/v1/transport.toml");
    let transport: toml::Value = toml::from_str(&toml_str).expect("Failed to parse transport.toml");
    let section = transport.get("secure_channel").unwrap_or_else(|| {
        panic!("transport.toml is missing [secure_channel]; update the contracts submodule")
    });
    let int = |key: &str| {
        section
            .get(key)
            .and_then(|v| v.as_integer())
            .unwrap_or_else(|| panic!("transport.toml is missing integer secure_channel.{key}"))
    };
    let string = |key: &str| {
        section
            .get(key)
            .and_then(|v| v.as_str())
            .unwrap_or_else(|| panic!("transport.toml is missing string secure_channel.{key}"))
            .to_string()
    };
    // The wire layout is implemented by hand: a change has to change the code too.
    assert_eq!(
        string("protocol"),
        "Noise_IK_25519_ChaChaPoly_BLAKE2s",
        "secure_channel.protocol changed; update core_interface::noise"
    );
    assert!(
        int("frame_type_handshake_init") == 1
            && int("frame_type_handshake_response") == 2
            && int("frame_type_transport") == 3
            && int("frame_type_unknown_session") == 5
            && int("session_id_bytes") == 4
            && int("counter_bytes") == 8
            && int("stream_length_prefix_bytes") == 2,
        "transport.toml secure_channel frame layout changed; update core_interface::secure_channel"
    );
    let key_id_bytes = int("key_id_bytes");
    assert!(
        (1..=32).contains(&key_id_bytes),
        "secure_channel.key_id_bytes out of range"
    );
    let replay_window = int("replay_window");
    assert!(
        (1..=64).contains(&replay_window),
        "secure_channel.replay_window must fit a 64-bit bitmap"
    );
    let max_plaintext_bytes = int("max_plaintext_bytes");
    // A frame (13-byte header, 16-byte tag) must fit the 2-byte stream length prefix.
    assert!(
        max_plaintext_bytes > 0 && max_plaintext_bytes + 29 <= 0xFFFF,
        "secure_channel.max_plaintext_bytes out of range"
    );
    let max_sessions = int("max_sessions");
    let max_sessions_per_client = int("max_sessions_per_client");
    assert!(
        (1..=255).contains(&max_sessions) && (1..=max_sessions).contains(&max_sessions_per_client),
        "secure_channel session limits out of range"
    );
    let idle_timeout_seconds = int("idle_timeout_seconds");
    let max_session_seconds = int("max_session_seconds");
    let max_session_messages = int("max_session_messages");
    let handshake_timeout_ms = int("handshake_timeout_ms");
    let max_client_label_bytes = int("max_client_label_bytes");
    let max_handshake_inits_per_second = int("max_handshake_inits_per_second");
    assert!(
        idle_timeout_seconds > 0
            && max_session_seconds > 0
            && max_session_messages > 0
            && handshake_timeout_ms > 0
            && (0..=255).contains(&max_client_label_bytes)
            && max_handshake_inits_per_second > 0,
        "secure_channel timeouts and limits out of range"
    );
    let prologue_label = string("prologue_label");

    let out_dir = std::env::var("OUT_DIR").unwrap();
    std::fs::write(
        std::path::Path::new(&out_dir).join("secure_channel.rs"),
        format!(
            "// @generated — do not edit. Source: contracts/opencar/core/v1/transport.toml\n\
             /// Start of the prologue, before a 0x00 byte and the device key ID.\n\
             pub const PROLOGUE_LABEL: &[u8] = b{prologue_label:?};\n\
             /// Bytes of the device key ID, before hex.\n\
             pub const DEVICE_KEY_ID_BYTES: usize = {key_id_bytes};\n\
             /// Transport frames accepted behind the highest counter seen.\n\
             pub const REPLAY_WINDOW: u64 = {replay_window};\n\
             /// Largest plaintext of one transport frame.\n\
             pub const MAX_PLAINTEXT_BYTES: usize = {max_plaintext_bytes};\n\
             /// Sessions the device keeps at once.\n\
             pub const MAX_SESSIONS: usize = {max_sessions};\n\
             /// Sessions one client may have at once.\n\
             pub const MAX_SESSIONS_PER_CLIENT: usize = {max_sessions_per_client};\n\
             /// A session without a valid transport frame for this long ends.\n\
             pub const SESSION_IDLE_TIMEOUT_MS: u64 = {idle_timeout_seconds} * 1_000;\n\
             /// A session ends this long after its handshake.\n\
             pub const MAX_SESSION_MS: u64 = {max_session_seconds} * 1_000;\n\
             /// A session ends after this many transport frames in one direction.\n\
             pub const MAX_SESSION_MESSAGES: u64 = {max_session_messages};\n\
             /// How long a client waits for the handshake response.\n\
             pub const HANDSHAKE_TIMEOUT_MS: u64 = {handshake_timeout_ms};\n\
             /// Longest client label, in UTF-8 bytes.\n\
             pub const MAX_CLIENT_LABEL_BYTES: usize = {max_client_label_bytes};\n\
             /// Handshake inits processed per second at most, all transports together.\n\
             pub const MAX_HANDSHAKE_INITS_PER_SECOND: u32 = {max_handshake_inits_per_second};\n"
        ),
    )
}

/// LAN direct's constants (`[lan]`, docs/lan.md in the contracts), for `lan.rs`.
fn generate_lan_constants() -> Result<()> {
    let toml_str = std::fs::read_to_string("../contracts/opencar/core/v1/transport.toml")
        .expect("Failed to read contracts/opencar/core/v1/transport.toml");
    let transport: toml::Value = toml::from_str(&toml_str).expect("Failed to parse transport.toml");
    let lan = transport.get("lan").unwrap_or_else(|| {
        panic!("transport.toml is missing [lan]; update the contracts submodule")
    });
    let int = |table: &toml::Value, path: &str, key: &str| {
        table
            .get(key)
            .and_then(|v| v.as_integer())
            .unwrap_or_else(|| panic!("transport.toml is missing integer {path}.{key}"))
    };
    let string = |table: &toml::Value, path: &str, key: &str| {
        table
            .get(key)
            .and_then(|v| v.as_str())
            .unwrap_or_else(|| panic!("transport.toml is missing string {path}.{key}"))
            .to_string()
    };
    let mdns = lan
        .get("mdns")
        .expect("transport.toml is missing [lan.mdns]");
    let udp = lan
        .get("udp_discovery")
        .expect("transport.toml is missing [lan.udp_discovery]");
    let tcp_port = int(lan, "lan", "tcp_port");
    let max_clients = int(lan, "lan", "max_clients");
    let version = int(lan, "lan", "protocol_version");
    let system_repeat = int(lan, "lan", "system_state_repeat_ms");
    assert!(
        system_repeat > 0,
        "transport.toml lan.system_state_repeat_ms out of range"
    );
    let udp_port = int(udp, "lan.udp_discovery", "port");
    let max_replies = int(udp, "lan.udp_discovery", "max_replies_per_second");
    assert!(
        (1..=0xFFFF).contains(&tcp_port) && (1..=0xFFFF).contains(&udp_port),
        "transport.toml lan ports out of range"
    );
    assert!(
        (1..=8).contains(&max_clients),
        "transport.toml lan.max_clients out of range"
    );
    assert!(
        (0..=255).contains(&version) && max_replies > 0,
        "transport.toml lan.protocol_version or max_replies_per_second out of range"
    );
    // The probe and reply layouts are implemented by hand: a change has to change the code.
    let probe_magic = string(udp, "lan.udp_discovery", "probe_magic");
    let reply_magic = string(udp, "lan.udp_discovery", "reply_magic");
    assert!(
        probe_magic.len() == 4
            && reply_magic.len() == 4
            && int(udp, "lan.udp_discovery", "probe_bytes") == 15
            && int(udp, "lan.udp_discovery", "reply_bytes") == 17,
        "transport.toml lan.udp_discovery layout changed; update core_interface::lan"
    );
    let service = string(mdns, "lan.mdns", "service");
    let txt_id = string(mdns, "lan.mdns", "txt_key_device_id");
    let txt_version = string(mdns, "lan.mdns", "txt_key_version");

    let out_dir = std::env::var("OUT_DIR").unwrap();
    std::fs::write(
        std::path::Path::new(&out_dir).join("lan.rs"),
        format!(
            "// @generated — do not edit. Source: contracts/opencar/core/v1/transport.toml\n\
             /// TCP port the device listens on for LAN connections.\n\
             pub const LAN_TCP_PORT: u16 = {tcp_port};\n\
             /// LAN connections the device accepts at once.\n\
             pub const LAN_MAX_CLIENTS: usize = {max_clients};\n\
             /// A LAN session gets a system state at least this often (ms), even unchanged.\n\
             pub const LAN_SYSTEM_STATE_REPEAT_MS: u64 = {system_repeat};\n\
             /// Version of the discovery formats (mDNS `v`, the probe's version byte).\n\
             pub const LAN_PROTOCOL_VERSION: u8 = {version};\n\
             /// DNS-SD service type the device announces.\n\
             pub const LAN_MDNS_SERVICE: &str = {service:?};\n\
             /// mDNS TXT key of the device key ID.\n\
             pub const LAN_MDNS_TXT_DEVICE_ID: &str = {txt_id:?};\n\
             /// mDNS TXT key of the protocol version.\n\
             pub const LAN_MDNS_TXT_VERSION: &str = {txt_version:?};\n\
             /// UDP port of the discovery probe.\n\
             pub const LAN_UDP_DISCOVERY_PORT: u16 = {udp_port};\n\
             /// First bytes of a discovery probe.\n\
             pub const LAN_PROBE_MAGIC: &[u8; 4] = b{probe_magic:?};\n\
             /// First bytes of a discovery reply.\n\
             pub const LAN_REPLY_MAGIC: &[u8; 4] = b{reply_magic:?};\n\
             /// Discovery replies sent per second at most.\n\
             pub const LAN_MAX_REPLIES_PER_SECOND: u32 = {max_replies};\n"
        ),
    )
}

/// The MQTT relay's constants (`[mqtt]`, docs/mqtt-relay.md in the contracts), for
/// `relay.rs`.
fn generate_relay_constants() -> Result<()> {
    let toml_str = std::fs::read_to_string("../contracts/opencar/core/v1/transport.toml")
        .expect("Failed to read contracts/opencar/core/v1/transport.toml");
    let transport: toml::Value = toml::from_str(&toml_str).expect("Failed to parse transport.toml");
    let mqtt = transport
        .get("mqtt")
        .expect("transport.toml is missing [mqtt]");
    let int = |key: &str| {
        mqtt.get(key)
            .and_then(|v| v.as_integer())
            .unwrap_or_else(|| panic!("transport.toml is missing integer mqtt.{key}"))
    };
    let string = |key: &str| {
        mqtt.get(key)
            .and_then(|v| v.as_str())
            .unwrap_or_else(|| {
                panic!(
                    "transport.toml is missing string mqtt.{key}; update the contracts submodule"
                )
            })
            .to_string()
    };
    let device_topic = string("device_topic_template");
    let device_filter = string("device_topic_filter");
    let client_topic = string("client_topic_template");
    let client_id = string("device_client_id_template");
    // The relay parses the client key ID from the end of the device topic, and fills the
    // templates by replacing their placeholders: a change of shape has to change the code.
    assert!(
        device_topic.ends_with("/{client_key_id}")
            && device_topic.matches('{').count() == 2
            && device_topic.replace("{client_key_id}", "+") == device_filter
            && client_topic.contains("{device_key_id}")
            && client_topic.ends_with("/{client_key_id}")
            && client_id.matches('{').count() == 1
            && client_id.contains("{device_key_id}"),
        "transport.toml mqtt topic layout changed; update core_interface::relay"
    );
    assert!(
        int("qos") == 1 && mqtt.get("retain").and_then(|v| v.as_bool()) == Some(false),
        "transport.toml mqtt.qos or mqtt.retain changed; update the boards' MQTT drivers"
    );
    let heartbeat = int("heartbeat_seconds");
    let activity = int("activity_window_seconds");
    let min_state = int("min_state_interval_ms");
    let idle_state = int("idle_state_interval_seconds");
    let system_repeat = int("system_state_repeat_ms");
    assert!(
        heartbeat > 0
            && activity > heartbeat
            && min_state >= 0
            && idle_state > 0
            && system_repeat > 0,
        "transport.toml mqtt relay timing out of range"
    );

    let out_dir = std::env::var("OUT_DIR").unwrap();
    std::fs::write(
        std::path::Path::new(&out_dir).join("relay.rs"),
        format!(
            "// @generated — do not edit. Source: contracts/opencar/core/v1/transport.toml\n\
             /// Client -> device topic template (`{{device_key_id}}`, `{{client_key_id}}`).\n\
             pub const RELAY_DEVICE_TOPIC_TEMPLATE: &str = {device_topic:?};\n\
             /// The filter the device subscribes to (`{{device_key_id}}`).\n\
             pub const RELAY_DEVICE_TOPIC_FILTER: &str = {device_filter:?};\n\
             /// Device -> client topic template (`{{device_key_id}}`, `{{client_key_id}}`).\n\
             pub const RELAY_CLIENT_TOPIC_TEMPLATE: &str = {client_topic:?};\n\
             /// The device's MQTT client ID template (`{{device_key_id}}`).\n\
             pub const RELAY_DEVICE_CLIENT_ID_TEMPLATE: &str = {client_id:?};\n\
             /// A session with an inbound frame this recently is active.\n\
             pub const RELAY_ACTIVITY_WINDOW_MS: u64 = {activity} * 1_000;\n\
             /// An active session gets a basic state at most this often.\n\
             pub const RELAY_MIN_STATE_INTERVAL_MS: u64 = {min_state};\n\
             /// An idle session gets the newest basic state this often.\n\
             pub const RELAY_IDLE_STATE_INTERVAL_MS: u64 = {idle_state} * 1_000;\n\
             /// A relay session gets a system state at least this often (ms), even unchanged.\n\
             pub const RELAY_SYSTEM_STATE_REPEAT_MS: u64 = {system_repeat};\n"
        ),
    )
}

/// The limits of the broker settings set over BLE (`[mqtt.broker_settings]`,
/// docs/mqtt-relay.md in the contracts), for `mqtt_broker.rs`.
fn generate_broker_settings_constants() -> Result<()> {
    let toml_str = std::fs::read_to_string("../contracts/opencar/core/v1/transport.toml")
        .expect("Failed to read contracts/opencar/core/v1/transport.toml");
    let transport: toml::Value = toml::from_str(&toml_str).expect("Failed to parse transport.toml");
    let settings = transport
        .get("mqtt")
        .and_then(|m| m.get("broker_settings"))
        .expect("transport.toml is missing [mqtt.broker_settings]; update the contracts submodule");
    let int = |key: &str| {
        let v = settings
            .get(key)
            .and_then(|v| v.as_integer())
            .unwrap_or_else(|| {
                panic!("transport.toml is missing integer mqtt.broker_settings.{key}")
            });
        assert!(
            v > 0 && v <= 4096,
            "transport.toml mqtt.broker_settings.{key} out of range"
        );
        v
    };
    assert_eq!(
        int("pinned_public_key_bytes"),
        32,
        "transport.toml mqtt.broker_settings.pinned_public_key_bytes changed; update core_interface::mqtt_broker"
    );
    let out_dir = std::env::var("OUT_DIR").unwrap();
    std::fs::write(
        std::path::Path::new(&out_dir).join("broker_settings.rs"),
        format!(
            "// @generated — do not edit. Source: contracts/opencar/core/v1/transport.toml\n\
             /// Longest broker URL set over BLE, in bytes.\n\
             pub const MQTT_MAX_URL_BYTES: usize = {};\n\
             /// Longest username, in bytes.\n\
             pub const MQTT_MAX_USERNAME_BYTES: usize = {};\n\
             /// Longest password, in bytes.\n\
             pub const MQTT_MAX_PASSWORD_BYTES: usize = {};\n\
             /// Longest CA certificate (DER), in bytes.\n\
             pub const MQTT_MAX_CA_CERTIFICATE_BYTES: usize = {};\n",
            int("max_url_bytes"),
            int("max_username_bytes"),
            int("max_password_bytes"),
            int("max_ca_certificate_bytes"),
        ),
    )
}

/// `[sealed_state]` and the state topic of `[mqtt]`: the sealed retained state
/// (docs/sealed-state.md in the contracts).
fn generate_sealed_state_constants() -> Result<()> {
    let toml_str = std::fs::read_to_string("../contracts/opencar/core/v1/transport.toml")
        .expect("Failed to read contracts/opencar/core/v1/transport.toml");
    let transport: toml::Value = toml::from_str(&toml_str).expect("Failed to parse transport.toml");
    let sealed = transport
        .get("sealed_state")
        .expect("transport.toml is missing [sealed_state]; update the contracts submodule");
    let int = |key: &str| {
        sealed
            .get(key)
            .and_then(|v| v.as_integer())
            .unwrap_or_else(|| panic!("transport.toml is missing integer sealed_state.{key}"))
    };
    let mqtt = &transport["mqtt"];
    let topic = mqtt
        .get("state_topic_template")
        .and_then(|v| v.as_str())
        .expect("transport.toml is missing string mqtt.state_topic_template");
    assert!(
        topic.matches('{').count() == 1 && topic.contains("{device_key_id}"),
        "transport.toml mqtt.state_topic_template layout changed; update core_interface::sealed_state"
    );
    assert!(
        mqtt.get("state_qos").and_then(|v| v.as_integer()) == Some(1)
            && mqtt.get("state_retain").and_then(|v| v.as_bool()) == Some(true),
        "transport.toml mqtt.state_qos or mqtt.state_retain changed; update the boards' MQTT drivers"
    );
    let frame_type = transport["secure_channel"]
        .get("frame_type_sealed_state")
        .and_then(|v| v.as_integer())
        .expect("transport.toml is missing integer secure_channel.frame_type_sealed_state");
    // The layout the code builds by hand: XChaCha20-Poly1305 with its usual sizes.
    assert!(
        sealed.get("aead").and_then(|v| v.as_str()) == Some("XChaCha20-Poly1305")
            && int("key_bytes") == 32
            && int("epoch_bytes") == 4
            && int("nonce_bytes") == 24
            && int("tag_bytes") == 16,
        "transport.toml [sealed_state] frame layout changed; update core_interface::sealed_state"
    );
    let max_plaintext = int("max_plaintext_bytes");
    let min_interval = int("min_interval_seconds");
    let refresh = int("refresh_seconds");
    assert!(
        min_interval > 0 && refresh > min_interval && max_plaintext > 0,
        "transport.toml [sealed_state] timing out of range"
    );

    let out_dir = std::env::var("OUT_DIR").unwrap();
    std::fs::write(
        std::path::Path::new(&out_dir).join("sealed_state.rs"),
        format!(
            "// @generated — do not edit. Source: contracts/opencar/core/v1/transport.toml\n\
             /// The retained state topic template (`{{device_key_id}}`).\n\
             pub const SEALED_STATE_TOPIC_TEMPLATE: &str = {topic:?};\n\
             /// Frame byte 0 of a sealed state.\n\
             pub const FRAME_SEALED_STATE: u8 = {frame_type};\n\
             /// Largest plaintext of a sealed state.\n\
             pub const SEALED_STATE_MAX_PLAINTEXT_BYTES: usize = {max_plaintext};\n\
             /// A changed basic state is published at most this often.\n\
             pub const SEALED_STATE_MIN_INTERVAL_MS: u64 = {min_interval} * 1_000;\n\
             /// The state is published again at least this often while unchanged.\n\
             pub const SEALED_STATE_REFRESH_MS: u64 = {refresh} * 1_000;\n"
        ),
    )
}

/// The limits of the WiFi network set over BLE and of a scan (`[wifi]`,
/// docs/device-network.md in the contracts), for `wifi.rs`.
fn generate_firmware_update_constants() -> Result<()> {
    let toml_str = std::fs::read_to_string("../contracts/opencar/core/v1/transport.toml")
        .expect("Failed to read contracts/opencar/core/v1/transport.toml");
    let transport: toml::Value = toml::from_str(&toml_str).expect("Failed to parse transport.toml");
    let update = transport
        .get("firmware_update")
        .expect("transport.toml is missing [firmware_update]; update the contracts submodule");
    let int = |key: &str| {
        let v = update
            .get(key)
            .and_then(|v| v.as_integer())
            .unwrap_or_else(|| panic!("transport.toml is missing integer firmware_update.{key}"));
        assert!(v > 0, "transport.toml firmware_update.{key} out of range");
        v
    };
    let label = update
        .get("signature_label")
        .and_then(|v| v.as_str())
        .expect("transport.toml is missing string firmware_update.signature_label");
    let (max_manifest, max_data, in_flight, idle_ms) = (
        int("max_manifest_bytes"),
        int("max_data_bytes"),
        int("max_data_in_flight"),
        int("idle_timeout_seconds") * 1000,
    );
    // The boards write whole words of flash.
    assert!(
        max_data % 4 == 0,
        "transport.toml firmware_update.max_data_bytes must be a multiple of 4"
    );
    let out_dir = std::env::var("OUT_DIR").unwrap();
    std::fs::write(
        std::path::Path::new(&out_dir).join("firmware_update.rs"),
        format!(
            "// @generated — do not edit. Source: contracts/opencar/core/v1/transport.toml\n\
             /// Signed before the manifest, with a zero byte between them.\n\
             pub const FIRMWARE_SIGNATURE_LABEL: &str = {label:?};\n\
             /// Longest signed manifest, in bytes.\n\
             pub const FIRMWARE_MAX_MANIFEST_BYTES: usize = {max_manifest};\n\
             /// Image bytes per data command, exactly, but for the last one.\n\
             pub const FIRMWARE_MAX_DATA_BYTES: usize = {max_data};\n\
             /// Data commands the app may have sent without an answer.\n\
             pub const FIRMWARE_MAX_DATA_IN_FLIGHT: usize = {in_flight};\n\
             /// An update that got nothing for this long is dropped.\n\
             pub const FIRMWARE_IDLE_TIMEOUT_MS: u64 = {idle_ms};\n"
        ),
    )?;
    Ok(())
}

fn generate_wifi_constants() -> Result<()> {
    let toml_str = std::fs::read_to_string("../contracts/opencar/core/v1/transport.toml")
        .expect("Failed to read contracts/opencar/core/v1/transport.toml");
    let transport: toml::Value = toml::from_str(&toml_str).expect("Failed to parse transport.toml");
    let wifi = transport
        .get("wifi")
        .expect("transport.toml is missing [wifi]; update the contracts submodule");
    let int = |key: &str| {
        let v = wifi
            .get(key)
            .and_then(|v| v.as_integer())
            .unwrap_or_else(|| panic!("transport.toml is missing integer wifi.{key}"));
        assert!(v > 0 && v <= 255, "transport.toml wifi.{key} out of range");
        v
    };
    let (max_ssid, min_password, max_password, max_results) = (
        int("max_ssid_bytes"),
        int("min_password_bytes"),
        int("max_password_bytes"),
        int("max_scan_results"),
    );
    assert!(
        max_ssid == 32 && min_password == 8 && max_password == 64,
        "transport.toml [wifi] password or SSID limits changed; update core_interface::wifi"
    );
    let out_dir = std::env::var("OUT_DIR").unwrap();
    std::fs::write(
        std::path::Path::new(&out_dir).join("wifi_settings.rs"),
        format!(
            "// @generated — do not edit. Source: contracts/opencar/core/v1/transport.toml\n\
             /// Longest SSID, in bytes.\n\
             pub const WIFI_MAX_SSID_BYTES: usize = {max_ssid};\n\
             /// Shortest WPA passphrase, in bytes.\n\
             pub const WIFI_MIN_PASSWORD_BYTES: usize = {min_password};\n\
             /// Longest password (64 hex digits is the raw key), in bytes.\n\
             pub const WIFI_MAX_PASSWORD_BYTES: usize = {max_password};\n\
             /// Most networks a scan answers with.\n\
             pub const WIFI_MAX_SCAN_RESULTS: usize = {max_results};\n"
        ),
    )?;
    Ok(())
}
