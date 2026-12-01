use std::io::Result;

fn main() -> Result<()> {
    println!("cargo:rerun-if-changed=../contracts/opencar/core/v1/core.proto");
    println!("cargo:rerun-if-changed=../contracts/opencar/core/v1/system.proto");
    println!("cargo:rerun-if-changed=../contracts/opencar/core/v1/transport.toml");

    // `BTreeMap` for proto maps: the default `HashMap` needs std, and this crate is no_std.
    prost_build::Config::new().btree_map(["."]).compile_protos(
        &["../contracts/opencar/core/v1/core.proto"],
        &["../contracts/"],
    )?;

    generate_ble_transport_constants()?;
    generate_phone_validation_constants()?;
    generate_secure_channel_constants()?;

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
    assert!(
        idle_timeout_seconds > 0
            && max_session_seconds > 0
            && max_session_messages > 0
            && handshake_timeout_ms > 0
            && (0..=255).contains(&max_client_label_bytes),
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
             pub const MAX_CLIENT_LABEL_BYTES: usize = {max_client_label_bytes};\n"
        ),
    )
}
