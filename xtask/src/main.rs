use serde::Deserialize;
use std::env;
use std::fs;
use std::path::Path;
use std::process::{Command, exit};

// ==========================================
// 1. TOML Configuration Data Models
// ==========================================

#[derive(Deserialize)]
pub struct Config {
    pub target: TargetConfig,
    pub hardware: toml::Value,
    pub network: NetworkConfig,
    /// Populated at runtime from `[workspace.dependencies]` in the root `Cargo.toml`.
    /// Not deserialized from `config.toml` — set manually after parsing.
    #[serde(skip, default = "default_empty_toml_table")]
    pub workspace_deps: toml::Value,
    /// Populated at runtime from `[patch]` in the root `Cargo.toml`.
    #[serde(skip, default = "default_empty_toml_table")]
    pub workspace_patch: toml::Value,
    /// `--production`: a release image. Set from the command line, not `config.toml`.
    #[serde(skip)]
    pub production: bool,
    #[serde(default)]
    pub debug: DebugConfig,
}

/// Development-only options (`[debug]`). xtask refuses them in builds they don't belong
/// in (see `check_debug_options`).
#[derive(Deserialize, Default)]
#[serde(deny_unknown_fields)]
pub struct DebugConfig {
    /// Starts the vehicle's state simulation at boot, for boards with no other way to
    /// switch it on (the PC board also has `POST /simulate`). Needs `--debug`: the
    /// simulation is only compiled into debug builds.
    #[serde(default)]
    pub start_simulation: bool,
}

/// Checks the `[debug]` options against the build: none of them may reach a production
/// image, and the simulation can only start in a debug build, the only one it is
/// compiled into. `builds_image` is false for commands that only lint or test.
pub fn check_debug_options(
    debug: &DebugConfig,
    production: bool,
    release: bool,
    builds_image: bool,
) -> Result<(), String> {
    if debug.start_simulation {
        if production {
            return Err("[debug].start_simulation can't be used in a --production build".into());
        }
        if release && builds_image {
            return Err(
                "[debug].start_simulation needs --debug: the simulation is only \
                        compiled into debug builds"
                    .into(),
            );
        }
    }
    Ok(())
}

/// The lines the generated `main.rs` runs after `core_interface::init`. A `--production`
/// build declares itself, which removes the CAN dev write lock; every other build keeps
/// the lock (one more condition before the device may transmit). See docs/can.md.
/// `[debug].start_simulation` switches the vehicle's simulation on; the line is
/// `cfg`-gated like the simulation itself, so a release lint still compiles.
pub fn build_kind_init(config: &Config) -> String {
    let mut init = String::new();
    if config.production {
        init.push_str("    core_interface::declare_production_build();\n");
    }
    if config.debug.start_simulation {
        init.push_str(
            "    #[cfg(debug_assertions)]\n    core_interface::set_simulation_enabled(true);\n",
        );
    }
    init
}

fn default_empty_toml_table() -> toml::Value {
    toml::Value::Table(Default::default())
}

#[derive(Deserialize)]
pub struct TargetConfig {
    #[serde(default)]
    pub board: Option<String>, // e.g., "esp" or "pc"
    pub platform: String,
    pub hardware_profile: Option<String>,
}

fn merge_toml(base: &mut toml::Value, override_val: &toml::Value) {
    match (base, override_val) {
        (toml::Value::Table(base_map), toml::Value::Table(override_map)) => {
            for (k, v) in override_map {
                if base_map.contains_key(k) {
                    merge_toml(base_map.get_mut(k).unwrap(), v);
                } else {
                    base_map.insert(k.clone(), v.clone());
                }
            }
        }
        (b, o) => {
            *b = o.clone();
        }
    }
}

#[derive(Deserialize)]
pub struct NetworkConfig {
    pub mqtt: MqttConfig,
    #[serde(default)]
    pub wifi: WifiConfig,
    #[serde(default)]
    pub can_logger: CanLoggerConfig,
    #[serde(default)]
    pub lan: LanConfig,
    #[serde(default)]
    pub lte: LteConfig,
}

/// LAN direct: the app connects to the device over TCP on the local network, through the
/// secure channel (docs/lan.md). Off by default.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LanConfig {
    #[serde(default)]
    pub enabled: bool,
    /// The TCP port; the contract's (`[lan] tcp_port`) when unset.
    pub port: Option<u16>,
    /// Announce the device over mDNS. The UDP probe and a manual address work without it.
    #[serde(default = "lan_mdns_default")]
    pub mdns: bool,
}

impl Default for LanConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            port: None,
            mdns: lan_mdns_default(),
        }
    }
}

fn lan_mdns_default() -> bool {
    true
}

impl LanConfig {
    /// The port as a Rust expression for a generated `main.rs`.
    pub fn port_expr(&self) -> String {
        match self.port {
            Some(port) => port.to_string(),
            None => "core_interface::LAN_TCP_PORT".into(),
        }
    }
}

/// LTE uplink settings: the SIM's, not the board's (the modem's wiring is in the
/// board's `[hardware.<board>.modem]`). Off by default.
#[derive(Deserialize, Default)]
#[serde(deny_unknown_fields)]
pub struct LteConfig {
    #[serde(default)]
    pub enabled: bool,
    /// The carrier's access point name.
    pub apn: Option<String>,
    /// PAP credentials for PPP; most carriers don't need any.
    #[serde(default)]
    pub username: String,
    #[serde(default)]
    pub password: String,
    /// Empty when the SIM has no PIN.
    #[serde(default)]
    pub sim_pin: String,
}

/// SavvyCAN network logger. Off by default: the port is open to the whole network and
/// has no authentication.
#[derive(Deserialize)]
pub struct CanLoggerConfig {
    #[serde(default)]
    pub enabled: bool,
    #[serde(default = "can_logger_port_default")]
    pub port: u16,
}

impl Default for CanLoggerConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            port: can_logger_port_default(),
        }
    }
}

fn can_logger_port_default() -> u16 {
    23
}

#[derive(Deserialize, Default)]
pub struct WifiConfig {
    #[serde(default = "wifi_enabled_default")]
    pub enabled: bool,
    pub ssid: Option<String>,
    pub password: Option<String>,
}

fn wifi_enabled_default() -> bool {
    true
}

#[derive(Deserialize)]
pub struct MqttConfig {
    /// The built-in broker, a development default used while no broker is set over BLE
    /// (docs/mqtt-relay.md). Empty for none.
    #[serde(default)]
    pub broker_url: String,
    /// ESP: build TLS in (`mqtts://`, about 540 KB of flash), so a `mqtts://` broker can be
    /// set over BLE. Required with LTE.
    #[serde(default = "tls_support_default")]
    pub tls_support: bool,
    /// No longer used: the device's MQTT client ID is its device key ID
    /// (docs/mqtt-relay.md in the contracts). Only read to warn about it.
    pub client_id: Option<String>,
    #[serde(default = "auth_mode_default")]
    pub auth_mode: String,
    // Used for mTLS
    pub ca_cert_file: Option<String>,
    pub client_cert_file: Option<String>,
    pub client_key_file: Option<String>,
    // Used for basic auth
    pub username: Option<String>,
    pub password: Option<String>,
}

fn tls_support_default() -> bool {
    true
}

fn auth_mode_default() -> String {
    "basic".to_string()
}

#[derive(Deserialize)]
pub struct TransportConfig {
    pub ble: TransportBle,
}

#[derive(Deserialize)]
pub struct TransportBle {
    pub service: TransportBleService,
    pub characteristics: TransportBleCharacteristics,
    pub pairing: TransportBlePairing,
}

#[derive(Deserialize)]
pub struct TransportBlePairing {
    pub pairing_window_seconds: u32,
    pub first_setup_pairing_window_seconds: u32,
    pub power_cycle_reset_short_boots: u8,
    pub power_cycle_reset_uptime_seconds: u32,
}

#[derive(Deserialize)]
pub struct TransportBleService {
    pub name: String,
    pub uuid: String,
}

#[derive(Deserialize)]
pub struct TransportBleCharacteristics {
    pub app_to_device: TransportBleCharacteristic,
    pub device_to_app: TransportBleCharacteristic,
}

#[derive(Deserialize)]
pub struct TransportBleCharacteristic {
    pub uuid: String,
    pub payload: String,
    pub properties: Vec<String>,
    pub direction: String,
}

/// The root `Cargo.toml`'s `[patch]` table, rendered for a generated crate's
/// Cargo.toml so it resolves the same patched crates as the workspace.
pub fn workspace_patch_section(config: &Config) -> String {
    let mut root = toml::Table::new();
    root.insert("patch".into(), config.workspace_patch.clone());
    format!(
        "\n{}",
        toml::to_string(&root).expect("Failed to serialize [patch] table")
    )
}

/// Returns the version string for a `[workspace.dependencies]` entry.
/// Handles both `dep = "1.2.3"` (plain string) and `dep = { version = "1.2.3", ... }` (table).
pub fn ws_dep_version(workspace_deps: &toml::Value, name: &str) -> String {
    let dep = workspace_deps.get(name).unwrap_or_else(|| {
        panic!(
            "Missing workspace dependency '{}'. Add it to [workspace.dependencies] in Cargo.toml.",
            name
        )
    });
    if let Some(s) = dep.as_str() {
        s.to_string()
    } else if let Some(v) = dep.get("version").and_then(|v| v.as_str()) {
        v.to_string()
    } else {
        panic!("Workspace dependency '{}' has no 'version' field.", name)
    }
}

/// Reads `contracts/opencar/cars/<platform>/v1/meta.toml` and returns `(platform_id, can_bus_count)`.
/// `platform` is the hyphenated name from `config.toml` (e.g. `"virtual-car"`).
pub fn load_platform_meta(platform: &str) -> (u32, usize) {
    #[derive(Deserialize)]
    struct PlatformMeta {
        platform_id: String,
        can_bus_count: usize,
    }
    let platform_underscore = platform.replace('-', "_");
    let meta_path = format!(
        "contracts/opencar/cars/{}/v1/meta.toml",
        platform_underscore
    );
    let meta_str = fs::read_to_string(&meta_path)
        .unwrap_or_else(|_| panic!("Could not read platform meta: {}", meta_path));
    let meta: PlatformMeta = toml::from_str(&meta_str).expect("Invalid platform meta.toml format");
    let hex = meta
        .platform_id
        .trim_start_matches("0x")
        .trim_start_matches("0X");
    let platform_id = u32::from_str_radix(hex, 16).expect("Invalid platform_id hex in meta.toml");
    (platform_id, meta.can_bus_count)
}

/// Reads `cars/<platform>/Cargo.toml` and returns `(crate_name, crate_ident)`.
/// `crate_ident` has hyphens replaced by underscores so it is valid in generated Rust code.
pub fn load_vehicle_crate_info(platform: &str) -> (String, String) {
    let path = format!("cars/{}/Cargo.toml", platform);
    let cargo_str = fs::read_to_string(&path)
        .unwrap_or_else(|_| panic!("Could not read vehicle Cargo.toml: {}", path));
    let cargo: toml::Value = toml::from_str(&cargo_str).expect("Invalid vehicle Cargo.toml");
    let name = cargo["package"]["name"]
        .as_str()
        .expect("Missing [package.name] in vehicle Cargo.toml")
        .to_string();
    let ident = name.replace('-', "_");
    (name, ident)
}

/// What a vehicle expects of one of its CAN buses, from
/// `[[package.metadata.opencar.can_buses]]` in `cars/<platform>/Cargo.toml`
/// (in bus order, matching the board's `can_buses` entries).
#[derive(Debug, PartialEq, Eq)]
pub struct VehicleCanBus {
    /// Nominal bitrate in bit/s, e.g. 500000.
    pub bitrate: u32,
    /// The bus carries CAN-FD frames: it never leaves listen-only mode.
    pub fd: bool,
}

/// Reads the per-bus expectations the vehicle declares. A vehicle that declares
/// none (e.g. the virtual car) gets no checks and no FD guard.
pub fn load_vehicle_can_buses(platform: &str) -> Vec<VehicleCanBus> {
    let path = format!("cars/{}/Cargo.toml", platform);
    let cargo_str = fs::read_to_string(&path)
        .unwrap_or_else(|_| panic!("Could not read vehicle Cargo.toml: {}", path));
    let cargo: toml::Value = toml::from_str(&cargo_str).expect("Invalid vehicle Cargo.toml");
    parse_vehicle_can_buses(&cargo).unwrap_or_else(|e| {
        eprintln!("\u{274c} {}: {}", path, e);
        exit(1);
    })
}

fn parse_vehicle_can_buses(cargo: &toml::Value) -> Result<Vec<VehicleCanBus>, String> {
    let Some(buses) = cargo
        .get("package")
        .and_then(|p| p.get("metadata"))
        .and_then(|m| m.get("opencar"))
        .and_then(|o| o.get("can_buses"))
    else {
        return Ok(Vec::new());
    };
    let buses = buses
        .as_array()
        .ok_or("[[package.metadata.opencar.can_buses]] must be an array of tables")?;
    buses
        .iter()
        .enumerate()
        .map(|(i, bus)| {
            let bitrate = bus
                .get("bitrate")
                .and_then(|v| v.as_integer())
                .and_then(|v| u32::try_from(v).ok())
                .ok_or(format!("can_buses entry {i} needs an integer 'bitrate'"))?;
            let fd = bus.get("fd").and_then(|v| v.as_bool()).unwrap_or(false);
            Ok(VehicleCanBus { bitrate, fd })
        })
        .collect()
}

/// Checks the bitrate configured for a bus against what the vehicle expects.
pub fn check_can_bitrate(
    bus_id: usize,
    configured: u32,
    expected: Option<&VehicleCanBus>,
) -> Result<(), String> {
    match expected {
        Some(e) if e.bitrate != configured => Err(format!(
            "CAN bus {bus_id} is configured for {configured} bit/s but the vehicle expects {} bit/s.",
            e.bitrate
        )),
        _ => Ok(()),
    }
}

/// Emits the `declare_can_fd_bus` calls for the buses the vehicle declares as CAN-FD.
pub fn generate_fd_bus_declarations(buses: &[VehicleCanBus], bus_count: usize) -> String {
    buses
        .iter()
        .take(bus_count)
        .enumerate()
        .filter(|(_, b)| b.fd)
        .map(|(i, _)| format!("    core_interface::declare_can_fd_bus({i});\n"))
        .collect()
}

/// How the device secures its connection to the broker, from `[network.mqtt]`. The relay's
/// frames are end-to-end encrypted either way: this only protects the broker password and
/// hides who talks to the device from the network (docs/mqtt-relay.md in the contracts).
#[derive(Debug, PartialEq)]
pub enum MqttSecurity {
    /// `mqtt://`: plain TCP. The broker password and the topics travel unencrypted.
    Plain,
    /// `mqtts://`: TLS, the broker verified against `ca`. With `client` (`auth_mode =
    /// "mtls"`) the device also presents its certificate and key.
    Tls {
        ca: String,
        client: Option<(String, String)>,
    },
}

/// Checks the MQTT security settings. `file_exists` gets each certificate path as
/// written in config.toml (relative to the firmware directory, or absolute).
pub fn mqtt_security(
    mqtt: &MqttConfig,
    file_exists: impl Fn(&str) -> bool,
) -> Result<MqttSecurity, String> {
    let tls = mqtt.broker_url.starts_with("mqtts://");
    let mtls = match mqtt.auth_mode.as_str() {
        "none" | "basic" => false,
        "mtls" => true,
        other => {
            return Err(format!(
                "[network.mqtt].auth_mode must be \"none\", \"basic\" or \"mtls\", got \"{other}\""
            ));
        }
    };
    if !tls {
        if mtls {
            return Err(
                "[network.mqtt].auth_mode = \"mtls\" needs a mqtts:// broker_url".to_string(),
            );
        }
        return Ok(MqttSecurity::Plain);
    }
    let file = |value: &Option<String>, key: &str| -> Result<String, String> {
        let path = value.as_deref().filter(|p| !p.is_empty()).ok_or_else(|| {
            format!("[network.mqtt].{key} is required with a mqtts:// broker_url")
        })?;
        if !file_exists(path) {
            return Err(format!("[network.mqtt].{key}: {path} not found"));
        }
        Ok(path.to_string())
    };
    let ca = file(&mqtt.ca_cert_file, "ca_cert_file")?;
    let client = if mtls {
        Some((
            file(&mqtt.client_cert_file, "client_cert_file")?,
            file(&mqtt.client_key_file, "client_key_file")?,
        ))
    } else {
        None
    };
    Ok(MqttSecurity::Tls { ca, client })
}

/// The generated `MQTT_TLS` constant (`Option<core_interface::MqttTls>`), and the
/// username and password to send. `none` and mTLS send none: with mTLS the broker takes
/// the device's identity from its certificate.
pub fn mqtt_security_code(mqtt: &MqttConfig, security: &MqttSecurity) -> (String, String, String) {
    // Paths are relative to the generated `.app_build/src/main.rs`, hence `../../`.
    let include = |path: &str| {
        let path = if Path::new(path).is_absolute() {
            path.to_string()
        } else {
            format!("../../{path}")
        };
        format!("include_bytes!(\"{}\")", escape_rust_string(&path))
    };
    let basic = mqtt.auth_mode == "basic";
    let user = || escape_rust_string(mqtt.username.as_deref().filter(|_| basic).unwrap_or(""));
    let pass = || escape_rust_string(mqtt.password.as_deref().filter(|_| basic).unwrap_or(""));
    match security {
        MqttSecurity::Plain => (
            "#[allow(dead_code)]\nconst MQTT_TLS: Option<core_interface::MqttTls> = None;"
                .to_string(),
            user(),
            pass(),
        ),
        MqttSecurity::Tls { ca, client } => {
            let client_code = match client {
                Some((cert, key)) => format!(
                    "Some(core_interface::MqttClientCert {{\n\
                     \x20       cert_pem: {},\n\
                     \x20       key_pem: {},\n\
                     \x20   }})",
                    include(cert),
                    include(key)
                ),
                None => "None".to_string(),
            };
            let code = format!(
                "#[allow(dead_code)]\n\
                 const MQTT_TLS: Option<core_interface::MqttTls> = Some(core_interface::MqttTls {{\n\
                 \x20   ca_pem: {},\n\
                 \x20   client: {},\n\
                 }});",
                include(ca),
                client_code
            );
            if client.is_some() {
                (code, String::new(), String::new())
            } else {
                (code, user(), pass())
            }
        }
    }
}

/// `mqtt_security` against the files on disk, exiting on an error.
pub fn checked_mqtt_security(config: &Config) -> MqttSecurity {
    let mqtt = &config.network.mqtt;
    let security = mqtt_security(mqtt, |p| Path::new(p).is_file()).unwrap_or_else(|e| {
        eprintln!("\u{274c} {e}");
        exit(1);
    });
    if mqtt.client_id.is_some() {
        eprintln!(
            "\u{26a0}\u{fe0f}  [network.mqtt].client_id is no longer used: the device connects with its \
             device key ID. Remove it from config.toml."
        );
    }
    if !mqtt.broker_url.is_empty() {
        // Exits on a malformed URL.
        let _ = parse_broker_url(&mqtt.broker_url);
    }
    if security == MqttSecurity::Plain && !mqtt.broker_url.is_empty() {
        eprintln!(
            "\u{2139}\u{fe0f}  MQTT uses plain TCP ({}): the car's state and commands stay end-to-end \
             encrypted, but the broker password and who talks to the device are visible on the \
             network. Use mqtts:// for a broker outside your own network (docs/mqtt-relay.md).",
            mqtt.broker_url
        );
    }
    security
}

/// Strips the scheme from a broker URL and returns `(host, port)` as strings.
/// Falls back to port 1883 for `mqtt://` and 8883 for `mqtts://`.
pub fn parse_broker_url(url: &str) -> (String, u16) {
    let (scheme, rest) = if let Some(r) = url.strip_prefix("mqtts://") {
        ("mqtts", r)
    } else if let Some(r) = url.strip_prefix("mqtt://") {
        ("mqtt", r)
    } else {
        eprintln!(
            "broker_url must start with mqtt:// or mqtts://, got: {}",
            url
        );
        std::process::exit(1);
    };
    let default_port: u16 = if scheme == "mqtts" { 8883 } else { 1883 };
    // strip any path component
    let host_port = rest.split('/').next().unwrap_or(rest);
    if let Some(colon) = host_port.rfind(':') {
        let host = &host_port[..colon];
        let port_str = &host_port[colon + 1..];
        let port = port_str.parse::<u16>().unwrap_or_else(|_| {
            eprintln!("Invalid port in broker_url: {}", port_str);
            std::process::exit(1);
        });
        (host.to_string(), port)
    } else {
        (host_port.to_string(), default_port)
    }
}

pub fn load_transport_contract() -> TransportConfig {
    let path = "contracts/opencar/core/v1/transport.toml";
    let content = fs::read_to_string(path)
        .unwrap_or_else(|_| panic!("Failed to read transport contract: {}", path));
    toml::from_str(&content).expect("Failed to parse transport.toml")
}

pub fn escape_rust_string(value: &str) -> String {
    value.replace('\\', "\\\\").replace('"', "\\\"")
}

pub fn parse_uuid_u128(uuid: &str, field_name: &str) -> u128 {
    let hex: String = uuid.chars().filter(|c| *c != '-').collect();
    if hex.len() != 32 {
        eprintln!(
            "transport.toml {} must be a 128-bit UUID, got: {}",
            field_name, uuid
        );
        exit(1);
    }
    u128::from_str_radix(&hex, 16).unwrap_or_else(|_| {
        eprintln!(
            "transport.toml {} is not valid hex UUID: {}",
            field_name, uuid
        );
        exit(1);
    })
}

pub fn validate_ble_transport_contract(transport: &TransportConfig) {
    let app_to_device = &transport.ble.characteristics.app_to_device;
    let device_to_app = &transport.ble.characteristics.device_to_app;

    if app_to_device.payload != "opencar.core.v1.AppToDevice" {
        eprintln!(
            "transport.toml ble.characteristics.app_to_device.payload must be opencar.core.v1.AppToDevice"
        );
        exit(1);
    }
    if app_to_device.direction != "app -> device" {
        eprintln!(
            "transport.toml ble.characteristics.app_to_device.direction must be 'app -> device'"
        );
        exit(1);
    }
    if app_to_device.properties.len() != 2
        || !app_to_device.properties.iter().any(|p| p == "write")
        || !app_to_device
            .properties
            .iter()
            .any(|p| p == "write_without_response")
    {
        eprintln!(
            "transport.toml ble.characteristics.app_to_device.properties must be [\"write\", \"write_without_response\"]"
        );
        exit(1);
    }

    if device_to_app.payload != "opencar.core.v1.DeviceToApp" {
        eprintln!(
            "transport.toml ble.characteristics.device_to_app.payload must be opencar.core.v1.DeviceToApp"
        );
        exit(1);
    }
    if device_to_app.direction != "device -> app" {
        eprintln!(
            "transport.toml ble.characteristics.device_to_app.direction must be 'device -> app'"
        );
        exit(1);
    }
    if device_to_app.properties.len() != 1 || device_to_app.properties[0] != "notify" {
        eprintln!(
            "transport.toml ble.characteristics.device_to_app.properties must be [\"notify\"]"
        );
        exit(1);
    }

    let _ = parse_uuid_u128(&transport.ble.service.uuid, "ble.service.uuid");
    let _ = parse_uuid_u128(
        &transport.ble.characteristics.app_to_device.uuid,
        "ble.characteristics.app_to_device.uuid",
    );
    let _ = parse_uuid_u128(
        &transport.ble.characteristics.device_to_app.uuid,
        "ble.characteristics.device_to_app.uuid",
    );

    if transport.ble.pairing.pairing_window_seconds == 0 {
        eprintln!("transport.toml ble.pairing.pairing_window_seconds must be > 0");
        exit(1);
    }
    if transport.ble.pairing.first_setup_pairing_window_seconds == 0 {
        eprintln!("transport.toml ble.pairing.first_setup_pairing_window_seconds must be > 0");
        exit(1);
    }
    if transport.ble.pairing.power_cycle_reset_short_boots == 0 {
        eprintln!("transport.toml ble.pairing.power_cycle_reset_short_boots must be > 0");
        exit(1);
    }
    if transport.ble.pairing.power_cycle_reset_uptime_seconds == 0 {
        eprintln!("transport.toml ble.pairing.power_cycle_reset_uptime_seconds must be > 0");
        exit(1);
    }
}

// ==========================================
// 2. The Main CLI Entrypoint
// ==========================================

fn main() {
    let args: Vec<String> = env::args().collect();

    let command = args.get(1).map(|s| s.as_str()).unwrap_or("");
    match command {
        "build" | "run" | "clippy" | "test" | "flash" | "ide" => {}
        _ => {
            eprintln!(
                "Usage: cargo xtask <build|run|clippy|test|flash|ide> [config_file.toml] [--board <board>] [--platform <platform>] [--on-hardware] [--debug] [--production] [--port <port>] [--monitor]"
            );
            exit(1);
        }
    }

    // Parse optional positional config path and named overrides from remaining args
    let mut config_path = "config.toml";
    let mut override_board: Option<String> = None;
    let mut override_platform: Option<String> = None;
    let mut on_hardware = false;
    let mut release = true;
    let mut production = false;
    let mut flash_port: Option<String> = None;
    let mut flash_monitor = false;

    let mut remaining = args[2..].iter();
    while let Some(arg) = remaining.next() {
        match arg.as_str() {
            "--board" => {
                override_board = remaining.next().cloned();
            }
            "--platform" => {
                override_platform = remaining.next().cloned();
            }
            "--on-hardware" => {
                on_hardware = true;
            }
            "--debug" => {
                release = false;
            }
            "--production" => {
                production = true;
            }
            "--port" => {
                flash_port = remaining.next().cloned();
            }
            "--monitor" => {
                flash_monitor = true;
            }
            other if !other.starts_with("--") => {
                config_path = other;
            }
            other => {
                eprintln!("Unknown argument: {}", other);
                exit(1);
            }
        }
    }

    // Auto-create config.toml from the example template on first use
    if config_path == "config.toml"
        && !std::path::Path::new("config.toml").exists()
        && std::path::Path::new("config.toml.example").exists()
    {
        fs::copy("config.toml.example", "config.toml")
            .expect("Failed to copy config.toml.example → config.toml");
        println!("📋 Created config.toml from config.toml.example — edit it to match your setup.");
    }

    println!("Starting custom {} using: {}", command, config_path);

    // Read and parse the config file, then apply any CLI overrides
    let config_str = fs::read_to_string(config_path)
        .unwrap_or_else(|_| panic!("Failed to read config file: {}", config_path));
    let mut config: Config =
        toml::from_str(&config_str).expect("Failed to parse TOML configuration");

    // Load workspace dependency versions from root Cargo.toml so builders don't hardcode them.
    let ws_toml_str =
        fs::read_to_string("Cargo.toml").expect("Could not read workspace Cargo.toml");
    let ws_toml: toml::Value =
        toml::from_str(&ws_toml_str).expect("Failed to parse workspace Cargo.toml");
    config.workspace_deps = ws_toml["workspace"]["dependencies"].clone();
    config.workspace_patch = ws_toml
        .get("patch")
        .cloned()
        .unwrap_or_else(default_empty_toml_table);

    if let Some(profile) = &config.target.hardware_profile {
        let profile_path = format!("hardware-profiles/{}.toml", profile);
        let profile_str = fs::read_to_string(&profile_path)
            .unwrap_or_else(|_| panic!("Failed to read hardware profile: {}", profile_path));
        let profile_toml: toml::Value =
            toml::from_str(&profile_str).expect("Failed to parse hardware profile TOML");
        if let Some(hw) = profile_toml.get("hardware") {
            let mut base_hw = hw.clone();
            merge_toml(&mut base_hw, &config.hardware);
            config.hardware = base_hw;
        }
        // Like the hardware settings, a board set in the config wins over the profile's.
        if config.target.board.is_none()
            && let Some(board) = profile_toml
                .get("target")
                .and_then(|t| t.get("board"))
                .and_then(|v| v.as_str())
        {
            config.target.board = Some(board.to_string());
        }
    }

    config.production = production;
    if let Some(board) = override_board {
        config.target.board = Some(board);
    }
    if let Some(platform) = override_platform {
        config.target.platform = platform;
    }

    // Host tests: no board-specific build needed
    if command == "test" && !on_hardware {
        run_host_tests(&config);
        return;
    }

    let board = config.target.board.as_deref().unwrap_or_else(|| {
        eprintln!("Error: 'board' must be specified in the [target] section of config.toml or inherited from a hardware profile.");
        exit(1);
    });
    let builder = get_builder(board);

    builder.validate(&config);

    let builds_image = matches!(command, "build" | "flash" | "run");
    if let Err(e) = check_debug_options(&config.debug, config.production, release, builds_image) {
        eprintln!("\u{274c} {e}");
        exit(1);
    }

    if command == "ide" {
        write_vscode_config(
            board,
            &builder.rust_analyzer_config(&config),
            builder.debug_launch_config(&config),
        );
        return;
    }

    match command {
        "test" => {
            // on_hardware is true here (handled above otherwise)
            builder.generate_app_test_build(&config);
            builder.test_hardware(&config);
        }
        _ => {
            builder.generate_app_build(&config);
            match command {
                "run" => builder.run(&config, release),
                "clippy" => builder.clippy(&config),
                "build" => builder.compile(&config, release),
                "flash" => {
                    builder.compile(&config, release);
                    builder.flash(&config, flash_port.as_deref(), flash_monitor, release);
                }
                _ => unreachable!(),
            }
        }
    }
}

/// rust-analyzer settings owned by `cargo xtask ide`: removed and rewritten on
/// every run. Anything else in the settings file is left alone.
const RUST_ANALYZER_KEYS: [&str; 6] = [
    "rust-analyzer.cargo.features",
    "rust-analyzer.cargo.target",
    "rust-analyzer.cargo.extraEnv",
    "rust-analyzer.cargo.extraArgs",
    "rust-analyzer.check.extraArgs",
    "rust-analyzer.check.allTargets",
];

/// Launch configurations whose name starts with this are owned by
/// `cargo xtask ide` and replaced on every run; others are left alone.
pub const LAUNCH_NAME_PREFIX: &str = "Firmware: ";

/// Points VS Code at the selected board by merging into its config files:
/// rust-analyzer settings (features, target, toolchain) into settings.json,
/// and the board's debug configuration into launch.json. rust-analyzer only
/// reads these from editor settings, not from `rust-analyzer.toml`.
///
/// Writes to `.vscode/` (both files are gitignored), or to the directory in
/// `OPENCAR_VSCODE_DIR` when the editor's workspace root is elsewhere (e.g. the
/// multi-repo workspace container). Keys and launch configs not owned by xtask
/// are kept.
fn write_vscode_config(board: &str, ra: &RustAnalyzerConfig, launch: serde_json::Value) {
    use serde_json::{Value, json};

    let dir = env::var("OPENCAR_VSCODE_DIR").unwrap_or_else(|_| ".vscode".into());
    fs::create_dir_all(&dir).unwrap_or_else(|_| panic!("Failed to create {dir}"));

    let settings_path = format!("{dir}/settings.json");
    let mut settings = read_vscode_json(&settings_path);
    for key in RUST_ANALYZER_KEYS {
        settings.remove(key);
    }
    settings.insert("rust-analyzer.cargo.features".into(), json!(ra.features));
    if let Some(target) = &ra.target {
        settings.insert("rust-analyzer.cargo.target".into(), json!(target));
    }
    if !ra.extra_env.is_empty() {
        let env: serde_json::Map<String, Value> = ra
            .extra_env
            .iter()
            .map(|(k, v)| (k.clone(), json!(v)))
            .collect();
        settings.insert("rust-analyzer.cargo.extraEnv".into(), Value::Object(env));
    }
    if !ra.extra_args.is_empty() {
        settings.insert("rust-analyzer.cargo.extraArgs".into(), json!(ra.extra_args));
    }
    if !ra.check_exclude.is_empty() {
        let args: Vec<&str> = ra
            .check_exclude
            .iter()
            .flat_map(|p| ["--exclude", p.as_str()])
            .collect();
        settings.insert("rust-analyzer.check.extraArgs".into(), json!(args));
    }
    if ra.check_skip_tests {
        settings.insert("rust-analyzer.check.allTargets".into(), json!(false));
    }
    write_vscode_json(&settings_path, settings);

    let launch_path = format!("{dir}/launch.json");
    let mut launch_json = read_vscode_json(&launch_path);
    let mut configurations: Vec<Value> = match launch_json.remove("configurations") {
        Some(Value::Array(list)) => list,
        _ => Vec::new(),
    };
    configurations.retain(|c| {
        !c.get("name")
            .and_then(Value::as_str)
            .is_some_and(|n| n.starts_with(LAUNCH_NAME_PREFIX))
    });
    let launch_name = launch["name"].as_str().unwrap_or_default().to_string();
    configurations.insert(0, launch);
    launch_json.insert("version".into(), json!("0.2.0"));
    launch_json.insert("configurations".into(), Value::Array(configurations));
    write_vscode_json(&launch_path, launch_json);

    let target = ra
        .target
        .as_deref()
        .map(|t| format!(", {t}"))
        .unwrap_or_default();
    println!(
        "✅ VS Code now targets the '{board}' board{target}: rust-analyzer settings and the \"{launch_name}\" debug config ({dir}/)."
    );
}

fn read_vscode_json(path: &str) -> serde_json::Map<String, serde_json::Value> {
    match fs::read_to_string(path) {
        Ok(s) if !s.trim().is_empty() => match serde_json::from_str(&s) {
            Ok(serde_json::Value::Object(map)) => map,
            _ => {
                eprintln!(
                    "Error: {path} isn't plain JSON (comments aren't supported); fix or delete it and re-run."
                );
                exit(1);
            }
        },
        _ => serde_json::Map::new(),
    }
}

fn write_vscode_json(path: &str, map: serde_json::Map<String, serde_json::Value>) {
    let contents = serde_json::to_string_pretty(&serde_json::Value::Object(map)).unwrap() + "\n";
    fs::write(path, contents).unwrap_or_else(|_| panic!("Failed to write {path}"));
}

/// Absolute path of the firmware workspace, for generated debug configs: VS
/// Code's `${workspaceFolder}` isn't this directory in the multi-repo workspace.
pub fn firmware_dir() -> String {
    env::current_dir()
        .expect("Failed to read the current directory")
        .to_string_lossy()
        .into_owned()
}

// ==========================================
// 3. Host Test Runner
// ==========================================

fn run_host_tests(config: &Config) {
    // Discover the configured vehicle crate name
    let (vehicle_crate, _) = load_vehicle_crate_info(&config.target.platform);

    let packages = [
        "core-interface",
        "board-pc",
        "board-esp",
        vehicle_crate.as_str(),
    ];

    for pkg in packages {
        println!("Testing {}...", pkg);
        let status = Command::new("cargo")
            .args(["test", "-p", pkg])
            .args(["--", "--test-threads=1"])
            .status()
            .expect("cargo test failed to spawn");
        if !status.success() {
            eprintln!("Tests failed for package '{}'", pkg);
            exit(status.code().unwrap_or(1));
        }
    }

    println!("All host tests passed.");
}

// ==========================================
// 4. Platform Builders (Strategy Pattern)
// ==========================================

/// How rust-analyzer must load the workspace to see the code the way this
/// board builds it. Written to VS Code's settings.json by `cargo xtask ide`.
#[derive(Default)]
pub struct RustAnalyzerConfig {
    pub features: Vec<String>,
    pub target: Option<String>,
    pub extra_env: Vec<(String, String)>,
    pub extra_args: Vec<String>,
    /// Workspace packages to leave out of `cargo check`, e.g. std-only crates
    /// when checking for a no_std target.
    pub check_exclude: Vec<String>,
    /// Check only libs/bins, not tests: host-only dev-dependencies don't
    /// compile for no_std targets.
    pub check_skip_tests: bool,
}

pub trait TargetBuilder {
    fn validate(&self, config: &Config);

    fn generate_app_build(&self, config: &Config);

    fn rust_analyzer_config(&self, config: &Config) -> RustAnalyzerConfig;

    /// VS Code launch configuration that builds and debugs this board's firmware.
    /// Its name must start with `LAUNCH_NAME_PREFIX`.
    fn debug_launch_config(&self, config: &Config) -> serde_json::Value;

    fn compile(&self, config: &Config, release: bool);

    // Default implementation for running clippy
    fn clippy(&self, _config: &Config) {
        let status = Command::new("cargo")
            .arg("clippy")
            .args(["--", "-D", "warnings"])
            .current_dir(".app_build")
            .status()
            .expect("Failed to execute cargo clippy");
        if !status.success() {
            exit(status.code().unwrap_or(1));
        }
    }

    // Default implementation for running the project
    fn run(&self, _config: &Config, release: bool) {
        let mut cmd = Command::new("cargo");
        cmd.arg("run");
        if release {
            cmd.arg("--release");
        }
        let status = cmd
            .current_dir(".app_build")
            .status()
            .expect("Failed to execute cargo run");
        if !status.success() {
            exit(status.code().unwrap_or(1));
        }
    }

    // Flash the compiled firmware to a connected device (opt-in per board)
    fn flash(&self, _config: &Config, _port: Option<&str>, _monitor: bool, _release: bool) {
        eprintln!("Flash is not supported for this board.");
        exit(1);
    }

    // On-hardware test support (opt-in per board)
    fn generate_app_test_build(&self, _config: &Config) {
        eprintln!("On-hardware tests are not supported for this board.");
        exit(1);
    }

    fn test_hardware(&self, _config: &Config) {
        eprintln!("On-hardware tests are not supported for this board.");
        exit(1);
    }
}

// Automatically discovered and linked board builders
include!(concat!(env!("OUT_DIR"), "/board_registry.rs"));

#[cfg(test)]
mod debug_option_tests {
    use super::*;

    const SIM: DebugConfig = DebugConfig {
        start_simulation: true,
    };

    #[test]
    fn simulation_needs_a_debug_build() {
        assert!(check_debug_options(&SIM, false, false, true).is_ok());
        assert!(check_debug_options(&SIM, false, true, true).is_err());
        // Lint and test commands don't build an image.
        assert!(check_debug_options(&SIM, false, true, false).is_ok());
    }

    #[test]
    fn simulation_never_reaches_production() {
        assert!(check_debug_options(&SIM, true, false, true).is_err());
        assert!(check_debug_options(&SIM, true, true, false).is_err());
    }

    #[test]
    fn no_debug_options_build_anything() {
        let none = DebugConfig::default();
        assert!(check_debug_options(&none, true, true, true).is_ok());
        assert!(check_debug_options(&none, false, false, true).is_ok());
    }
}

#[cfg(test)]
mod can_bus_tests {
    use super::*;

    fn parse(s: &str) -> Result<Vec<VehicleCanBus>, String> {
        parse_vehicle_can_buses(&toml::from_str(s).unwrap())
    }

    #[test]
    fn vehicle_without_declaration_has_no_buses() {
        assert_eq!(parse("[package]\nname = \"x\"").unwrap(), vec![]);
    }

    #[test]
    fn parses_bitrate_and_fd() {
        let buses = parse(
            "[[package.metadata.opencar.can_buses]]\nbitrate = 500000\n\
             [[package.metadata.opencar.can_buses]]\nbitrate = 500000\nfd = true",
        )
        .unwrap();
        assert_eq!(
            buses,
            vec![
                VehicleCanBus {
                    bitrate: 500_000,
                    fd: false
                },
                VehicleCanBus {
                    bitrate: 500_000,
                    fd: true
                },
            ]
        );
    }

    #[test]
    fn bitrate_is_required() {
        assert!(parse("[[package.metadata.opencar.can_buses]]\nfd = true").is_err());
    }

    #[test]
    fn bitrate_mismatch_is_rejected() {
        let expected = VehicleCanBus {
            bitrate: 500_000,
            fd: false,
        };
        assert!(check_can_bitrate(0, 500_000, Some(&expected)).is_ok());
        assert!(check_can_bitrate(0, 250_000, Some(&expected)).is_err());
        assert!(check_can_bitrate(0, 250_000, None).is_ok());
    }

    #[test]
    fn fd_declarations_cover_only_used_fd_buses() {
        let buses = [
            VehicleCanBus {
                bitrate: 500_000,
                fd: false,
            },
            VehicleCanBus {
                bitrate: 500_000,
                fd: true,
            },
            VehicleCanBus {
                bitrate: 500_000,
                fd: true,
            },
        ];
        assert_eq!(
            generate_fd_bus_declarations(&buses, 2),
            "    core_interface::declare_can_fd_bus(1);\n"
        );
    }
}

#[cfg(test)]
mod mqtt_security_tests {
    use super::*;

    fn mqtt(url: &str, auth: &str) -> MqttConfig {
        MqttConfig {
            broker_url: url.into(),
            tls_support: true,
            client_id: None,
            auth_mode: auth.into(),
            ca_cert_file: Some("certs/ca.pem".into()),
            client_cert_file: Some("certs/client_cert.pem".into()),
            client_key_file: Some("certs/client_key.pem".into()),
            username: Some("user".into()),
            password: Some("secret".into()),
        }
    }

    fn all_exist(_: &str) -> bool {
        true
    }

    #[test]
    fn plain_url_is_plain() {
        assert_eq!(
            mqtt_security(&mqtt("mqtt://broker:1883", "basic"), all_exist),
            Ok(MqttSecurity::Plain)
        );
    }

    #[test]
    fn mtls_needs_mqtts() {
        assert!(mqtt_security(&mqtt("mqtt://broker", "mtls"), all_exist).is_err());
    }

    #[test]
    fn unknown_auth_mode_is_rejected() {
        assert!(mqtt_security(&mqtt("mqtts://broker", "token"), all_exist).is_err());
    }

    #[test]
    fn mqtts_with_basic_verifies_the_broker_only() {
        assert_eq!(
            mqtt_security(&mqtt("mqtts://broker", "basic"), all_exist),
            Ok(MqttSecurity::Tls {
                ca: "certs/ca.pem".into(),
                client: None
            })
        );
    }

    #[test]
    fn mtls_takes_the_client_certificate() {
        assert_eq!(
            mqtt_security(&mqtt("mqtts://broker", "mtls"), all_exist),
            Ok(MqttSecurity::Tls {
                ca: "certs/ca.pem".into(),
                client: Some((
                    "certs/client_cert.pem".into(),
                    "certs/client_key.pem".into()
                ))
            })
        );
    }

    #[test]
    fn tls_needs_the_ca_and_existing_files() {
        let mut no_ca = mqtt("mqtts://broker", "basic");
        no_ca.ca_cert_file = None;
        assert!(mqtt_security(&no_ca, all_exist).is_err());

        let missing_key = |p: &str| p != "certs/client_key.pem";
        assert!(mqtt_security(&mqtt("mqtts://broker", "mtls"), missing_key).is_err());
        // Basic auth doesn't read the client files.
        assert!(mqtt_security(&mqtt("mqtts://broker", "basic"), missing_key).is_ok());
    }

    #[test]
    fn mtls_sends_no_password() {
        let config = mqtt("mqtts://broker", "mtls");
        let security = mqtt_security(&config, all_exist).unwrap();
        let (code, user, pass) = mqtt_security_code(&config, &security);
        assert!(code.contains("include_bytes!(\"../../certs/ca.pem\")"));
        assert!(code.contains("key_pem: include_bytes!(\"../../certs/client_key.pem\")"));
        assert_eq!((user.as_str(), pass.as_str()), ("", ""));
    }

    #[test]
    fn no_auth_sends_no_password_with_or_without_tls() {
        for url in ["mqtt://broker", "mqtts://broker"] {
            let config = mqtt(url, "none");
            let security = mqtt_security(&config, all_exist).unwrap();
            let (_, user, pass) = mqtt_security_code(&config, &security);
            assert_eq!((user.as_str(), pass.as_str()), ("", ""));
        }
    }

    #[test]
    fn plain_and_basic_keep_the_password() {
        let config = mqtt("mqtt://broker", "basic");
        let (code, user, pass) = mqtt_security_code(&config, &MqttSecurity::Plain);
        assert!(code.contains("= None;"));
        assert_eq!((user.as_str(), pass.as_str()), ("user", "secret"));
    }

    #[test]
    fn absolute_paths_are_kept() {
        let config = mqtt("mqtts://broker", "basic");
        let security = MqttSecurity::Tls {
            ca: "/etc/opencar/ca.pem".into(),
            client: None,
        };
        let (code, _, _) = mqtt_security_code(&config, &security);
        assert!(code.contains("include_bytes!(\"/etc/opencar/ca.pem\")"));
        assert!(code.contains("client: None"));
    }
}
