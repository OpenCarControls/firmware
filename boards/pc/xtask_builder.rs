use crate::{
    Config, LAUNCH_NAME_PREFIX, RustAnalyzerConfig, TargetBuilder, escape_rust_string,
    firmware_dir, load_transport_contract, parse_broker_url, render_topic_from_template,
    validate_ble_transport_contract,
};
use serde::Deserialize;
use std::fs;
use std::process::{Command, exit};

#[derive(Deserialize)]
struct PcCanBus {
    interface: String,
}

#[derive(Deserialize)]
struct PcBleConfig {
    #[serde(default)]
    device_name: Option<String>,
    #[serde(default = "default_ble_http_bind")]
    http_bind: String,
    #[serde(default = "default_ble_http_port")]
    http_port: u16,
    #[serde(default = "default_max_bonded_phones")]
    max_bonded_phones: u8,
    #[serde(default = "default_paired_phones_file")]
    paired_phones_file: String,
}

impl Default for PcBleConfig {
    fn default() -> Self {
        Self {
            device_name: None,
            http_bind: default_ble_http_bind(),
            http_port: default_ble_http_port(),
            max_bonded_phones: default_max_bonded_phones(),
            paired_phones_file: default_paired_phones_file(),
        }
    }
}

fn default_ble_http_bind() -> String {
    "127.0.0.1".to_string()
}

fn default_ble_http_port() -> u16 {
    4242
}

fn default_max_bonded_phones() -> u8 {
    8
}

fn default_paired_phones_file() -> String {
    "/tmp/opencar-paired-phones.txt".to_string()
}

#[derive(Deserialize)]
struct PcHardwareConfig {
    #[serde(default)]
    ble: PcBleConfig,
    #[serde(default)]
    can_buses: Vec<PcCanBus>,
    /// Where the owner's CAN read-write approval is kept (the ESP keeps it in flash).
    #[serde(default = "default_can_rw_approval_file")]
    can_rw_approval_file: String,
    /// Where the phones validated in the car are kept (the ESP keeps them in flash).
    #[serde(default = "default_phone_validations_file")]
    phone_validations_file: String,
    /// Where the device identity key of the secure channel is kept (the ESP keeps it in
    /// flash). Deleting it gives the device a new identity: phones pair again.
    #[serde(default = "default_device_identity_file")]
    device_identity_file: String,
    /// Where the clients' enrolled keys are kept (the ESP keeps them in flash).
    #[serde(default = "default_client_keys_file")]
    client_keys_file: String,
}

fn default_can_rw_approval_file() -> String {
    "/tmp/opencar-can-rw-approval.txt".to_string()
}

fn default_phone_validations_file() -> String {
    "/tmp/opencar-phone-validations.txt".to_string()
}

fn default_device_identity_file() -> String {
    "/tmp/opencar-device-identity.txt".to_string()
}

fn default_client_keys_file() -> String {
    "/tmp/opencar-client-keys.txt".to_string()
}

pub struct Builder;

impl Builder {
    fn get_pc_hw(config: &Config) -> PcHardwareConfig {
        config
            .hardware
            .get("pc")
            .expect("\u{274c} Missing [hardware.pc] section in config")
            .clone()
            .try_into()
            .expect("\u{274c} Invalid [hardware.pc] config format")
    }

    fn execute_cargo_command(&self, cargo_cmd: &str, release: bool) {
        let mut cmd = Command::new("cargo");
        cmd.arg(cargo_cmd)
            .arg("--manifest-path")
            .arg(".app_build/Cargo.toml");
        if release {
            cmd.arg("--release");
        }
        if cargo_cmd == "clippy" {
            // Lints must fail the build, not just print.
            cmd.args(["--", "-D", "warnings"]);
        }
        let status = cmd.status().expect("Failed to execute cargo command");
        if !status.success() {
            exit(status.code().unwrap_or(1));
        }
    }
}

impl TargetBuilder for Builder {
    fn validate(&self, config: &Config) {
        if config.network.lte.enabled {
            eprintln!(
                "\u{274c} [network.lte] is for boards with a modem the firmware drives. On the PC \
                 board the OS brings LTE up (e.g. ModemManager) and the firmware uses it like any \
                 network: set [network.lte].enabled = false."
            );
            std::process::exit(1);
        }
        if cfg!(windows) {
            println!(
                "Warning: Running PC simulator on Windows. Native SocketCAN will not be available."
            );
        }
    }

    fn rust_analyzer_config(&self, _config: &Config) -> RustAnalyzerConfig {
        // board-pc has no features to enable; the host target is the default.
        RustAnalyzerConfig::default()
    }

    fn debug_launch_config(&self, _config: &Config) -> serde_json::Value {
        let fw = firmware_dir();
        serde_json::json!({
            "type": "lldb",
            "request": "launch",
            "name": format!("{LAUNCH_NAME_PREFIX}debug PC board"),
            "preLaunchTask": "Build: PC firmware (debug)",
            "program": format!("{fw}/.app_build/target/debug/app-build"),
            "args": [],
            "cwd": fw,
            "env": { "RUST_LOG": "info" }
        })
    }

    fn generate_app_build(&self, config: &Config) {
        let transport = load_transport_contract();
        validate_ble_transport_contract(&transport);

        let pc_hw = Self::get_pc_hw(config);
        let vehicle_platform = &config.target.platform;

        let (platform_id, can_bus_count) = crate::load_platform_meta(vehicle_platform);
        let (vehicle_crate_name, vehicle_crate_ident) =
            crate::load_vehicle_crate_info(vehicle_platform);

        // Validate CAN bus count
        if pc_hw.can_buses.len() < can_bus_count {
            eprintln!(
                "Vehicle '{}' requires {} CAN bus(es) but [hardware.pc] only defines {} [[hardware.pc.can_buses]] entries.",
                vehicle_platform,
                can_bus_count,
                pc_hw.can_buses.len()
            );
            exit(1);
        }

        // Generate one socket_can_task spawn per bus.
        // Only the first `can_bus_count` buses are used by the vehicle; extras are ignored.
        let fd_declarations = crate::generate_fd_bus_declarations(
            &crate::load_vehicle_can_buses(vehicle_platform),
            can_bus_count,
        );
        let can_spawns: String = pc_hw.can_buses.iter().take(can_bus_count).enumerate()
            .map(|(bus_id, bus)| format!(
                "    spawner.spawn(board_pc::socket_can_task(\"{}\", {}, {}::CAN_FILTERS).unwrap());\n",
                bus.interface, bus_id, vehicle_crate_ident
            ))
            .collect();

        // Build .app_build/Cargo.toml
        let mut cargo_toml = String::new();
        cargo_toml.push_str(
            "[package]\nname = \"app-build\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n",
        );
        cargo_toml.push_str("[dependencies]\n");
        cargo_toml.push_str("core-interface = { path = \"../core-interface\" }\n");
        cargo_toml.push_str("board-pc = { path = \"../boards/pc\" }\n");
        cargo_toml.push_str(&format!(
            "{} = {{ path = \"../cars/{}\" }}\n",
            vehicle_crate_name, vehicle_platform
        ));
        let v = |name: &str| crate::ws_dep_version(&config.workspace_deps, name);
        cargo_toml.push_str(&format!("embassy-executor = {{ version = \"{}\", features = [\"platform-std\", \"executor-thread\"] }}\n", v("embassy-executor")));
        cargo_toml.push_str(&format!(
            "embassy-time = {{ version = \"{}\", features = [\"std\"] }}\n",
            v("embassy-time")
        ));
        cargo_toml.push_str(&format!(
            "critical-section = {{ version = \"{}\", features = [\"std\"] }}\n",
            v("critical-section")
        ));
        cargo_toml.push_str("env_logger = \"0.11\"\n");
        cargo_toml.push_str(&format!("log = \"{}\"\n", v("log")));

        // Build .app_build/src/main.rs from template
        let mqtt_security = crate::checked_mqtt_security(config);
        let (mqtt_tls, mqtt_username, mqtt_password) =
            crate::mqtt_security_code(&config.network.mqtt, &mqtt_security);

        // Generate network constants and MQTT driver spawn
        let (broker_host, broker_port) = parse_broker_url(&config.network.mqtt.broker_url);
        let client_id = &config.network.mqtt.client_id;
        let mqtt_cmd_topic = escape_rust_string(&render_topic_from_template(
            &transport.mqtt.command_topic_template,
            client_id,
            "mqtt.command_topic_template",
        ));
        let mqtt_data_topic = escape_rust_string(&render_topic_from_template(
            &transport.mqtt.data_topic_template,
            client_id,
            "mqtt.data_topic_template",
        ));
        let ble_device_name = pc_hw
            .ble
            .device_name
            .as_deref()
            .unwrap_or(transport.ble.service.name.as_str());
        let ble_device_name = escape_rust_string(ble_device_name);
        let broker_host = escape_rust_string(&broker_host);
        let client_id = escape_rust_string(client_id);
        let paired_phones_file = escape_rust_string(&pc_hw.ble.paired_phones_file);

        if pc_hw.ble.max_bonded_phones == 0 || pc_hw.ble.http_port == 0 {
            eprintln!("[hardware.pc.ble].max_bonded_phones and http_port must be > 0");
            exit(1);
        }

        if pc_hw.ble.http_bind.parse::<std::net::IpAddr>().is_err() {
            eprintln!(
                "[hardware.pc.ble].http_bind must be an IP address, got '{}'",
                pc_hw.ble.http_bind
            );
            exit(1);
        }

        let network_constants = format!(
            "const MQTT_BROKER_HOST: &str = \"{host}\";\n\
             const MQTT_BROKER_PORT: u16 = {port};\n\
             const BLE_DEVICE_NAME_BASE: &str = \"{ble_name}\";\n\
             const BLE_HTTP_BIND: &str = \"{ble_http_bind}\";\n\
             const BLE_HTTP_PORT: u16 = {ble_http_port};\n\
             const BLE_PAIRING_WINDOW_S: u32 = {pair_window};\n\
             const BLE_MAX_BONDED_PHONES: u8 = {max_bonds};\n\
             const BLE_PAIRED_PHONES_FILE: &str = \"{store_path}\";\n\
             const CAN_RW_APPROVAL_FILE: &str = \"{approval_path}\";\n\
             const PHONE_VALIDATIONS_FILE: &str = \"{validations_path}\";\n\
             const DEVICE_IDENTITY_FILE: &str = \"{identity_path}\";\n\
             const CLIENT_KEYS_FILE: &str = \"{client_keys_path}\";\n\
             const MQTT_CLIENT_ID: &str = \"{cid}\";\n\
             const MQTT_CMD_TOPIC: &str = \"{cmd_topic}\";\n\
             const MQTT_DATA_TOPIC: &str = \"{data_topic}\";\n\
             const MQTT_USERNAME: &str = \"{user}\";\n\
             const MQTT_PASSWORD: &str = \"{pass}\";",
            host = broker_host,
            port = broker_port,
            ble_name = ble_device_name,
            ble_http_bind = pc_hw.ble.http_bind,
            ble_http_port = pc_hw.ble.http_port,
            pair_window = transport.ble.pairing.pairing_window_seconds,
            max_bonds = pc_hw.ble.max_bonded_phones,
            store_path = paired_phones_file,
            approval_path = escape_rust_string(&pc_hw.can_rw_approval_file),
            validations_path = escape_rust_string(&pc_hw.phone_validations_file),
            identity_path = escape_rust_string(&pc_hw.device_identity_file),
            client_keys_path = escape_rust_string(&pc_hw.client_keys_file),
            cid = client_id,
            cmd_topic = mqtt_cmd_topic,
            data_topic = mqtt_data_topic,
            user = mqtt_username,
            pass = mqtt_password,
        );

        let ble_http_spawn = "    spawner\n\
             .spawn(board_pc::ble_http_task(BLE_HTTP_BIND, BLE_HTTP_PORT, BLE_DEVICE_NAME_BASE, BLE_PAIRING_WINDOW_S).unwrap());\n"
            .to_string();

        let mqtt_driver_spawn = "    core_interface::set_mqtt_client_id(MQTT_CLIENT_ID);\n\
             \x20   spawner\n\
             .spawn(board_pc::mqtt_driver_task(\n\
             MQTT_BROKER_HOST,\n\
             MQTT_BROKER_PORT,\n\
             MQTT_CLIENT_ID,\n\
             MQTT_CMD_TOPIC,\n\
             MQTT_DATA_TOPIC,\n\
             MQTT_USERNAME,\n\
             MQTT_PASSWORD,\n\
             MQTT_TLS,\n\
             ).unwrap());\n"
            .to_string();

        let can_logger = &config.network.can_logger;
        let can_logger_spawn = if can_logger.enabled {
            format!(
                "    spawner.spawn(board_pc::can_logger_task({}, {}).unwrap());\n",
                can_logger.port, can_bus_count
            )
        } else {
            String::new()
        };

        let lan = &config.network.lan;
        if lan.port == Some(0) {
            eprintln!("[network.lan].port must be > 0");
            exit(1);
        }
        let lan_spawn = if lan.enabled {
            format!(
                "    spawner.spawn(board_pc::lan_task({port}, BLE_DEVICE_NAME_BASE, {mdns}).unwrap());\n",
                port = lan.port_expr(),
                mdns = lan.mdns,
            )
        } else {
            String::new()
        };

        let template = fs::read_to_string("boards/pc/main.template.rs")
            .expect("\u{274c} Could not read boards/pc/main.template.rs");
        let main_rs = template
            .replace("{PLATFORM_ID}", &format!("0x{:08X}", platform_id))
            .replace("{VEHICLE_CRATE_IDENT}", &vehicle_crate_ident)
            .replace("{CAN_SPAWNS}", &format!("{fd_declarations}{can_spawns}"))
            .replace("{BLE_HTTP_SPAWN}", &ble_http_spawn)
            .replace("{MQTT_TLS}", &mqtt_tls)
            .replace("{NETWORK_CONSTANTS}", &network_constants)
            .replace("{MQTT_DRIVER_SPAWN}", &mqtt_driver_spawn)
            .replace("{CAN_LOGGER_SPAWN}", &can_logger_spawn)
            .replace("{LAN_SPAWN}", &lan_spawn)
            .replace("{BUILD_KIND_INIT}", &crate::build_kind_init(config));

        fs::create_dir_all(".app_build/src").expect("Failed to create .app_build/src");
        fs::write(".app_build/Cargo.toml", cargo_toml)
            .expect("Failed to write .app_build/Cargo.toml");
        fs::write(".app_build/src/main.rs", main_rs)
            .expect("Failed to write .app_build/src/main.rs");
    }

    fn compile(&self, _config: &Config, release: bool) {
        let profile = if release {
            "release"
        } else {
            "debug (unoptimized)"
        };
        println!("Compiling the PC simulator ({profile})...");
        self.execute_cargo_command("build", release);
    }

    fn run(&self, _config: &Config, release: bool) {
        println!("Running the PC simulator natively...");
        self.execute_cargo_command("run", release);
    }

    fn clippy(&self, _config: &Config) {
        println!("Running clippy on the PC simulator...");
        self.execute_cargo_command("clippy", true);
    }
}
