use crate::{
    Config, LAUNCH_NAME_PREFIX, RustAnalyzerConfig, TargetBuilder, escape_rust_string,
    firmware_dir, load_transport_contract,
    validate_ble_transport_contract,
};
use serde::Deserialize;
use std::fs;
use std::process::{Command, exit};

/// Load `boards/esp/Cargo.toml` as a raw TOML value for version lookups.
fn load_esp_board_toml() -> toml::Value {
    let toml_str = fs::read_to_string("boards/esp/Cargo.toml")
        .expect("Could not read boards/esp/Cargo.toml");
    toml::from_str(&toml_str).expect("Failed to parse boards/esp/Cargo.toml")
}

/// Look up a crate version from `boards/esp/Cargo.toml`.
/// Checks `[dependencies]` first, then `[package.metadata.xtask-only-deps]`.
fn esp_dep_version(board_toml: &toml::Value, name: &str) -> String {
    if let Some(dep) = board_toml.get("dependencies").and_then(|d| d.get(name)) {
        if let Some(s) = dep.as_str() {
            return s.to_string();
        }
        if let Some(v) = dep.get("version").and_then(|v| v.as_str()) {
            return v.to_string();
        }
    }
    if let Some(v) = board_toml
        .get("package")
        .and_then(|p| p.get("metadata"))
        .and_then(|m| m.get("xtask-only-deps"))
        .and_then(|x| x.get(name))
        .and_then(|v| v.as_str())
    {
        return v.to_string();
    }
    panic!(
        "Missing ESP dependency '{}'. Add it to [dependencies] or \
         [package.metadata.xtask-only-deps] in boards/esp/Cargo.toml.",
        name
    );
}

/// The flash layout of the chips with a bootloader in [`BOOTLOADERS`].
const PARTITIONS: &str = "boards/esp/partitions.csv";
const BOOTLOADERS: &str = "boards/esp/bootloader";

/// The chip's bootloader with rollback. Only the chips that have one can be updated over
/// Bluetooth: the others keep espflash's bootloader and flash layout.
fn update_bootloader(mcu: &str) -> Option<String> {
    let path = format!("{BOOTLOADERS}/{mcu}.bin");
    std::path::Path::new(&path).exists().then_some(path)
}

/// Has espflash make an image of `elf`. Exits when it fails.
fn save_image(mcu: &str, options: &[&str], elf: &str, image: &str) {
    let status = Command::new("espflash")
        .args(["save-image", "--chip", mcu])
        .args(options)
        .args([elf, image])
        .status()
        .expect("Failed to execute espflash — is it installed?");
    if !status.success() {
        exit(status.code().unwrap_or(1));
    }
}

/// The chip's name as people write it: `esp32c3` is an ESP32-C3.
fn chip_name(mcu: &str) -> String {
    match mcu.strip_prefix("esp32") {
        Some("") | None => mcu.to_uppercase(),
        Some(variant) => format!("ESP32-{}", variant.to_uppercase()),
    }
}

/// The room a firmware slot has, from the partition table. Both have to be the same size:
/// an update goes to whichever isn't running.
fn slot_size(table: &str) -> Result<u32, String> {
    let slots = table
        .lines()
        .map(|line| line.split(',').map(str::trim).collect::<Vec<_>>())
        .filter(|fields| fields.len() >= 5 && fields[2].starts_with("ota_"))
        .map(|fields| {
            let size = fields[4].trim_start_matches("0x");
            u32::from_str_radix(size, 16).map_err(|_| format!("bad size {}", fields[4]))
        })
        .collect::<Result<Vec<_>, _>>()?;
    match slots[..] {
        [a, b] if a == b => Ok(a),
        _ => Err("needs two firmware slots of the same size".into()),
    }
}

#[derive(Deserialize)]
struct EspBleConfig {
    #[serde(default)]
    device_name: Option<String>,
    #[serde(default)]
    pairing_button_pin: Option<i32>,
    #[serde(default = "default_pairing_button_hold_s")]
    pairing_button_hold_s: u32,
    #[serde(default = "default_max_bonded_phones")]
    max_bonded_phones: u8,
    #[serde(default = "default_controller_lease_ttl_s")]
    controller_lease_ttl_s: u32,
}

impl Default for EspBleConfig {
    fn default() -> Self {
        Self {
            device_name: None,
            pairing_button_pin: None,
            pairing_button_hold_s: default_pairing_button_hold_s(),
            max_bonded_phones: default_max_bonded_phones(),
            controller_lease_ttl_s: default_controller_lease_ttl_s(),
        }
    }
}

fn default_pairing_button_hold_s() -> u32 {
    3
}

fn default_max_bonded_phones() -> u8 {
    8
}

fn default_controller_lease_ttl_s() -> u32 {
    15
}

/// Maps an MCU name from `config.toml` to its Rust no_std target triple.
fn mcu_to_target_arch(mcu: &str) -> &'static str {
    match mcu {
        "esp32"   => "xtensa-esp32-none-elf",
        "esp32s3" => "xtensa-esp32s3-none-elf",
        "esp32c3" => "riscv32imc-unknown-none-elf",
        "esp32c6" => "riscv32imac-unknown-none-elf",
        _ => unreachable!("Unsupported MCU: {}", mcu),
    }
}

/// The oldest Rust that links a RISC-V (ESP32-C3/C6) build: `mbedtls-rs` needs `wcslen`,
/// which `compiler_builtins` only has from 1.100. Xtensa builds use the `+esp` toolchain.
const MIN_RISCV_RUST_MINOR: u32 = 100;

/// The minor version in `rustc --version` output (`rustc 1.100.0 (…)`), if it reads.
fn rustc_minor(version: &str) -> Option<u32> {
    let number = version.split_whitespace().nth(1)?;
    let mut parts = number.split(['.', '-']);
    if parts.next()? != "1" {
        return None;
    }
    parts.next()?.parse().ok()
}

/// Stops a RISC-V build early with a clear message when the active Rust is too old,
/// instead of a `wcslen` link error. Run in `.app_build`, so a toolchain override there
/// counts. Says nothing when the version can't be read.
fn check_riscv_rust() {
    let Ok(output) = Command::new("rustc").arg("--version").current_dir(".app_build").output()
    else {
        return;
    };
    let version = String::from_utf8_lossy(&output.stdout);
    if let Some(minor) = rustc_minor(&version)
        && minor < MIN_RISCV_RUST_MINOR
    {
        eprintln!(
            "\u{274c} {} is too old for RISC-V ESP builds: they need Rust 1.{} or newer \
             (run `rustup update stable`).",
            version.trim(),
            MIN_RISCV_RUST_MINOR
        );
        exit(1);
    }
}

/// The main stack (CPU0's) every ESP image gets. Every Embassy task is polled on it, so
/// it only has to hold the deepest call chain: a TLS handshake, ~14 KB on the ESP32-C3
/// (firmware#144). The heap gets the rest of the SRAM the statics leave
/// (`Builder::compile`).
const MAIN_STACK: u32 = 32 * 1024;

/// The smallest main heap an image may have: the radio and BLE stacks alone take about
/// 20 KB of it at boot, and a TLS session about 58 KB at its handshake's peak.
const MIN_MAIN_HEAP: u32 = 64 * 1024;

/// What `heap_allocator!` gets in the generated `main.rs`, the main heap (not the one in
/// the bootloader's RAM, which has the `reclaimed` attribute).
const MAIN_HEAP_CALL: &str = "esp_alloc::heap_allocator!(size: ";

/// The main heap size in a generated `main.rs`, in bytes: a number or `N * 1024`.
fn main_heap_size(main_rs: &str) -> Option<u32> {
    let at = main_rs.find(MAIN_HEAP_CALL)? + MAIN_HEAP_CALL.len();
    let expr = &main_rs[at..at + main_rs[at..].find(')')?];
    expr.split('*').map(|n| n.trim().parse::<u32>().ok()).product()
}

/// `main_rs` with the main heap set to `size` bytes.
fn with_main_heap_size(main_rs: &str, size: u32) -> Option<String> {
    let at = main_rs.find(MAIN_HEAP_CALL)? + MAIN_HEAP_CALL.len();
    let end = at + main_rs[at..].find(')')?;
    Some(format!("{}{size}{}", &main_rs[..at], &main_rs[end..]))
}

/// The main heap size that leaves the main stack `MAIN_STACK` (to 1 KB above it), given
/// the heap an image was linked with and the stack it got: both come from the same SRAM.
/// `None` if the stack is already that; an error if the statics leave too little.
fn fitted_main_heap(heap: u32, stack: u32) -> Result<Option<u32>, String> {
    if (MAIN_STACK..MAIN_STACK + 1024).contains(&stack) {
        return Ok(None);
    }
    // 64 B of room for the alignment of what the linker places after the heap.
    let fitted = (heap + stack).saturating_sub(MAIN_STACK + 64) / 256 * 256;
    if fitted < MIN_MAIN_HEAP {
        return Err(format!(
            "the statics leave {} B for the heap and the stack: under the {MIN_MAIN_HEAP} B \
             heap minimum with a {MAIN_STACK} B stack",
            heap + stack
        ));
    }
    Ok(Some(fitted))
}

/// The values of the named symbols in an ELF32 little-endian image (both ESP
/// architectures), in the same order; `None` for a symbol it doesn't have. `None` if
/// the file isn't such an image or has no symbol table.
fn elf32_symbols(elf: &[u8], names: &[&str]) -> Option<Vec<Option<u32>>> {
    let u16_at = |at: usize| Some(u16::from_le_bytes(elf.get(at..at + 2)?.try_into().ok()?));
    let u32_at = |at: usize| Some(u32::from_le_bytes(elf.get(at..at + 4)?.try_into().ok()?));
    // Magic, 32-bit, little-endian.
    if elf.get(..6)? != b"\x7fELF\x01\x01" {
        return None;
    }
    let sections = u32_at(0x20)? as usize;
    let section_size = u16_at(0x2e)? as usize;
    let section_count = u16_at(0x30)? as usize;
    let section = |i: usize| sections + i * section_size;
    let symtab = (0..section_count).find(|&i| u32_at(section(i) + 4) == Some(2))?;
    let (offset, size) = (
        u32_at(section(symtab) + 16)? as usize,
        u32_at(section(symtab) + 20)? as usize,
    );
    let strtab = u32_at(section(symtab) + 24)? as usize;
    let strings = u32_at(section(strtab) + 16)? as usize;

    let mut values = vec![None; names.len()];
    for symbol in (offset..offset + size).step_by(16) {
        let name_at = strings + u32_at(symbol)? as usize;
        let name = elf.get(name_at..)?.split(|&b| b == 0).next()?;
        if let Some(i) = names.iter().position(|n| n.as_bytes() == name) {
            values[i] = Some(u32_at(symbol + 4)?);
        }
    }
    Some(values)
}

/// The main stack's size from the linker's symbols, or why it can't be told.
fn main_stack_size(elf: &[u8]) -> Result<u32, &'static str> {
    let values = elf32_symbols(elf, &["_stack_start_cpu0", "_stack_end_cpu0"])
        .ok_or("not an ELF32 image with symbols")?;
    match values[..] {
        [Some(start), Some(end)] if start >= end => Ok(start - end),
        _ => Err("no stack symbols"),
    }
}

/// The generated firmware entry point.
const MAIN_RS: &str = ".app_build/src/main.rs";

/// A cellular modem on a UART (`[hardware.esp.modem]`): how it is wired. The SIM
/// settings are in `[network.lte]`. See docs/lte.md.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct EspModemConfig {
    /// The modem model, e.g. "sim7670g".
    kind: String,
    /// ESP pin that sends to the modem (the modem's RXD).
    uart_tx_pin: u8,
    /// ESP pin that receives from the modem (the modem's TXD).
    uart_rx_pin: u8,
    #[serde(default = "default_modem_baudrate")]
    baudrate: u32,
    pwrkey_pin: Option<u8>,
    /// Level that presses the power key at the ESP pin (a board transistor may invert it).
    #[serde(default = "default_level_high")]
    pwrkey_level: String,
    reset_pin: Option<u8>,
    #[serde(default = "default_level_low")]
    reset_level: String,
    /// Switches the modem's supply, on boards that can.
    power_enable_pin: Option<u8>,
    #[serde(default = "default_level_high")]
    power_enable_level: String,
    /// DTR, held low so the modem stays awake.
    dtr_pin: Option<u8>,
    /// The ring indicator. Reserved for waking the ESP from sleep; not used yet.
    #[allow(dead_code)]
    ring_pin: Option<u8>,
}

fn default_modem_baudrate() -> u32 {
    115_200
}

fn default_level_high() -> String {
    "high".into()
}

fn default_level_low() -> String {
    "low".into()
}

/// The modem models board-esp drives, by their `kind` name.
fn modem_kind_ident(kind: &str) -> Result<&'static str, String> {
    match kind {
        "sim7670g" => Ok("board_esp::ModemKind::Sim7670g"),
        _ => Err(format!(
            "[hardware.esp.modem].kind = \"{kind}\" is not supported. Supported: \"sim7670g\"."
        )),
    }
}

/// `"high"` → true, `"low"` → false.
fn parse_level(field: &str, level: &str) -> Result<bool, String> {
    match level {
        "high" => Ok(true),
        "low" => Ok(false),
        _ => Err(format!("[hardware.esp.modem].{field} must be \"high\" or \"low\", got \"{level}\"")),
    }
}

/// The networks a build joins (see docs/lte.md). With both, the relay prefers WiFi and
/// falls back to LTE, and LAN direct and the CAN logger run on WiFi.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Uplink {
    None,
    Wifi,
    Lte,
    Both,
}

impl Uplink {
    fn has_wifi(self) -> bool {
        matches!(self, Uplink::Wifi | Uplink::Both)
    }

    fn has_lte(self) -> bool {
        matches!(self, Uplink::Lte | Uplink::Both)
    }
}

fn select_uplink(
    wifi_enabled: bool,
    lte_enabled: bool,
    has_modem: bool,
    can_logger_enabled: bool,
) -> Result<Uplink, String> {
    let uplink = match (wifi_enabled, lte_enabled) {
        (true, true) => Uplink::Both,
        (true, false) => Uplink::Wifi,
        (false, true) => Uplink::Lte,
        (false, false) => Uplink::None,
    };
    if uplink.has_lte() && !has_modem {
        return Err("[network.lte].enabled = true needs a modem: this board has no \
                    [hardware.esp.modem] (use a hardware profile with one, or add it)."
            .into());
    }
    if can_logger_enabled && !uplink.has_wifi() {
        return Err("[network.can_logger].enabled = true needs [network.wifi].enabled = true: \
                    SavvyCAN connects to the device, which a carrier network doesn't allow."
            .into());
    }
    Ok(uplink)
}

/// Whether LAN direct is built in: on every build that joins WiFi (a carrier network
/// doesn't let the phone reach the device).
fn lan_on_uplink(uplink: Uplink) -> bool {
    uplink.has_wifi()
}

/// The board-esp feature that builds LAN direct in: the ESP32-C3 serves one phone at once,
/// to leave a TLS broker the heap it needs (docs/lan.md).
fn lan_feature(mcu: &str) -> &'static str {
    match mcu {
        "esp32c3" => "lan-one-client",
        _ => "lan",
    }
}

/// The generated `main.rs` code that spawns the MQTT relay driver: on `net_stack`, with
/// `lte_stack` as the fallback when the build joins both networks.
fn mqtt_driver_spawn_code(uplink: Uplink) -> String {
    let fallback = if uplink == Uplink::Both { "Some(lte_stack)" } else { "None" };
    format!(
        "    spawner\n\
         \x20       .spawn(board_esp::mqtt_driver_task(net_stack, {fallback}).unwrap());\n"
    )
}

/// Whether the build has TLS for MQTT (the `mqtt-tls` feature): every build with an
/// uplink, since the broker is set at runtime over BLE, unless `tls_support` turns it off.
/// A build with LTE needs it: over the internet plain MQTT shows the broker's password and
/// who talks to the device, so the device refuses a `mqtt://` broker (docs/mqtt-relay.md).
fn esp_mqtt_tls(tls_support: bool, uplink: Uplink) -> Result<bool, String> {
    if uplink == Uplink::None {
        return Ok(false);
    }
    if uplink.has_lte() && !tls_support {
        return Err("[network.mqtt].tls_support = false: a build with LTE needs TLS".into());
    }
    Ok(tls_support)
}

/// Checks `[network.lte]` with the rules the firmware applies to what it sends the modem.
fn check_lte_settings(lte: &crate::LteConfig) -> Result<(), String> {
    let apn = lte
        .apn
        .as_deref()
        .ok_or("[network.lte].apn is required when [network.lte].enabled = true (your carrier's APN)")?;
    // The firmware quotes it in AT+CGDCONT, which can't escape anything.
    if apn.len() > 100 || !apn.bytes().all(|b| (0x20..0x7f).contains(&b) && b != b'"') {
        return Err("[network.lte].apn must be printable ASCII without '\"', at most 100 characters".into());
    }
    let pin = &lte.sim_pin;
    if !pin.is_empty() && (!(4..=8).contains(&pin.len()) || !pin.bytes().all(|b| b.is_ascii_digit())) {
        return Err("[network.lte].sim_pin must be 4 to 8 digits, or empty for a SIM without a PIN".into());
    }
    Ok(())
}

/// The generated `main.rs` code that opens the modem's UART and starts the LTE stack
/// as the variable `stack_var`.
fn lte_init_code(modem: &EspModemConfig, stack_var: &str) -> Result<String, String> {
    let kind = modem_kind_ident(&modem.kind)?;
    let pin = |field: &str, pin: Option<u8>, active_high: bool| match pin {
        Some(p) => format!(
            "        {field}: Some(board_esp::ControlPin::new(peripherals.GPIO{p}, {active_high})),\n"
        ),
        None => format!("        {field}: None,\n"),
    };
    let mut code = String::new();
    code.push_str(&format!("    let {stack_var} = board_esp::init_lte(\n        &spawner,\n"));
    code.push_str(&format!(
        "        board_esp::new_modem_uart(peripherals.UART1, peripherals.GPIO{}, peripherals.GPIO{}, {}),\n",
        modem.uart_tx_pin, modem.uart_rx_pin, modem.baudrate
    ));
    code.push_str("        board_esp::ModemPins {\n");
    code.push_str(&pin("    power_enable", modem.power_enable_pin, parse_level("power_enable_level", &modem.power_enable_level)?));
    code.push_str(&pin("    pwrkey", modem.pwrkey_pin, parse_level("pwrkey_level", &modem.pwrkey_level)?));
    code.push_str(&pin("    reset", modem.reset_pin, parse_level("reset_level", &modem.reset_level)?));
    // DTR is asserted low, as on the modem's own pin.
    code.push_str(&pin("    dtr", modem.dtr_pin, false));
    code.push_str("        },\n");
    code.push_str(&format!(
        "        board_esp::LteSettings {{\n\
         \x20           kind: {kind},\n\
         \x20           apn: LTE_APN,\n\
         \x20           username: LTE_USERNAME,\n\
         \x20           password: LTE_PASSWORD,\n\
         \x20           sim_pin: LTE_SIM_PIN,\n\
         \x20       }},\n    );\n"
    ));
    Ok(code)
}

#[derive(Deserialize)]
struct EspConfig {
    mcu: String,
    #[serde(default)]
    modem: Option<EspModemConfig>,
    #[serde(default)]
    ble: EspBleConfig,
    #[serde(default)]
    can_buses: Vec<toml::Value>,
    #[serde(default)]
    status_leds: Vec<toml::Value>,
}

pub struct Builder;

impl Builder {
    fn get_esp_config(config: &Config) -> EspConfig {
        config.hardware.get("esp")
            .expect("Missing [hardware.esp] section in config")
            .clone()
            .try_into()
            .expect("Invalid [hardware.esp] config format")
    }

    /// Where `compile` keeps the main heap size it fitted last, for a profile: the key of
    /// the `main.rs` it was for, and the size.
    fn fitted_heap_cache(release: bool) -> String {
        format!(".app_build/main-heap-{}", if release { "release" } else { "debug" })
    }

    /// A key for the generated `main.rs` apart from its main heap size: the same key means
    /// the same configuration.
    fn main_rs_key() -> Option<String> {
        use std::hash::{Hash, Hasher};
        let main_rs = with_main_heap_size(&fs::read_to_string(MAIN_RS).ok()?, 0)?;
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        main_rs.hash(&mut hasher);
        Some(format!("{:016x}", hasher.finish()))
    }

    /// Remembers `size` as the fitted main heap for the generated `main.rs`.
    fn keep_fitted_heap(cache: &str, size: u32) {
        if let Some(key) = Self::main_rs_key() {
            let _ = fs::write(cache, format!("{key} {size}"));
        }
    }

    /// Writes the generated `main.rs` with the main heap set to `size` bytes.
    fn set_main_heap_size(size: u32) {
        let main_rs = fs::read_to_string(MAIN_RS).expect("Failed to read .app_build/src/main.rs");
        let main_rs = with_main_heap_size(&main_rs, size).expect("No main heap in main.rs");
        fs::write(MAIN_RS, main_rs).expect("Failed to write .app_build/src/main.rs");
    }

    /// The firmware image `cargo build` writes in `.app_build`.
    fn elf_path(config: &Config, release: bool) -> String {
        let target_arch = mcu_to_target_arch(&Self::get_esp_config(config).mcu);
        let profile_dir = if release { "release" } else { "debug" };
        format!(".app_build/target/{target_arch}/{profile_dir}/app-build")
    }

    fn execute_cargo_command(&self, config: &Config, cargo_cmd: &str, release: bool) {
        let esp_hw = Self::get_esp_config(config);
        let mcu = &esp_hw.mcu;

        let target_arch = mcu_to_target_arch(mcu);

        let mut cmd = Command::new("cargo");
        // The dependencies' build scripts have no business with it.
        cmd.env_remove(crate::firmware_package::SIGNING_KEY_ENV);

        if target_arch.starts_with("xtensa") {
            cmd.arg("+esp");
        } else if cargo_cmd == "build" || cargo_cmd == "run" {
            check_riscv_rust();
        }

        cmd.arg(cargo_cmd)
            .env("ESP_LOG", "info")
            .current_dir(".app_build");

        if release {
            cmd.arg("--release");
        }

        let features = format!("esp-hal/{mcu},esp-rtos/{mcu},esp-backtrace/{mcu},esp-println/{mcu},esp-radio/{mcu},esp-storage/{mcu},esp-bootloader-esp-idf/{mcu}");
        cmd.arg("--features").arg(features);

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
        let esp = Self::get_esp_config(config);
        if esp.mcu == "esp32s2" {
            eprintln!("Error: The ESP32-S2 chip does not have Bluetooth/BLE capabilities. This project strictly requires BLE for phone app configuration and control.");
            exit(1);
        }
        let supported_mcus = ["esp32", "esp32s3", "esp32c3", "esp32c6"];
        if !supported_mcus.contains(&esp.mcu.as_str()) {
            eprintln!("Error: Unsupported ESP MCU '{}'. Supported MCUs are: {:?}", esp.mcu, supported_mcus);
            exit(1);
        }
        let pairing_pin = esp.ble.pairing_button_pin.unwrap_or(0);
        if pairing_pin > 48 {
            eprintln!(
                "Error: [hardware.esp.ble].pairing_button_pin={:?} is out of range.",
                esp.ble.pairing_button_pin
            );
            std::process::exit(1);
        }
        if esp.ble.pairing_button_hold_s == 0
            || esp.ble.max_bonded_phones == 0
            || esp.ble.controller_lease_ttl_s == 0
        {
            eprintln!(
                "Error: BLE lifecycle values must be > 0 (pairing_button_hold_s, max_bonded_phones, controller_lease_ttl_s)."
            );
            exit(1);
        }
    }

    fn rust_analyzer_config(&self, config: &Config) -> RustAnalyzerConfig {
        let mcu = Self::get_esp_config(config).mcu;
        let target = mcu_to_target_arch(&mcu);
        let mut ra = RustAnalyzerConfig {
            features: vec![mcu.clone()],
            target: Some(target.to_string()),
            // std-only crates can't be checked for a no_std target.
            check_exclude: vec!["xtask".into(), "build-utils".into(), "board-pc".into()],
            check_skip_tests: true,
            ..Default::default()
        };
        // Xtensa has no prebuilt `core`: mirror the `+esp` toolchain and build-std
        // that execute_cargo_command and .app_build/.cargo/config.toml use.
        if target.starts_with("xtensa") {
            ra.extra_env.push(("RUSTUP_TOOLCHAIN".into(), "esp".into()));
            ra.extra_args.push("-Zbuild-std=core,alloc".into());
        }
        ra
    }

    fn debug_launch_config(&self, config: &Config) -> serde_json::Value {
        let mcu = Self::get_esp_config(config).mcu;
        let target = mcu_to_target_arch(&mcu);
        // "esp32c3" -> "ESP32-C3", "esp32" -> "ESP32"
        let variant = mcu.trim_start_matches("esp32").to_uppercase();
        let chip_name = if variant.is_empty() { "ESP32".to_string() } else { format!("ESP32-{variant}") };
        serde_json::json!({
            "type": "probe-rs-debug",
            "request": "launch",
            "name": format!("{LAUNCH_NAME_PREFIX}debug {chip_name} (probe-rs)"),
            "preLaunchTask": "Build: ESP firmware (debug)",
            "chip": mcu,
            "flashingConfig": {
                "flashingEnabled": true,
                "resetAfterFlashing": true,
                "haltAfterReset": true
            },
            "coreConfigs": [{
                "coreIndex": 0,
                "programBinary": format!("{}/.app_build/target/{target}/debug/app-build", firmware_dir())
            }]
        })
    }

    fn generate_app_build(&self, config: &Config) {
        let transport = load_transport_contract();
        validate_ble_transport_contract(&transport);

        let esp_hw = Self::get_esp_config(config);
        let vehicle_platform = &config.target.platform;

        let crate::PlatformMeta {
            platform_id,
            can_bus_count,
            ..
        } = crate::load_platform_meta(vehicle_platform);
        let (vehicle_crate_name, vehicle_crate_ident) = crate::load_vehicle_crate_info(vehicle_platform);

        // Validate CAN bus count
        if esp_hw.can_buses.len() < can_bus_count {
            eprintln!(
                "Vehicle '{}' requires {} CAN bus(es) but [hardware.esp] only defines {} [[hardware.esp.can_buses]] entries.",
                vehicle_platform, can_bus_count, esp_hw.can_buses.len()
            );
            exit(1);
        }

        // Generate per-bus CAN hardware init expressions and task definitions.
        // FIXME: Only the first `can_bus_count` buses are wired up; extras in config are ignored.
        let mut can_hardware_init = String::new();
        let mut can_task_defs = String::new();
        let mut can_task_spawns = String::new();
        let mut mcp_spi_idx: u8 = 2; // SPI0/SPI1 reserved for flash; MCP2515 buses start at SPI2
        let filters_expr = format!("{}::CAN_FILTERS", vehicle_crate_ident);
        let vehicle_buses = crate::load_vehicle_can_buses(vehicle_platform);
        can_hardware_init.push_str(&crate::generate_fd_bus_declarations(&vehicle_buses, can_bus_count));

        for (bus_id, bus) in esp_hw.can_buses.iter().take(can_bus_count).enumerate() {
            let interface = bus.get("interface")
                .and_then(|v| v.as_str())
                .unwrap_or_else(|| { eprintln!("\u{274c} can_buses entry {} is missing 'interface'", bus_id); exit(1); });

            match interface {
                "twai" => {
                    let tx = bus.get("tx_pin").and_then(|v| v.as_integer())
                        .unwrap_or_else(|| { eprintln!("\u{274c} TWAI bus {} missing 'tx_pin'", bus_id); exit(1); });
                    let rx = bus.get("rx_pin").and_then(|v| v.as_integer())
                        .unwrap_or_else(|| { eprintln!("\u{274c} TWAI bus {} missing 'rx_pin'", bus_id); exit(1); });
                    let bitrate = bus.get("bitrate").and_then(|v| v.as_integer()).unwrap_or(500_000) as u32;
                    match bitrate {
                        125_000 | 250_000 | 500_000 | 1_000_000 => {}
                        other => { eprintln!("\u{274c} Unsupported bitrate {} for TWAI bus {}. Use: 125000, 250000, 500000, 1000000.", other, bus_id); exit(1); }
                    };
                    if let Err(e) = crate::check_can_bitrate(bus_id, bitrate, vehicle_buses.get(bus_id)) {
                        eprintln!("\u{274c} {e} Set 'bitrate' in this [[hardware.esp.can_buses]] entry.");
                        exit(1);
                    }
                    let mut standby_init = String::new();
                    if let Some(enable_pin) = bus.get("enable_pin").and_then(|v| v.as_integer()) {
                        let enable_level = bus.get("enable_level").and_then(|v| v.as_str()).unwrap_or("high");
                        let level_enum = if enable_level.eq_ignore_ascii_case("low") {
                            "esp_hal::gpio::Level::Low"
                        } else {
                            "esp_hal::gpio::Level::High"
                        };
                        standby_init = format!(
                            "    let _can_bus_{0}_enable = esp_hal::gpio::Output::new(peripherals.GPIO{1}, {2}, esp_hal::gpio::OutputConfig::default());\n",
                            bus_id, enable_pin, level_enum
                        );
                    }
                    can_hardware_init.push_str(&format!(
                        "{4}    let can_bus_{0} = board_esp::init_twai(peripherals.TWAI0, peripherals.GPIO{2}, peripherals.GPIO{1}, {3}, {5});\n",
                        bus_id, tx, rx, filters_expr, standby_init, bitrate
                    ));
                    can_task_defs.push_str(&format!(
                        "#[embassy_executor::task]\nasync fn can_bus_{0}_task(driver: board_esp::TwaiDriver) {{\n    board_esp::run_twai_loop(driver, {0}, {1}).await;\n}}\n",
                        bus_id, filters_expr
                    ));
                    can_task_spawns.push_str(&format!(
                        "                s.spawn(can_bus_{0}_task(can_bus_{0}).unwrap());\n",
                        bus_id
                    ));
                }
                "mcp2515" => {
                    let cs   = bus.get("cs_pin")  .and_then(|v| v.as_integer()).unwrap_or_else(|| { eprintln!("\u{274c} MCP2515 bus {} missing 'cs_pin'",   bus_id); exit(1); });
                    let clk  = bus.get("clk_pin") .and_then(|v| v.as_integer()).unwrap_or_else(|| { eprintln!("\u{274c} MCP2515 bus {} missing 'clk_pin'",  bus_id); exit(1); });
                    let mosi = bus.get("mosi_pin").and_then(|v| v.as_integer()).unwrap_or_else(|| { eprintln!("\u{274c} MCP2515 bus {} missing 'mosi_pin'", bus_id); exit(1); });
                    let miso = bus.get("miso_pin").and_then(|v| v.as_integer()).unwrap_or_else(|| { eprintln!("\u{274c} MCP2515 bus {} missing 'miso_pin'", bus_id); exit(1); });
                    let int  = bus.get("int_pin") .and_then(|v| v.as_integer()).unwrap_or_else(|| { eprintln!("\u{274c} MCP2515 bus {} missing 'int_pin'",  bus_id); exit(1); });
                    let can_speed_str = bus.get("can_speed").and_then(|v| v.as_str()).unwrap_or("500kbps");
                    let mcp_speed_str = bus.get("mcp_speed").and_then(|v| v.as_str()).unwrap_or("16mhz");
                    let can_speed_expr = match can_speed_str {
                        "100kbps"  => "board_esp::CanSpeed::Kbps100",
                        "125kbps"  => "board_esp::CanSpeed::Kbps125",
                        "250kbps"  => "board_esp::CanSpeed::Kbps250",
                        "500kbps"  => "board_esp::CanSpeed::Kbps500",
                        "1000kbps" => "board_esp::CanSpeed::Kbps1000",
                        other => { eprintln!("\u{274c} Unknown can_speed '{}' for bus {}. Use: 100kbps, 125kbps, 250kbps, 500kbps, 1000kbps.", other, bus_id); exit(1); }
                    };
                    let mcp_speed_expr = match mcp_speed_str {
                        "8mhz"  => "board_esp::McpSpeed::MHz8",
                        "16mhz" => "board_esp::McpSpeed::MHz16",
                        other => { eprintln!("\u{274c} Unknown mcp_speed '{}' for bus {}. Use: 8mhz, 16mhz.", other, bus_id); exit(1); }
                    };
                    let can_bitrate = match can_speed_str {
                        "100kbps" => 100_000, "125kbps" => 125_000, "250kbps" => 250_000,
                        "500kbps" => 500_000, _ => 1_000_000,
                    };
                    if let Err(e) = crate::check_can_bitrate(bus_id, can_bitrate, vehicle_buses.get(bus_id)) {
                        eprintln!("\u{274c} {e} Set 'can_speed' in this [[hardware.esp.can_buses]] entry.");
                        exit(1);
                    }
                    let spi  = format!("SPI{}", mcp_spi_idx);
                    mcp_spi_idx += 1;
                    can_hardware_init.push_str(&format!(
                        "    let can_bus_{0}_cs = esp_hal::gpio::Output::new(peripherals.GPIO{2}, esp_hal::gpio::Level::High, esp_hal::gpio::OutputConfig::default());\n\
                             let can_bus_{0}_int = esp_hal::gpio::Input::new(peripherals.GPIO{7}, esp_hal::gpio::InputConfig::default().with_pull(esp_hal::gpio::Pull::Up));\n\
                         let (can_bus_{0}, can_bus_{0}_int) = board_esp::init_mcp2515(\n\
                             peripherals.{1},\n\
                             peripherals.GPIO{3},\n\
                             peripherals.GPIO{4},\n\
                             peripherals.GPIO{5},\n\
                             can_bus_{0}_cs,\n\
                             {6},\n\
                             {0},\n\
                             {8},\n\
                             {9},\n\
                             can_bus_{0}_int,\n\
                         );\n",
                        bus_id, spi, cs, clk, mosi, miso, filters_expr, int, can_speed_expr, mcp_speed_expr
                    ));
                    // The MCP2515 has only 6 hardware RX filters, and `init_mcp2515` programs
                    // the first 6 of this bus's filters with exact-match masks. Any filter past
                    // the sixth would never match: its frames are rejected in hardware before
                    // the software filter sees them, so the vehicle would silently miss those
                    // signals (E-GMP has 33 filters on bus 0). Today those register writes
                    // happen outside Configuration mode and have no effect, so the chip
                    // accepts every frame (see docs/can.md); this check keeps a vehicle from
                    // relying on that, since fixing the writes would start dropping frames.
                    // The vehicle's filters are a Rust const, so xtask can't count them here;
                    // instead the generated main.rs gets a compile-time check that fails the
                    // build. Lifting the limit means accepting all frames in hardware (as CAN
                    // debug mode does) and filtering in software, at the risk of RX overruns
                    // on a busy bus.
                    can_task_defs.push_str(&format!(
                        "const _: () = assert!(\n    board_esp::bus_filter_count({1}, {0}) <= board_esp::MCP2515_HW_FILTERS,\n    \"CAN bus {0} is an MCP2515, which has 6 hardware RX filters, but the vehicle defines more than 6 CAN filters for this bus: the frames past the sixth would be silently dropped. Use a TWAI bus for this vehicle, or see the MCP2515 notes in boards/esp/xtask_builder.rs.\"\n);\n",
                        bus_id, filters_expr
                    ));
                    can_task_defs.push_str(&format!(
                        "#[embassy_executor::task]\nasync fn can_bus_{0}_task(driver: board_esp::Mcp2515Driver, int_pin: board_esp::CanIntPin) {{\n    board_esp::run_mcp2515_loop(driver, int_pin, {0}, {1}).await;\n}}\n",
                        bus_id, filters_expr
                    ));
                    can_task_spawns.push_str(&format!(
                        "                s.spawn(can_bus_{0}_task(can_bus_{0}, can_bus_{0}_int).unwrap());\n",
                        bus_id
                    ));
                }
                other => {
                    eprintln!("\u{274c} Unknown CAN interface '{}' for bus {}. Supported: 'twai', 'mcp2515'.", other, bus_id);
                    exit(1);
                }
            }
        }

        // Build .app_build/Cargo.toml
        let mut cargo_toml = String::new();
        cargo_toml.push_str("[package]\nname = \"app-build\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n");
        cargo_toml.push_str("[dependencies]\n");
        cargo_toml.push_str("core-interface = { path = \"../core-interface\" }\n");
        crate::warn_removed_mqtt_keys(config);
        crate::warn_removed_network_keys(config);
        let lte = &config.network.lte;
        let uplink = select_uplink(
            config.network.wifi.enabled,
            lte.enabled,
            esp_hw.modem.is_some(),
            config.network.can_logger.enabled,
        )
        .unwrap_or_else(|e| {
            eprintln!("\u{274c} {e}");
            exit(1);
        });
        // LAN direct runs on the WiFi stack, also in a build that joins LTE too.
        let lan_enabled = lan_on_uplink(uplink);
        let mqtt_tls_built_in = esp_mqtt_tls(config.network.mqtt.tls_support, uplink)
        .unwrap_or_else(|e| {
            eprintln!("\u{274c} {e}");
            exit(1);
        });
        let lan_feature_name;
        let mut board_features = vec!["\"hardware\""];
        if mqtt_tls_built_in {
            board_features.push("\"mqtt-tls\"");
        }
        if lan_enabled {
            lan_feature_name = format!("\"{}\"", lan_feature(&esp_hw.mcu));
            board_features.push(&lan_feature_name);
        }
        let board_features = board_features.join(", ");
        cargo_toml.push_str(&format!(
            "board-esp = {{ path = \"../boards/esp\", features = [{board_features}] }}\n"
        ));
        cargo_toml.push_str(&format!(
            "{} = {{ path = \"../cars/{}\" }}\n",
            vehicle_crate_name, vehicle_platform
        ));
        let v = |name: &str| crate::ws_dep_version(&config.workspace_deps, name);
        let board_toml = load_esp_board_toml();
        let ev = |name: &str| esp_dep_version(&board_toml, name);
        cargo_toml.push_str(&format!("esp-hal = {{ version = \"{}\", features = [\"unstable\"] }}\n", ev("esp-hal")));
        cargo_toml.push_str(&format!("esp-rtos = {{ version = \"{}\", features = [\"embassy\", \"esp-radio\", \"esp-alloc\"] }}\n", ev("esp-rtos")));
        cargo_toml.push_str(&format!("esp-backtrace = {{ version = \"{}\", features = [\"panic-handler\", \"println\"] }}\n", ev("esp-backtrace")));
        // The classic ESP32 has no USB-Serial-JTAG peripheral; log over UART0 there.
        let println_iface = if esp_hw.mcu == "esp32" { "uart" } else { "jtag-serial" };
        cargo_toml.push_str(&format!("esp-println = {{ version = \"{}\", default-features = false, features = [\"log-04\", \"{}\"] }}\n", ev("esp-println"), println_iface));
        cargo_toml.push_str(&format!("esp-alloc = \"{}\"\n", ev("esp-alloc")));
        cargo_toml.push_str(&format!("embassy-executor = \"{}\"\n", v("embassy-executor")));
        cargo_toml.push_str(&format!("embassy-time = \"{}\"\n", v("embassy-time")));
        cargo_toml.push_str(&format!("static_cell = \"{}\"\n", ev("static_cell")));
        cargo_toml.push_str(&format!("log = \"{}\"\n", v("log")));
        // Direct dep so we can forward the MCU chip feature via --features esp-radio/<mcu>
        cargo_toml.push_str(&format!("esp-radio = {{ version = \"{}\", features = [\"wifi\", \"ble\", \"unstable\"] }}\n", ev("esp-radio")));
        // Direct dep so we can forward the MCU chip feature via --features esp-storage/<mcu>
        cargo_toml.push_str(&format!("esp-storage = {{ version = \"{}\", features = [\"critical-section\"] }}\n", ev("esp-storage")));
        // App descriptor for the ESP-IDF 2nd stage bootloader (sets min_efuse_blk_rev_full to 0)
        cargo_toml.push_str(&format!("esp-bootloader-esp-idf = {{ version = \"{}\" }}\n", ev("esp-bootloader-esp-idf")));

        cargo_toml.push_str(&crate::workspace_patch_section(config));

        // Debug-profile: optimize for size while keeping debug symbols so probe-rs can still
        // attach.  Without this, opt-level=0 leaves BLE/rand_chacha stack frames so large that
        // the default Embassy task stack overflows, corrupting return addresses and producing the
        // misleading infinite-recursion trace seen in the backtrace.
        cargo_toml.push_str("\n[profile.dev]\nopt-level = \"s\"\ndebug = true\n");

        // Release-profile: an update over BLE needs two copies of the image in flash, and on
        // a 4 MB chip Cargo's defaults make it too large for that. Both parts are needed:
        // fat LTO in one unit, and optimizing for size.
        cargo_toml.push_str(
            "\n[profile.release]\nopt-level = \"s\"\nlto = \"fat\"\ncodegen-units = 1\n",
        );

        // Build .app_build/src/main.rs from template
        // Generate network constants and WiFi/MQTT driver spawn

        let ble_device_name = esp_hw
            .ble
            .device_name
            .as_deref()
            .unwrap_or(transport.ble.service.name.as_str());
        let ble_device_name = escape_rust_string(ble_device_name);

        let ble_constants = format!(
            "const BLE_DEVICE_NAME_BASE: &str = \"{ble_name}\";\n\
             const BLE_PAIRING_BUTTON_PIN: Option<u8> = {pair_btn};\n\
             const BLE_PAIRING_BUTTON_HOLD_S: u32 = {pair_hold};\n\
             const BLE_PAIRING_WINDOW_S: u32 = {pair_window};\n\
             const BLE_FIRST_SETUP_PAIRING_WINDOW_S: u32 = {first_setup_window};\n\
             const BLE_MAX_BONDED_PHONES: u8 = {max_bonds};\n\
             const BLE_CONTROLLER_LEASE_TTL_S: u32 = {lease_ttl};\n\
             const BLE_POWER_CYCLE_RESET: Option<board_esp::PowerCycleReset> = {power_cycle_reset};",
            ble_name = ble_device_name,
            pair_btn = match esp_hw.ble.pairing_button_pin {
                Some(p) if p >= 0 => format!("Some({})", p),
                _ => "None".to_string()
            },
            pair_hold = esp_hw.ble.pairing_button_hold_s,
            pair_window = transport.ble.pairing.pairing_window_seconds,
            first_setup_window = transport.ble.pairing.first_setup_pairing_window_seconds,
            max_bonds = esp_hw.ble.max_bonded_phones,
            lease_ttl = esp_hw.ble.controller_lease_ttl_s,
            // Boards with a pairing button open the window with it instead.
            power_cycle_reset = match esp_hw.ble.pairing_button_pin {
                Some(p) if p >= 0 => "None".to_string(),
                _ => format!(
                    "Some(board_esp::PowerCycleReset {{ short_boots: {}, uptime_s: {} }})",
                    transport.ble.pairing.power_cycle_reset_short_boots,
                    transport.ble.pairing.power_cycle_reset_uptime_seconds,
                ),
            },
        );

        let mut uplink_constants = String::new();
        if uplink.has_lte() {
            check_lte_settings(lte).unwrap_or_else(|e| {
                eprintln!("\u{274c} {e}");
                exit(1);
            });
            uplink_constants.push_str(&format!(
                "const LTE_APN: &str = \"{}\";\n\
                 const LTE_USERNAME: &str = \"{}\";\n\
                 const LTE_PASSWORD: &str = \"{}\";\n\
                 const LTE_SIM_PIN: &str = \"{}\";\n",
                escape_rust_string(lte.apn.as_deref().unwrap_or("")),
                escape_rust_string(&lte.username),
                escape_rust_string(&lte.password),
                escape_rust_string(&lte.sim_pin),
            ));
        }

        let network_constants = if uplink != Uplink::None {
            format!("{uplink_constants}{ble_constants}")
        } else {
            ble_constants
        };

        // `net_stack` is the preferred uplink: WiFi when the build joins it (LAN direct
        // and the CAN logger run there), else LTE. With both, LTE is `lte_stack`.
        let mut network_hardware_init = String::new();
        if uplink.has_wifi() {
            network_hardware_init.push_str(concat!(
                "    let net_stack = board_esp::init_wifi(\n",
                "        &spawner,\n",
                "        peripherals.WIFI,\n",
                "    );\n",
            ));
        }
        if uplink.has_lte() {
            let modem = esp_hw.modem.as_ref().expect("select_uplink checked the modem");
            let stack_var = if uplink == Uplink::Both { "lte_stack" } else { "net_stack" };
            network_hardware_init.push_str(&lte_init_code(modem, stack_var).unwrap_or_else(|e| {
                eprintln!("\u{274c} {e}");
                exit(1);
            }));
        }

        let ble_driver_spawn = concat!(
            "    spawner\n",
            "        .spawn(board_esp::ble_transport_task(\n",
            "            peripherals.BT,\n",
            "            peripherals.FLASH,\n",
            "            BLE_DEVICE_NAME_BASE,\n",
            "            BLE_POWER_CYCLE_RESET,\n",
            "        ).unwrap());\n",
        ).to_string();

        let mqtt_driver_spawn = if uplink != Uplink::None {
            format!(
                "    core_interface::set_mqtt_tls_support({tls}, {lte});\n{spawn}",
                tls = mqtt_tls_built_in,
                lte = uplink.has_lte(),
                spawn = mqtt_driver_spawn_code(uplink),
            )
        } else {
            "    // No uplink (WiFi and LTE disabled): MQTT driver not spawned.\n".to_string()
        };

        let can_logger = &config.network.can_logger;
        // `select_uplink` only allows the logger with WiFi, which is `net_stack`.
        let can_logger_spawn = if can_logger.enabled {
            format!(
                "    spawner\n\
                 \x20       .spawn(board_esp::can_logger_task(net_stack, {port}, {buses}).unwrap());\n",
                port = can_logger.port,
                buses = can_bus_count,
            )
        } else {
            String::new()
        };

        let lan_spawn = if lan_enabled {
            "    board_esp::start_lan(&spawner, net_stack, core_interface::LAN_TCP_PORT, BLE_DEVICE_NAME_BASE, true);\n".to_string()
        } else {
            String::new()
        };

        let is_dual_core = esp_hw.mcu == "esp32" || esp_hw.mcu == "esp32s3";
        // A build that joins WiFi and LTE has both network stacks in static RAM, which
        // takes ~48 KB from the shared stack/heap SRAM on the dual-core chips. On the
        // ESP32-S3 part of the heap is in the bootloader's RAM (below), which leaves enough
        // for the main stack: with TLS and LAN direct 12 KB was left, and it overflowed.
        let both_on_s3 = esp_hw.mcu == "esp32s3" && uplink == Uplink::Both;
        // A first guess, small enough to link: `compile` then sizes the heap so the main
        // stack is `MAIN_STACK`.
        let heap_size = match (is_dual_core, uplink == Uplink::Both) {
            _ if both_on_s3 => "88 * 1024",
            (true, false) => "160 * 1024",
            (true, true) => "104 * 1024",
            (false, _) => "83 * 1024",
        };
        // RAM used by the 2nd-stage bootloader is free once the app runs. On the RISC-V
        // chips it is a separate ~64 KB region, so use it as extra heap for the WiFi/BLE
        // stacks instead of taking more from the shared stack/heap SRAM.
        let reclaimed_heap = if mcu_to_target_arch(&esp_hw.mcu).starts_with("riscv") {
            "    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 64 * 1024);\n"
        } else if both_on_s3 {
            "    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 72 * 1024);\n"
        } else {
            ""
        };

        let can_driver_spawn = if is_dual_core {
            format!(
                "    static CORE1_STACK: static_cell::StaticCell<esp_hal::system::Stack<8192>> = static_cell::StaticCell::new();\n\
                     static CORE1_EXECUTOR: static_cell::StaticCell<esp_rtos::embassy::Executor> = static_cell::StaticCell::new();\n\
                 \n\
                     esp_rtos::start_second_core(\n\
                         peripherals.CPU_CTRL,\n\
                         unsafe {{ esp_hal::interrupt::software::SoftwareInterrupt::<1>::steal() }},\n\
                         CORE1_STACK.init(esp_hal::system::Stack::new()),\n\
                         move || {{\n\
                             CORE1_EXECUTOR.init(esp_rtos::embassy::Executor::new()).run(|s: embassy_executor::Spawner| {{\n\
                 {0}            }});\n\
                         }},\n\
                     );\n",
                can_task_spawns
            )
        } else {
            can_task_spawns.replace("                s.spawn(", "    spawner.spawn(")
        };

        let mut idle_loop = String::new();
        if esp_hw.status_leds.is_empty() {
            idle_loop.push_str("    loop {\n        embassy_time::Timer::after(embassy_time::Duration::from_secs(1)).await;\n    }");
        } else {
            let mut init_block = String::new();
            let mut loop_block = String::new();
            loop_block.push_str("        let flags = board_esp::status_leds::get_flags();\n");

            for led in &esp_hw.status_leds {
                let typ = led.get("type").and_then(|v| v.as_str()).unwrap_or("gpio");
                if typ == "gpio" {
                    let pin = led.get("pin").and_then(|v| v.as_integer()).unwrap_or_else(|| { eprintln!("Status LED missing 'pin'"); exit(1); });
                    let role = led.get("role").and_then(|v| v.as_str()).unwrap_or("power");
                    let role_ident = role.replace('-', "_");
                    
                    let active_low = led.get("active_low").and_then(|v| v.as_bool()).unwrap_or(true);
                    let (on_level, off_level) = if active_low {
                        ("set_low", "set_high")
                    } else {
                        ("set_high", "set_low")
                    };
                    
                    let init_level = if active_low { "High" } else { "Low" };
                    init_block.push_str(&format!(
                        "    let mut led_{0} = esp_hal::gpio::Output::new(peripherals.GPIO{1}, esp_hal::gpio::Level::{2}, esp_hal::gpio::OutputConfig::default());\n",
                        role_ident, pin, init_level
                    ));
                    
                    let flag_const = match role {
                        "power" => "FLAG_POWER",
                        "wireless" => "FLAG_WIRELESS",
                        "can" => "FLAG_CAN",
                        _ => "FLAG_POWER", // fallback
                    };

                    loop_block.push_str(&format!(
                        "        if (flags & board_esp::status_leds::{1}) != 0 {{\n\
                                     led_{0}.{2}();\n\
                                 }} else {{\n\
                                     led_{0}.{3}();\n\
                                 }}\n",
                        role_ident, flag_const, on_level, off_level
                    ));
                    if role == "can" {
                        loop_block.push_str("        board_esp::status_leds::set_flag(board_esp::status_leds::FLAG_CAN, false);\n");
                    }
                }
            }
            loop_block.push_str("        embassy_time::Timer::after(embassy_time::Duration::from_millis(50)).await;\n");
            idle_loop.push_str(&init_block);
            idle_loop.push_str("    loop {\n");
            idle_loop.push_str(&loop_block);
            idle_loop.push_str("    }");
        }

        let template = fs::read_to_string("boards/esp/main.template.rs")
            .expect("\u{274c} Could not read boards/esp/main.template.rs");
        let main_rs = template
            .replace("{PLATFORM_ID}", &format!("0x{:08X}", platform_id))
            .replace("{VEHICLE_CRATE_IDENT}", &vehicle_crate_ident)
            .replace("{HEAP_SIZE}", heap_size)
            .replace("{RECLAIMED_HEAP}", reclaimed_heap)
            .replace("{CAN_HARDWARE_INIT}", &can_hardware_init)
            .replace("{CAN_TASK_DEFS}", &can_task_defs)
            .replace("{CAN_DRIVER_SPAWN}", &can_driver_spawn)
            .replace("{NETWORK_CONSTANTS}", &network_constants)
            .replace("{NETWORK_HARDWARE_INIT}", &network_hardware_init)
            .replace("{BLE_DRIVER_SPAWN}", &ble_driver_spawn)
            .replace("{MQTT_DRIVER_SPAWN}", &mqtt_driver_spawn)
            .replace("{CAN_LOGGER_SPAWN}", &can_logger_spawn)
            .replace("{LAN_SPAWN}", &lan_spawn)
            .replace("{IDLE_LOOP}", &idle_loop)
            .replace("{BUILD_KIND_INIT}", &(crate::build_kind_init(config)
                + &crate::firmware_package::firmware_build_init(config, &chip_name(&esp_hw.mcu), update_bootloader(&esp_hw.mcu).is_some())));

        let target_arch = mcu_to_target_arch(&esp_hw.mcu);
        let cargo_config = if target_arch.starts_with("xtensa") {
            format!(
                "[unstable]\nbuild-std = [\"core\", \"alloc\"]\n\n\
                 [build]\ntarget = \"{target}\"\n\n\
                 [target.{target}]\nrustflags = [\"-C\", \"link-arg=-Tlinkall.x\"]\n",
                target = target_arch
            )
        } else {
            format!(
                "[build]\ntarget = \"{target}\"\n\n\
                 [target.{target}]\nrustflags = [\"-C\", \"link-arg=-Tlinkall.x\"]\n",
                target = target_arch
            )
        };

        fs::create_dir_all(".app_build/src").expect("Failed to create .app_build/src");
        fs::create_dir_all(".app_build/.cargo").expect("Failed to create .app_build/.cargo");
        fs::write(".app_build/Cargo.toml", cargo_toml).expect("Failed to write .app_build/Cargo.toml");
        fs::write(".app_build/.cargo/config.toml", cargo_config).expect("Failed to write .app_build/.cargo/config.toml");
        fs::write(".app_build/src/main.rs", main_rs).expect("Failed to write .app_build/src/main.rs");
        
        // The generated crate resolves the root Cargo.toml's `[patch.crates-io]` (a git
        // `bitvec`; `radium` in the released 1.0 doesn't build for Xtensa). A Cargo.lock left
        // from an earlier build can pin the unpatched crates.io version, so it is deleted
        // to force a fresh resolve. Tracked for removal once a `bitvec` release with the fix
        // ships and the patch can go (see the reproducible-builds item in
        // OpenCarControls/contracts#11).
        let _ = fs::remove_file(".app_build/Cargo.lock");
    }

    fn compile(&self, config: &Config, release: bool) {
        let profile = if release { "release" } else { "debug (unoptimized)" };
        println!("Compiling the bare-metal firmware ({profile})...");
        // Taken out until this build fits again: a size that doesn't link isn't kept.
        let fitted = Self::fitted_heap_cache(release);
        let cached = fs::read_to_string(&fitted).ok().and_then(|cached| {
            let (key, size) = cached.split_once(' ')?;
            (key == Self::main_rs_key()?).then(|| size.trim().parse().ok())?
        });
        let _ = fs::remove_file(&fitted);
        if let Some(size) = cached {
            Self::set_main_heap_size(size);
        }
        self.execute_cargo_command(config, "build", release);

        // The heap is a static, and the stack gets the SRAM the statics leave: the heap
        // takes all of it but `MAIN_STACK`, so a new static takes from the heap, not the
        // stack. Linking twice gets that size, and the cache spares the 2nd link next time.
        let elf_path = Self::elf_path(config, release);
        let stack = match fs::read(&elf_path).map(|elf| main_stack_size(&elf)) {
            Ok(Ok(stack)) => stack,
            _ => {
                eprintln!("\u{274c} Can't read the main stack's size from {elf_path}.");
                exit(1);
            }
        };
        let main_rs = fs::read_to_string(MAIN_RS).unwrap_or_default();
        let Some(heap) = main_heap_size(&main_rs) else {
            eprintln!("\u{274c} No main heap size in {MAIN_RS}.");
            exit(1);
        };
        match fitted_main_heap(heap, stack) {
            Err(why) => {
                eprintln!("\u{274c} No room for the heap: {why}.");
                exit(1);
            }
            Ok(None) => {
                println!("Main heap: {heap} B, main stack: {stack} B.");
                Self::keep_fitted_heap(&fitted, heap);
            }
            Ok(Some(size)) => {
                println!(
                    "Main heap: {heap} B left a {stack} B main stack; linking again with {size} B."
                );
                Self::set_main_heap_size(size);
                self.execute_cargo_command(config, "build", release);
                match fs::read(&elf_path).map(|elf| main_stack_size(&elf)) {
                    Ok(Ok(stack)) if stack >= MAIN_STACK => {
                        println!("Main heap: {size} B, main stack: {stack} B.");
                        Self::keep_fitted_heap(&fitted, size);
                    }
                    stack => {
                        eprintln!(
                            "\u{274c} The main stack isn't {MAIN_STACK} B after resizing the heap \
                             ({stack:?})."
                        );
                        exit(1);
                    }
                }
            }
        }
    }

    fn flash(&self, config: &Config, port: Option<&str>, monitor: bool, release: bool) {
        let esp_hw = Self::get_esp_config(config);
        let mcu = &esp_hw.mcu;
        let elf_path = Self::elf_path(config, release);

        println!(
            "Flashing {} ({}) via {}...",
            mcu,
            elf_path,
            port.unwrap_or("auto-detected port"),
        );

        let mut cmd = Command::new("espflash");
        cmd.arg("flash");

        if let Some(p) = port {
            cmd.arg("--port").arg(p);
        }

        if monitor {
            cmd.arg("--monitor");
        }

        // A debug build is too large for a slot: it gets espflash's layout, without updates.
        if let Some(bootloader) = update_bootloader(mcu).filter(|_| release) {
            // The record of the slot to start is erased: the image goes to the first one.
            cmd.args(["--bootloader", &bootloader, "--partition-table", PARTITIONS]);
            cmd.args(["--erase-data-parts", "ota"]);
        }

        cmd.arg(&elf_path);

        let status = cmd.status().expect("Failed to execute espflash — is it installed?");
        if !status.success() {
            exit(status.code().unwrap_or(1));
        }

        if !monitor {
            println!("Flash complete.");
        }
    }

    fn package(&self, config: &Config) {
        let mcu = &Self::get_esp_config(config).mcu;
        let elf = Self::elf_path(config, true);
        fs::create_dir_all("dist").expect("Could not create dist");

        // To flash over USB. Not padded to the flash size: that would erase the settings,
        // which are at its end.
        let flash_image = format!("dist/{}.bin", crate::firmware_package::release_name(config));
        let bootloader = update_bootloader(mcu);
        let mut args = vec!["--merge", "--skip-padding"];
        if let Some(bootloader) = &bootloader {
            args.extend(["--bootloader", bootloader, "--partition-table", PARTITIONS]);
        }
        save_image(mcu, &args, &elf, &flash_image);
        println!("Flash image (at 0x0): {flash_image}");

        if bootloader.is_none() {
            println!("No update package: the {mcu} has no bootloader in {BOOTLOADERS}.");
            return;
        }
        if !crate::firmware_package::can_sign(config) {
            println!("No update package: there is no release key yet (docs/ota.md).");
            return;
        }
        let table = fs::read_to_string(PARTITIONS).expect("Could not read the partition table");
        let slot_bytes = slot_size(&table).unwrap_or_else(|e| crate::fail(&format!("{PARTITIONS}: {e}")));
        let image = ".app_build/update.bin";
        save_image(mcu, &["--partition-table", PARTITIONS], &elf, image);
        let image = fs::read(image).expect("Could not read the image espflash wrote");
        match crate::firmware_package::write_package(config, image, slot_bytes) {
            Ok(path) => println!("Update package: {path}"),
            Err(e) => crate::fail(&e),
        }
    }

    fn run(&self, config: &Config, release: bool) {
        println!("Running the firmware build pipeline...");
        // Builds with the fitted heap first: `cargo run` then has nothing to rebuild.
        self.compile(config, release);
        self.execute_cargo_command(config, "run", release);
    }

    fn clippy(&self, config: &Config) {
        println!("Running clippy on the firmware build pipeline...");
        self.execute_cargo_command(config, "clippy", true);
    }

    fn generate_app_test_build(&self, config: &Config) {
        let esp_hw = Self::get_esp_config(config);
        let mcu = &esp_hw.mcu;

        // Read platform meta for PLATFORM_ID
        let platform_id = crate::load_platform_meta(&config.target.platform).platform_id;

        // Read any user-defined on-hardware tests from boards/esp/tests/hardware.rs
        let extra_tests = fs::read_to_string("boards/esp/tests/hardware.rs").unwrap_or_default();

        // Build .app_test_build/Cargo.toml
        let mut cargo_toml = String::new();
        cargo_toml.push_str("[workspace]\n\n[package]\nname = \"app-test-build\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n");
        cargo_toml.push_str("[dependencies]\n");
        cargo_toml.push_str("core-interface = { path = \"../core-interface\" }\n");
        cargo_toml.push_str("board-esp = { path = \"../boards/esp\", features = [\"hardware\"] }\n");
        let v = |name: &str| crate::ws_dep_version(&config.workspace_deps, name);
        let board_toml = load_esp_board_toml();
        let ev = |name: &str| esp_dep_version(&board_toml, name);
        cargo_toml.push_str(&format!("esp-hal = {{ version = \"{}\", features = [\"unstable\"] }}\n", ev("esp-hal")));
        cargo_toml.push_str(&format!("esp-rtos = {{ version = \"{}\", features = [\"embassy\", \"esp-alloc\"] }}\n", ev("esp-rtos")));
        cargo_toml.push_str(&format!("esp-radio = {{ version = \"{}\", features = [\"unstable\"] }}\n", ev("esp-radio")));
        cargo_toml.push_str(&format!("esp-storage = {{ version = \"{}\", features = [\"critical-section\"] }}\n", ev("esp-storage")));
        cargo_toml.push_str(&format!("esp-alloc = \"{}\"\n", ev("esp-alloc")));
        cargo_toml.push_str(&format!("esp-println = {{ version = \"{}\", features = [\"log-04\"] }}\n", ev("esp-println")));
        cargo_toml.push_str(&format!("embassy-executor = \"{}\"\n", v("embassy-executor")));
        cargo_toml.push_str(&format!("embassy-time = \"{}\"\n", v("embassy-time")));
        cargo_toml.push_str(&format!("static_cell = \"{}\"\n", ev("static_cell")));
        // external-executor: pass esp_rtos::embassy::Executor to the tests macro.
        // embassy-09: also required by the macro even with external-executor.
        // xtensa-semihosting: required for Xtensa targets (openocd-semihosting interface).
        // semihosting + panic-handler: re-enable defaults (workspace has default-features = false).
        // Do NOT include esp-backtrace here — embedded-test's panic-handler feature covers it,
        // and the chip feature for esp-backtrace is forwarded via board-esp's hardware feature.
        let is_xtensa = matches!(mcu.as_str(), "esp32" | "esp32s3");
        let embedded_test_features = if is_xtensa {
            "\"external-executor\", \"embassy-09\", \"semihosting\", \"xtensa-semihosting\", \"panic-handler\""
        } else {
            "\"external-executor\", \"embassy-09\", \"semihosting\", \"panic-handler\""
        };
        cargo_toml.push_str(&format!("embedded-test = {{ version = \"{}\", features = [{embedded_test_features}] }}\n", ev("embedded-test")));
        // No defmt in test build: _defmt_timestamp and _defmt_panic are not wired for Xtensa
        // without panic-probe. Test pass/fail is communicated via semihosting, not defmt RTT.
        cargo_toml.push_str(&format!("embedded-can = \"{}\"\n", v("embedded-can")));
        cargo_toml.push_str(&format!("esp-bootloader-esp-idf = {{ version = \"{}\" }}\n", ev("esp-bootloader-esp-idf")));

        // Chip-specific feature string — must include esp-radio/{mcu}, esp-storage/{mcu},
        // and esp-backtrace/{mcu} to satisfy build scripts pulled in transitively by board-esp's hardware feature.
        let features = format!(
            "\"esp-hal/{mcu}\", \"esp-rtos/{mcu}\", \"esp-println/{mcu}\", \"esp-radio/{mcu}\", \"esp-storage/{mcu}\", \"esp-bootloader-esp-idf/{mcu}\""
        );
        cargo_toml.push_str(&format!("\n[features]\ndefault = [{}]\n", features));

        // embedded-test requires harness = false for the binary target.
        cargo_toml.push_str("\n[[bin]]\nname = \"app-test-build\"\ntest = true\nharness = false\n");

        cargo_toml.push_str(&crate::workspace_patch_section(config));

        // Generate main.rs from template
        let template = fs::read_to_string("boards/esp/tests.template.rs")
            .expect("\u{274c} Could not read boards/esp/tests.template.rs");
        let main_rs = template
            .replace("{PLATFORM_ID}", &format!("0x{:08X}", platform_id))
            .replace("{ON_HARDWARE_TESTS}", &extra_tests);

        fs::create_dir_all(".app_test_build/src").expect("Failed to create .app_test_build/src");
        fs::write(".app_test_build/Cargo.toml", cargo_toml)
            .expect("Failed to write .app_test_build/Cargo.toml");
        fs::write(".app_test_build/src/main.rs", main_rs)
            .expect("Failed to write .app_test_build/src/main.rs");
            
        // Same as `.app_build`: delete the lock so the `bitvec` patch is resolved afresh.
        let _ = fs::remove_file(".app_test_build/Cargo.lock");
        
        println!(".app_test_build/ generated for {} ({})", mcu, config.target.platform);
    }

    fn test_hardware(&self, config: &Config) {
        let esp_hw = Self::get_esp_config(config);
        let mcu = &esp_hw.mcu;

        let target_arch = mcu_to_target_arch(mcu);

        println!("Compiling on-hardware tests for {} ({})...", mcu, target_arch);

        let mut build_cmd = Command::new("cargo");
        if target_arch.starts_with("xtensa") {
            build_cmd.arg("+esp").arg("-Zbuild-std=core,alloc");
        }
        build_cmd
            .arg("test")
            .arg("--no-run")
            .arg("--manifest-path").arg(".app_test_build/Cargo.toml")
            .arg("--target").arg(target_arch);
        build_cmd.env("RUSTFLAGS", "-C link-arg=-Tlinkall.x -C link-arg=-Tembedded-test.x");

        let status = build_cmd.status().expect("Failed to compile test binary");
        if !status.success() { exit(status.code().unwrap_or(1)); }

        // Locate the compiled test binary under .app_test_build/target/
        // Pick the most recently modified match to avoid stale hashes from prior builds.
        let test_bin_dir = format!(".app_test_build/target/{}/debug/deps", target_arch);
        let test_binary = fs::read_dir(&test_bin_dir)
            .unwrap_or_else(|_| panic!("\u{274c} Could not read {}", test_bin_dir))
            .filter_map(|e| e.ok())
            .filter(|e| {
                let name = e.file_name();
                let s = name.to_string_lossy();
                s.starts_with("app_test_build") && !s.contains('.')
            })
            .max_by_key(|e| e.metadata().and_then(|m| m.modified()).ok())
            .unwrap_or_else(|| panic!("\u{274c} Could not find test binary in {}", test_bin_dir))
            .path();

        println!("Flashing and running tests via probe-rs: {}", test_binary.display());
        // probe-rs needs raw USB access; in the dev container the USB device is
        // owned by root:root so we use `sudo` (passwordless in devcontainer) when
        // the direct open fails due to permissions.  Resolve the full path so sudo
        // can find the binary even if /usr/local/cargo/bin isn't in root's PATH.
        let probe_rs_bin = std::process::Command::new("sh")
            .args(["-c", "which probe-rs"])
            .output()
            .ok()
            .and_then(|o| if o.status.success() { Some(o.stdout) } else { None })
            .map(|b| String::from_utf8_lossy(&b).trim().to_string())
            .unwrap_or_else(|| "probe-rs".to_string());
        let run_status = Command::new("sudo")
            .arg("--preserve-env")
            .arg(&probe_rs_bin)
            .arg("run")
            .arg(&test_binary)
            .arg("--chip").arg(mcu)
            .status()
            .expect("probe-rs not found — install it with: cargo install probe-rs-tools");
        if !run_status.success() { exit(run_status.code().unwrap_or(1)); }
    }
}


#[cfg(test)]
mod update_tests {
    use super::*;

    #[test]
    fn the_slots_take_the_same_image() {
        let table = std::fs::read_to_string("../boards/esp/partitions.csv").unwrap();
        assert_eq!(slot_size(&table), Ok(0x1f0000));
        assert!(slot_size("ota_0, app, ota_0, 0x10000, 0x1f0000").is_err());
        assert!(slot_size("a, app, ota_0, 0, 0x10\nb, app, ota_1, 0, 0x20").is_err());
    }

    #[test]
    fn chips_are_named_as_people_write_them() {
        assert_eq!(chip_name("esp32"), "ESP32");
        assert_eq!(chip_name("esp32c3"), "ESP32-C3");
    }
}

#[cfg(test)]
mod lte_tests {
    use super::*;

    fn modem(toml_str: &str) -> EspModemConfig {
        toml::from_str(toml_str).unwrap()
    }

    #[test]
    fn uplinks_from_the_config() {
        assert_eq!(select_uplink(true, false, false, false), Ok(Uplink::Wifi));
        assert_eq!(select_uplink(false, true, true, false), Ok(Uplink::Lte));
        assert_eq!(select_uplink(false, false, true, false), Ok(Uplink::None));
        assert_eq!(select_uplink(true, true, true, false), Ok(Uplink::Both));
        assert!(select_uplink(true, true, false, false).is_err());
    }

    #[test]
    fn relay_prefers_wifi_and_falls_back_to_lte() {
        let both = mqtt_driver_spawn_code(Uplink::Both);
        assert!(both.contains("mqtt_driver_task(net_stack, Some(lte_stack))"));
        for single in [Uplink::Wifi, Uplink::Lte] {
            assert!(mqtt_driver_spawn_code(single).contains("mqtt_driver_task(net_stack, None)"));
        }
    }

    #[test]
    fn tls_is_built_in_unless_turned_off_and_lte_needs_it() {
        // Set over BLE: TLS in every build with an uplink.
        assert_eq!(esp_mqtt_tls(true, Uplink::Wifi), Ok(true));
        assert_eq!(esp_mqtt_tls(true, Uplink::None), Ok(false));
        assert_eq!(esp_mqtt_tls(false, Uplink::Wifi), Ok(false));
        // LTE needs TLS.
        for uplink in [Uplink::Lte, Uplink::Both] {
            assert_eq!(esp_mqtt_tls(true, uplink), Ok(true));
            assert!(esp_mqtt_tls(false, uplink).is_err());
        }
    }

    #[test]
    fn lan_runs_on_every_wifi_build() {
        assert!(lan_on_uplink(Uplink::Wifi));
        assert!(lan_on_uplink(Uplink::Both));
        assert!(!lan_on_uplink(Uplink::Lte));
        assert!(!lan_on_uplink(Uplink::None));
    }

    #[test]
    fn the_c3_serves_one_lan_client() {
        assert_eq!(lan_feature("esp32c3"), "lan-one-client");
        for mcu in ["esp32", "esp32s3", "esp32c6"] {
            assert_eq!(lan_feature(mcu), "lan");
        }
    }

    #[test]
    fn lte_needs_a_modem() {
        assert!(select_uplink(false, true, false, false).is_err());
    }

    #[test]
    fn can_logger_needs_wifi() {
        assert_eq!(select_uplink(true, false, false, true), Ok(Uplink::Wifi));
        assert_eq!(select_uplink(true, true, true, true), Ok(Uplink::Both));
        assert!(select_uplink(false, true, true, true).is_err());
        assert!(select_uplink(false, false, false, true).is_err());
    }

    #[test]
    fn lte_settings_are_checked() {
        let lte = |apn: Option<&str>, pin: &str| crate::LteConfig {
            enabled: true,
            apn: apn.map(str::to_string),
            sim_pin: pin.to_string(),
            ..Default::default()
        };
        assert!(check_lte_settings(&lte(Some("internet"), "")).is_ok());
        assert!(check_lte_settings(&lte(Some("internet"), "1234")).is_ok());
        assert!(check_lte_settings(&lte(None, "")).is_err());
        assert!(check_lte_settings(&lte(Some("bad\"apn"), "")).is_err());
        assert!(check_lte_settings(&lte(Some(&"a".repeat(101)), "")).is_err());
        assert!(check_lte_settings(&lte(Some("internet"), "123")).is_err());
        assert!(check_lte_settings(&lte(Some("internet"), "12a4")).is_err());
    }

    #[test]
    fn modem_config_defaults_and_unknown_fields() {
        let m = modem("kind = \"sim7670g\"\nuart_tx_pin = 11\nuart_rx_pin = 10");
        assert_eq!(m.baudrate, 115_200);
        assert_eq!(m.pwrkey_level, "high");
        assert_eq!(m.reset_level, "low");
        assert!(toml::from_str::<EspModemConfig>(
            "kind = \"sim7670g\"\nuart_tx_pin = 11\nuart_rx_pin = 10\ntx_pin = 3"
        )
        .is_err());
    }

    #[test]
    fn lte_init_code_wires_the_pins() {
        let code = lte_init_code(&modem(
            "kind = \"sim7670g\"\nuart_tx_pin = 11\nuart_rx_pin = 10\n\
             pwrkey_pin = 18\nreset_pin = 17\ndtr_pin = 9",
        ), "lte_stack")
        .unwrap();
        assert!(code.starts_with("    let lte_stack = board_esp::init_lte("));
        assert!(code.contains("new_modem_uart(peripherals.UART1, peripherals.GPIO11, peripherals.GPIO10, 115200)"));
        assert!(code.contains("power_enable: None,"));
        assert!(code.contains("pwrkey: Some(board_esp::ControlPin::new(peripherals.GPIO18, true)),"));
        assert!(code.contains("reset: Some(board_esp::ControlPin::new(peripherals.GPIO17, false)),"));
        assert!(code.contains("dtr: Some(board_esp::ControlPin::new(peripherals.GPIO9, false)),"));
        assert!(code.contains("kind: board_esp::ModemKind::Sim7670g,"));
    }

    #[test]
    fn unknown_modem_and_bad_levels_are_rejected() {
        assert!(lte_init_code(&modem("kind = \"bg96\"\nuart_tx_pin = 1\nuart_rx_pin = 2"), "net_stack").is_err());
        assert!(lte_init_code(&modem(
            "kind = \"sim7670g\"\nuart_tx_pin = 1\nuart_rx_pin = 2\npwrkey_pin = 3\npwrkey_level = \"up\""
        ), "net_stack")
        .is_err());
    }

    #[test]
    fn lilygo_profile_parses() {
        let profile: toml::Value = toml::from_str(
            &fs::read_to_string(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../hardware-profiles/lilygo-t-sim7670g-s3.toml"
            ))
            .unwrap(),
        )
        .unwrap();
        let esp: EspConfig = profile["hardware"]["esp"].clone().try_into().unwrap();
        assert_eq!(esp.mcu, "esp32s3");
        assert!(lte_init_code(esp.modem.as_ref().unwrap(), "net_stack").is_ok());
    }
}

#[cfg(test)]
mod rust_version_tests {
    use super::*;

    #[test]
    fn reads_the_rust_minor_version() {
        assert_eq!(rustc_minor("rustc 1.100.0 (abc 2026-12-01)"), Some(100));
        assert_eq!(rustc_minor("rustc 1.99.0 (abc 2026-10-01)"), Some(99));
        assert_eq!(rustc_minor("rustc 1.92.0-nightly (esp)"), Some(92));
        assert_eq!(rustc_minor("not rustc"), None);
    }
}

#[cfg(test)]
mod main_stack_tests {
    use super::*;

    /// A minimal ELF32 little-endian image: a null section, a symbol table and its
    /// string table, with the given symbols.
    fn image(symbols: &[(&str, u32)]) -> Vec<u8> {
        let mut strings = vec![0u8];
        let mut table = vec![0u8; 16]; // the null symbol
        for (name, value) in symbols {
            table.extend((strings.len() as u32).to_le_bytes());
            table.extend(value.to_le_bytes());
            table.extend([0u8; 8]);
            strings.extend(name.as_bytes());
            strings.push(0);
        }
        let table_at = 52;
        let strings_at = table_at + table.len();
        let sections_at = strings_at + strings.len();
        let mut elf = vec![0u8; 52];
        elf[..6].copy_from_slice(b"\x7fELF\x01\x01");
        elf[0x20..0x24].copy_from_slice(&(sections_at as u32).to_le_bytes());
        elf[0x2e..0x30].copy_from_slice(&40u16.to_le_bytes());
        elf[0x30..0x32].copy_from_slice(&3u16.to_le_bytes());
        elf.extend(&table);
        elf.extend(&strings);
        let section = |kind: u32, at: usize, size: usize, link: u32| {
            let mut s = vec![0u8; 40];
            s[4..8].copy_from_slice(&kind.to_le_bytes());
            s[16..20].copy_from_slice(&(at as u32).to_le_bytes());
            s[20..24].copy_from_slice(&(size as u32).to_le_bytes());
            s[24..28].copy_from_slice(&link.to_le_bytes());
            s
        };
        elf.extend(vec![0u8; 40]);
        elf.extend(section(2, table_at, table.len(), 2));
        elf.extend(section(3, strings_at, strings.len(), 0));
        elf
    }

    #[test]
    fn reads_the_stack_size_from_the_linker_symbols() {
        let elf = image(&[
            ("_stack_end", 0x3fcc_0000),
            ("_stack_end_cpu0", 0x3fcc_66d8),
            ("_stack_start_cpu0", 0x3fcc_e400),
        ]);
        assert_eq!(main_stack_size(&elf), Ok(0x7d28));
    }

    #[test]
    fn a_missing_symbol_or_another_format_is_not_a_size() {
        let elf = image(&[("_stack_start_cpu0", 0x3fcc_e400)]);
        assert_eq!(main_stack_size(&elf), Err("no stack symbols"));
        assert!(main_stack_size(b"\x7fELF\x02\x01 a 64-bit image").is_err());
        assert!(main_stack_size(&[]).is_err());
        // Truncated: the section headers are past the end.
        let elf = image(&[("_stack_end_cpu0", 1), ("_stack_start_cpu0", 2)]);
        assert!(main_stack_size(&elf[..60]).is_err());
    }

    #[test]
    fn the_main_heap_size_is_read_and_set_in_main_rs() {
        let main_rs = "    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 64 * 1024);\n\
                       \x20   esp_alloc::heap_allocator!(size: 83 * 1024);\n";
        assert_eq!(main_heap_size(main_rs), Some(83 * 1024));
        let resized = with_main_heap_size(main_rs, 119_808).unwrap();
        assert!(resized.contains("(size: 119808);"));
        assert!(resized.contains("reclaimed)] size: 64 * 1024);"));
        assert_eq!(main_heap_size(&resized), Some(119_808));
        assert_eq!(main_heap_size("no heap here"), None);
        assert_eq!(main_heap_size("esp_alloc::heap_allocator!(size: HEAP);"), None);
    }

    #[test]
    fn the_heap_takes_all_but_the_main_stack() {
        // A WiCAN build: 83 KB of heap left a 66 KB stack.
        let fitted = fitted_main_heap(83 * 1024, 66_872).unwrap().unwrap();
        assert_eq!(fitted % 256, 0);
        let stack = 83 * 1024 + 66_872 - fitted;
        assert!((MAIN_STACK..MAIN_STACK + 1024).contains(&stack), "{stack}");
        // LAN direct's statics left it 1.4 KB with a bigger heap: the heap shrinks.
        let fitted = fitted_main_heap(117 * 1024, 1_376).unwrap().unwrap();
        assert!(fitted < 117 * 1024);
        assert!((MAIN_STACK..MAIN_STACK + 1024).contains(&(117 * 1024 + 1_376 - fitted)));
        // Already there.
        assert_eq!(fitted_main_heap(117 * 1024, MAIN_STACK + 100), Ok(None));
        // Too little for both.
        assert!(fitted_main_heap(40 * 1024, 40 * 1024).is_err());
    }

    #[test]
    fn symbols_come_back_in_the_order_asked() {
        let elf = image(&[("b", 2), ("a", 1)]);
        assert_eq!(elf32_symbols(&elf, &["a", "c", "b"]), Some(vec![Some(1), None, Some(2)]));
    }
}
