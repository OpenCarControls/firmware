//! Board support crate for the ESP32 family.
//!
//! Wires the `core-interface` task set to ESP32-specific hardware drivers: BLE
//! (trouble-host), WiFi and/or LTE (esp-radio or a PPP modem, + embassy-net) with MQTT and, on WiFi, LAN direct, and CAN buses (TWAI and/or
//! MCP2515). The public API is kept minimal: [`start`] spawns the core protocol
//! tasks, and hardware-init functions are re-exported for use by the generated
//! `main.rs` entry point produced by `xtask`.

#![cfg_attr(not(test), no_std)]
#[cfg(not(test))]
extern crate alloc;

mod ble;
mod can;
mod lan;
#[cfg(feature = "hardware")]
mod main_stack;
// Only the `hardware` code drives the modem; host builds compile its pure parts for tests.
#[cfg_attr(not(feature = "hardware"), allow(dead_code, unused_imports))]
mod modem;
mod network;
// Only the `hardware` code runs it; host builds compile its pure parts for tests.
#[cfg_attr(not(feature = "hardware"), allow(dead_code))]
mod sntp;
pub mod status_leds;
// Only the `hardware` code uses it; host builds compile it for its tests.
#[cfg_attr(not(feature = "hardware"), allow(dead_code))]
mod uplink;

// `const` helpers the generated `main.rs` uses to check the vehicle's CAN filters.
pub use can::{MCP2515_HW_FILTERS, bus_filter_count};

#[cfg(feature = "hardware")]
mod hardware {
    use super::{ble, can, modem, network, status_leds};

    pub use ble::{PowerCycleReset, ble_lifecycle_task, ble_transport_task, start_boot_watchdog};

    pub use status_leds::*;

    pub use can::{
        CanIntPin, CanSpeed, Mcp2515Driver, McpSpeed, TwaiDriver, init_mcp2515, init_twai,
        run_mcp2515_loop, run_twai_loop,
    };

    pub use network::{NetStack, can_logger_task, init_wifi, mqtt_driver_task};

    #[cfg(feature = "lan")]
    pub use super::lan::start_lan;

    pub use modem::{ControlPin, LteSettings, ModemKind, ModemPins, init_lte, new_modem_uart};

    use core_interface::SYSTEM_COMMAND_CHANNEL;

    /// Spawns all `core-interface` protocol tasks on the provided Embassy executor.
    /// Called once from the generated `main.rs` entry point running on Core 0.
    /// Hardware-specific tasks (BLE transport, CAN loops, MQTT driver) are spawned
    /// separately by `main.rs` after hardware peripherals have been initialised.
    pub fn start(spawner: &embassy_executor::Spawner) {
        crate::main_stack::paint();
        status_leds::set_flag(status_leds::FLAG_POWER, true);
        spawner.spawn(core_interface::process_ble_commands_task().unwrap());
        spawner.spawn(core_interface::route_responses_task().unwrap());
        spawner.spawn(core_interface::publish_state_task().unwrap());
        spawner.spawn(core_interface::publish_can_access_task().unwrap());
        spawner.spawn(core_interface::publish_command_availability_task().unwrap());
        spawner.spawn(core_interface::publish_can_bus_health_task().unwrap());
        spawner.spawn(system_command_task().unwrap());
        core_interface::set_random_source(fill_random);
    }

    /// The validation codes' random source: the hardware RNG, a true random source while
    /// the radio runs (BLE always does).
    fn fill_random(buf: &mut [u8]) {
        esp_hal::rng::Rng::new().read(buf);
    }

    #[embassy_executor::task]
    pub async fn system_command_task() {
        // TODO: This should be moved to core-interface and the ESP should just implement it as a trait.
        loop {
            let request = SYSTEM_COMMAND_CHANNEL.receiver().receive().await;
            let message_id = request.message_id;
            match request.command.action {
                Some(core_interface::proto::system_command::Action::RestartCommand(_)) => {
                    // The dispatcher has answered already: give the answer time to reach
                    // the phone, then let the BLE task, which owns the flash, finish its
                    // writes and reset the chip.
                    log::warn!("SYSTEM: restart requested");
                    embassy_time::Timer::after(core_interface::RESTART_RESPONSE_GRACE).await;
                    ble::bond_ops::BOND_OPS
                        .send(ble::bond_ops::BondOp::Restart)
                        .await;
                }
                // The dispatcher has checked who sends a removal, and the pairing window.
                Some(core_interface::proto::system_command::Action::RemovePairedPhone(req)) => {
                    let Some(addr) = ble::bond_ops::parse_phone_device_id(&req.device_id) else {
                        log::warn!("SYSTEM: remove paired phone: not a BLE device id");
                        core_interface::answer_system_request(
                            message_id,
                            Err(ble::bond_ops::NO_SUCH_PHONE),
                        )
                        .await;
                        continue;
                    };
                    // The BLE task removes the bond and the registry entry, then answers.
                    ble::bond_ops::BOND_OPS
                        .send(ble::bond_ops::BondOp::Remove { addr, message_id })
                        .await;
                    log::info!("SYSTEM: remove paired phone queued");
                }
                Some(core_interface::proto::system_command::Action::ClearPairedPhones(_)) => {
                    ble::bond_ops::BOND_OPS
                        .send(ble::bond_ops::BondOp::Clear { message_id })
                        .await;
                    log::info!("SYSTEM: clear paired phones queued");
                }
                Some(core_interface::proto::system_command::Action::UpsertPairedPhone(req)) => {
                    // Phones enter the registry by bonding, never by command: a registry
                    // entry without a bond would list a phone that cannot connect.
                    log::warn!(
                        "SYSTEM: upsert paired phone refused on ESP, device_id_len={}",
                        req.device_id.len(),
                    );
                    core_interface::answer_system_request(
                        message_id,
                        Err("command rejected: a phone is only added by pairing"),
                    )
                    .await;
                }
                #[allow(deprecated)]
                Some(core_interface::proto::system_command::Action::SetCanDebugEnabled(_))
                | Some(core_interface::proto::system_command::Action::UpdateCanDebugFilters(_))
                // Handled by core-interface's BLE dispatcher, never forwarded here.
                | Some(core_interface::proto::system_command::Action::ListPairedPhones(_))
                | Some(core_interface::proto::system_command::Action::SetCanReadWriteApproval(_))
                | Some(core_interface::proto::system_command::Action::SetCanDevWriteUnlock(_))
                | Some(core_interface::proto::system_command::Action::ListPhoneValidationMethods(_))
                | Some(core_interface::proto::system_command::Action::StartPhoneValidation(_))
                | Some(core_interface::proto::system_command::Action::SubmitPhoneValidationCode(_))
                | Some(core_interface::proto::system_command::Action::CancelPhoneValidation(_))
                | Some(core_interface::proto::system_command::Action::EnrollClientKey(_))
                | Some(core_interface::proto::system_command::Action::SetMqttBroker(_))
                | Some(core_interface::proto::system_command::Action::ClearMqttBroker(_))
                | Some(core_interface::proto::system_command::Action::SetMqttClientCertificate(_))
                | Some(core_interface::proto::system_command::Action::GetStateKey(_))
                | Some(core_interface::proto::system_command::Action::SetWifiNetwork(_))
                | Some(core_interface::proto::system_command::Action::ClearWifiNetwork(_))
                | Some(core_interface::proto::system_command::Action::ScanWifiNetworks(_))
                | Some(core_interface::proto::system_command::Action::StartFirmwareUpdate(_))
                | Some(core_interface::proto::system_command::Action::FirmwareData(_))
                | Some(core_interface::proto::system_command::Action::FinishFirmwareUpdate(_))
                | Some(core_interface::proto::system_command::Action::CancelFirmwareUpdate(_))
                | None => {}
            }
        }
    }
}

#[cfg(feature = "hardware")]
pub use hardware::*;
