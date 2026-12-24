mod ble;
mod can;
mod can_approval;
mod can_logger;
mod lan;
mod mqtt_broker_store;
mod network;
mod phone_validations;
mod restart;
mod secure_keys;

use core_interface::SYSTEM_COMMAND_CHANNEL;

pub use ble::{ble_http_task, set_ble_paired_store_path};
pub use can::socket_can_task;
pub use can_approval::{can_rw_approval_store_task, restore_can_rw_approval};
pub use can_logger::can_logger_task;
pub use lan::lan_task;
pub use mqtt_broker_store::{mqtt_broker_store_task, restore_mqtt_broker};
pub use network::mqtt_driver_task;
pub use phone_validations::{phone_validations_store_task, restore_phone_validations};
pub use secure_keys::{client_keys_store_task, restore_secure_keys};

pub fn start(spawner: &embassy_executor::Spawner) {
    spawner.spawn(core_interface::process_ble_commands_task().unwrap());
    spawner.spawn(core_interface::route_responses_task().unwrap());
    spawner.spawn(core_interface::publish_state_task().unwrap());
    spawner.spawn(core_interface::publish_can_access_task().unwrap());
    spawner.spawn(core_interface::publish_command_availability_task().unwrap());
    spawner.spawn(core_interface::publish_can_bus_health_task().unwrap());
    spawner.spawn(can_rw_approval_store_task().unwrap());
    spawner.spawn(phone_validations_store_task().unwrap());
    spawner.spawn(client_keys_store_task().unwrap());
    spawner.spawn(mqtt_broker_store_task().unwrap());
    core_interface::set_random_source(fill_random);
    set_wall_clock_from_system();
    spawner.spawn(system_command_task().unwrap());
}

/// The PC knows the time: its system clock (kept by NTP). Stamps `wall_clock_ms` and lets
/// the relay publish the sealed state.
fn set_wall_clock_from_system() {
    let unix_ms = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0);
    if !core_interface::set_wall_clock(unix_ms, embassy_time::Instant::now().as_millis()) {
        log::warn!("Wall clock: the system clock isn't set, the sealed state stays off");
    }
}

/// The validation codes' random source: the kernel's CSPRNG.
fn fill_random(buf: &mut [u8]) {
    use std::io::Read as _;
    if let Err(e) = std::fs::File::open("/dev/urandom").and_then(|mut f| f.read_exact(buf)) {
        // Never fall back to a guessable code.
        panic!("no random source for the validation code: {e}");
    }
}

#[embassy_executor::task]
pub async fn system_command_task() {
    // Restore persisted bonded-phone registry on startup.
    let path = ble::ble_paired_store_path();
    let persisted = ble::load_paired_phones_from_file(path);
    for id in &persisted {
        let _ = core_interface::add_paired_phone(id).await;
    }
    if !persisted.is_empty() {
        log::info!(
            "BLE store: restored {} paired phone(s) from {}",
            persisted.len(),
            path
        );
    }
    // A validation, or a client key, never outlives its phone's bond.
    core_interface::prune_phone_validations().await;

    loop {
        let request = SYSTEM_COMMAND_CHANNEL.receiver().receive().await;
        match request.command.action {
            Some(core_interface::proto::system_command::Action::RestartCommand(_)) => {
                // The dispatcher has answered already: give the answer time to reach the
                // app before the process goes away.
                log::warn!("SYSTEM: restart requested");
                embassy_time::Timer::after(core_interface::RESTART_RESPONSE_GRACE).await;
                restart::flush_and_restart();
            }
            // The dispatcher has checked who sends a removal, and the pairing window.
            Some(core_interface::proto::system_command::Action::RemovePairedPhone(req)) => {
                let removed = core_interface::remove_paired_phone(&req.device_id).await;
                if removed {
                    ble::persist_paired_phones().await;
                }
                log::debug!(
                    "SYSTEM: remove paired phone requested, removed={}, device_id_len={}",
                    removed,
                    req.device_id.len(),
                );
                let result = removed
                    .then_some(())
                    .ok_or("command failed: no such paired phone");
                core_interface::answer_system_request(request.message_id, result).await;
            }
            Some(core_interface::proto::system_command::Action::ClearPairedPhones(_)) => {
                let removed = core_interface::clear_paired_phones().await;
                if removed > 0 {
                    ble::persist_paired_phones().await;
                }
                log::info!(
                    "SYSTEM: clear paired phones requested, removed={} (PC runtime)",
                    removed
                );
                core_interface::answer_system_request(request.message_id, Ok(())).await;
            }
            Some(core_interface::proto::system_command::Action::UpsertPairedPhone(req)) => {
                let result = if !core_interface::is_pairing_window_open() {
                    Err("command rejected: the pairing window is closed")
                } else if core_interface::add_paired_phone(&req.device_id).await {
                    ble::persist_paired_phones().await;
                    Ok(())
                } else {
                    Err("command failed: the phone can't be added")
                };
                log::debug!(
                    "SYSTEM: upsert paired phone requested, result={:?}, device_id_len={}",
                    result,
                    req.device_id.len()
                );
                core_interface::answer_system_request(request.message_id, result).await;
            }
            #[allow(deprecated)]
            Some(core_interface::proto::system_command::Action::SetCanDebugEnabled(_)) => {
                // Deprecated: dropped by core-interface, never forwarded here.
            }
            #[allow(deprecated)]
            Some(core_interface::proto::system_command::Action::UpdateCanDebugFilters(_)) => {
                // Deprecated: dropped by core-interface, never forwarded here.
            }
            // Handled by core-interface's BLE dispatcher, never forwarded here.
            #[allow(deprecated)]
            Some(core_interface::proto::system_command::Action::ListPairedPhones(_))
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
