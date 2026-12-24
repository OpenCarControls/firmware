use alloc::string::String;
use alloc::vec::Vec;
use portable_atomic::Ordering;

use crate::channels::{
    ADVANCED_CMD_CHANNEL, BASIC_CMD_CHANNEL, BLE_RX_CHANNEL, SYSTEM_COMMAND_CHANNEL,
};
use crate::dedupe::is_duplicate_command;
use crate::proto;
use crate::routing::send_to;
use crate::types::{InboundCommand, SystemRequest, Transport};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;

static BLE_CONTROLLER_LEASE_TTL_S: portable_atomic::AtomicU32 = portable_atomic::AtomicU32::new(15);

#[derive(Default)]
struct BleControllerLease {
    owner_device_id: Vec<u8>,
    expires_at_ms: u64,
}

static BLE_CONTROLLER_LEASE: Mutex<CriticalSectionRawMutex, BleControllerLease> =
    Mutex::new(BleControllerLease {
        owner_device_id: Vec::new(),
        expires_at_ms: 0,
    });

pub fn set_ble_controller_lease_ttl_s(seconds: u32) {
    if seconds > 0 {
        BLE_CONTROLLER_LEASE_TTL_S.store(seconds, Ordering::Relaxed);
    }
}

async fn ble_controller_allows(source_device_id: &[u8], now_ms: u64) -> bool {
    if source_device_id.is_empty() {
        return false;
    }
    let ttl_ms = (BLE_CONTROLLER_LEASE_TTL_S.load(Ordering::Relaxed) as u64) * 1_000;
    let mut lease = BLE_CONTROLLER_LEASE.lock().await;
    if lease.owner_device_id.is_empty()
        || now_ms >= lease.expires_at_ms
        || lease.owner_device_id.as_slice() == source_device_id
    {
        lease.owner_device_id.clear();
        lease.owner_device_id.extend_from_slice(source_device_id);
        lease.expires_at_ms = now_ms.saturating_add(ttl_ms);
        return true;
    }
    false
}

async fn send_not_controller_response(transport: Transport, message_id: u64) {
    send_to(
        transport,
        proto::DeviceToApp {
            timestamp_ms: embassy_time::Instant::now().as_millis(),
            wall_clock_ms: crate::wall_clock::wall_clock_ms_at(
                embassy_time::Instant::now().as_millis(),
            ),
            platform_id: crate::PLATFORM_ID.load(Ordering::Relaxed),
            payload: Some(proto::device_to_app::Payload::CommandResponse(
                proto::CommandResponse {
                    message_id,
                    success: false,
                    error_message: String::from(
                        "command rejected: active controller lease held by another phone",
                    ),
                    response_data: None,
                    status_code: proto::CommandStatusCode::RejectedNotController as i32,
                },
            )),
        },
    )
    .await;
}

/// Why a system command was refused: the status code, the reason shown to the user, and
/// data that explains it (why a validation command was refused, say).
struct Refusal {
    status: proto::CommandStatusCode,
    message: &'static str,
    result: Option<proto::system_command_result::Result>,
}

impl Refusal {
    fn failed(message: &'static str) -> Self {
        Self {
            status: proto::CommandStatusCode::Failed,
            message,
            result: None,
        }
    }

    fn not_validated(message: &'static str) -> Self {
        Self {
            status: proto::CommandStatusCode::RejectedNotValidated,
            message,
            result: None,
        }
    }
}

/// What a system command handled here answers: its data on success.
type SystemAnswer = Result<Option<proto::system_command_result::Result>, Refusal>;

/// Answers a system command over BLE.
async fn send_system_command_response(message_id: u64, answer: SystemAnswer) {
    send_system_command_response_on(Transport::Ble, message_id, answer).await;
}

/// Answers a system command on `transport`: BLE, or the secure channel session that
/// carried it (`GetStateKeyCommand` only).
async fn send_system_command_response_on(
    transport: Transport,
    message_id: u64,
    answer: SystemAnswer,
) {
    let (success, error_message, status_code, result) = match answer {
        Ok(result) => (true, String::new(), proto::CommandStatusCode::Ok, result),
        Err(refusal) => (
            false,
            String::from(refusal.message),
            refusal.status,
            refusal.result,
        ),
    };
    send_to(
        transport,
        proto::DeviceToApp {
            timestamp_ms: embassy_time::Instant::now().as_millis(),
            wall_clock_ms: crate::wall_clock::wall_clock_ms_at(
                embassy_time::Instant::now().as_millis(),
            ),
            platform_id: crate::PLATFORM_ID.load(Ordering::Relaxed),
            payload: Some(proto::device_to_app::Payload::CommandResponse(
                proto::CommandResponse {
                    message_id,
                    success,
                    error_message,
                    response_data: result.map(|result| {
                        proto::command_response::ResponseData::SystemResult(
                            proto::SystemCommandResult {
                                result: Some(result),
                            },
                        )
                    }),
                    status_code: status_code as i32,
                },
            )),
        },
    )
    .await;
}

/// The CAN read-write policy commands change whether the device may transmit on the
/// car's bus, so only a bonded phone may send them. `source_device_id` is the one the
/// transport stamped, never the app's: on ESP, a phone that isn't bonded can still write
/// while the pairing window is open.
const NOT_BONDED: &str = "command rejected: only a bonded phone can change CAN read-write mode";

/// Once a phone is validated for this car, a merely bonded phone can't change the approval:
/// it could otherwise lock the owner out, or approve a car it was never validated in.
const APPROVAL_NOT_VALIDATED: &str =
    "command rejected: only a phone validated in this car can change CAN read-write mode";

async fn handle_can_read_write_approval(source_device_id: &[u8], approved: bool) -> SystemAnswer {
    if !crate::pairing::is_phone_paired(source_device_id).await {
        return Err(Refusal::failed(NOT_BONDED));
    }
    if crate::phone_trust::car_has_validated_phone()
        && !crate::phone_trust::is_phone_validated(source_device_id)
    {
        return Err(Refusal::not_validated(APPROVAL_NOT_VALIDATED));
    }
    if approved {
        crate::can_access::approve_can_read_write().map_err(|e| Refusal::failed(e.message()))?;
    } else {
        crate::can_access::revoke_can_read_write_approval();
    }
    Ok(None)
}

async fn handle_can_dev_write_unlock(source_device_id: &[u8], unlocked: bool) -> SystemAnswer {
    if !crate::pairing::is_phone_paired(source_device_id).await {
        return Err(Refusal::failed(NOT_BONDED));
    }
    crate::can_access::set_can_dev_write_unlocked(unlocked)
        .map_err(|e| Refusal::failed(e.message()))?;
    Ok(None)
}

// ── Restart ───────────────────────────────────────────────────────────────────

// ── Firmware update ───────────────────────────────────────────────────────────

/// The firmware update commands (`firmware_update.rs`). BLE only, from the phones that may
/// restart the device, which an update does. `None` when the board answers later, through
/// [`answer_firmware_command`].
async fn handle_firmware_update(
    source_device_id: &[u8],
    message_id: u64,
    action: proto::system_command::Action,
) -> Option<SystemAnswer> {
    use crate::firmware_update as update;
    use proto::system_command::Action;
    if let Some(refusal) = restart_refusal(source_device_id).await {
        return Some(Err(Refusal {
            message: match refusal.status {
                proto::CommandStatusCode::RejectedNotValidated => UPDATE_NOT_VALIDATED,
                _ => UPDATE_NOT_BONDED,
            },
            ..refusal
        }));
    }
    let now_ms = embassy_time::Instant::now().as_millis();
    let refused = match action {
        Action::StartFirmwareUpdate(cmd) => {
            return Some(firmware_answer(update::start_firmware_update(
                source_device_id,
                &cmd,
                now_ms,
            )));
        }
        Action::CancelFirmwareUpdate(_) => {
            return Some(
                update::cancel_firmware_update()
                    .map(|()| None)
                    .map_err(firmware_refusal),
            );
        }
        Action::FirmwareData(cmd) => {
            update::receive_firmware_data(source_device_id, message_id, cmd, now_ms)
        }
        Action::FinishFirmwareUpdate(_) => {
            update::finish_firmware_update(source_device_id, message_id, now_ms)
        }
        _ => return None,
    };
    refused.err().map(|e| Err(firmware_refusal(e)))
}

const UPDATE_NOT_BONDED: &str = "command rejected: only a bonded phone can update the device";
const UPDATE_NOT_VALIDATED: &str =
    "command rejected: only a phone validated in this car can update the device";

fn firmware_refusal(e: crate::firmware_update::Refused) -> Refusal {
    Refusal {
        status: proto::CommandStatusCode::Failed,
        message: e.message(),
        result: Some(proto::system_command_result::Result::FirmwareRefusal(
            proto::FirmwareRefusal {
                reason: e.reason as i32,
                next_offset: e.next_offset,
            },
        )),
    }
}

fn firmware_answer(
    progress: Result<proto::FirmwareUpdateProgress, crate::firmware_update::Refused>,
) -> SystemAnswer {
    progress
        .map(|progress| {
            Some(proto::system_command_result::Result::FirmwareUpdate(
                progress,
            ))
        })
        .map_err(firmware_refusal)
}

/// Answers a firmware command once the board has done its part (`firmware_op_done`).
pub(crate) async fn answer_firmware_command(
    message_id: u64,
    progress: Result<proto::FirmwareUpdateProgress, crate::firmware_update::Refused>,
) {
    send_system_command_response(message_id, firmware_answer(progress)).await;
}

// ── Restart rule ──────────────────────────────────────────────────────────────

const RESTART_NOT_BONDED: &str = "command rejected: only a bonded phone can restart the device";

/// Once a phone is validated for this car, a merely bonded phone can't restart the device:
/// a restart ends what it is doing for the owner (a battery preconditioning session, the
/// dev lock) and drops the owner's connection.
const RESTART_NOT_VALIDATED: &str =
    "command rejected: only a phone validated in this car can restart the device";

/// Who may restart the device: the same rule as the CAN read-write approval. `None` when
/// the restart is allowed.
async fn restart_refusal(source_device_id: &[u8]) -> Option<Refusal> {
    if !crate::pairing::is_phone_paired(source_device_id).await {
        return Some(Refusal::failed(RESTART_NOT_BONDED));
    }
    (crate::phone_trust::car_has_validated_phone()
        && !crate::phone_trust::is_phone_validated(source_device_id))
    .then(|| Refusal::not_validated(RESTART_NOT_VALIDATED))
}

// ── Phone trust ───────────────────────────────────────────────────────────────

const VALIDATION_NOT_BONDED: &str = "command rejected: only a bonded phone can be validated";

const REMOVAL_NOT_VALIDATED: &str =
    "command rejected: only a phone validated in this car can remove other phones";
const REMOVAL_WINDOW_CLOSED: &str =
    "command rejected: other phones can only be removed while the pairing window is open";

/// Who may remove phones: `target`, or every phone (`None`). A phone can always remove its
/// own bond, since it only gives up its own access: `source_device_id` is the one the
/// transport stamped, so it can't pass for another phone. Pairing is Just Works, so a
/// merely bonded phone doesn't prove it belongs to the owner and can't remove another one.
/// `None` when the removal is allowed.
fn phone_removal_refusal(source_device_id: &[u8], target: Option<&[u8]>) -> Option<Refusal> {
    if !source_device_id.is_empty() && target == Some(source_device_id) {
        return None;
    }
    if !crate::phone_trust::is_phone_validated(source_device_id) {
        return Some(Refusal::not_validated(REMOVAL_NOT_VALIDATED));
    }
    (!crate::lifecycle::is_pairing_window_open()).then_some(Refusal {
        status: proto::CommandStatusCode::RejectedUnavailable,
        message: REMOVAL_WINDOW_CLOSED,
        result: None,
    })
}

/// Hands a system command to the board, which answers a phone management command with
/// [`answer_system_request`].
async fn forward_to_board(message_id: u64, action: proto::system_command::Action) {
    SYSTEM_COMMAND_CHANNEL
        .sender()
        .send(SystemRequest {
            message_id,
            command: proto::SystemCommand {
                action: Some(action),
            },
        })
        .await;
}

/// Answers a phone management command the board took off `SYSTEM_COMMAND_CHANNEL`, once it
/// has done it, or with why it couldn't.
pub async fn answer_system_request(message_id: u64, result: Result<(), &'static str>) {
    let answer = result.map(|()| None).map_err(Refusal::failed);
    send_system_command_response(message_id, answer).await;
}

fn paired_phones_answer(source_device_id: &[u8], phones: Vec<Vec<u8>>) -> SystemAnswer {
    Ok(Some(proto::system_command_result::Result::PairedPhones(
        proto::PairedPhones {
            phones: phones
                .into_iter()
                .map(|device_id| proto::PairedPhone {
                    trust: crate::phone_trust::phone_trust_level(&device_id) as i32,
                    is_requester: device_id.as_slice() == source_device_id,
                    remote_key_enrolled: crate::client_keys::is_client_key_enrolled(&device_id),
                    remote_key_label: crate::client_keys::client_key_label(&device_id),
                    device_id,
                })
                .collect(),
        },
    )))
}

// ── Client keys ───────────────────────────────────────────────────────────────

/// Enrolls the sending phone's key for the secure channel (`client_keys.rs`). BLE only, from
/// a validated phone; answered with the device identity.
fn handle_enroll_client_key(
    source_device_id: &[u8],
    cmd: &proto::EnrollClientKeyCommand,
) -> SystemAnswer {
    use crate::client_keys::EnrollError;
    match crate::client_keys::enroll_client_key(source_device_id, cmd) {
        Ok(identity) => Ok(Some(proto::system_command_result::Result::DeviceIdentity(
            identity,
        ))),
        Err(e @ EnrollError::NotValidated) => Err(Refusal::not_validated(e.message())),
        Err(e) => Err(Refusal::failed(e.message())),
    }
}

// ── State key ─────────────────────────────────────────────────────────────────

/// Gives an enrolled client the state key of the sealed retained state
/// (`sealed_state.rs`). `client_id` is the stamped one: the BLE phone, or the session's
/// client.
fn handle_get_state_key(client_id: &[u8]) -> SystemAnswer {
    if !crate::client_keys::is_client_key_enrolled(client_id) {
        return Err(Refusal::not_validated(
            "command rejected: only a phone with a remote key enrolled can get the state key",
        ));
    }
    crate::sealed_state::state_key_answer()
        .map(|key| Some(proto::system_command_result::Result::StateKey(key)))
        .ok_or_else(|| Refusal::failed("command failed: the device has no state key yet"))
}

// ── MQTT broker ───────────────────────────────────────────────────────────────

/// The broker settings commands (`mqtt_broker.rs`). BLE only, from a validated phone.
fn handle_mqtt_broker(
    source_device_id: &[u8],
    action: &proto::system_command::Action,
) -> SystemAnswer {
    use crate::mqtt_broker::BrokerError;
    use proto::system_command::Action;
    let result = match action {
        Action::SetMqttBroker(cmd) => crate::mqtt_broker::set_mqtt_broker(source_device_id, cmd),
        Action::ClearMqttBroker(_) => crate::mqtt_broker::clear_mqtt_broker(source_device_id),
        #[allow(deprecated)]
        Action::SetMqttClientCertificate(_) => {
            return Err(Refusal::failed(
                "command rejected: this firmware doesn't support client certificates (mTLS)",
            ));
        }
        _ => return Ok(None),
    };
    match result {
        Ok(()) => Ok(None),
        Err(e @ BrokerError::NotValidated) => Err(Refusal::not_validated(e.message())),
        Err(e) => Err(Refusal {
            status: proto::CommandStatusCode::Failed,
            message: e.message(),
            result: e
                .refusal()
                .map(proto::system_command_result::Result::MqttBrokerRefusal),
        }),
    }
}

// ── WiFi ──────────────────────────────────────────────────────────────────────

/// The WiFi network commands (`wifi.rs`). BLE only, from a validated phone.
fn handle_wifi_network(
    source_device_id: &[u8],
    action: &proto::system_command::Action,
) -> SystemAnswer {
    use proto::system_command::Action;
    let result = match action {
        Action::SetWifiNetwork(cmd) => crate::wifi::set_wifi_network(source_device_id, cmd),
        Action::ClearWifiNetwork(_) => crate::wifi::clear_wifi_network(source_device_id),
        _ => return Ok(None),
    };
    result.map(|()| None).map_err(wifi_refusal)
}

fn wifi_refusal(e: crate::wifi::WifiError) -> Refusal {
    use crate::wifi::WifiError;
    match e {
        WifiError::NotValidated => Refusal::not_validated(e.message()),
        e => Refusal {
            status: proto::CommandStatusCode::Failed,
            message: e.message(),
            result: e
                .refusal()
                .map(proto::system_command_result::Result::WifiRefusal),
        },
    }
}

/// Answers a `ScanWifiNetworksCommand` once the board's scan is done (`wifi.rs`): the
/// networks it found, or a failure.
pub(crate) async fn answer_wifi_scan(message_id: u64, networks: Option<proto::WifiNetworks>) {
    let answer = match networks {
        Some(networks) => Ok(Some(proto::system_command_result::Result::WifiNetworks(
            networks,
        ))),
        None => Err(Refusal::failed("command failed: the WiFi scan failed")),
    };
    send_system_command_response(message_id, answer).await;
}

fn validation_refusal((error, data): crate::validation::Refused) -> Refusal {
    Refusal {
        status: proto::CommandStatusCode::Failed,
        message: error.message(),
        result: Some(data),
    }
}

/// The validation commands, from a bonded phone only (`source_device_id` is the stamped
/// one). The session belongs to the sending phone.
async fn handle_phone_validation(
    source_device_id: &[u8],
    action: proto::system_command::Action,
) -> SystemAnswer {
    use proto::system_command::Action;
    use proto::system_command_result::Result as Data;

    if !crate::pairing::is_phone_paired(source_device_id).await {
        return Err(Refusal::failed(VALIDATION_NOT_BONDED));
    }
    let now_ms = embassy_time::Instant::now().as_millis();
    match action {
        Action::ListPhoneValidationMethods(_) => Ok(Some(Data::ValidationMethods(
            crate::validation::validation_methods(),
        ))),
        Action::StartPhoneValidation(cmd) => {
            crate::validation::start_validation(source_device_id, &cmd.method_id, now_ms)
                .map(|session| Some(Data::ValidationSession(session)))
                .map_err(validation_refusal)
        }
        Action::SubmitPhoneValidationCode(cmd) => {
            crate::validation::submit_validation_code(source_device_id, &cmd.code, now_ms)
                .map(|session| Some(Data::ValidationSession(session)))
                .map_err(validation_refusal)
        }
        Action::CancelPhoneValidation(_) => {
            crate::validation::cancel_validation(source_device_id, now_ms)
                .map(|()| None)
                .map_err(|e| validation_refusal(e.refused()))
        }
        _ => Ok(None),
    }
}

/// Vehicle commands act on the car, so they are refused while the device must not
/// transmit (the CAN read-write policy, see `can_access.rs`), with the reason. Refusing
/// them here means every vehicle, the simulator included, reports a read-only device
/// truthfully instead of claiming a command it never sent worked. System commands
/// (approval, dev lock, pairing) are not gated.
fn read_only_rejection(message_id: u64) -> Option<proto::DeviceToApp> {
    let reason = crate::can_access::can_read_only_reason()?;
    Some(proto::DeviceToApp {
        timestamp_ms: embassy_time::Instant::now().as_millis(),
        wall_clock_ms: crate::wall_clock::wall_clock_ms_at(
            embassy_time::Instant::now().as_millis(),
        ),
        platform_id: crate::PLATFORM_ID.load(Ordering::Relaxed),
        payload: Some(proto::device_to_app::Payload::CommandResponse(
            proto::CommandResponse {
                message_id,
                success: false,
                error_message: alloc::format!(
                    "command rejected: the device is read-only: {reason}"
                ),
                response_data: None,
                status_code: proto::CommandStatusCode::RejectedUnavailable as i32,
            },
        )),
    })
}

/// Advanced vehicle commands need Bluetooth: through the secure channel (the LAN, the
/// relay) the client could be anywhere, so only basic commands are accepted there.
fn needs_bluetooth_rejection(message_id: u64) -> proto::DeviceToApp {
    proto::DeviceToApp {
        timestamp_ms: embassy_time::Instant::now().as_millis(),
        wall_clock_ms: crate::wall_clock::wall_clock_ms_at(
            embassy_time::Instant::now().as_millis(),
        ),
        platform_id: crate::PLATFORM_ID.load(Ordering::Relaxed),
        payload: Some(proto::device_to_app::Payload::CommandResponse(
            proto::CommandResponse {
                message_id,
                success: false,
                error_message: String::from(
                    "command rejected: advanced commands need a Bluetooth connection",
                ),
                response_data: None,
                status_code: proto::CommandStatusCode::RejectedUnavailable as i32,
            },
        )),
    }
}

/// Vehicle commands also need the sending phone to be validated for this car (see
/// `phone_trust.rs`): a phone that only bonded during a pairing window can't act on the car.
fn not_validated_rejection(message_id: u64) -> proto::DeviceToApp {
    proto::DeviceToApp {
        timestamp_ms: embassy_time::Instant::now().as_millis(),
        wall_clock_ms: crate::wall_clock::wall_clock_ms_at(
            embassy_time::Instant::now().as_millis(),
        ),
        platform_id: crate::PLATFORM_ID.load(Ordering::Relaxed),
        payload: Some(proto::device_to_app::Payload::CommandResponse(
            proto::CommandResponse {
                message_id,
                success: false,
                error_message: String::from(
                    "command rejected: this phone is not validated in this car",
                ),
                response_data: None,
                status_code: proto::CommandStatusCode::RejectedNotValidated as i32,
            },
        )),
    }
}

/// The checks a vehicle command from a phone passes before it reaches the vehicle, in
/// order: the device is read-write, the phone is validated, the phone holds the controller
/// lease. The same over BLE and through the secure channel, where `source_device_id` is
/// the client's authenticated ID. Returns the command's authorization, or the rejection
/// to answer with.
async fn admit_vehicle_command(
    message_id: u64,
    source_device_id: &[u8],
) -> Result<crate::can_tx::CommandAuthorization, Option<alloc::boxed::Box<proto::DeviceToApp>>> {
    if let Some(rejection) = read_only_rejection(message_id) {
        return Err(Some(alloc::boxed::Box::new(rejection)));
    }
    if !crate::phone_trust::is_phone_validated(source_device_id) {
        return Err(Some(alloc::boxed::Box::new(not_validated_rejection(
            message_id,
        ))));
    }
    if !ble_controller_allows(source_device_id, embassy_time::Instant::now().as_millis()).await {
        // Answered by `send_not_controller_response`.
        return Err(None);
    }
    Ok(crate::can_tx::CommandAuthorization::new(
        source_device_id.to_vec(),
    ))
}

/// Which vehicle command channel a command goes to.
#[derive(Clone, Copy)]
enum VehicleCommand {
    Basic,
    Advanced,
}

/// Admits a vehicle command from a phone ([`admit_vehicle_command`]) and hands it to the
/// vehicle, or answers the rejection on `transport`.
async fn dispatch_vehicle_command(
    transport: Transport,
    kind: VehicleCommand,
    message_id: u64,
    source_device_id: Vec<u8>,
    bytes: Vec<u8>,
) {
    let authorization = match admit_vehicle_command(message_id, &source_device_id).await {
        Ok(authorization) => authorization,
        Err(Some(rejection)) => {
            send_to(transport, *rejection).await;
            return;
        }
        Err(None) => {
            send_not_controller_response(transport, message_id).await;
            return;
        }
    };
    let channel = match kind {
        VehicleCommand::Basic => &BASIC_CMD_CHANNEL,
        VehicleCommand::Advanced => &ADVANCED_CMD_CHANNEL,
    };
    channel
        .sender()
        .send(InboundCommand {
            message_id,
            transport,
            source_device_id,
            bytes,
            authorization: Some(authorization),
        })
        .await;
}

pub async fn reset_ble_controller_lease_for_tests() {
    let mut lease = BLE_CONTROLLER_LEASE.lock().await;
    lease.owner_device_id.clear();
    lease.expires_at_ms = 0;
}

// ── BLE Dispatcher ────────────────────────────────────────────────────────────

/// Processes a single `AppToDevice` message arriving from the BLE driver.
/// Validates `platform_id` and routes each payload variant to the correct channel:
/// - `system_command`:
///   - `restart_command` → answered with a successful `CommandResponse`, then
///     `SYSTEM_COMMAND_CHANNEL` (the board restarts after `RESTART_RESPONSE_GRACE`). From a
///     bonded phone only, and a validated one once a phone is validated for this car
///   - `set_can_debug_enabled` / `update_can_debug_filters` → dropped (deprecated: the
///     BLE CAN debug stream is gone, CAN logging goes to SavvyCAN instead)
///   - `set_can_read_write_approval` / `set_can_dev_write_unlock` → handled here (the CAN
///     read-write policy), from a bonded phone only (a validated one for the approval once
///     a phone is validated for this car), and answered with a `CommandResponse`
///   - `list_paired_phones` and the phone validation commands → handled here and answered
///     with a `CommandResponse` carrying a `SystemCommandResult`
///   - `enroll_client_key` → handled here (`client_keys.rs`), from a validated phone only
///     (`REJECTED_NOT_VALIDATED` otherwise), answered with the device identity
///   - `set_mqtt_broker` / `clear_mqtt_broker` → handled here (`mqtt_broker.rs`), from a
///     validated phone only, answered with a `MqttBrokerRefusal` when refused
///   - `set_mqtt_client_certificate` (deprecated, mTLS was removed) → refused (`FAILED`)
///   - `get_state_key` → handled here (`sealed_state.rs`), from a phone with a client key
///     enrolled (`REJECTED_NOT_VALIDATED` otherwise), answered with the state key
///   - `start_firmware_update` / `firmware_data` / `finish_firmware_update` /
///     `cancel_firmware_update` → handled here (`firmware_update.rs`), from the phones that
///     may restart the device, answered with the progress or a `FirmwareRefusal`; data and
///     finish are answered once the board has done them
///   - `remove_paired_phone` / `clear_paired_phones` → `SYSTEM_COMMAND_CHANNEL`, answered
///     by the board (`answer_system_request`). A phone can always remove itself; removing
///     others needs a validated phone (`REJECTED_NOT_VALIDATED` otherwise) and an open
///     pairing window (`REJECTED_UNAVAILABLE` otherwise)
///   - `upsert_paired_phone` → `SYSTEM_COMMAND_CHANNEL`, answered by the board
/// - `basic_command_bytes` → `BASIC_CMD_CHANNEL` (Transport::Ble)
/// - `advanced_command_bytes` → `ADVANCED_CMD_CHANNEL` (Transport::Ble)
///
/// Basic and advanced commands are answered with a failed `CommandResponse` instead,
/// giving the reason, while the device is CAN read-only or the phone isn't validated for
/// this car (`REJECTED_NOT_VALIDATED`). Those that pass carry a `CommandAuthorization`.
///
/// Messages with a mismatched `platform_id` are silently dropped, and so are commands
/// whose (source, `message_id`) pair was seen recently on either transport (see
/// `dedupe.rs`).
///
/// Responses are only queued while the BLE link is up (see `set_link_up`).
pub async fn handle_ble_message(msg: proto::AppToDevice) {
    if msg.platform_id != crate::PLATFORM_ID.load(Ordering::Relaxed) {
        return;
    }
    let source_device_id = msg.source_device_id.clone();
    let is_command = !matches!(
        msg.payload,
        None | Some(proto::app_to_device::Payload::Heartbeat(_))
    );
    if is_command && is_duplicate_command(&source_device_id, msg.message_id) {
        return;
    }
    match msg.payload {
        Some(proto::app_to_device::Payload::SystemCommand(cmd)) => match cmd.action {
            Some(proto::system_command::Action::RestartCommand(restart)) => {
                if let Some(refusal) = restart_refusal(&source_device_id).await {
                    send_system_command_response(msg.message_id, Err(refusal)).await;
                    return;
                }
                // Answered before the board acts: it waits `RESTART_RESPONSE_GRACE` so the
                // answer reaches the phone before the restart drops the link.
                send_system_command_response(msg.message_id, Ok(None)).await;
                forward_to_board(
                    msg.message_id,
                    proto::system_command::Action::RestartCommand(restart),
                )
                .await;
            }
            #[allow(deprecated)]
            Some(proto::system_command::Action::SetCanDebugEnabled(_))
            | Some(proto::system_command::Action::UpdateCanDebugFilters(_)) => {}
            Some(proto::system_command::Action::ListPairedPhones(_)) => {
                let phones = crate::pairing::list_paired_phones().await;
                let answer = paired_phones_answer(&source_device_id, phones);
                send_system_command_response(msg.message_id, answer).await;
            }
            Some(proto::system_command::Action::RemovePairedPhone(mut cmd)) => {
                // Empty: the sending phone itself.
                if cmd.device_id.is_empty() {
                    cmd.device_id.clone_from(&source_device_id);
                }
                if let Some(refusal) =
                    phone_removal_refusal(&source_device_id, Some(&cmd.device_id))
                {
                    send_system_command_response(msg.message_id, Err(refusal)).await;
                    return;
                }
                forward_to_board(
                    msg.message_id,
                    proto::system_command::Action::RemovePairedPhone(cmd),
                )
                .await;
            }
            Some(action @ proto::system_command::Action::ClearPairedPhones(_)) => {
                if let Some(refusal) = phone_removal_refusal(&source_device_id, None) {
                    send_system_command_response(msg.message_id, Err(refusal)).await;
                    return;
                }
                forward_to_board(msg.message_id, action).await;
            }
            Some(action @ proto::system_command::Action::UpsertPairedPhone(_)) => {
                forward_to_board(msg.message_id, action).await;
            }
            Some(proto::system_command::Action::SetCanReadWriteApproval(cmd)) => {
                let result = handle_can_read_write_approval(&source_device_id, cmd.approved).await;
                send_system_command_response(msg.message_id, result).await;
            }
            Some(proto::system_command::Action::SetCanDevWriteUnlock(cmd)) => {
                let result = handle_can_dev_write_unlock(&source_device_id, cmd.unlocked).await;
                send_system_command_response(msg.message_id, result).await;
            }
            Some(
                action @ (proto::system_command::Action::ListPhoneValidationMethods(_)
                | proto::system_command::Action::StartPhoneValidation(_)
                | proto::system_command::Action::SubmitPhoneValidationCode(_)
                | proto::system_command::Action::CancelPhoneValidation(_)),
            ) => {
                let result = handle_phone_validation(&source_device_id, action).await;
                send_system_command_response(msg.message_id, result).await;
            }
            Some(proto::system_command::Action::EnrollClientKey(cmd)) => {
                let result = handle_enroll_client_key(&source_device_id, &cmd);
                send_system_command_response(msg.message_id, result).await;
            }
            #[allow(deprecated)]
            Some(
                action @ (proto::system_command::Action::SetMqttBroker(_)
                | proto::system_command::Action::ClearMqttBroker(_)
                | proto::system_command::Action::SetMqttClientCertificate(_)),
            ) => {
                let result = handle_mqtt_broker(&source_device_id, &action);
                send_system_command_response(msg.message_id, result).await;
            }
            Some(proto::system_command::Action::GetStateKey(_)) => {
                let result = handle_get_state_key(&source_device_id);
                send_system_command_response(msg.message_id, result).await;
            }
            Some(
                action @ (proto::system_command::Action::SetWifiNetwork(_)
                | proto::system_command::Action::ClearWifiNetwork(_)),
            ) => {
                let result = handle_wifi_network(&source_device_id, &action);
                send_system_command_response(msg.message_id, result).await;
            }
            Some(proto::system_command::Action::ScanWifiNetworks(_)) => {
                // Answered by `answer_wifi_scan` once the board's scan is done.
                if let Err(e) = crate::wifi::request_wifi_scan(&source_device_id, msg.message_id) {
                    send_system_command_response(msg.message_id, Err(wifi_refusal(e))).await;
                }
            }
            Some(
                action @ (proto::system_command::Action::StartFirmwareUpdate(_)
                | proto::system_command::Action::FirmwareData(_)
                | proto::system_command::Action::FinishFirmwareUpdate(_)
                | proto::system_command::Action::CancelFirmwareUpdate(_)),
            ) => {
                if let Some(answer) =
                    handle_firmware_update(&source_device_id, msg.message_id, action).await
                {
                    send_system_command_response(msg.message_id, answer).await;
                }
            }
            None => {}
        },
        Some(proto::app_to_device::Payload::BasicCommandBytes(bytes)) => {
            dispatch_vehicle_command(
                Transport::Ble,
                VehicleCommand::Basic,
                msg.message_id,
                source_device_id,
                bytes,
            )
            .await;
        }
        Some(proto::app_to_device::Payload::AdvancedCommandBytes(bytes)) => {
            dispatch_vehicle_command(
                Transport::Ble,
                VehicleCommand::Advanced,
                msg.message_id,
                source_device_id,
                bytes,
            )
            .await;
        }
        // Heartbeats are for the relay's throttle: nothing to do over BLE.
        Some(proto::app_to_device::Payload::Heartbeat(_)) => {}
        None => {}
    }
}

#[embassy_executor::task]
pub async fn process_ble_commands_task() {
    let receiver = BLE_RX_CHANNEL.receiver();
    loop {
        handle_ble_message(receiver.receive().await).await;
    }
}

// ── Secure channel dispatcher ─────────────────────────────────────────────────

/// Processes a single `AppToDevice` that a secure channel session carried
/// (`secure_channel.rs`), already stamped with its client's ID as `source_device_id`.
/// Every transport that carries the channel is the remote tier: reaching the device over a
/// network is no proof of being at the car.
/// - `basic_command_bytes` → the same checks as the same phone over BLE (read-only,
///   validated for this car, controller lease), then `BASIC_CMD_CHANNEL` with the
///   command's authorization. The response goes back through the session
///   (`Transport::Secure`).
/// - `advanced_command_bytes` → refused with `REJECTED_UNAVAILABLE`: they need Bluetooth.
/// - `system_command` → dropped: system commands need physical presence, so BLE only.
///   Except `get_state_key`, answered through the session with the state key: it only
///   opens the basic state the session already gets (docs/sealed-state.md).
/// - `heartbeat` → nothing (any frame already keeps the session alive).
///
/// Messages with a mismatched `platform_id` are dropped, and so are commands whose
/// (client, `message_id`) pair was seen recently on any transport (see `dedupe.rs`).
pub async fn handle_secure_message(
    session: crate::secure_channel::SessionHandle,
    msg: proto::AppToDevice,
) {
    if msg.platform_id != crate::PLATFORM_ID.load(Ordering::Relaxed)
        || msg.source_device_id.is_empty()
    {
        return;
    }
    let transport = Transport::Secure(session);
    if let Some(proto::app_to_device::Payload::SystemCommand(proto::SystemCommand {
        action: Some(proto::system_command::Action::GetStateKey(_)),
    })) = &msg.payload
    {
        if is_duplicate_command(&msg.source_device_id, msg.message_id) {
            return;
        }
        let answer = handle_get_state_key(&msg.source_device_id);
        send_system_command_response_on(transport, msg.message_id, answer).await;
        return;
    }
    let kind = match &msg.payload {
        Some(proto::app_to_device::Payload::BasicCommandBytes(_)) => VehicleCommand::Basic,
        Some(proto::app_to_device::Payload::AdvancedCommandBytes(_)) => VehicleCommand::Advanced,
        // BLE only, or nothing to do.
        _ => return,
    };
    if is_duplicate_command(&msg.source_device_id, msg.message_id) {
        return;
    }
    let bytes = match (kind, msg.payload) {
        (VehicleCommand::Basic, Some(proto::app_to_device::Payload::BasicCommandBytes(bytes))) => {
            bytes
        }
        (VehicleCommand::Advanced, _) => {
            send_to(transport, needs_bluetooth_rejection(msg.message_id)).await;
            return;
        }
        _ => return,
    };
    dispatch_vehicle_command(transport, kind, msg.message_id, msg.source_device_id, bytes).await;
}
