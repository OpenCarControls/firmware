//! Firmware updates over BLE (docs/firmware-update.md in the contracts): only a manifest
//! signed by a trusted key, for this hardware and this car, starts one; pieces go to the
//! board in order; a dropped link resumes; the image is only selected when it matches and
//! the car is parked.

use core_interface::{
    BLE_TX_CHANNEL, FIRMWARE_MAX_DATA_BYTES, FIRMWARE_MAX_DATA_IN_FLIGHT,
    FIRMWARE_MAX_MANIFEST_BYTES, FIRMWARE_SIGNATURE_LABEL, FirmwareBuild, FirmwareOp,
    FirmwareOpError, ImageHasher, SYSTEM_COMMAND_CHANNEL, add_paired_phone,
    can_access_state_update, clear_paired_phones, confirm_car_fingerprint, confirm_car_identity,
    declare_firmware_build, declare_firmware_slot, firmware_confirmed, firmware_op_done,
    firmware_state, handle_ble_message, init, may_activate_firmware, proto, report_car_parked,
    reset_can_access_for_tests, reset_firmware_update_for_tests, reset_phone_trust_for_tests,
    revoke_car_identity, try_next_firmware_op, validate_phone_for_tests,
};
use ed25519_dalek::{Signer, SigningKey};
use prost::Message;
use proto::FirmwareRefusalReason as Reason;
use proto::app_to_device::Payload;
use proto::system_command::Action;
use proto::system_command_result::Result as Data;

const PLATFORM_ID: u32 = 0xDEAD_BEEF;
const OTHER_PLATFORM_ID: u32 = 0x1234_5678;
const PROFILE: &str = "test-board";
const SLOT: u32 = 0x1F_0000;
const CAR: &[u8] = b"KNAC381AAP5000001";
const PHONE: &[u8] = b"ble:\x01\x02\x03\x04\x05\x06";
const OTHER_PHONE: &[u8] = b"ble:\x0A\x0B\x0C\x0D\x0E\x0F";

fn release_key() -> SigningKey {
    SigningKey::from_bytes(&[7; 32])
}

fn declare_build(keys: &[[u8; 32]]) {
    declare_firmware_build(FirmwareBuild {
        version: "1.2.3",
        hardware_profile: PROFILE,
        hardware_type: "Test",
        trusted_keys: Box::leak(keys.to_vec().into_boxed_slice()),
    });
}

/// Two bonded phones, none validated, no car heard, a board with an update slot.
fn boot() {
    init(PLATFORM_ID);
    revoke_car_identity();
    reset_can_access_for_tests();
    embassy_futures::block_on(clear_paired_phones());
    reset_phone_trust_for_tests();
    reset_firmware_update_for_tests();
    core_interface::set_link_up(core_interface::Transport::Ble, true);
    core_interface::reset_recent_commands_for_tests();
    while BLE_TX_CHANNEL.try_receive().is_ok() {}
    while SYSTEM_COMMAND_CHANNEL.try_receive().is_ok() {}
    for phone in [PHONE, OTHER_PHONE] {
        embassy_futures::block_on(add_paired_phone(phone));
    }
    declare_build(&[release_key().verifying_key().to_bytes()]);
    declare_firmware_slot(SLOT, false, false);
}

/// An image a little over two pieces long.
fn image() -> Vec<u8> {
    (0..FIRMWARE_MAX_DATA_BYTES * 2 + 100)
        .map(|i| (i * 31 % 251) as u8)
        .collect()
}

fn hash(image: &[u8]) -> [u8; 32] {
    let mut hasher = ImageHasher::new();
    hasher.update(image);
    hasher.finish()
}

fn manifest(image: &[u8]) -> proto::FirmwareManifest {
    proto::FirmwareManifest {
        platform_name: "opencar.cars.test.v1".into(),
        platform_id: PLATFORM_ID,
        hardware_profile: PROFILE.into(),
        version: "1.3.0".into(),
        image_size: image.len() as u32,
        image_sha256: hash(image).to_vec(),
    }
}

fn sign_bytes(manifest: Vec<u8>, key: &SigningKey) -> proto::SignedFirmwareManifest {
    let mut message = FIRMWARE_SIGNATURE_LABEL.as_bytes().to_vec();
    message.push(0);
    message.extend_from_slice(&manifest);
    proto::SignedFirmwareManifest {
        signature: key.sign(&message).to_bytes().to_vec(),
        manifest,
    }
}

fn sign(manifest: &proto::FirmwareManifest) -> proto::SignedFirmwareManifest {
    sign_bytes(manifest.encode_to_vec(), &release_key())
}

fn start(signed: proto::SignedFirmwareManifest) -> Action {
    Action::StartFirmwareUpdate(proto::StartFirmwareUpdateCommand {
        signed_manifest: Some(signed),
        allow_platform_change: false,
    })
}

fn data(image: &[u8], offset: usize) -> Action {
    let end = image.len().min(offset + FIRMWARE_MAX_DATA_BYTES);
    Action::FirmwareData(proto::FirmwareDataCommand {
        offset: offset as u32,
        data: image[offset..end].to_vec(),
    })
}

fn finish() -> Action {
    Action::FinishFirmwareUpdate(proto::FinishFirmwareUpdateCommand {})
}

fn send(source: &[u8], action: Action) {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    embassy_futures::block_on(handle_ble_message(proto::AppToDevice {
        message_id: NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed),
        platform_id: PLATFORM_ID,
        source_device_id: source.to_vec(),
        payload: Some(Payload::SystemCommand(proto::SystemCommand {
            action: Some(action),
        })),
    }));
}

fn response() -> Option<proto::CommandResponse> {
    while let Ok(msg) = BLE_TX_CHANNEL.try_receive() {
        if let Some(proto::device_to_app::Payload::CommandResponse(resp)) = msg.payload {
            return Some(resp);
        }
    }
    None
}

fn result(resp: proto::CommandResponse) -> Option<Data> {
    match resp.response_data {
        Some(proto::command_response::ResponseData::SystemResult(r)) => r.result,
        _ => None,
    }
}

/// The next offset of a successful answer.
#[track_caller]
fn assert_progress(next_offset: usize) {
    let resp = response().expect("no answer");
    assert!(resp.success, "{}", resp.error_message);
    match result(resp) {
        Some(Data::FirmwareUpdate(p)) => assert_eq!(p.next_offset as usize, next_offset),
        other => panic!("expected progress, got {other:?}"),
    }
}

#[track_caller]
fn assert_refused(reason: Reason) -> u32 {
    let resp = response().expect("no answer");
    assert!(!resp.success);
    assert_eq!(resp.status_code, proto::CommandStatusCode::Failed as i32);
    assert!(!resp.error_message.is_empty());
    match result(resp) {
        Some(Data::FirmwareRefusal(r)) => {
            assert_eq!(r.reason(), reason);
            r.next_offset
        }
        other => panic!("expected a refusal, got {other:?}"),
    }
}

/// Does the board's next op against `slot`.
fn board_step(slot: &mut Vec<u8>) {
    let op = try_next_firmware_op().expect("no op");
    let done = match &op {
        FirmwareOp::Write { offset, data, .. } => {
            assert_eq!(*offset as usize, slot.len(), "a gap in the writes");
            slot.extend_from_slice(data);
            Ok(())
        }
        FirmwareOp::Activate {
            image_size,
            image_sha256,
            ..
        } => {
            if hash(&slot[..*image_size as usize]) != *image_sha256 {
                Err(FirmwareOpError::ImageMismatch)
            } else if !may_activate_firmware() {
                Err(FirmwareOpError::CarNotParked)
            } else {
                Ok(())
            }
        }
    };
    embassy_futures::block_on(firmware_op_done(&op, done));
}

fn send_image(image: &[u8], slot: &mut Vec<u8>) {
    for offset in (0..image.len()).step_by(FIRMWARE_MAX_DATA_BYTES) {
        send(PHONE, data(image, offset));
        assert!(response().is_none(), "answered before it was written");
        board_step(slot);
        assert_progress(slot.len());
    }
}

fn restart_requested() -> bool {
    matches!(
        SYSTEM_COMMAND_CHANNEL.try_receive(),
        Ok(core_interface::SystemRequest {
            command: proto::SystemCommand {
                action: Some(Action::RestartCommand(_))
            },
            ..
        })
    )
}

#[test]
fn a_signed_image_is_written_checked_and_restarted_into() {
    boot();
    let image = image();
    let mut slot = Vec::new();
    send(PHONE, start(sign(&manifest(&image))));
    assert_progress(0);
    send_image(&image, &mut slot);
    assert_eq!(slot, image);
    send(PHONE, finish());
    assert!(response().is_none());
    assert!(!restart_requested());
    board_step(&mut slot);
    assert_progress(image.len());
    assert!(restart_requested());
    // Nothing changes the update while the device restarts.
    send(PHONE, start(sign(&manifest(&image))));
    assert_refused(Reason::Busy);
    send(PHONE, Action::CancelFirmwareUpdate(Default::default()));
    assert_refused(Reason::Busy);
}

#[test]
fn only_a_trusted_signature_over_the_exact_manifest_is_accepted() {
    boot();
    let image = image();
    let good = sign(&manifest(&image));

    let other_key = sign_bytes(good.manifest.clone(), &SigningKey::from_bytes(&[8; 32]));
    let mut changed = good.clone();
    changed.manifest[30] ^= 1;
    let mut no_label = good.clone();
    no_label.signature = release_key().sign(&good.manifest).to_bytes().to_vec();
    let mut short = good.clone();
    short.signature.pop();
    for bad in [other_key, changed, no_label, short] {
        send(PHONE, start(bad));
        assert_refused(Reason::InvalidSignature);
    }

    send(PHONE, start(sign_bytes(vec![0xFF; 20], &release_key())));
    assert_refused(Reason::InvalidManifest);
    let long = vec![0; FIRMWARE_MAX_MANIFEST_BYTES + 1];
    send(PHONE, start(sign_bytes(long, &release_key())));
    assert_refused(Reason::InvalidManifest);
    assert!(try_next_firmware_op().is_none());

    // Any of the build's keys will do; a build without one takes no update.
    declare_build(&[[1; 32], release_key().verifying_key().to_bytes()]);
    send(PHONE, start(good.clone()));
    assert_progress(0);
    declare_build(&[]);
    assert_eq!(firmware_state().unwrap().update_supported, Some(false));
    send(PHONE, start(good));
    assert_refused(Reason::NotSupported);
}

#[test]
fn an_image_for_something_else_is_refused() {
    boot();
    let image = image();
    for (change, reason) in [
        (
            (|m| m.hardware_profile = "other".into()) as fn(&mut proto::FirmwareManifest),
            Reason::OtherHardware,
        ),
        (|m| m.platform_id = OTHER_PLATFORM_ID, Reason::OtherPlatform),
        (|m| m.image_size = SLOT + 1, Reason::TooLarge),
        (|m| m.image_size = 0, Reason::InvalidManifest),
        (|m| m.image_sha256.truncate(31), Reason::InvalidManifest),
        (|m| m.version.clear(), Reason::InvalidManifest),
    ] {
        let mut manifest = manifest(&image);
        change(&mut manifest);
        send(PHONE, start(sign(&manifest)));
        assert_refused(reason);
    }
    // Moving to another car is explicit, and other hardware never passes.
    let mut other_car = manifest(&image);
    other_car.platform_id = OTHER_PLATFORM_ID;
    let allowed = |m: &proto::FirmwareManifest| {
        Action::StartFirmwareUpdate(proto::StartFirmwareUpdateCommand {
            signed_manifest: Some(sign(m)),
            allow_platform_change: true,
        })
    };
    send(PHONE, allowed(&other_car));
    assert_progress(0);
    other_car.hardware_profile = "other".into();
    send(PHONE, allowed(&other_car));
    assert_refused(Reason::OtherHardware);
}

#[test]
fn a_device_without_a_slot_takes_no_update() {
    boot();
    reset_firmware_update_for_tests();
    declare_build(&[release_key().verifying_key().to_bytes()]);
    assert_eq!(firmware_state().unwrap().update_supported, Some(false));
    send(PHONE, start(sign(&manifest(&image()))));
    assert_refused(Reason::NotSupported);
}

#[test]
fn a_bonded_phone_updates_until_one_is_validated() {
    boot();
    let signed = sign(&manifest(&image()));
    send(b"ble:nobody", start(signed.clone()));
    let resp = response().unwrap();
    assert!(!resp.success);
    assert!(resp.error_message.contains("bonded"));

    confirm_car_identity();
    assert!(confirm_car_fingerprint(CAR));
    send(OTHER_PHONE, start(signed.clone()));
    assert_progress(0);
    assert!(validate_phone_for_tests(PHONE));
    // Also halfway: the other phone's update stops there.
    for action in [start(signed.clone()), data(&image(), 0), finish()] {
        send(OTHER_PHONE, action);
        let resp = response().unwrap();
        assert_eq!(
            resp.status_code,
            proto::CommandStatusCode::RejectedNotValidated as i32
        );
    }
    send(PHONE, start(signed));
    assert_progress(0);
}

#[test]
fn a_car_awake_and_not_in_park_blocks_the_start_and_the_finish() {
    boot();
    let image = image();
    let mut slot = Vec::new();
    report_car_parked(Some(false));
    send(PHONE, start(sign(&manifest(&image))));
    assert_refused(Reason::CarNotParked);

    report_car_parked(Some(true));
    send(PHONE, start(sign(&manifest(&image))));
    assert_progress(0);
    // Driving off only matters at the end.
    report_car_parked(Some(false));
    send_image(&image, &mut slot);
    send(PHONE, finish());
    assert_refused(Reason::CarNotParked);
    // It also counts while the board checks the image.
    report_car_parked(Some(true));
    send(PHONE, finish());
    report_car_parked(Some(false));
    board_step(&mut slot);
    assert_refused(Reason::CarNotParked);
    assert!(!restart_requested());
    // Parked again, or the car asleep: the image is still there.
    report_car_parked(None);
    send(PHONE, finish());
    board_step(&mut slot);
    assert_progress(image.len());
    assert!(restart_requested());
}

#[test]
fn pieces_out_of_order_or_of_the_wrong_size_say_where_to_go_on() {
    boot();
    let image = image();
    let piece = FIRMWARE_MAX_DATA_BYTES;
    let mut slot = Vec::new();
    send(PHONE, data(&image, 0));
    assert_refused(Reason::NotStarted);
    send(PHONE, start(sign(&manifest(&image))));
    assert_progress(0);
    send(PHONE, data(&image, piece));
    assert_eq!(assert_refused(Reason::WrongOffset), 0);
    send(PHONE, data(&image[..100], 0));
    assert_eq!(assert_refused(Reason::WrongOffset), 0);
    send(PHONE, finish());
    assert_eq!(assert_refused(Reason::WrongOffset), 0);

    // As many as may be in flight are queued before the first is written.
    assert_eq!(FIRMWARE_MAX_DATA_IN_FLIGHT, 2);
    send(PHONE, data(&image, 0));
    send(PHONE, data(&image, piece));
    send(PHONE, data(&image, piece));
    assert_eq!(assert_refused(Reason::WrongOffset) as usize, 2 * piece);
    board_step(&mut slot);
    assert_progress(piece);
    board_step(&mut slot);
    assert_progress(2 * piece);
    // The last piece is exactly what is left.
    let mut too_long = image[2 * piece..].to_vec();
    too_long.push(0);
    send(
        PHONE,
        Action::FirmwareData(proto::FirmwareDataCommand {
            offset: 2 * piece as u32,
            data: too_long,
        }),
    );
    assert_eq!(assert_refused(Reason::WrongOffset) as usize, 2 * piece);
    send(PHONE, data(&image, 2 * piece));
    board_step(&mut slot);
    assert_progress(image.len());
    send(PHONE, data(&image, 0));
    assert_eq!(assert_refused(Reason::WrongOffset) as usize, image.len());
    assert_eq!(slot, image);
}

#[test]
fn the_same_manifest_resumes_and_another_starts_over() {
    boot();
    let image = image();
    let piece = FIRMWARE_MAX_DATA_BYTES;
    let mut slot = Vec::new();
    send(PHONE, start(sign(&manifest(&image))));
    assert_progress(0);
    send(PHONE, data(&image, 0));
    // The link drops with the piece still queued: the board writes it all the same.
    core_interface::set_link_up(core_interface::Transport::Ble, false);
    core_interface::set_link_up(core_interface::Transport::Ble, true);
    send(PHONE, start(sign(&manifest(&image))));
    assert_progress(piece);
    board_step(&mut slot);
    assert_progress(piece);
    // Any phone that may update can go on.
    send(OTHER_PHONE, start(sign(&manifest(&image))));
    assert_progress(piece);
    send(PHONE, data(&image, piece));
    assert_refused(Reason::NotStarted);

    // Another image starts from 0, and what was queued for the old one is not written.
    send(OTHER_PHONE, data(&image, piece));
    let mut newer = manifest(&image);
    newer.version = "1.4.0".into();
    send(PHONE, start(sign(&newer)));
    assert_progress(0);
    assert!(try_next_firmware_op().is_none());

    send(PHONE, Action::CancelFirmwareUpdate(Default::default()));
    assert!(response().unwrap().success);
    send(PHONE, data(&image, 0));
    assert_refused(Reason::NotStarted);
}

#[test]
fn a_damaged_image_or_a_failed_write_ends_the_update() {
    boot();
    let image = image();
    let mut slot = Vec::new();
    send(PHONE, start(sign(&manifest(&image))));
    assert_progress(0);
    send_image(&image, &mut slot);
    slot[5000] ^= 1;
    send(PHONE, finish());
    board_step(&mut slot);
    assert_refused(Reason::ImageMismatch);
    assert!(!restart_requested());
    send(PHONE, finish());
    assert_refused(Reason::NotStarted);

    send(PHONE, start(sign(&manifest(&image))));
    assert_progress(0);
    send(PHONE, data(&image, 0));
    let op = try_next_firmware_op().unwrap();
    embassy_futures::block_on(firmware_op_done(&op, Err(FirmwareOpError::Storage)));
    assert_refused(Reason::StorageFailed);
    send(PHONE, start(sign(&manifest(&image))));
    assert_progress(0);
}

#[test]
fn no_update_during_a_trial_and_the_app_is_told_about_it() {
    boot();
    declare_firmware_slot(SLOT, true, false);
    let state = firmware_state().unwrap();
    assert_eq!(
        (state.on_trial, state.rolled_back),
        (Some(true), Some(false))
    );
    send(PHONE, start(sign(&manifest(&image()))));
    assert_refused(Reason::OnTrial);
    firmware_confirmed();
    assert_eq!(firmware_state().unwrap().on_trial, Some(false));

    // A device that went back says so until the next update starts.
    declare_firmware_slot(SLOT, false, true);
    assert_eq!(firmware_state().unwrap().rolled_back, Some(true));
    send(PHONE, start(sign(&manifest(&image()))));
    assert_progress(0);
    assert_eq!(firmware_state().unwrap().rolled_back, Some(false));
}

#[test]
fn the_system_state_says_what_the_device_runs() {
    boot();
    let msg = can_access_state_update(65_000);
    let Some(proto::device_to_app::Payload::StateUpdate(update)) = msg.payload else {
        panic!("not a state update");
    };
    let system = update.system_state.unwrap();
    assert_eq!(system.firmware_version, "1.2.3");
    assert_eq!(system.hardware_type, "Test");
    assert_eq!(system.uptime_s, 65);
    let firmware = system.firmware.unwrap();
    assert_eq!(firmware.hardware_profile.as_deref(), Some(PROFILE));
    assert_eq!(firmware.update_supported, Some(true));
}
