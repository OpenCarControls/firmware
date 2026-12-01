//! The secure channel's keys (docs/ble.md, "Device identity" and "Client keys"): the
//! device identity is created once and kept, a validated phone enrolls its key over BLE
//! only, and the key goes away with the phone's bond but not with its validation.

use core_interface::{
    BLE_TX_CHANNEL, MQTT_TX_CHANNEL, add_paired_phone, approve_can_read_write, clear_paired_phones,
    client_for_key, client_key_label, confirm_car_fingerprint, confirm_car_identity,
    device_identity, device_key_id, encode_client_keys, encode_device_identity,
    forget_phone_validation, handle_ble_message, handle_mqtt_message, init, is_client_key_enrolled,
    proto, prune_phone_validations, remove_paired_phone, reset_can_access_for_tests,
    reset_client_keys_for_tests, reset_device_identity_for_tests, reset_phone_trust_for_tests,
    reset_phone_validation_for_tests, restore_client_keys, restore_device_identity,
    revoke_car_identity, set_random_source, try_take_client_keys_to_store,
    validate_phone_for_tests,
};
use proto::app_to_device::Payload;
use proto::system_command::Action;
use proto::system_command_result::Result as Data;

const PLATFORM_ID: u32 = 0xDEAD_BEEF;
const CAR_A: &[u8] = b"KNAC381AAP5000001";
const CAR_B: &[u8] = b"KNAC381AAP5000002";
const OWNER: &[u8] = b"ble:\x01\x02\x03\x04\x05\x06";
const SECOND: &[u8] = b"ble:\x0A\x0B\x0C\x0D\x0E\x0F";
const OWNER_KEY: [u8; 32] = [0x11; 32];
const SECOND_KEY: [u8; 32] = [0x22; 32];

fn counting_random(buf: &mut [u8]) {
    static NEXT: std::sync::atomic::AtomicU8 = std::sync::atomic::AtomicU8::new(1);
    for b in buf {
        *b = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }
}

fn vectors() -> serde_json::Value {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../contracts/docs/secure-channel-vectors.json"
    );
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

/// Car A identified, the owner validated in it and the second phone only bonded, and a
/// device identity.
fn boot() {
    init(PLATFORM_ID);
    revoke_car_identity();
    reset_can_access_for_tests();
    embassy_futures::block_on(clear_paired_phones());
    reset_phone_trust_for_tests();
    reset_phone_validation_for_tests();
    reset_client_keys_for_tests();
    reset_device_identity_for_tests();
    set_random_source(counting_random);
    assert!(restore_device_identity(&[]).is_some());
    core_interface::set_link_up(core_interface::Transport::Ble, true);
    core_interface::set_link_up(core_interface::Transport::Mqtt, true);
    core_interface::reset_recent_commands_for_tests();
    while BLE_TX_CHANNEL.try_receive().is_ok() {}
    while MQTT_TX_CHANNEL.try_receive().is_ok() {}
    for phone in [OWNER, SECOND] {
        embassy_futures::block_on(add_paired_phone(phone));
    }
    confirm_car_identity();
    assert!(confirm_car_fingerprint(CAR_A));
    assert!(validate_phone_for_tests(OWNER));
}

fn next_message_id() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

fn system_message(source: &[u8], action: Action) -> proto::AppToDevice {
    proto::AppToDevice {
        message_id: next_message_id(),
        platform_id: PLATFORM_ID,
        source_device_id: source.to_vec(),
        payload: Some(Payload::SystemCommand(proto::SystemCommand {
            action: Some(action),
        })),
    }
}

fn system(source: &[u8], action: Action) -> proto::CommandResponse {
    embassy_futures::block_on(handle_ble_message(system_message(source, action)));
    loop {
        let msg = BLE_TX_CHANNEL.try_receive().expect("no BLE response");
        if let Some(proto::device_to_app::Payload::CommandResponse(resp)) = msg.payload {
            return resp;
        }
    }
}

fn enroll_cmd(key: &[u8], kind: proto::ClientKind, label: &str) -> Action {
    Action::EnrollClientKey(proto::EnrollClientKeyCommand {
        public_key: key.to_vec(),
        kind: kind as i32,
        label: label.into(),
    })
}

fn enroll(source: &[u8], key: [u8; 32], label: &str) -> proto::CommandResponse {
    system(source, enroll_cmd(&key, proto::ClientKind::Phone, label))
}

fn result(resp: &proto::CommandResponse) -> Option<&Data> {
    match &resp.response_data {
        Some(proto::command_response::ResponseData::SystemResult(r)) => r.result.as_ref(),
        _ => None,
    }
}

fn listed(source: &[u8]) -> Vec<proto::PairedPhone> {
    let resp = system(source, Action::ListPairedPhones(Default::default()));
    match result(&resp) {
        Some(Data::PairedPhones(p)) => p.phones.clone(),
        _ => panic!("no paired phones"),
    }
}

// ── Device identity ───────────────────────────────────────────────────────────

#[test]
fn key_id_matches_the_contract_vectors() {
    let v = vectors();
    let public: [u8; 32] = hex(v["device_static_public"].as_str().unwrap())
        .try_into()
        .unwrap();
    assert_eq!(device_key_id(&public), v["device_key_id"].as_str().unwrap());
}

#[test]
fn a_stored_identity_is_restored_and_reported() {
    boot();
    let v = vectors();
    let mut stored = vec![1u8];
    stored.extend(hex(v["device_static_private"].as_str().unwrap()));
    assert_eq!(
        restore_device_identity(&stored),
        None,
        "nothing new to store"
    );
    let identity = device_identity().unwrap();
    assert_eq!(
        identity.public_key,
        hex(v["device_static_public"].as_str().unwrap())
    );
    assert_eq!(identity.key_id, v["device_key_id"].as_str().unwrap());
    assert_eq!(encode_device_identity().unwrap(), stored);

    // Reported over BLE with the access state.
    let update = core_interface::can_access_state_update(0);
    let Some(proto::device_to_app::Payload::StateUpdate(state)) = update.payload else {
        panic!("no state update");
    };
    assert_eq!(state.system_state.unwrap().device_identity, Some(identity));
}

#[test]
fn a_missing_or_malformed_identity_is_created_once() {
    boot();
    reset_device_identity_for_tests();
    let created = restore_device_identity(&[]).expect("a new identity to store");
    assert_eq!(created.len(), 33);
    let identity = device_identity().unwrap();
    // After a restart, the stored one is used.
    reset_device_identity_for_tests();
    assert_eq!(restore_device_identity(&created), None);
    assert_eq!(device_identity().unwrap(), identity);
    // An unknown format reads as none, and a new key replaces it.
    let mut unknown = created.clone();
    unknown[0] = 9;
    assert!(restore_device_identity(&unknown).is_some());
    assert_ne!(device_identity().unwrap(), identity);
}

#[test]
fn no_identity_without_a_random_source() {
    boot();
    reset_device_identity_for_tests();
    reset_phone_validation_for_tests(); // forgets the random source
    assert_eq!(restore_device_identity(&[]), None);
    assert_eq!(device_identity(), None);
    set_random_source(counting_random);
    assert!(validate_phone_for_tests(OWNER));
    let resp = enroll(OWNER, OWNER_KEY, "Pixel");
    assert!(!resp.success);
    assert!(!is_client_key_enrolled(OWNER));
}

#[test]
fn the_identity_survives_clearing_the_phones() {
    boot();
    let identity = device_identity().unwrap();
    embassy_futures::block_on(clear_paired_phones());
    assert_eq!(device_identity().unwrap(), identity);
}

// ── Enrollment ────────────────────────────────────────────────────────────────

#[test]
fn a_validated_phone_enrolls_its_key_and_gets_the_device_identity() {
    boot();
    let resp = enroll(OWNER, OWNER_KEY, "Pixel 9");
    assert!(resp.success, "{}", resp.error_message);
    assert_eq!(
        result(&resp),
        Some(&Data::DeviceIdentity(device_identity().unwrap()))
    );
    assert!(is_client_key_enrolled(OWNER));
    assert_eq!(
        client_for_key(&OWNER_KEY),
        Some((OWNER.to_vec(), proto::ClientKind::Phone))
    );
    let phones = listed(OWNER);
    let owner = phones.iter().find(|p| p.device_id == OWNER).unwrap();
    assert!(owner.remote_key_enrolled);
    assert_eq!(owner.remote_key_label, "Pixel 9");
    let second = phones.iter().find(|p| p.device_id == SECOND).unwrap();
    assert!(!second.remote_key_enrolled);
    assert_eq!(second.remote_key_label, "");
}

#[test]
fn a_bonded_but_not_validated_phone_cannot_enroll() {
    boot();
    let resp = enroll(SECOND, SECOND_KEY, "Other");
    assert!(!resp.success);
    assert_eq!(
        resp.status_code,
        proto::CommandStatusCode::RejectedNotValidated as i32
    );
    assert!(!is_client_key_enrolled(SECOND));
    assert_eq!(client_for_key(&SECOND_KEY), None);
}

#[test]
fn enrollment_over_mqtt_is_ignored() {
    boot();
    embassy_futures::block_on(handle_mqtt_message(system_message(
        OWNER,
        enroll_cmd(&OWNER_KEY, proto::ClientKind::Phone, "Pixel"),
    )));
    assert!(!is_client_key_enrolled(OWNER));
    assert!(
        MQTT_TX_CHANNEL.try_receive().is_err(),
        "no answer over MQTT"
    );
}

#[test]
fn enrolling_again_replaces_the_key() {
    boot();
    assert!(enroll(OWNER, OWNER_KEY, "Old").success);
    let new_key = [0x33; 32];
    assert!(enroll(OWNER, new_key, "New").success);
    assert_eq!(client_for_key(&OWNER_KEY), None);
    assert_eq!(
        client_for_key(&new_key),
        Some((OWNER.to_vec(), proto::ClientKind::Phone))
    );
    assert_eq!(client_key_label(OWNER), "New");
}

#[test]
fn hubs_bad_keys_long_labels_and_other_clients_keys_are_refused() {
    boot();
    let refused = |action: Action| {
        let resp = system(OWNER, action);
        assert!(!resp.success);
        assert_eq!(resp.status_code, proto::CommandStatusCode::Failed as i32);
    };
    refused(enroll_cmd(
        &OWNER_KEY,
        proto::ClientKind::Hub,
        "Home Assistant",
    ));
    refused(enroll_cmd(&OWNER_KEY, proto::ClientKind::Unspecified, ""));
    refused(enroll_cmd(&OWNER_KEY[..31], proto::ClientKind::Phone, ""));
    refused(enroll_cmd(&[0; 32], proto::ClientKind::Phone, ""));
    refused(enroll_cmd(
        &OWNER_KEY,
        proto::ClientKind::Phone,
        &"x".repeat(core_interface::MAX_CLIENT_LABEL_BYTES + 1),
    ));
    assert!(!is_client_key_enrolled(OWNER));

    // A key enrolled by another phone stays that phone's.
    assert!(validate_phone_for_tests(SECOND));
    assert!(enroll(SECOND, SECOND_KEY, "Second").success);
    refused(enroll_cmd(&SECOND_KEY, proto::ClientKind::Phone, ""));
    assert_eq!(client_for_key(&SECOND_KEY).unwrap().0, SECOND);
}

// ── Revocation ────────────────────────────────────────────────────────────────

#[test]
fn the_key_goes_away_with_the_bond() {
    boot();
    assert!(enroll(OWNER, OWNER_KEY, "Pixel").success);
    embassy_futures::block_on(remove_paired_phone(OWNER));
    assert!(!is_client_key_enrolled(OWNER));
    assert_eq!(client_for_key(&OWNER_KEY), None);
}

#[test]
fn the_key_goes_away_when_the_phone_pairs_again() {
    boot();
    assert!(enroll(OWNER, OWNER_KEY, "Pixel").success);
    forget_phone_validation(OWNER);
    assert!(!is_client_key_enrolled(OWNER));
}

#[test]
fn every_phone_key_goes_away_when_the_phones_are_cleared() {
    boot();
    assert!(validate_phone_for_tests(SECOND));
    assert!(enroll(OWNER, OWNER_KEY, "Pixel").success);
    assert!(enroll(SECOND, SECOND_KEY, "Second").success);
    embassy_futures::block_on(clear_paired_phones());
    assert!(!is_client_key_enrolled(OWNER));
    assert!(!is_client_key_enrolled(SECOND));
    assert!(encode_client_keys().is_empty());
}

#[test]
fn keys_of_phones_no_longer_bonded_are_pruned_at_boot() {
    boot();
    assert!(validate_phone_for_tests(SECOND));
    assert!(enroll(OWNER, OWNER_KEY, "Pixel").success);
    assert!(enroll(SECOND, SECOND_KEY, "Second").success);
    let stored = encode_client_keys();

    // A bond reset: only the owner's bond is restored.
    embassy_futures::block_on(clear_paired_phones());
    reset_client_keys_for_tests();
    assert!(restore_client_keys(&stored));
    embassy_futures::block_on(add_paired_phone(OWNER));
    embassy_futures::block_on(prune_phone_validations());
    assert!(is_client_key_enrolled(OWNER));
    assert!(!is_client_key_enrolled(SECOND));
    let persisted = try_take_client_keys_to_store().expect("the pruned keys to store");
    assert_eq!(persisted, encode_client_keys());
}

#[test]
fn the_key_stays_when_the_validation_ends() {
    boot();
    assert!(enroll(OWNER, OWNER_KEY, "Pixel").success);
    approve_can_read_write().unwrap();
    // Moved to another car and approved there: every validation ends.
    assert!(confirm_car_fingerprint(CAR_B));
    approve_can_read_write().unwrap();
    assert!(!core_interface::is_phone_validated(OWNER));
    assert!(is_client_key_enrolled(OWNER));
    assert_eq!(client_for_key(&OWNER_KEY).unwrap().0, OWNER);
}

// ── Persistence ───────────────────────────────────────────────────────────────

#[test]
fn keys_round_trip_through_the_store_encoding() {
    boot();
    assert!(validate_phone_for_tests(SECOND));
    assert!(enroll(OWNER, OWNER_KEY, "Pixel 9 Pro").success);
    assert!(enroll(SECOND, SECOND_KEY, "").success);
    let stored = try_take_client_keys_to_store().expect("a change to store");
    assert_eq!(stored, encode_client_keys());

    reset_client_keys_for_tests();
    assert!(!is_client_key_enrolled(OWNER));
    assert!(restore_client_keys(&stored));
    assert_eq!(client_for_key(&OWNER_KEY).unwrap().0, OWNER);
    assert_eq!(client_for_key(&SECOND_KEY).unwrap().0, SECOND);
    assert_eq!(client_key_label(OWNER), "Pixel 9 Pro");
    assert_eq!(encode_client_keys(), stored);
}

#[test]
fn malformed_stored_keys_read_as_none() {
    boot();
    assert!(enroll(OWNER, OWNER_KEY, "Pixel").success);
    let stored = encode_client_keys();
    for bad in [
        vec![],
        vec![2, 0],
        stored[..stored.len() - 1].to_vec(),
        [stored.as_slice(), &[0]].concat(),
    ] {
        reset_client_keys_for_tests();
        assert!(!restore_client_keys(&bad), "{bad:?}");
        assert!(!is_client_key_enrolled(OWNER));
    }
}
