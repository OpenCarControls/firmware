//! The sealed retained state (docs/sealed-state.md): the frame against the contract
//! vectors, the state key (who gets it, when it rotates, how it is stored), and what the
//! relay publishes on the state topic and when.

use core_interface::{
    BLE_TX_CHANNEL, Initiator, InitiatorSession, RelayConnection, SEALED_STATE_MIN_INTERVAL_MS,
    SEALED_STATE_REFRESH_MS, Transport, VehicleStatePayload, add_paired_phone,
    approve_can_read_write, clear_paired_phones, confirm_car_fingerprint, confirm_car_identity,
    device_identity, device_key_id, encode_client_keys, forget_phone_validation,
    handle_ble_message, init, open_state_frame, proto, publish_single_state, relay_connect,
    relay_receive_frame, relay_try_next_frame, remove_paired_phone, reset_can_access_for_tests,
    reset_client_keys_for_tests, reset_command_availability_for_tests,
    reset_device_identity_for_tests, reset_lan_for_tests, reset_latest_ble_state_for_tests,
    reset_phone_trust_for_tests, reset_phone_validation_for_tests, reset_relay_for_tests,
    reset_secure_channel_for_tests, reset_wall_clock_for_tests, restore_client_keys,
    restore_device_identity, revoke_car_identity, seal_state_frame, set_random_source,
    set_wall_clock, state_key_epoch, validate_phone_for_tests,
};
use embassy_time::Instant;
use prost::Message as _;
use proto::app_to_device::Payload;
use proto::device_to_app::Payload as Out;
use proto::system_command::Action;
use proto::system_command_result::Result as Data;

const PLATFORM_ID: u32 = 0xDEAD_BEEF;
const CAR: &[u8] = b"KNAC381AAP5000001";
const OWNER: &[u8] = b"ble:\x01\x02\x03\x04\x05\x06";
const SECOND: &[u8] = b"ble:\x0A\x0B\x0C\x0D\x0E\x0F";
const OWNER_STATIC: [u8; 32] = [0x41; 32];
const SECOND_STATIC: [u8; 32] = [0x42; 32];
/// 2026-01-01T00:00:00Z.
const UNIX_MS: u64 = 1_767_225_600_000;

fn counting_random(buf: &mut [u8]) {
    static NEXT: std::sync::atomic::AtomicU8 = std::sync::atomic::AtomicU8::new(1);
    for b in buf {
        *b = NEXT.fetch_add(7, std::sync::atomic::Ordering::Relaxed);
    }
}

fn next_id() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

fn now() -> u64 {
    Instant::now().as_millis()
}

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

fn vectors() -> serde_json::Value {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../contracts/docs/sealed-state-vectors.json"
    );
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn public(secret: [u8; 32]) -> [u8; 32] {
    x25519_dalek::PublicKey::from(&x25519_dalek::StaticSecret::from(secret)).to_bytes()
}

fn system(source: &[u8], action: Action) -> proto::CommandResponse {
    let msg = proto::AppToDevice {
        message_id: next_id(),
        platform_id: PLATFORM_ID,
        source_device_id: source.to_vec(),
        payload: Some(Payload::SystemCommand(proto::SystemCommand {
            action: Some(action),
        })),
    };
    embassy_futures::block_on(handle_ble_message(msg));
    loop {
        let msg = BLE_TX_CHANNEL.try_receive().expect("no BLE response");
        if let Some(Out::CommandResponse(resp)) = msg.payload {
            return resp;
        }
    }
}

fn enroll(phone: &[u8], client_static: [u8; 32]) {
    let resp = system(
        phone,
        Action::EnrollClientKey(proto::EnrollClientKeyCommand {
            public_key: public(client_static).to_vec(),
            kind: proto::ClientKind::Phone as i32,
            label: "test".into(),
        }),
    );
    assert!(resp.success, "{resp:?}");
}

fn state_key_of(resp: &proto::CommandResponse) -> Option<proto::StateKey> {
    match &resp.response_data {
        Some(proto::command_response::ResponseData::SystemResult(r)) => match &r.result {
            Some(Data::StateKey(key)) => Some(key.clone()),
            _ => None,
        },
        _ => None,
    }
}

fn get_state_key(phone: &[u8]) -> proto::CommandResponse {
    system(phone, Action::GetStateKey(Default::default()))
}

/// The car identified, both phones bonded and validated, only the owner enrolled, the
/// device's time known, and no broker session.
fn boot() {
    init(PLATFORM_ID);
    revoke_car_identity();
    reset_can_access_for_tests();
    embassy_futures::block_on(clear_paired_phones());
    reset_phone_trust_for_tests();
    reset_phone_validation_for_tests();
    reset_client_keys_for_tests();
    reset_device_identity_for_tests();
    reset_secure_channel_for_tests();
    reset_command_availability_for_tests();
    reset_latest_ble_state_for_tests();
    reset_lan_for_tests();
    reset_relay_for_tests();
    reset_wall_clock_for_tests();
    set_random_source(counting_random);
    assert!(restore_device_identity(&[]).is_some());
    core_interface::set_link_up(Transport::Ble, true);
    core_interface::reset_recent_commands_for_tests();
    for phone in [OWNER, SECOND] {
        embassy_futures::block_on(add_paired_phone(phone));
    }
    confirm_car_identity();
    assert!(confirm_car_fingerprint(CAR));
    approve_can_read_write().unwrap();
    assert!(validate_phone_for_tests(OWNER));
    assert!(validate_phone_for_tests(SECOND));
    enroll(OWNER, OWNER_STATIC);
    assert!(set_wall_clock(UNIX_MS, now()));
    while BLE_TX_CHANNEL.try_receive().is_ok() {}
}

fn device_id() -> String {
    device_identity().unwrap().key_id
}

fn state_topic() -> String {
    format!("opencar/{}/state", device_id())
}

fn publish_state(basic: u8, at: u64) {
    embassy_futures::block_on(publish_single_state(
        VehicleStatePayload {
            basic: vec![0x08, basic],
            advanced: vec![0x10, 0x02],
            car_data_at_ms: None,
        },
        at,
    ));
}

/// The retained frames the relay has ready at `at`.
fn retained(relay: RelayConnection, at: u64) -> Vec<core_interface::RelayFrame> {
    core::iter::from_fn(|| relay_try_next_frame(relay, at))
        .filter(|f| f.retain)
        .collect()
}

/// Opens a sealed frame with the key the owner gets: the epoch and the message.
fn open(frame: &[u8]) -> (u32, proto::DeviceToApp) {
    let key = state_key_of(&get_state_key(OWNER)).expect("no state key");
    let key: [u8; 32] = key.key.try_into().unwrap();
    let (epoch, plaintext) = open_state_frame(&key, &device_id(), frame).expect("doesn't open");
    (
        epoch,
        proto::DeviceToApp::decode(plaintext.as_slice()).unwrap(),
    )
}

fn basic_of(msg: &proto::DeviceToApp) -> proto::VehicleState {
    match &msg.payload {
        Some(Out::StateUpdate(u)) => u.vehicle_state.clone().unwrap(),
        other => panic!("not a state update: {other:?}"),
    }
}

// ── The frame ─────────────────────────────────────────────────────────────────

#[test]
fn frames_match_the_contract_vectors() {
    let v = vectors();
    let key: [u8; 32] = hex(v["state_key"].as_str().unwrap()).try_into().unwrap();
    let device = v["device_key_id"].as_str().unwrap();
    for sealed in v["sealed"].as_array().unwrap() {
        let nonce: [u8; 24] = hex(sealed["nonce"].as_str().unwrap()).try_into().unwrap();
        let plaintext = hex(sealed["plaintext"].as_str().unwrap());
        let epoch = sealed["epoch"].as_u64().unwrap() as u32;
        let frame = hex(sealed["frame"].as_str().unwrap());
        assert_eq!(
            seal_state_frame(&key, epoch, device, &nonce, &plaintext),
            frame
        );
        assert_eq!(
            open_state_frame(&key, device, &frame),
            Some((epoch, plaintext))
        );
    }
    let basic = &v["sealed"][0];
    let msg =
        proto::DeviceToApp::decode(hex(basic["plaintext"].as_str().unwrap()).as_slice()).unwrap();
    assert_eq!(msg.wall_clock_ms, basic["wall_clock_ms"].as_u64());
    assert_eq!(
        msg.platform_id as u64,
        basic["platform_id"].as_u64().unwrap()
    );
    assert_eq!(
        basic_of(&msg).basic_state_bytes,
        hex(basic["basic_state_bytes"].as_str().unwrap())
    );
}

#[test]
fn rejected_vectors_do_not_open() {
    let v = vectors();
    let key: [u8; 32] = hex(v["state_key"].as_str().unwrap()).try_into().unwrap();
    for rejected in v["rejected"].as_array().unwrap() {
        let device = rejected["device_key_id"]
            .as_str()
            .unwrap_or(v["device_key_id"].as_str().unwrap());
        let frame = hex(rejected["frame"].as_str().unwrap());
        assert_eq!(
            open_state_frame(&key, device, &frame),
            None,
            "{}",
            rejected["description"]
        );
    }
}

// ── The state key ─────────────────────────────────────────────────────────────

#[test]
fn an_enrolled_phone_gets_the_state_key_and_one_without_a_key_is_refused() {
    boot();
    let resp = get_state_key(OWNER);
    assert!(resp.success);
    let key = state_key_of(&resp).unwrap();
    assert_eq!(key.key.len(), 32);
    assert_eq!(key.epoch, 1);
    assert_eq!(state_key_epoch(), Some(1));

    let refused = get_state_key(SECOND);
    assert!(!refused.success);
    assert_eq!(
        refused.status_code,
        proto::CommandStatusCode::RejectedNotValidated as i32
    );
    assert_eq!(state_key_of(&refused), None);
}

#[test]
fn the_key_rotates_when_a_client_key_is_removed_or_replaced() {
    boot();
    let first = state_key_of(&get_state_key(OWNER)).unwrap();

    // Enrolling the same key again isn't a removal.
    enroll(OWNER, OWNER_STATIC);
    assert_eq!(state_key_of(&get_state_key(OWNER)).unwrap(), first);

    // Another key for the owner: the old one is gone.
    enroll(OWNER, [0x51; 32]);
    let second = state_key_of(&get_state_key(OWNER)).unwrap();
    assert_eq!(second.epoch, first.epoch + 1);
    assert_ne!(second.key, first.key);

    // Another phone removed.
    enroll(SECOND, SECOND_STATIC);
    embassy_futures::block_on(remove_paired_phone(SECOND));
    let third = state_key_of(&get_state_key(OWNER)).unwrap();
    assert_eq!(third.epoch, second.epoch + 1);

    // A phone pairing again.
    let before = state_key_epoch().unwrap();
    forget_phone_validation(OWNER);
    assert_eq!(state_key_epoch(), Some(before + 1));
    assert!(before >= third.epoch);

    // A phone without a key removed: nothing to rotate.
    embassy_futures::block_on(add_paired_phone(SECOND));
    let before = state_key_epoch();
    embassy_futures::block_on(remove_paired_phone(SECOND));
    assert_eq!(state_key_epoch(), before);
}

#[test]
fn the_key_rotates_when_every_phone_is_removed_and_its_epoch_is_kept() {
    boot();
    let first = state_key_of(&get_state_key(OWNER)).unwrap();
    embassy_futures::block_on(clear_paired_phones());
    assert_eq!(state_key_epoch(), Some(first.epoch + 1));
    let stored = encode_client_keys();
    reset_client_keys_for_tests();
    assert!(!restore_client_keys(&stored));
    assert_eq!(state_key_epoch(), Some(first.epoch + 1));
}

#[test]
fn the_key_is_stored_with_the_client_keys() {
    boot();
    let key = state_key_of(&get_state_key(OWNER)).unwrap();
    let stored = encode_client_keys();
    reset_client_keys_for_tests();
    assert_eq!(state_key_epoch(), None);
    assert!(restore_client_keys(&stored));
    assert_eq!(state_key_of(&get_state_key(OWNER)).unwrap(), key);
}

#[test]
fn client_keys_stored_before_the_state_key_are_still_read() {
    boot();
    // Version 1: the clients only.
    let mut v1 = vec![1, 1, proto::ClientKind::Phone as u8, OWNER.len() as u8];
    v1.extend_from_slice(OWNER);
    v1.extend_from_slice(&public(OWNER_STATIC));
    v1.extend_from_slice(&[4, b't', b'e', b's', b't']);
    reset_client_keys_for_tests();
    assert!(restore_client_keys(&v1));
    assert_eq!(state_key_epoch(), None);
    // The key is made when first needed.
    assert_eq!(state_key_of(&get_state_key(OWNER)).unwrap().epoch, 1);
}

#[test]
fn the_epoch_is_in_the_ble_system_state() {
    boot();
    let epoch = state_key_epoch().unwrap();
    let update = core_interface::can_access_state_update(now());
    match update.payload {
        Some(Out::StateUpdate(u)) => {
            assert_eq!(u.system_state.unwrap().state_key_epoch, Some(epoch))
        }
        other => panic!("{other:?}"),
    }
}

// ── Publishing on the relay ───────────────────────────────────────────────────

#[test]
fn the_relay_publishes_the_sealed_basic_state_retained_without_a_session() {
    boot();
    assert!(set_wall_clock(UNIX_MS, 0));
    let at = now();
    publish_state(1, at);
    let relay = relay_connect().unwrap();
    let frames = retained(relay, at);
    assert_eq!(frames.len(), 1, "{frames:?}");
    assert_eq!(frames[0].topic, state_topic());
    let (epoch, msg) = open(&frames[0].frame);
    assert_eq!(Some(epoch), state_key_epoch());
    assert_eq!(msg.platform_id, PLATFORM_ID);
    assert_eq!(msg.wall_clock_ms, Some(UNIX_MS + at));
    let vehicle = basic_of(&msg);
    assert_eq!(vehicle.basic_state_bytes, vec![0x08, 1]);
    assert!(vehicle.advanced_state_bytes.is_empty(), "basic state only");
}

#[test]
fn nothing_is_sealed_until_the_device_knows_the_time() {
    boot();
    reset_wall_clock_for_tests();
    publish_state(1, now());
    let relay = relay_connect().unwrap();
    assert!(retained(relay, now()).is_empty());
    // A modem clock that was never set isn't the time.
    assert!(!set_wall_clock(315_532_800_000, now()));
    assert!(retained(relay, now()).is_empty());
    assert!(set_wall_clock(UNIX_MS, now()));
    assert_eq!(retained(relay, now()).len(), 1);
}

#[test]
fn a_changed_state_waits_for_the_minimum_interval_and_an_unchanged_one_is_refreshed() {
    boot();
    let at = now();
    publish_state(1, at);
    let relay = relay_connect().unwrap();
    assert_eq!(retained(relay, at).len(), 1);

    publish_state(2, at + 1);
    assert!(retained(relay, at + SEALED_STATE_MIN_INTERVAL_MS - 1).is_empty());
    let frames = retained(relay, at + SEALED_STATE_MIN_INTERVAL_MS);
    assert_eq!(frames.len(), 1);
    assert_eq!(
        basic_of(&open(&frames[0].frame).1).basic_state_bytes,
        vec![0x08, 2]
    );

    // Unchanged: only the refresh.
    let sent = at + SEALED_STATE_MIN_INTERVAL_MS;
    assert!(retained(relay, sent + SEALED_STATE_REFRESH_MS - 1).is_empty());
    assert_eq!(retained(relay, sent + SEALED_STATE_REFRESH_MS).len(), 1);
}

#[test]
fn a_refreshed_state_says_since_when_it_is_unchanged_and_when_the_car_last_sent_data() {
    boot();
    assert!(set_wall_clock(UNIX_MS, 0));
    let at = now();
    let car_quiet_at = at + 500;
    embassy_futures::block_on(publish_single_state(
        VehicleStatePayload {
            basic: vec![0x08, 7],
            advanced: vec![],
            car_data_at_ms: Some(car_quiet_at),
        },
        at + 1_000,
    ));
    let relay = relay_connect().unwrap();
    let first = retained(relay, at + 1_000);
    let vehicle = basic_of(&open(&first[0].frame).1);
    assert_eq!(vehicle.basic_state_unchanged_ms, Some(0));
    assert_eq!(vehicle.car_data_age_ms, Some(500));

    // The refresh vouches for the same state later: the ages grow, so the app still dates
    // the change and the car's last data to before.
    let refreshed_at = at + 1_000 + SEALED_STATE_REFRESH_MS;
    let frames = retained(relay, refreshed_at);
    assert_eq!(frames.len(), 1);
    let (_, msg) = open(&frames[0].frame);
    let vehicle = basic_of(&msg);
    assert_eq!(msg.wall_clock_ms, Some(UNIX_MS + refreshed_at));
    assert_eq!(
        vehicle.basic_state_unchanged_ms,
        Some(SEALED_STATE_REFRESH_MS)
    );
    assert_eq!(vehicle.car_data_age_ms, Some(refreshed_at - car_quiet_at));
}

#[test]
fn a_rotation_republishes_at_once_under_the_new_key() {
    boot();
    let at = now();
    publish_state(1, at);
    let relay = relay_connect().unwrap();
    let first = retained(relay, at);
    let (first_epoch, _) = open(&first[0].frame);

    enroll(SECOND, SECOND_STATIC);
    embassy_futures::block_on(remove_paired_phone(SECOND));
    let frames = retained(relay, at + 1);
    assert_eq!(frames.len(), 1, "a rotation doesn't wait for the interval");
    let (epoch, _) = open(&frames[0].frame);
    assert_eq!(epoch, first_epoch + 1);
}

#[test]
fn with_no_client_left_the_retained_state_is_removed_once() {
    boot();
    let at = now();
    publish_state(1, at);
    let relay = relay_connect().unwrap();
    assert_eq!(retained(relay, at).len(), 1);

    embassy_futures::block_on(clear_paired_phones());
    let frames = retained(relay, at + 1);
    assert_eq!(frames.len(), 1);
    assert_eq!(frames[0].topic, state_topic());
    assert!(
        frames[0].frame.is_empty(),
        "an empty retained publish removes it"
    );
    assert!(retained(relay, at + SEALED_STATE_REFRESH_MS).is_empty());
}

// ── Through the secure channel ────────────────────────────────────────────────

struct Client {
    relay: RelayConnection,
    key_id: String,
    session: InitiatorSession,
    session_id: [u8; 4],
    counter: u64,
}

fn prologue() -> Vec<u8> {
    let mut p = b"opencar/secure/1\0".to_vec();
    p.extend_from_slice(device_id().as_bytes());
    p
}

fn connect(relay: RelayConnection, client_static: [u8; 32]) -> Client {
    let key_id = device_key_id(&public(client_static));
    let device_key: [u8; 32] = device_identity().unwrap().public_key.try_into().unwrap();
    let mut ephemeral = [0u8; 32];
    ephemeral[1..9].copy_from_slice(&next_id().to_le_bytes());
    ephemeral[31] = 0x66;
    let (initiator, message1) =
        Initiator::start(&prologue(), client_static, ephemeral, device_key).unwrap();
    let session_id = (next_id() as u32).to_be_bytes();
    let mut frame = vec![1];
    frame.extend_from_slice(&session_id);
    frame.extend_from_slice(&message1);
    let topic = format!("opencar/{}/d/{key_id}", device_id());
    let reply = embassy_futures::block_on(relay_receive_frame(relay, &topic, &frame))
        .expect("no handshake reply");
    Client {
        relay,
        session: initiator.finish(&reply.frame[5..]).unwrap(),
        key_id,
        session_id,
        counter: 0,
    }
}

impl Client {
    fn send(&mut self, msg: &proto::AppToDevice) -> Option<core_interface::RelayFrame> {
        let mut frame = vec![3];
        frame.extend_from_slice(&self.session_id);
        frame.extend_from_slice(&self.counter.to_be_bytes());
        frame.extend_from_slice(&self.session.encrypt(self.counter, &msg.encode_to_vec()));
        self.counter += 1;
        let topic = format!("opencar/{}/d/{}", device_id(), self.key_id);
        embassy_futures::block_on(relay_receive_frame(self.relay, &topic, &frame))
    }

    fn received(&self, at: u64) -> Vec<proto::DeviceToApp> {
        let topic = format!("opencar/{}/c/{}", device_id(), self.key_id);
        core::iter::from_fn(|| relay_try_next_frame(self.relay, at))
            .filter(|f| f.topic == topic)
            .map(|f| {
                let counter = u64::from_be_bytes(f.frame[5..13].try_into().unwrap());
                let plaintext = self.session.decrypt(counter, &f.frame[13..]).unwrap();
                proto::DeviceToApp::decode(plaintext.as_slice()).unwrap()
            })
            .collect()
    }
}

#[test]
fn a_session_gets_the_state_key_and_its_epoch_through_the_channel() {
    boot();
    let relay = relay_connect().unwrap();
    let mut owner = connect(relay, OWNER_STATIC);
    let epoch = state_key_epoch().unwrap();
    let first = owner.received(now());
    let systems: Vec<_> = first
        .iter()
        .filter_map(|m| match &m.payload {
            Some(Out::StateUpdate(u)) => u.system_state.clone(),
            _ => None,
        })
        .collect();
    assert_eq!(systems[0].state_key_epoch, Some(epoch));

    let message_id = next_id();
    let request = proto::AppToDevice {
        message_id,
        platform_id: PLATFORM_ID,
        source_device_id: b"forged".to_vec(),
        payload: Some(Payload::SystemCommand(proto::SystemCommand {
            action: Some(Action::GetStateKey(Default::default())),
        })),
    };
    assert_eq!(owner.send(&request), None);
    let answer = owner
        .received(now())
        .into_iter()
        .find_map(|m| match m.payload {
            Some(Out::CommandResponse(r)) if r.message_id == message_id => Some(r),
            _ => None,
        })
        .expect("no answer through the session");
    assert!(answer.success);
    assert_eq!(state_key_of(&answer).unwrap().epoch, epoch);
}

#[test]
fn other_system_commands_stay_dropped_through_the_channel() {
    boot();
    let relay = relay_connect().unwrap();
    let mut owner = connect(relay, OWNER_STATIC);
    let _ = owner.received(now());
    let request = proto::AppToDevice {
        message_id: next_id(),
        platform_id: PLATFORM_ID,
        source_device_id: OWNER.to_vec(),
        payload: Some(Payload::SystemCommand(proto::SystemCommand {
            action: Some(Action::ListPairedPhones(Default::default())),
        })),
    };
    assert_eq!(owner.send(&request), None);
    assert!(
        owner
            .received(now())
            .iter()
            .all(|m| !matches!(m.payload, Some(Out::CommandResponse(_))))
    );
}
