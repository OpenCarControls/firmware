//! The MQTT relay (docs/mqtt-relay.md): per-client topics, the handshake's topic check,
//! what a relay session is sent and how often, and what a broker reconnect does.

use core_interface::{
    Availability, BLE_TX_CHANNEL, CommandKind, Initiator, InitiatorSession,
    RELAY_ACTIVITY_WINDOW_MS, RELAY_IDLE_STATE_INTERVAL_MS, RELAY_MIN_STATE_INTERVAL_MS,
    RELAY_SYSTEM_STATE_REPEAT_MS, RelayConnection, Transport, VehicleStatePayload,
    add_paired_phone, approve_can_read_write, clear_paired_phones, confirm_car_fingerprint,
    confirm_car_identity, device_identity, device_key_id, handle_ble_message, init, proto,
    publish_single_state, relay_client_id, relay_client_key_id_from_topic, relay_connect,
    relay_disconnect, relay_receive_frame, relay_session_count, relay_subscribe_filter,
    relay_try_next_frame, report_command_availability_at, reset_can_access_for_tests,
    reset_client_keys_for_tests, reset_command_availability_for_tests,
    reset_device_identity_for_tests, reset_lan_for_tests, reset_latest_ble_state_for_tests,
    reset_phone_trust_for_tests, reset_phone_validation_for_tests, reset_relay_for_tests,
    reset_secure_channel_for_tests, restore_device_identity, revoke_car_identity,
    route_single_response, set_can_dev_write_unlocked, set_can_read_only, set_random_source,
    validate_phone_for_tests,
};
use embassy_time::Instant;
use prost::Message as _;
use proto::CommandAvailabilityState as State;
use proto::app_to_device::Payload;
use proto::device_to_app::Payload as Out;

const PLATFORM_ID: u32 = 0xDEAD_BEEF;
const CAR: &[u8] = b"KNAC381AAP5000001";
const OTHER_CAR: &[u8] = b"KNAC381AAP5000002";
const OWNER: &[u8] = b"ble:\x01\x02\x03\x04\x05\x06";
const SECOND: &[u8] = b"ble:\x0A\x0B\x0C\x0D\x0E\x0F";
const OWNER_STATIC: [u8; 32] = [0x41; 32];
const SECOND_STATIC: [u8; 32] = [0x42; 32];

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

fn public(secret: [u8; 32]) -> [u8; 32] {
    x25519_dalek::PublicKey::from(&x25519_dalek::StaticSecret::from(secret)).to_bytes()
}

fn ephemeral() -> [u8; 32] {
    let mut e = [0u8; 32];
    e[1..9].copy_from_slice(&next_id().to_le_bytes());
    e[31] = 0x66;
    e
}

fn enroll(phone: &[u8], client_static: [u8; 32]) {
    let msg = proto::AppToDevice {
        message_id: next_id(),
        platform_id: PLATFORM_ID,
        source_device_id: phone.to_vec(),
        payload: Some(Payload::SystemCommand(proto::SystemCommand {
            action: Some(proto::system_command::Action::EnrollClientKey(
                proto::EnrollClientKeyCommand {
                    public_key: public(client_static).to_vec(),
                    kind: proto::ClientKind::Phone as i32,
                    label: "test".into(),
                },
            )),
        })),
    };
    embassy_futures::block_on(handle_ble_message(msg));
    while BLE_TX_CHANNEL.try_receive().is_ok() {}
}

/// The car identified and read-write, both phones bonded and enrolled, only the owner
/// validated, a broker session up.
fn boot() -> RelayConnection {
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
    set_random_source(counting_random);
    assert!(restore_device_identity(&[]).is_some());
    core_interface::set_link_up(Transport::Ble, true);
    core_interface::reset_recent_commands_for_tests();
    embassy_futures::block_on(core_interface::reset_ble_controller_lease_for_tests());
    while core_interface::BASIC_CMD_CHANNEL.try_receive().is_ok() {}
    for phone in [OWNER, SECOND] {
        embassy_futures::block_on(add_paired_phone(phone));
    }
    confirm_car_identity();
    assert!(confirm_car_fingerprint(CAR));
    approve_can_read_write().unwrap();
    set_can_dev_write_unlocked(true).unwrap();
    assert!(!set_can_read_only(false));
    assert!(validate_phone_for_tests(OWNER));
    assert!(validate_phone_for_tests(SECOND));
    enroll(OWNER, OWNER_STATIC);
    enroll(SECOND, SECOND_STATIC);
    // Back in this car after another one: only the owner validates again.
    assert!(confirm_car_fingerprint(OTHER_CAR));
    approve_can_read_write().unwrap();
    assert!(confirm_car_fingerprint(CAR));
    approve_can_read_write().unwrap();
    assert!(!set_can_read_only(false));
    assert!(validate_phone_for_tests(OWNER));
    while BLE_TX_CHANNEL.try_receive().is_ok() {}
    relay_connect().expect("no identity")
}

fn device_id() -> String {
    device_identity().unwrap().key_id
}

fn client_key_id(client_static: [u8; 32]) -> String {
    device_key_id(&public(client_static))
}

fn device_topic(client: &str) -> String {
    format!("opencar/{}/d/{client}", device_id())
}

fn client_topic(client: &str) -> String {
    format!("opencar/{}/c/{client}", device_id())
}

fn prologue() -> Vec<u8> {
    let mut p = b"opencar/secure/1\0".to_vec();
    p.extend_from_slice(device_id().as_bytes());
    p
}

struct Client {
    relay: RelayConnection,
    key_id: String,
    session: InitiatorSession,
    session_id: [u8; 4],
    counter: u64,
}

fn init_frame(client_static: [u8; 32]) -> (Initiator, [u8; 4], Vec<u8>) {
    let device_key: [u8; 32] = device_identity().unwrap().public_key.try_into().unwrap();
    let (initiator, message1) =
        Initiator::start(&prologue(), client_static, ephemeral(), device_key).unwrap();
    let session_id = (next_id() as u32).to_be_bytes();
    let mut frame = vec![1];
    frame.extend_from_slice(&session_id);
    frame.extend_from_slice(&message1);
    (initiator, session_id, frame)
}

/// Handshakes on the client's own device topic.
fn connect(relay: RelayConnection, client_static: [u8; 32]) -> Client {
    let key_id = client_key_id(client_static);
    let (initiator, session_id, frame) = init_frame(client_static);
    let reply =
        embassy_futures::block_on(relay_receive_frame(relay, &device_topic(&key_id), &frame))
            .expect("no handshake reply");
    assert_eq!(reply.topic, client_topic(&key_id));
    assert_eq!(reply.frame[0], 2);
    Client {
        relay,
        session: initiator.finish(&reply.frame[5..]).unwrap(),
        key_id,
        session_id,
        counter: 0,
    }
}

impl Client {
    fn frame(&mut self, plaintext: &[u8]) -> Vec<u8> {
        let mut frame = vec![3];
        frame.extend_from_slice(&self.session_id);
        frame.extend_from_slice(&self.counter.to_be_bytes());
        frame.extend_from_slice(&self.session.encrypt(self.counter, plaintext));
        self.counter += 1;
        frame
    }

    fn send(&mut self, msg: &proto::AppToDevice) -> Option<core_interface::RelayFrame> {
        let frame = self.frame(&msg.encode_to_vec());
        embassy_futures::block_on(relay_receive_frame(
            self.relay,
            &device_topic(&self.key_id),
            &frame,
        ))
    }

    fn open(&self, frame: &[u8]) -> proto::DeviceToApp {
        assert_eq!(frame[0], 3);
        assert_eq!(frame[1..5], self.session_id);
        let counter = u64::from_be_bytes(frame[5..13].try_into().unwrap());
        let plaintext = self.session.decrypt(counter, &frame[13..]).unwrap();
        proto::DeviceToApp::decode(plaintext.as_slice()).unwrap()
    }
}

/// Everything the relay has ready at `at`, by topic.
fn publish_all(relay: RelayConnection, at: u64) -> Vec<core_interface::RelayFrame> {
    core::iter::from_fn(|| relay_try_next_frame(relay, at)).collect()
}

fn opened(client: &Client, frames: &[core_interface::RelayFrame]) -> Vec<proto::DeviceToApp> {
    frames
        .iter()
        .filter(|f| f.topic == client_topic(&client.key_id))
        .map(|f| client.open(&f.frame))
        .collect()
}

fn system_states(msgs: &[proto::DeviceToApp]) -> Vec<proto::SystemState> {
    msgs.iter()
        .filter_map(|m| match &m.payload {
            Some(Out::StateUpdate(u)) => u.system_state.clone(),
            _ => None,
        })
        .collect()
}

fn vehicle_states(msgs: &[proto::DeviceToApp]) -> Vec<proto::VehicleState> {
    msgs.iter()
        .filter_map(|m| match &m.payload {
            Some(Out::StateUpdate(u)) => u.vehicle_state.clone(),
            _ => None,
        })
        .collect()
}

fn report_available(at: u64) {
    report_command_availability_at(CommandKind::Basic, &[(1, Availability::Available)], at);
    report_command_availability_at(CommandKind::Advanced, &[(2, Availability::Available)], at);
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

fn basic_command(message_id: u64) -> proto::AppToDevice {
    proto::AppToDevice {
        message_id,
        platform_id: PLATFORM_ID,
        // Whatever the app puts here, the session's client ID replaces it.
        source_device_id: b"forged".to_vec(),
        payload: Some(Payload::BasicCommandBytes(vec![0x0A, 0x00])),
    }
}

// ── Topics ────────────────────────────────────────────────────────────────────

#[test]
fn the_device_connects_with_its_key_id_and_subscribes_to_every_client_topic() {
    let _relay = boot();
    let id = device_id();
    assert_eq!(relay_client_id().as_deref(), Some(id.as_str()));
    assert_eq!(relay_subscribe_filter(), Some(format!("opencar/{id}/d/+")));
    let owner = client_key_id(OWNER_STATIC);
    assert_eq!(
        relay_client_key_id_from_topic(&device_topic(&owner)),
        Some(owner.as_str())
    );
    // Another device's topic, a client topic, or a malformed key ID: not for the relay.
    assert_eq!(
        relay_client_key_id_from_topic(&format!("opencar/00000000000000000000/d/{owner}")),
        None
    );
    assert_eq!(relay_client_key_id_from_topic(&client_topic(&owner)), None);
    assert_eq!(relay_client_key_id_from_topic(&device_topic("abc")), None);
    assert_eq!(
        relay_client_key_id_from_topic(&device_topic(&owner.to_uppercase())),
        None
    );
}

#[test]
fn a_handshake_on_another_clients_topic_is_dropped() {
    let relay = boot();
    let (_, _, frame) = init_frame(OWNER_STATIC);
    let reply = embassy_futures::block_on(relay_receive_frame(
        relay,
        &device_topic(&client_key_id(SECOND_STATIC)),
        &frame,
    ));
    assert_eq!(reply, None, "the topic must name the handshake's key");
    assert_eq!(relay_session_count(), 0);
}

#[test]
fn nothing_is_published_without_a_session() {
    let relay = boot();
    report_available(now());
    publish_state(1, now());
    assert!(publish_all(relay, now()).is_empty());
}

// ── What a session is sent ────────────────────────────────────────────────────

#[test]
fn a_new_session_gets_the_system_state_then_the_basic_state_on_its_topic() {
    let relay = boot();
    let at = now();
    report_available(at);
    publish_state(1, at);
    let owner = connect(relay, OWNER_STATIC);
    let frames = publish_all(relay, at);
    assert!(
        frames
            .iter()
            .all(|f| f.topic == client_topic(&owner.key_id)),
        "{frames:?}"
    );
    let msgs = opened(&owner, &frames);
    let systems = system_states(&msgs);
    assert_eq!(systems.len(), 1);
    let availability = systems[0].command_availability.as_ref().unwrap();
    assert_eq!(availability.basic[&1], State::Available as i32);
    assert_eq!(
        availability.advanced[&2],
        State::Unavailable as i32,
        "the relay is the remote tier"
    );
    let vehicle = vehicle_states(&msgs);
    assert_eq!(vehicle.len(), 1);
    assert_eq!(vehicle[0].basic_state_bytes, vec![0x08, 0x01]);
    assert!(vehicle[0].advanced_state_bytes.is_empty());
}

#[test]
fn each_client_gets_its_own_frames_on_its_own_topic() {
    let relay = boot();
    let at = now();
    report_available(at);
    let owner = connect(relay, OWNER_STATIC);
    let second = connect(relay, SECOND_STATIC);
    let frames = publish_all(relay, at);
    let owner_systems = system_states(&opened(&owner, &frames));
    let second_systems = system_states(&opened(&second, &frames));
    assert_eq!(owner_systems.len(), 1);
    assert_eq!(second_systems.len(), 1);
    // The second phone isn't validated for this car.
    let second_basic = second_systems[0]
        .command_availability
        .as_ref()
        .unwrap()
        .basic[&1];
    assert_eq!(second_basic, State::Unavailable as i32);
}

#[test]
fn the_system_state_repeats_at_the_relay_rate() {
    let relay = boot();
    let at = now();
    report_available(at);
    let owner = connect(relay, OWNER_STATIC);
    assert_eq!(
        system_states(&opened(&owner, &publish_all(relay, at))).len(),
        1
    );
    let before = at + RELAY_SYSTEM_STATE_REPEAT_MS - 1;
    report_available(before);
    assert!(system_states(&opened(&owner, &publish_all(relay, before))).is_empty());
    let due = at + RELAY_SYSTEM_STATE_REPEAT_MS;
    report_available(due);
    assert_eq!(
        system_states(&opened(&owner, &publish_all(relay, due))).len(),
        1
    );
}

#[test]
fn an_active_session_gets_state_at_most_once_per_interval() {
    let relay = boot();
    let at = now();
    let mut owner = connect(relay, OWNER_STATIC);
    // A heartbeat keeps the session active.
    assert_eq!(
        owner.send(&proto::AppToDevice {
            message_id: next_id(),
            platform_id: PLATFORM_ID,
            source_device_id: Vec::new(),
            payload: Some(Payload::Heartbeat(true)),
        }),
        None
    );
    publish_state(1, at);
    assert_eq!(
        vehicle_states(&opened(&owner, &publish_all(relay, at))).len(),
        1
    );
    publish_state(2, at);
    publish_state(3, at);
    assert!(
        vehicle_states(&opened(&owner, &publish_all(relay, at))).is_empty(),
        "within the interval"
    );
    let later = at + RELAY_MIN_STATE_INTERVAL_MS;
    let vehicle = vehicle_states(&opened(&owner, &publish_all(relay, later)));
    assert_eq!(vehicle.len(), 1, "the newest one");
    assert_eq!(vehicle[0].basic_state_bytes, vec![0x08, 0x03]);
}

#[test]
fn an_idle_session_gets_state_at_the_idle_rate() {
    let relay = boot();
    let owner = connect(relay, OWNER_STATIC);
    // Nothing received from the client for longer than the activity window.
    let idle = now() + RELAY_ACTIVITY_WINDOW_MS + 1_000;
    publish_state(1, idle);
    assert_eq!(
        vehicle_states(&opened(&owner, &publish_all(relay, idle))).len(),
        1
    );
    publish_state(2, idle);
    let soon = idle + RELAY_MIN_STATE_INTERVAL_MS;
    assert!(vehicle_states(&opened(&owner, &publish_all(relay, soon))).is_empty());
    let due = idle + RELAY_IDLE_STATE_INTERVAL_MS;
    assert_eq!(
        vehicle_states(&opened(&owner, &publish_all(relay, due))).len(),
        1
    );
}

#[test]
fn a_new_handshake_moves_the_state_to_the_clients_new_session() {
    let relay = boot();
    let at = now();
    let _old = connect(relay, OWNER_STATIC);
    let _ = publish_all(relay, at);
    let new = connect(relay, OWNER_STATIC);
    assert_eq!(relay_session_count(), 1);
    publish_state(1, at);
    let frames = publish_all(relay, at);
    assert!(!frames.is_empty());
    // Every frame opens with the new session's keys.
    assert_eq!(vehicle_states(&opened(&new, &frames)).len(), 1);
}

// ── Commands ──────────────────────────────────────────────────────────────────

#[test]
fn a_validated_phones_basic_command_reaches_the_vehicle_and_is_answered_on_its_topic() {
    let relay = boot();
    let mut owner = connect(relay, OWNER_STATIC);
    let _ = publish_all(relay, now());
    let id = next_id();
    assert_eq!(owner.send(&basic_command(id)), None);
    let cmd = core_interface::BASIC_CMD_CHANNEL
        .try_receive()
        .expect("the command reaches the vehicle");
    assert_eq!(cmd.source_device_id, OWNER);
    assert!(cmd.authorization.is_some());
    embassy_futures::block_on(route_single_response(
        cmd.transport,
        proto::CommandResponse {
            message_id: id,
            success: true,
            status_code: proto::CommandStatusCode::Ok as i32,
            ..Default::default()
        },
        now(),
    ));
    let frames = publish_all(relay, now());
    let responses: Vec<_> = opened(&owner, &frames)
        .into_iter()
        .filter_map(|m| match m.payload {
            Some(Out::CommandResponse(r)) => Some(r),
            _ => None,
        })
        .collect();
    assert_eq!(responses.len(), 1);
    assert_eq!(responses[0].message_id, id);
}

#[test]
fn advanced_commands_are_refused_over_the_relay() {
    let relay = boot();
    let mut owner = connect(relay, OWNER_STATIC);
    let _ = publish_all(relay, now());
    let mut msg = basic_command(next_id());
    msg.payload = Some(Payload::AdvancedCommandBytes(vec![0x0A, 0x00]));
    owner.send(&msg);
    assert!(core_interface::ADVANCED_CMD_CHANNEL.try_receive().is_err());
    let response = opened(&owner, &publish_all(relay, now()))
        .into_iter()
        .find_map(|m| match m.payload {
            Some(Out::CommandResponse(r)) => Some(r),
            _ => None,
        })
        .expect("refused with an answer");
    assert_eq!(
        response.status_code,
        proto::CommandStatusCode::RejectedUnavailable as i32
    );
}

#[test]
fn plaintext_is_never_accepted_from_the_broker() {
    let relay = boot();
    let owner = client_key_id(OWNER_STATIC);
    let reply = embassy_futures::block_on(relay_receive_frame(
        relay,
        &device_topic(&owner),
        &basic_command(next_id()).encode_to_vec(),
    ));
    assert!(core_interface::BASIC_CMD_CHANNEL.try_receive().is_err());
    // At most an unknown session hint, never anything decrypted.
    if let Some(reply) = reply {
        assert_eq!(reply.frame[0], 5);
    }
}

// ── Broker sessions ───────────────────────────────────────────────────────────

#[test]
fn a_broker_reconnect_ends_the_sessions_and_the_client_is_told_on_its_topic() {
    let relay = boot();
    let mut owner = connect(relay, OWNER_STATIC);
    relay_disconnect(relay);
    assert_eq!(relay_session_count(), 0);
    let relay = relay_connect().unwrap();
    owner.relay = relay;
    let frame = owner.frame(&basic_command(next_id()).encode_to_vec());
    let reply = embassy_futures::block_on(relay_receive_frame(
        relay,
        &device_topic(&owner.key_id),
        &frame,
    ))
    .expect("an unknown session frame");
    assert_eq!(reply.topic, client_topic(&owner.key_id));
    assert_eq!(reply.frame, [&[5u8][..], &owner.session_id[..]].concat());
    assert!(core_interface::BASIC_CMD_CHANNEL.try_receive().is_err());
}

#[test]
fn a_stale_broker_session_is_ignored() {
    let old = boot();
    let _new = relay_connect().unwrap();
    let (_, _, frame) = init_frame(OWNER_STATIC);
    assert_eq!(
        embassy_futures::block_on(relay_receive_frame(
            old,
            &device_topic(&client_key_id(OWNER_STATIC)),
            &frame,
        )),
        None
    );
    assert_eq!(relay_try_next_frame(old, now()), None);
}
