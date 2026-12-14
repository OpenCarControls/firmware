//! The secure channel's device side (docs/architecture.md, "Secure channel"): handshakes
//! with enrolled clients only, frames, the replay window, sessions and their expiry, and
//! messages authorized like the same phone over BLE.

use core_interface::{
    ADVANCED_CMD_CHANNEL, BASIC_CMD_CHANNEL, BLE_TX_CHANNEL, ChannelLink, FrameOutcome, Initiator,
    InitiatorSession, MAX_SESSIONS, MAX_SESSIONS_PER_CLIENT, REPLAY_WINDOW, SECURE_TX_CHANNEL,
    SESSION_IDLE_TIMEOUT_MS, SYSTEM_COMMAND_CHANNEL, SessionHandle, Transport, add_paired_phone,
    approve_can_read_write, clear_paired_phones, close_link, confirm_car_fingerprint,
    confirm_car_identity, device_identity, handle_ble_message, handle_secure_message, init,
    on_frame, on_handshake_init_for_tests, proto, remove_paired_phone, reset_can_access_for_tests,
    reset_client_keys_for_tests, reset_device_identity_for_tests, reset_phone_trust_for_tests,
    reset_phone_validation_for_tests, reset_secure_channel_for_tests, restore_device_identity,
    revoke_car_identity, seal, secure_session_count, set_can_dev_write_unlocked, set_can_read_only,
    set_random_source, validate_phone_for_tests,
};
use prost::Message as _;
use proto::app_to_device::Payload;

const PLATFORM_ID: u32 = 0xDEAD_BEEF;
const CAR_A: &[u8] = b"KNAC381AAP5000001";
const CAR_B: &[u8] = b"KNAC381AAP5000002";
const OWNER: &[u8] = b"ble:\x01\x02\x03\x04\x05\x06";
const SECOND: &[u8] = b"ble:\x0A\x0B\x0C\x0D\x0E\x0F";
const OWNER_STATIC: [u8; 32] = [0x41; 32];
const SECOND_STATIC: [u8; 32] = [0x42; 32];
const LAN: ChannelLink = ChannelLink::relay(1);
const RELAY: ChannelLink = ChannelLink::relay(2);

fn counting_random(buf: &mut [u8]) {
    static NEXT: std::sync::atomic::AtomicU8 = std::sync::atomic::AtomicU8::new(1);
    for b in buf {
        *b = NEXT.fetch_add(7, std::sync::atomic::Ordering::Relaxed);
    }
}

fn public(secret: [u8; 32]) -> [u8; 32] {
    x25519_dalek::PublicKey::from(&x25519_dalek::StaticSecret::from(secret)).to_bytes()
}

fn next_id() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

fn ephemeral() -> [u8; 32] {
    let mut e = [0u8; 32];
    // Clamping clears the low bits of byte 0, so keep the counter out of it.
    e[1..9].copy_from_slice(&next_id().to_le_bytes());
    e[31] = 0x55;
    e
}

fn drain() {
    while BLE_TX_CHANNEL.try_receive().is_ok() {}
    while SECURE_TX_CHANNEL.try_receive().is_ok() {}
    while BASIC_CMD_CHANNEL.try_receive().is_ok() {}
    while ADVANCED_CMD_CHANNEL.try_receive().is_ok() {}
    while SYSTEM_COMMAND_CHANNEL.try_receive().is_ok() {}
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
    let resp = BLE_TX_CHANNEL.try_receive().unwrap();
    let Some(proto::device_to_app::Payload::CommandResponse(resp)) = resp.payload else {
        panic!("no response");
    };
    assert!(resp.success, "{}", resp.error_message);
}

/// Car A identified, approved and read-write, both phones bonded, the owner validated and
/// both enrolled.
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
    set_random_source(counting_random);
    assert!(restore_device_identity(&[]).is_some());
    core_interface::set_link_up(Transport::Ble, true);
    core_interface::reset_recent_commands_for_tests();
    embassy_futures::block_on(core_interface::reset_ble_controller_lease_for_tests());
    drain();
    for phone in [OWNER, SECOND] {
        embassy_futures::block_on(add_paired_phone(phone));
    }
    confirm_car_identity();
    assert!(confirm_car_fingerprint(CAR_A));
    approve_can_read_write().unwrap();
    set_can_dev_write_unlocked(true).unwrap();
    assert!(!set_can_read_only(false));
    assert!(validate_phone_for_tests(OWNER));
    assert!(validate_phone_for_tests(SECOND));
    enroll(OWNER, OWNER_STATIC);
    enroll(SECOND, SECOND_STATIC);
    // Approving another car ends every validation but keeps the keys. Back in car A, only
    // the owner validates again: the second phone has a key but no validation.
    assert!(confirm_car_fingerprint(CAR_B));
    approve_can_read_write().unwrap();
    assert!(confirm_car_fingerprint(CAR_A));
    approve_can_read_write().unwrap();
    assert!(!set_can_read_only(false));
    assert!(validate_phone_for_tests(OWNER));
    drain();
}

fn prologue() -> Vec<u8> {
    let mut p = b"opencar/secure/1\0".to_vec();
    p.extend_from_slice(device_identity().unwrap().key_id.as_bytes());
    p
}

struct Client {
    session: InitiatorSession,
    session_id: [u8; 4],
    link: ChannelLink,
    counter: u64,
}

fn init_frame(client_static: [u8; 32], session_id: [u8; 4]) -> (Initiator, Vec<u8>) {
    let device_key: [u8; 32] = device_identity().unwrap().public_key.try_into().unwrap();
    let (initiator, message1) =
        Initiator::start(&prologue(), client_static, ephemeral(), device_key).unwrap();
    let mut frame = vec![1];
    frame.extend_from_slice(&session_id);
    frame.extend_from_slice(&message1);
    (initiator, frame)
}

fn connect_at(client_static: [u8; 32], link: ChannelLink, now_ms: u64) -> Client {
    let session_id = (next_id() as u32).to_be_bytes();
    let (initiator, frame) = init_frame(client_static, session_id);
    let FrameOutcome::Reply(reply) = on_frame(link, &frame, now_ms) else {
        panic!("no handshake response");
    };
    assert_eq!(reply[0], 2);
    assert_eq!(reply[1..5], session_id);
    Client {
        session: initiator.finish(&reply[5..]).unwrap(),
        session_id,
        link,
        counter: 0,
    }
}

fn connect(client_static: [u8; 32], link: ChannelLink) -> Client {
    connect_at(client_static, link, 0)
}

impl Client {
    fn frame_at(&self, counter: u64, plaintext: &[u8]) -> Vec<u8> {
        let mut frame = vec![3];
        frame.extend_from_slice(&self.session_id);
        frame.extend_from_slice(&counter.to_be_bytes());
        frame.extend_from_slice(&self.session.encrypt(counter, plaintext));
        frame
    }

    fn frame(&mut self, msg: &proto::AppToDevice) -> Vec<u8> {
        let frame = self.frame_at(self.counter, &msg.encode_to_vec());
        self.counter += 1;
        frame
    }

    fn send_at(&mut self, msg: &proto::AppToDevice, now_ms: u64) -> FrameOutcome {
        let frame = self.frame(msg);
        on_frame(self.link, &frame, now_ms)
    }

    fn send(&mut self, msg: &proto::AppToDevice) -> FrameOutcome {
        self.send_at(msg, 1)
    }

    fn open(&self, frame: &[u8]) -> proto::DeviceToApp {
        assert_eq!(frame[0], 3);
        assert_eq!(frame[1..5], self.session_id);
        let counter = u64::from_be_bytes(frame[5..13].try_into().unwrap());
        let plaintext = self.session.decrypt(counter, &frame[13..]).unwrap();
        proto::DeviceToApp::decode(plaintext.as_slice()).unwrap()
    }
}

fn basic(source: &[u8]) -> proto::AppToDevice {
    proto::AppToDevice {
        message_id: next_id(),
        platform_id: PLATFORM_ID,
        source_device_id: source.to_vec(),
        payload: Some(Payload::BasicCommandBytes(vec![0x08, 0x01])),
    }
}

fn message(outcome: FrameOutcome) -> (SessionHandle, proto::AppToDevice) {
    match outcome {
        FrameOutcome::Message(session, msg) => (session, msg),
        other => panic!("expected a message, got {other:?}"),
    }
}

/// The response the dispatcher queued for the session, opened by the client.
fn secure_response(client: &Client) -> proto::CommandResponse {
    let (session, msg) = SECURE_TX_CHANNEL.try_receive().expect("no response queued");
    let (link, frame) = seal(session, &msg, 2).expect("session closed");
    assert_eq!(link, client.link);
    match client.open(&frame).payload {
        Some(proto::device_to_app::Payload::CommandResponse(r)) => r,
        other => panic!("not a response: {other:?}"),
    }
}

// ── Handshake ─────────────────────────────────────────────────────────────────

#[test]
fn the_device_handshake_matches_the_contract_vectors() {
    boot();
    let v: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../contracts/docs/secure-channel-vectors.json"
        ))
        .unwrap(),
    )
    .unwrap();
    let hex = |k: &str| -> Vec<u8> {
        let s = v[k].as_str().unwrap();
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    };
    let mut stored = vec![1];
    stored.extend(hex("device_static_private"));
    assert_eq!(restore_device_identity(&stored), None);
    assert_eq!(
        device_identity().unwrap().key_id,
        v["device_key_id"].as_str().unwrap()
    );
    let client_static: [u8; 32] = hex("client_static_private").try_into().unwrap();
    enroll(OWNER, client_static);
    let outcome = on_handshake_init_for_tests(
        LAN,
        &hex("handshake_init_frame"),
        0,
        hex("device_ephemeral_private").try_into().unwrap(),
    );
    assert_eq!(
        outcome,
        FrameOutcome::Reply(hex("handshake_response_frame"))
    );
    // A transport frame of the vectors decrypts (it isn't an AppToDevice, so it is dropped
    // after decryption), and the unknown session frame matches.
    let frame = hex("unknown_session_frame");
    let mut transport = vec![3];
    transport.extend_from_slice(&frame[1..5]);
    transport.extend_from_slice(&[0; 8]);
    transport.extend_from_slice(&[0; 16]);
    assert_eq!(on_frame(RELAY, &transport, 0), FrameOutcome::Reply(frame));
}

#[test]
fn an_unknown_client_key_gets_no_answer() {
    boot();
    let (_, frame) = init_frame([0x77; 32], [1, 2, 3, 4]);
    assert_eq!(on_frame(LAN, &frame, 0), FrameOutcome::Drop);
    assert_eq!(secure_session_count(), 0);
}

#[test]
fn a_replayed_handshake_init_is_refused() {
    boot();
    let (_, frame) = init_frame(OWNER_STATIC, [1, 2, 3, 4]);
    assert!(matches!(on_frame(LAN, &frame, 0), FrameOutcome::Reply(_)));
    assert_eq!(on_frame(LAN, &frame, 0), FrameOutcome::Drop);
    assert_eq!(on_frame(RELAY, &frame, 0), FrameOutcome::Drop);
    assert_eq!(secure_session_count(), 1);
}

#[test]
fn malformed_frames_are_dropped() {
    boot();
    let mut client = connect(OWNER_STATIC, LAN);
    for frame in [vec![], vec![3, 0, 0], vec![9; 40], vec![2; 53], vec![4; 40]] {
        assert_eq!(on_frame(LAN, &frame, 1), FrameOutcome::Drop, "{frame:?}");
    }
    let mut tampered = client.frame(&basic(OWNER));
    *tampered.last_mut().unwrap() ^= 1;
    assert_eq!(on_frame(LAN, &tampered, 1), FrameOutcome::Drop);
}

// ── Messages and authorization ────────────────────────────────────────────────

#[test]
fn a_validated_phone_command_reaches_the_vehicle_stamped_and_authorized() {
    boot();
    let mut client = connect(OWNER_STATIC, LAN);
    // Whatever the client claims, the session's client is the source.
    let msg = basic(SECOND);
    let (session, stamped) = message(client.send(&msg));
    assert_eq!(stamped.source_device_id, OWNER);
    embassy_futures::block_on(handle_secure_message(session, stamped));
    let cmd = BASIC_CMD_CHANNEL
        .try_receive()
        .expect("command not dispatched");
    assert_eq!(cmd.source_device_id, OWNER);
    assert_eq!(cmd.message_id, msg.message_id);
    assert_eq!(cmd.transport, Transport::Secure(session));
    assert!(cmd.authorization.is_some());
}

#[test]
fn advanced_commands_are_refused_through_a_session() {
    boot();
    let mut client = connect(OWNER_STATIC, RELAY);
    let mut msg = basic(OWNER);
    msg.payload = Some(Payload::AdvancedCommandBytes(vec![0x08, 0x02]));
    let (session, stamped) = message(client.send(&msg));
    embassy_futures::block_on(handle_secure_message(session, stamped));
    assert!(
        ADVANCED_CMD_CHANNEL.try_receive().is_err(),
        "advanced commands need Bluetooth"
    );
    let resp = secure_response(&client);
    assert_eq!(resp.message_id, msg.message_id);
    assert_eq!(
        resp.status_code,
        proto::CommandStatusCode::RejectedUnavailable as i32
    );
}

#[test]
fn a_phone_that_is_not_validated_is_refused_through_the_session() {
    boot();
    assert!(!core_interface::is_phone_validated(SECOND));
    let mut client = connect(SECOND_STATIC, LAN);
    let (session, stamped) = message(client.send(&basic(SECOND)));
    embassy_futures::block_on(handle_secure_message(session, stamped));
    assert!(BASIC_CMD_CHANNEL.try_receive().is_err());
    let resp = secure_response(&client);
    assert_eq!(
        resp.status_code,
        proto::CommandStatusCode::RejectedNotValidated as i32
    );
}

#[test]
fn a_read_only_device_refuses_with_the_reason() {
    boot();
    set_can_dev_write_unlocked(false).unwrap();
    let mut client = connect(OWNER_STATIC, LAN);
    let (session, stamped) = message(client.send(&basic(OWNER)));
    embassy_futures::block_on(handle_secure_message(session, stamped));
    assert!(BASIC_CMD_CHANNEL.try_receive().is_err());
    let resp = secure_response(&client);
    assert_eq!(
        resp.status_code,
        proto::CommandStatusCode::RejectedUnavailable as i32
    );
}

#[test]
fn system_commands_are_dropped() {
    boot();
    let mut client = connect(OWNER_STATIC, LAN);
    for action in [
        proto::system_command::Action::RestartCommand(Default::default()),
        proto::system_command::Action::ClearPairedPhones(Default::default()),
        proto::system_command::Action::SetCanReadWriteApproval(
            proto::SetCanReadWriteApprovalCommand { approved: false },
        ),
        proto::system_command::Action::EnrollClientKey(Default::default()),
    ] {
        let mut msg = basic(OWNER);
        msg.payload = Some(Payload::SystemCommand(proto::SystemCommand {
            action: Some(action),
        }));
        let (session, stamped) = message(client.send(&msg));
        embassy_futures::block_on(handle_secure_message(session, stamped));
    }
    assert!(SYSTEM_COMMAND_CHANNEL.try_receive().is_err());
    assert!(SECURE_TX_CHANNEL.try_receive().is_err());
    assert_eq!(
        embassy_futures::block_on(core_interface::paired_phone_count()),
        2
    );
    assert!(!core_interface::is_can_read_only());
}

#[test]
fn a_command_resent_on_ble_after_the_channel_is_a_duplicate() {
    boot();
    let mut client = connect(OWNER_STATIC, LAN);
    let msg = basic(OWNER);
    let (session, stamped) = message(client.send(&msg));
    embassy_futures::block_on(handle_secure_message(session, stamped));
    assert!(BASIC_CMD_CHANNEL.try_receive().is_ok());
    embassy_futures::block_on(handle_ble_message(msg));
    assert!(BASIC_CMD_CHANNEL.try_receive().is_err());
    assert!(BLE_TX_CHANNEL.try_receive().is_err());
}

#[test]
fn responses_are_sealed_for_the_session_only() {
    boot();
    let mut client = connect(OWNER_STATIC, LAN);
    let (session, _) = message(client.send(&basic(OWNER)));
    let msg = proto::DeviceToApp {
        timestamp_ms: 7,
        wall_clock_ms: None,
        platform_id: PLATFORM_ID,
        payload: None,
    };
    let (link, first) = seal(session, &msg, 2).unwrap();
    assert_eq!(link, LAN);
    let (_, second) = seal(session, &msg, 2).unwrap();
    // Each frame has its own counter.
    assert_eq!(first[5..13], 0u64.to_be_bytes());
    assert_eq!(second[5..13], 1u64.to_be_bytes());
    assert_eq!(client.open(&first), msg);
    assert_eq!(client.open(&second), msg);
    // Another client's session can't read it.
    let other = connect(SECOND_STATIC, RELAY);
    let counter = u64::from_be_bytes(first[5..13].try_into().unwrap());
    assert!(other.session.decrypt(counter, &first[13..]).is_err());
    // Too large for one frame.
    let huge = proto::DeviceToApp {
        timestamp_ms: 0,
        wall_clock_ms: None,
        platform_id: PLATFORM_ID,
        payload: Some(proto::device_to_app::Payload::CommandResponse(
            proto::CommandResponse {
                error_message: "x".repeat(core_interface::MAX_PLAINTEXT_BYTES),
                ..Default::default()
            },
        )),
    };
    assert_eq!(seal(session, &huge, 2), None);
}

// ── Replay window ─────────────────────────────────────────────────────────────

#[test]
fn duplicated_and_old_frames_are_dropped() {
    boot();
    let client = connect(OWNER_STATIC, LAN);
    let msg = |id| proto::AppToDevice {
        message_id: id,
        platform_id: PLATFORM_ID,
        source_device_id: vec![],
        payload: Some(Payload::Heartbeat(Default::default())),
    };
    let frame5 = client.frame_at(5, &msg(5).encode_to_vec());
    assert!(matches!(
        on_frame(LAN, &frame5, 1),
        FrameOutcome::Message(..)
    ));
    assert_eq!(on_frame(LAN, &frame5, 1), FrameOutcome::Drop, "duplicate");
    // Out of order within the window: accepted once.
    let frame2 = client.frame_at(2, &msg(2).encode_to_vec());
    assert!(matches!(
        on_frame(LAN, &frame2, 1),
        FrameOutcome::Message(..)
    ));
    assert_eq!(on_frame(LAN, &frame2, 1), FrameOutcome::Drop);
    // Far ahead, then one that falls outside the window behind it.
    let far = 5 + REPLAY_WINDOW + 10;
    let frame_far = client.frame_at(far, &msg(far).encode_to_vec());
    assert!(matches!(
        on_frame(LAN, &frame_far, 1),
        FrameOutcome::Message(..)
    ));
    let frame6 = client.frame_at(6, &msg(6).encode_to_vec());
    assert_eq!(
        on_frame(LAN, &frame6, 1),
        FrameOutcome::Drop,
        "outside the window"
    );
    let inside = far - REPLAY_WINDOW + 1;
    let frame_inside = client.frame_at(inside, &msg(inside).encode_to_vec());
    assert!(matches!(
        on_frame(LAN, &frame_inside, 1),
        FrameOutcome::Message(..)
    ));
}

#[test]
fn an_empty_plaintext_is_a_keepalive() {
    boot();
    let client = connect(OWNER_STATIC, LAN);
    let keepalive = client.frame_at(0, &[]);
    assert_eq!(
        on_frame(LAN, &keepalive, SESSION_IDLE_TIMEOUT_MS - 1),
        FrameOutcome::Drop
    );
    // It kept the session alive past the first idle timeout.
    let late = client.frame_at(1, &basic(OWNER).encode_to_vec());
    assert!(matches!(
        on_frame(LAN, &late, 2 * SESSION_IDLE_TIMEOUT_MS - 2),
        FrameOutcome::Message(..)
    ));
}

// ── Sessions ──────────────────────────────────────────────────────────────────

fn unknown_session(client: &Client) -> FrameOutcome {
    let mut frame = vec![5];
    frame.extend_from_slice(&client.session_id);
    FrameOutcome::Reply(frame)
}

#[test]
fn a_frame_for_an_unknown_session_is_answered_with_unknown_session() {
    boot();
    let mut client = connect(OWNER_STATIC, LAN);
    // The session belongs to its link.
    let frame = client.frame(&basic(OWNER));
    assert_eq!(on_frame(RELAY, &frame, 1), unknown_session(&client));
    // The device restarted.
    reset_secure_channel_for_tests();
    assert_eq!(client.send(&basic(OWNER)), unknown_session(&client));
}

#[test]
fn an_idle_session_expires() {
    boot();
    let mut client = connect(OWNER_STATIC, LAN);
    assert!(matches!(
        client.send_at(&basic(OWNER), SESSION_IDLE_TIMEOUT_MS - 1),
        FrameOutcome::Message(..)
    ));
    assert_eq!(
        client.send_at(&basic(OWNER), 2 * SESSION_IDLE_TIMEOUT_MS),
        unknown_session(&client)
    );
}

#[test]
fn a_session_ends_after_its_lifetime() {
    boot();
    let mut client = connect(OWNER_STATIC, LAN);
    let mut now = 0;
    while now + SESSION_IDLE_TIMEOUT_MS / 2 < core_interface::MAX_SESSION_MS {
        now += SESSION_IDLE_TIMEOUT_MS / 2;
        assert!(matches!(
            client.send_at(&basic(OWNER), now),
            FrameOutcome::Message(..)
        ));
    }
    assert_eq!(
        client.send_at(&basic(OWNER), core_interface::MAX_SESSION_MS),
        unknown_session(&client)
    );
}

#[test]
fn removing_the_key_ends_the_session() {
    boot();
    let mut client = connect(OWNER_STATIC, LAN);
    let (session, _) = message(client.send(&basic(OWNER)));
    assert!(core_interface::is_session_open(session));
    embassy_futures::block_on(remove_paired_phone(OWNER));
    assert!(!core_interface::is_session_open(session));
    assert_eq!(client.send(&basic(OWNER)), unknown_session(&client));
    assert_eq!(seal(session, &Default::default(), 1), None);
    // And it can't handshake again.
    let (_, frame) = init_frame(OWNER_STATIC, [9, 9, 9, 9]);
    assert_eq!(on_frame(LAN, &frame, 1), FrameOutcome::Drop);
}

#[test]
fn closing_the_link_ends_its_sessions() {
    boot();
    let mut lan = connect(OWNER_STATIC, LAN);
    let mut relay = connect(OWNER_STATIC, RELAY);
    close_link(LAN);
    assert_eq!(lan.send(&basic(OWNER)), unknown_session(&lan));
    assert!(matches!(
        relay.send(&basic(OWNER)),
        FrameOutcome::Message(..)
    ));
}

#[test]
fn a_client_at_its_limit_replaces_its_idlest_session() {
    boot();
    let mut first = connect_at(OWNER_STATIC, LAN, 0);
    let mut second = connect_at(OWNER_STATIC, RELAY, 10);
    let other = connect_at(SECOND_STATIC, LAN, 20);
    assert_eq!(MAX_SESSIONS_PER_CLIENT, 2);
    let mut third = connect_at(OWNER_STATIC, ChannelLink::relay(3), 30);
    assert_eq!(first.send_at(&basic(OWNER), 31), unknown_session(&first));
    assert!(matches!(
        second.send_at(&basic(OWNER), 31),
        FrameOutcome::Message(..)
    ));
    assert!(matches!(
        third.send_at(&basic(OWNER), 31),
        FrameOutcome::Message(..)
    ));
    assert_eq!(secure_session_count(), 3);
    let _ = other;
}

#[test]
fn a_full_table_replaces_the_idlest_session() {
    boot();
    assert_eq!(MAX_SESSIONS, 4);
    let mut clients = vec![
        connect_at(OWNER_STATIC, ChannelLink::relay(10), 0),
        connect_at(SECOND_STATIC, ChannelLink::relay(11), 1),
        connect_at(OWNER_STATIC, ChannelLink::relay(12), 2),
        connect_at(SECOND_STATIC, ChannelLink::relay(13), 3),
    ];
    // The first one is the idlest unless used: use it.
    assert!(matches!(
        clients[0].send_at(&basic(OWNER), 4),
        FrameOutcome::Message(..)
    ));
    // The owner is at its limit: its idlest (connection 12) is replaced.
    let _new = connect_at(OWNER_STATIC, ChannelLink::relay(14), 5);
    assert_eq!(
        clients[2].send_at(&basic(OWNER), 6),
        unknown_session(&clients[2])
    );
    assert!(matches!(
        clients[0].send_at(&basic(OWNER), 6),
        FrameOutcome::Message(..)
    ));
    assert!(matches!(
        clients[1].send_at(&basic(SECOND), 6),
        FrameOutcome::Message(..)
    ));
    assert_eq!(secure_session_count(), 4);
}

#[test]
fn the_same_session_id_on_a_link_is_replaced() {
    boot();
    let a = connect(OWNER_STATIC, LAN);
    let (initiator, frame) = init_frame(OWNER_STATIC, a.session_id);
    let FrameOutcome::Reply(reply) = on_frame(LAN, &frame, 1) else {
        panic!()
    };
    let mut b = Client {
        session: initiator.finish(&reply[5..]).unwrap(),
        session_id: a.session_id,
        link: LAN,
        counter: 0,
    };
    assert_eq!(secure_session_count(), 1);
    assert!(matches!(b.send(&basic(OWNER)), FrameOutcome::Message(..)));
    let old = a.frame_at(0, &basic(OWNER).encode_to_vec());
    assert_eq!(
        on_frame(LAN, &old, 1),
        FrameOutcome::Drop,
        "the old keys no longer work"
    );
}

#[test]
fn a_session_and_a_handshake_fit_the_esp_heap() {
    // A session's table entry; its client ID adds ~10 bytes on the heap. Printed for the
    // heap budget (docs/architecture.md).
    println!("session: {} bytes", core_interface::SESSION_BYTES);
    assert!(core_interface::SESSION_BYTES <= 512);
}
