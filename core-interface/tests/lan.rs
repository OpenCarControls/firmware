//! LAN direct (docs/lan.md): connection slots, what a LAN session is sent, the UDP
//! discovery reply and the handshake rate limit.

use core_interface::{
    Availability, BLE_TX_CHANNEL, ChannelLink, CommandKind, FrameOutcome, Initiator,
    InitiatorSession, LAN_MAX_CLIENTS, LAN_MAX_REPLIES_PER_SECOND, LAN_MDNS_SERVICE,
    LAN_PROBE_BYTES, LAN_REPLY_BYTES, LanConnection, MAX_HANDSHAKE_INITS_PER_SECOND, Rejection,
    Transport, VehicleStatePayload, add_paired_phone, approve_can_read_write,
    can_access_state_update, clear_paired_phones, confirm_car_fingerprint, confirm_car_identity,
    device_identity, handle_ble_message, init, lan_accept, lan_close, lan_discovery_reply,
    lan_frame_length_ok, lan_mdns_announcement, lan_mdns_instance_name, lan_mdns_response,
    lan_mdns_txt, lan_receive_frame, lan_should_close, lan_try_next_frame, newest_session,
    on_frame, proto, publish_single_state, report_command_availability_at,
    reset_can_access_for_tests, reset_client_keys_for_tests, reset_command_availability_for_tests,
    reset_device_identity_for_tests, reset_lan_for_tests, reset_latest_ble_state_for_tests,
    reset_phone_trust_for_tests, reset_phone_validation_for_tests, reset_secure_channel_for_tests,
    restore_device_identity, revoke_car_identity, route_single_response,
    set_can_dev_write_unlocked, set_can_read_only, set_lan_address, set_random_source,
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
    e[31] = 0x55;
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
/// validated, no LAN connection.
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
    // Enrolling needs a validated phone. Approving another car ends every validation but
    // keeps the keys; back in this car only the owner validates again.
    assert!(validate_phone_for_tests(OWNER));
    assert!(validate_phone_for_tests(SECOND));
    enroll(OWNER, OWNER_STATIC);
    enroll(SECOND, SECOND_STATIC);
    assert!(confirm_car_fingerprint(OTHER_CAR));
    approve_can_read_write().unwrap();
    assert!(confirm_car_fingerprint(CAR));
    approve_can_read_write().unwrap();
    assert!(!set_can_read_only(false));
    assert!(validate_phone_for_tests(OWNER));
    while BLE_TX_CHANNEL.try_receive().is_ok() {}
}

struct Client {
    conn: LanConnection,
    session: InitiatorSession,
    session_id: [u8; 4],
    counter: u64,
}

fn prologue() -> Vec<u8> {
    let mut p = b"opencar/secure/1\0".to_vec();
    p.extend_from_slice(device_identity().unwrap().key_id.as_bytes());
    p
}

/// Opens a LAN connection and handshakes on it.
fn connect(client_static: [u8; 32]) -> Client {
    let conn = lan_accept(now()).expect("no LAN slot");
    handshake(conn, client_static)
}

fn handshake(conn: LanConnection, client_static: [u8; 32]) -> Client {
    let device_key: [u8; 32] = device_identity().unwrap().public_key.try_into().unwrap();
    let (initiator, message1) =
        Initiator::start(&prologue(), client_static, ephemeral(), device_key).unwrap();
    let session_id = (next_id() as u32).to_be_bytes();
    let mut frame = vec![1];
    frame.extend_from_slice(&session_id);
    frame.extend_from_slice(&message1);
    let reply =
        embassy_futures::block_on(lan_receive_frame(conn, &frame)).expect("no handshake reply");
    assert_eq!(reply[0], 2);
    Client {
        conn,
        session: initiator.finish(&reply[5..]).unwrap(),
        session_id,
        counter: 0,
    }
}

impl Client {
    fn send(&mut self, msg: &proto::AppToDevice) -> Option<Vec<u8>> {
        let mut frame = vec![3];
        frame.extend_from_slice(&self.session_id);
        frame.extend_from_slice(&self.counter.to_be_bytes());
        frame.extend_from_slice(&self.session.encrypt(self.counter, &msg.encode_to_vec()));
        self.counter += 1;
        embassy_futures::block_on(lan_receive_frame(self.conn, &frame))
    }

    fn open(&self, frame: &[u8]) -> proto::DeviceToApp {
        assert_eq!(frame[0], 3);
        assert_eq!(frame[1..5], self.session_id);
        let counter = u64::from_be_bytes(frame[5..13].try_into().unwrap());
        let plaintext = self.session.decrypt(counter, &frame[13..]).unwrap();
        proto::DeviceToApp::decode(plaintext.as_slice()).unwrap()
    }

    /// Everything the device has ready for this connection, opened.
    fn receive_all(&self) -> Vec<proto::DeviceToApp> {
        let mut out = Vec::new();
        while let Some(frame) = lan_try_next_frame(self.conn, now()) {
            out.push(self.open(&frame));
        }
        out
    }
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

fn report_available() {
    report_command_availability_at(CommandKind::Basic, &[(1, Availability::Available)], now());
    report_command_availability_at(
        CommandKind::Advanced,
        &[(2, Availability::Available)],
        now(),
    );
}

fn publish_state() {
    embassy_futures::block_on(publish_single_state(
        VehicleStatePayload {
            basic: vec![0x08, 0x01],
            advanced: vec![0x10, 0x02],
            car_data_at_ms: None,
        },
        now(),
    ));
}

// ── Connection slots ──────────────────────────────────────────────────────────

#[test]
#[cfg(not(feature = "lan-one-client"))]
fn a_full_lan_refuses_new_connections_but_replaces_one_without_a_session() {
    boot();
    let owner = connect(OWNER_STATIC);
    let idle = lan_accept(now()).unwrap();
    assert_eq!(LAN_MAX_CLIENTS, 2, "the test assumes two slots");
    assert_eq!(core_interface::LAN_CLIENTS, LAN_MAX_CLIENTS);
    // The idle connection has no session: a new one takes its slot.
    let newer = lan_accept(now()).expect("slot of the connection without a session");
    assert_eq!(newer.slot, idle.slot);
    assert!(
        lan_should_close(idle, now()),
        "the replaced connection is closed"
    );
    assert!(!lan_should_close(owner.conn, now()));
    // Both connections have sessions: the next one is refused.
    let _second = handshake(newer, SECOND_STATIC);
    assert_eq!(lan_accept(now()), None);
    // Once a connection closes, its slot is free again.
    lan_close(owner.conn);
    assert!(newest_session(owner.conn.link(), now()).is_none());
    assert!(lan_accept(now()).is_some());
}

/// The ESP32-C3 serves one connection (`lan-one-client`): a second phone is refused
/// while the first has a session, and takes the slot of one that has none.
#[test]
#[cfg(feature = "lan-one-client")]
fn one_client_lan_refuses_a_second_phone_but_replaces_one_without_a_session() {
    boot();
    assert_eq!(core_interface::LAN_CLIENTS, 1);
    let idle = lan_accept(now()).unwrap();
    let owner_conn = lan_accept(now()).expect("slot of the connection without a session");
    assert_eq!(owner_conn.slot, idle.slot);
    assert!(lan_should_close(idle, now()));
    let owner = handshake(owner_conn, OWNER_STATIC);
    assert_eq!(lan_accept(now()), None);
    lan_close(owner.conn);
    assert!(lan_accept(now()).is_some());
}

#[test]
fn a_connection_without_a_handshake_is_closed_after_the_handshake_timeout() {
    boot();
    let opened = now();
    let conn = lan_accept(opened).unwrap();
    assert!(!lan_should_close(conn, opened + 1));
    assert!(lan_should_close(
        conn,
        opened + core_interface::HANDSHAKE_TIMEOUT_MS
    ));
}

#[test]
fn frame_lengths_outside_one_frame_close_the_connection() {
    assert!(!lan_frame_length_ok(0));
    assert!(lan_frame_length_ok(1));
    assert!(lan_frame_length_ok(core_interface::MAX_FRAME_BYTES));
    assert!(!lan_frame_length_ok(core_interface::MAX_FRAME_BYTES + 1));
}

#[test]
fn frames_from_a_link_that_is_not_lan_never_reach_a_lan_connection() {
    boot();
    let owner = connect(OWNER_STATIC);
    assert!(newest_session(ChannelLink::relay(owner.conn.slot as u32), now()).is_none());
}

// ── What a session is sent ────────────────────────────────────────────────────

#[test]
fn a_new_session_gets_the_system_state_then_the_basic_vehicle_state() {
    boot();
    report_available();
    set_lan_address(Some("192.168.1.20:4734"));
    publish_state();
    let owner = connect(OWNER_STATIC);
    let msgs = owner.receive_all();
    let systems = system_states(&msgs);
    assert_eq!(systems.len(), 1, "{msgs:?}");
    assert_eq!(systems[0].lan_address.as_deref(), Some("192.168.1.20:4734"));
    let availability = systems[0].command_availability.as_ref().unwrap();
    assert_eq!(availability.basic[&1], State::Available as i32);
    assert_eq!(
        availability.advanced[&2],
        State::Unavailable as i32,
        "advanced commands need Bluetooth"
    );
    let vehicle = vehicle_states(&msgs);
    assert_eq!(vehicle.len(), 1);
    assert_eq!(vehicle[0].basic_state_bytes, vec![0x08, 0x01]);
    assert!(
        vehicle[0].advanced_state_bytes.is_empty(),
        "the LAN is the remote tier: basic state only"
    );
    // Nothing more until something changes.
    assert!(owner.receive_all().is_empty());
    publish_state();
    assert_eq!(vehicle_states(&owner.receive_all()).len(), 1);
}

#[test]
fn a_session_gets_the_reasons_of_the_basic_commands_only_for_a_validated_phone() {
    boot();
    let driving = Rejection::Unmet("command rejected: the car is driving");
    let entries = [(1, Availability::Unavailable(driving))];
    report_command_availability_at(CommandKind::Basic, &entries, now());
    report_command_availability_at(CommandKind::Advanced, &entries, now());

    let owner = connect(OWNER_STATIC);
    let systems = system_states(&owner.receive_all());
    // A single-client build has one slot.
    lan_close(owner.conn);
    let availability = systems[0].command_availability.as_ref().unwrap();
    assert_eq!(
        availability.basic_unavailable_reasons[&1],
        "The car is driving."
    );
    assert!(availability.advanced_unavailable_reasons.is_empty());

    let second = system_states(&connect(SECOND_STATIC).receive_all());
    let availability = second[0].command_availability.as_ref().unwrap();
    assert!(availability.basic_unavailable_reasons.is_empty());
}

#[test]
fn a_phone_that_is_not_validated_is_told_every_command_is_unavailable() {
    boot();
    report_available();
    let second = connect(SECOND_STATIC);
    let systems = system_states(&second.receive_all());
    let availability = systems[0].command_availability.as_ref().unwrap();
    assert_eq!(availability.basic[&1], State::Unavailable as i32);
    assert_eq!(availability.advanced[&2], State::Unavailable as i32);
}

#[test]
fn an_address_change_reaches_open_sessions_and_ble() {
    boot();
    let owner = connect(OWNER_STATIC);
    let _ = owner.receive_all();
    set_lan_address(Some("10.0.0.5:4734"));
    let systems = system_states(&owner.receive_all());
    assert_eq!(systems.len(), 1);
    assert_eq!(systems[0].lan_address.as_deref(), Some("10.0.0.5:4734"));
    let Some(Out::StateUpdate(update)) = can_access_state_update(0).payload else {
        panic!("no state update");
    };
    assert_eq!(
        update.system_state.unwrap().lan_address.as_deref(),
        Some("10.0.0.5:4734")
    );
}

#[test]
fn a_command_over_the_lan_is_dispatched_and_answered_on_its_connection() {
    boot();
    let mut owner = connect(OWNER_STATIC);
    let _ = owner.receive_all();
    let message_id = next_id();
    let reply = owner.send(&proto::AppToDevice {
        message_id,
        platform_id: PLATFORM_ID,
        source_device_id: b"forged".to_vec(),
        payload: Some(Payload::BasicCommandBytes(vec![0x08, 0x01])),
    });
    assert_eq!(reply, None);
    let cmd = core_interface::BASIC_CMD_CHANNEL.try_receive().unwrap();
    assert_eq!(
        cmd.source_device_id, OWNER,
        "stamped with the session's phone"
    );
    assert!(cmd.authorization.is_some());
    embassy_futures::block_on(route_single_response(
        cmd.transport,
        proto::CommandResponse {
            message_id,
            success: true,
            ..Default::default()
        },
        now(),
    ));
    let msgs = owner.receive_all();
    assert!(
        msgs.iter().any(|m| matches!(
            &m.payload,
            Some(Out::CommandResponse(r)) if r.message_id == message_id && r.success
        )),
        "{msgs:?}"
    );
}

#[test]
fn an_advanced_command_over_the_lan_is_refused() {
    boot();
    report_available();
    let mut owner = connect(OWNER_STATIC);
    let _ = owner.receive_all();
    let message_id = next_id();
    let reply = owner.send(&proto::AppToDevice {
        message_id,
        platform_id: PLATFORM_ID,
        source_device_id: OWNER.to_vec(),
        payload: Some(Payload::AdvancedCommandBytes(vec![0x08, 0x02])),
    });
    assert_eq!(reply, None);
    assert!(core_interface::ADVANCED_CMD_CHANNEL.try_receive().is_err());
    let msgs = owner.receive_all();
    assert!(
        msgs.iter().any(|m| matches!(
            &m.payload,
            Some(Out::CommandResponse(r)) if r.message_id == message_id
                && !r.success
                && r.status_code == proto::CommandStatusCode::RejectedUnavailable as i32
        )),
        "{msgs:?}"
    );
}

#[test]
fn a_closed_connection_drops_what_was_queued_for_it() {
    boot();
    let mut owner = connect(OWNER_STATIC);
    let _ = owner.receive_all();
    owner.send(&proto::AppToDevice {
        message_id: next_id(),
        platform_id: PLATFORM_ID,
        source_device_id: vec![],
        payload: Some(Payload::BasicCommandBytes(vec![0x08, 0x01])),
    });
    let cmd = core_interface::BASIC_CMD_CHANNEL.try_receive().unwrap();
    lan_close(owner.conn);
    embassy_futures::block_on(route_single_response(
        cmd.transport,
        proto::CommandResponse::default(),
        now(),
    ));
    assert_eq!(lan_try_next_frame(owner.conn, now()), None);
}

// ── Discovery ─────────────────────────────────────────────────────────────────

fn key_id_bytes() -> Vec<u8> {
    let key_id = device_identity().unwrap().key_id;
    (0..key_id.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&key_id[i..i + 2], 16).unwrap())
        .collect()
}

fn probe(key_id: &[u8]) -> Vec<u8> {
    let mut p = b"OCDQ\x01".to_vec();
    p.extend_from_slice(key_id);
    p
}

#[test]
fn the_device_answers_probes_for_itself_or_any_device() {
    boot();
    let key_id = key_id_bytes();
    let reply = lan_discovery_reply(&probe(&key_id), 4734, 0).unwrap();
    assert_eq!(reply.len(), LAN_REPLY_BYTES);
    assert_eq!(&reply[..5], b"OCDR\x01");
    assert_eq!(&reply[5..15], key_id.as_slice());
    assert_eq!(&reply[15..], &4734u16.to_be_bytes());
    assert_eq!(
        lan_discovery_reply(&probe(&[0; 10]), 4734, 0).map(|r| r[5..15].to_vec()),
        Some(key_id)
    );
}

#[test]
fn the_device_ignores_malformed_probes_and_probes_for_another_device() {
    boot();
    assert_eq!(lan_discovery_reply(&probe(&[7; 10]), 4734, 0), None);
    let good = probe(&[0; 10]);
    assert_eq!(good.len(), LAN_PROBE_BYTES);
    assert_eq!(lan_discovery_reply(&good[..14], 4734, 0), None);
    let mut long = good.clone();
    long.push(0);
    assert_eq!(lan_discovery_reply(&long, 4734, 0), None);
    let mut magic = good.clone();
    magic[3] = b'R';
    assert_eq!(lan_discovery_reply(&magic, 4734, 0), None);
    let mut version = good;
    version[4] = 2;
    assert_eq!(lan_discovery_reply(&version, 4734, 0), None);
}

#[test]
fn discovery_replies_are_rate_limited() {
    boot();
    let any = probe(&[0; 10]);
    for _ in 0..LAN_MAX_REPLIES_PER_SECOND {
        assert!(lan_discovery_reply(&any, 4734, 5_000).is_some());
    }
    assert_eq!(lan_discovery_reply(&any, 4734, 5_999), None);
    assert!(lan_discovery_reply(&any, 4734, 6_000).is_some());
}

#[test]
fn mdns_announces_only_the_key_id_and_the_version() {
    boot();
    let txt = lan_mdns_txt().unwrap();
    assert_eq!(txt[0], ("id", device_identity().unwrap().key_id));
    assert_eq!(txt[1], ("v", "1".to_string()));
}

fn dns_name(name: &str) -> Vec<u8> {
    let mut out = Vec::new();
    for label in name.split('.') {
        out.push(label.len() as u8);
        out.extend_from_slice(label.as_bytes());
    }
    out.push(0);
    out
}

fn mdns_query(id: u16, flags: u16, name: &str, qtype: u16) -> Vec<u8> {
    let mut q = Vec::new();
    q.extend_from_slice(&id.to_be_bytes());
    q.extend_from_slice(&flags.to_be_bytes());
    q.extend_from_slice(&[0, 1, 0, 0, 0, 0, 0, 0]);
    q.extend_from_slice(&dns_name(name));
    q.extend_from_slice(&qtype.to_be_bytes());
    q.extend_from_slice(&1u16.to_be_bytes());
    q
}

/// The records of an mDNS answer without name compression (what the device sends): name,
/// type, class, TTL and data, after `skip` bytes of echoed questions.
fn mdns_records(msg: &[u8], skip: usize) -> Vec<(String, u16, u16, u32, Vec<u8>)> {
    fn name(msg: &[u8], mut at: usize) -> (String, usize) {
        let mut labels = Vec::new();
        while msg[at] != 0 {
            let len = msg[at] as usize;
            labels.push(String::from_utf8(msg[at + 1..at + 1 + len].to_vec()).unwrap());
            at += 1 + len;
        }
        (labels.join("."), at + 1)
    }
    let count = u16::from_be_bytes([msg[6], msg[7]]);
    let mut at = 12 + skip;
    let mut out = Vec::new();
    for _ in 0..count {
        let (n, after) = name(msg, at);
        let field = |i: usize| u16::from_be_bytes([msg[after + i], msg[after + i + 1]]);
        let ttl = u32::from_be_bytes(msg[after + 4..after + 8].try_into().unwrap());
        let len = field(8) as usize;
        let data = msg[after + 10..after + 10 + len].to_vec();
        out.push((n, field(0), field(2), ttl, data));
        at = after + 10 + len;
    }
    assert_eq!(at, msg.len());
    out
}

#[test]
fn mdns_answers_a_legacy_unicast_query_for_the_service() {
    boot();
    let service = format!("{LAN_MDNS_SERVICE}.local");
    let query = mdns_query(0x1234, 0, &service, 12);
    let reply = lan_mdns_response(&query, true, "OpenCar", [192, 168, 1, 20], 4734).unwrap();
    // Its ID, a response, the question echoed, four answers.
    assert_eq!(reply[..12], [0x12, 0x34, 0x84, 0, 0, 1, 0, 4, 0, 0, 0, 0]);
    let question = &query[12..];
    assert_eq!(&reply[12..12 + question.len()], question);

    let key_id = device_identity().unwrap().key_id;
    let instance = format!("OpenCar-{}.{service}", &key_id[..4]);
    let host = format!("opencar-{key_id}.local");
    let records = mdns_records(&reply, question.len());
    let types: Vec<u16> = records.iter().map(|r| r.1).collect();
    assert_eq!(types, [12, 33, 16, 1]);
    assert!(
        records.iter().all(|r| r.2 == 1 && r.3 == 10),
        "IN, short TTL, no flush"
    );
    assert_eq!(records[0].0, service);
    assert_eq!(records[0].4, dns_name(&instance));
    assert_eq!(records[1].0, instance);
    let mut srv = vec![0, 0, 0, 0, 0x12, 0x7e];
    srv.extend_from_slice(&dns_name(&host));
    assert_eq!(records[1].4, srv);
    let mut txt = vec![(3 + key_id.len()) as u8];
    txt.extend_from_slice(format!("id={key_id}").as_bytes());
    txt.extend_from_slice(b"\x03v=1");
    assert_eq!(records[2].4, txt);
    assert_eq!(records[3].0, host);
    assert_eq!(records[3].4, [192, 168, 1, 20]);
}

#[test]
fn mdns_answers_multicast_queries_to_the_group() {
    boot();
    let service = format!("{LAN_MDNS_SERVICE}.local");
    let reply = lan_mdns_response(
        &mdns_query(7, 0, &service, 255),
        false,
        "OpenCar",
        [10, 0, 0, 2],
        4734,
    )
    .unwrap();
    // No ID or question, cache flush on the unique records.
    assert_eq!(reply[..8], [0, 0, 0x84, 0, 0, 0, 0, 4]);
    let classes: Vec<u16> = mdns_records(&reply, 0).iter().map(|r| r.2).collect();
    assert_eq!(classes, [1, 0x8001, 0x8001, 0x8001]);

    let key_id = device_identity().unwrap().key_id;
    let host = format!("OPENCAR-{key_id}.LOCAL");
    assert!(
        lan_mdns_response(
            &mdns_query(7, 0, &host, 1),
            false,
            "OpenCar",
            [10, 0, 0, 2],
            4734
        )
        .is_some()
    );
    let announcement = lan_mdns_announcement("OpenCar", [10, 0, 0, 2], 4734).unwrap();
    assert_eq!(announcement, reply);
}

#[test]
fn mdns_stays_silent_for_anything_else() {
    boot();
    let service = format!("{LAN_MDNS_SERVICE}.local");
    let ip = [10, 0, 0, 2];
    let ask = |query: &[u8]| lan_mdns_response(query, true, "OpenCar", ip, 4734);
    assert!(ask(&mdns_query(1, 0, "_http._tcp.local", 12)).is_none());
    assert!(
        ask(&mdns_query(1, 0, &service, 1)).is_none(),
        "an A question for the service"
    );
    assert!(
        ask(&mdns_query(1, 0x8400, &service, 12)).is_none(),
        "a response"
    );
    let query = mdns_query(1, 0, &service, 12);
    assert!(ask(&query[..query.len() - 3]).is_none(), "truncated");
    assert!(ask(&[0; 5]).is_none());
    // A compression pointer to itself.
    let mut looping = query[..12].to_vec();
    looping.extend_from_slice(&[0xC0, 12, 0, 12, 0, 1]);
    assert!(ask(&looping).is_none());
    // No identity, nothing to announce.
    reset_device_identity_for_tests();
    assert!(ask(&query).is_none());
    assert!(lan_mdns_announcement("OpenCar", ip, 4734).is_none());
}

#[test]
fn the_mdns_instance_name_tells_devices_with_the_same_name_apart() {
    boot();
    let key_id = device_identity().unwrap().key_id;
    assert_eq!(
        lan_mdns_instance_name("OpenCar").unwrap(),
        format!("OpenCar-{}", &key_id[..4])
    );
    assert_eq!(
        lan_mdns_instance_name("my.car").unwrap(),
        format!("my-car-{}", &key_id[..4])
    );
    assert_eq!(lan_mdns_instance_name(&"x".repeat(80)).unwrap().len(), 63);
    reset_device_identity_for_tests();
    assert!(lan_mdns_instance_name("OpenCar").is_none());
}

// ── Handshake rate ────────────────────────────────────────────────────────────

#[test]
fn handshake_inits_beyond_the_rate_are_dropped_until_the_next_second() {
    boot();
    let device_key: [u8; 32] = device_identity().unwrap().public_key.try_into().unwrap();
    let init = || {
        let (_, message1) =
            Initiator::start(&prologue(), OWNER_STATIC, ephemeral(), device_key).unwrap();
        let mut frame = vec![1];
        frame.extend_from_slice(&(next_id() as u32).to_be_bytes());
        frame.extend_from_slice(&message1);
        frame
    };
    let link = ChannelLink::relay(1);
    for _ in 0..MAX_HANDSHAKE_INITS_PER_SECOND {
        assert!(matches!(
            on_frame(link, &init(), 10_000),
            FrameOutcome::Reply(_)
        ));
    }
    assert_eq!(on_frame(link, &init(), 10_999), FrameOutcome::Drop);
    assert!(matches!(
        on_frame(link, &init(), 11_000),
        FrameOutcome::Reply(_)
    ));
}
