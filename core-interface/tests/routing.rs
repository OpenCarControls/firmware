use core_interface::{
    BLE_STATE_TX, BLE_TX_CHANNEL, Transport, VehicleStatePayload, init, latest_ble_state, proto,
    publish_single_state, reset_latest_ble_state_for_tests, route_single_response, set_link_up,
    state_ages_at,
};

const PLATFORM_ID: u32 = 0xCAFE_BABE;
const TS: u64 = 12345;

/// Drain the outbound channel and state slot and bring the link up so earlier tests
/// don't pollute later ones when running under `cargo test` (single process, shared
/// statics).
fn drain_tx_channels() {
    while BLE_TX_CHANNEL.try_receive().is_ok() {}
    BLE_STATE_TX.reset();
    set_link_up(Transport::Ble, true);
}

fn response_id(msg: proto::DeviceToApp) -> u64 {
    match msg.payload {
        Some(proto::device_to_app::Payload::CommandResponse(r)) => r.message_id,
        other => panic!("not a command response: {:?}", other),
    }
}

fn make_response(message_id: u64) -> proto::CommandResponse {
    proto::CommandResponse {
        message_id,
        success: true,
        error_message: String::new(),
        response_data: None,
        status_code: 1,
    }
}

// ── route_single_response ─────────────────────────────────────────────────────

#[test]
fn ble_response_goes_to_ble_tx_only() {
    drain_tx_channels();
    init(PLATFORM_ID);
    let resp = make_response(1);
    embassy_futures::block_on(route_single_response(Transport::Ble, resp, TS));
    let msg = BLE_TX_CHANNEL.try_receive().expect("BLE_TX has no message");
    assert_eq!(msg.timestamp_ms, TS);
    assert!(matches!(
        msg.payload,
        Some(proto::device_to_app::Payload::CommandResponse(_))
    ));
}

#[test]
fn response_carries_correct_platform_id() {
    drain_tx_channels();
    init(PLATFORM_ID);
    embassy_futures::block_on(route_single_response(Transport::Ble, make_response(3), TS));
    let msg = BLE_TX_CHANNEL.try_receive().unwrap();
    assert_eq!(msg.platform_id, PLATFORM_ID);
}

#[test]
fn responses_are_dropped_while_the_link_is_down() {
    drain_tx_channels();
    init(PLATFORM_ID);
    set_link_up(Transport::Ble, false);
    embassy_futures::block_on(route_single_response(Transport::Ble, make_response(5), TS));
    assert!(BLE_TX_CHANNEL.try_receive().is_err());
}

#[test]
fn link_down_clears_what_was_queued_for_the_peer() {
    drain_tx_channels();
    init(PLATFORM_ID);
    embassy_futures::block_on(route_single_response(Transport::Ble, make_response(30), TS));
    set_link_up(Transport::Ble, false);
    set_link_up(Transport::Ble, true);
    assert!(
        BLE_TX_CHANNEL.try_receive().is_err(),
        "the next phone must not get the previous phone's response"
    );
}

#[test]
fn a_response_waiting_for_room_is_dropped_when_the_link_goes_down() {
    drain_tx_channels();
    init(PLATFORM_ID);
    for id in 40..44 {
        embassy_futures::block_on(route_single_response(Transport::Ble, make_response(id), TS));
    }
    // The queue is full: the next response waits until the phone leaves, and a new
    // phone connecting right after must not get it either.
    embassy_futures::block_on(embassy_futures::join::join(
        route_single_response(Transport::Ble, make_response(44), TS),
        async {
            embassy_futures::yield_now().await;
            set_link_up(Transport::Ble, false);
            set_link_up(Transport::Ble, true);
        },
    ));
    assert!(BLE_TX_CHANNEL.try_receive().is_err());
}

#[test]
fn a_response_waiting_for_room_is_sent_once_there_is_room() {
    drain_tx_channels();
    init(PLATFORM_ID);
    for id in 50..54 {
        embassy_futures::block_on(route_single_response(Transport::Ble, make_response(id), TS));
    }
    embassy_futures::block_on(embassy_futures::join::join(
        route_single_response(Transport::Ble, make_response(54), TS),
        async {
            embassy_futures::yield_now().await;
            assert_eq!(response_id(BLE_TX_CHANNEL.try_receive().unwrap()), 50);
        },
    ));
    let ids: Vec<u64> = core::iter::from_fn(|| BLE_TX_CHANNEL.try_receive().ok())
        .map(response_id)
        .collect();
    assert_eq!(ids, vec![51, 52, 53, 54]);
}

#[test]
fn state_updates_never_push_out_responses() {
    drain_tx_channels();
    init(PLATFORM_ID);
    for id in 60..64 {
        embassy_futures::block_on(route_single_response(Transport::Ble, make_response(id), TS));
    }
    for basic in 0..10u8 {
        let payload = VehicleStatePayload {
            basic: vec![basic],
            advanced: vec![],
            car_data_at_ms: None,
        };
        embassy_futures::block_on(publish_single_state(payload, TS));
    }
    let ids: Vec<u64> = core::iter::from_fn(|| BLE_TX_CHANNEL.try_receive().ok())
        .map(response_id)
        .collect();
    assert_eq!(ids, vec![60, 61, 62, 63]);
    // Only the newest state waits in the slot.
    match BLE_STATE_TX.try_take().expect("no state").payload {
        Some(proto::device_to_app::Payload::StateUpdate(update)) => {
            assert_eq!(update.vehicle_state.unwrap().basic_state_bytes, vec![9]);
        }
        other => panic!("unexpected payload: {:?}", other),
    }
    assert!(BLE_STATE_TX.try_take().is_none());
}

// ── publish_single_state ──────────────────────────────────────────────────────

#[test]
fn ble_receives_full_state_basic_and_advanced() {
    drain_tx_channels();
    init(PLATFORM_ID);
    let payload = VehicleStatePayload {
        basic: vec![0x01, 0x02],
        advanced: vec![0x03, 0x04],
        car_data_at_ms: None,
    };
    embassy_futures::block_on(publish_single_state(payload, TS));

    let msg = BLE_STATE_TX
        .try_take()
        .expect("BLE_TX has no state message");
    match msg.payload {
        Some(proto::device_to_app::Payload::StateUpdate(update)) => {
            let vs = update
                .vehicle_state
                .expect("no vehicle_state in BLE update");
            assert_eq!(vs.basic_state_bytes, vec![0x01, 0x02]);
            assert_eq!(vs.advanced_state_bytes, vec![0x03, 0x04]);
        }
        other => panic!("unexpected BLE payload: {:?}", other),
    }
}

#[test]
fn state_publish_carries_correct_timestamp() {
    drain_tx_channels();
    init(PLATFORM_ID);
    let payload = VehicleStatePayload {
        basic: vec![],
        advanced: vec![],
        car_data_at_ms: None,
    };
    embassy_futures::block_on(publish_single_state(payload, 9999));
    let ble_msg = BLE_STATE_TX.try_take().unwrap();
    assert_eq!(ble_msg.timestamp_ms, 9999);
}

// ── latest_ble_state ──────────────────────────────────────────────────────────

#[test]
fn latest_ble_state_is_none_before_any_publish() {
    drain_tx_channels();
    reset_latest_ble_state_for_tests();
    assert!(latest_ble_state().is_none());
}

#[test]
fn latest_ble_state_keeps_the_newest_full_state() {
    drain_tx_channels();
    reset_latest_ble_state_for_tests();
    init(PLATFORM_ID);
    for (basic, ts) in [(0x01, 1000), (0x02, 2000)] {
        let payload = VehicleStatePayload {
            basic: vec![basic],
            advanced: vec![0xBB],
            car_data_at_ms: None,
        };
        embassy_futures::block_on(publish_single_state(payload, ts));
    }
    drain_tx_channels();

    // Still available after the slot was taken (as the BLE task does
    // while nobody has subscribed).
    let msg = latest_ble_state().expect("no cached BLE state");
    assert_eq!(msg.timestamp_ms, 2000);
    assert_eq!(msg.platform_id, PLATFORM_ID);
    match msg.payload {
        Some(proto::device_to_app::Payload::StateUpdate(update)) => {
            let vs = update.vehicle_state.expect("no vehicle_state");
            assert_eq!(vs.basic_state_bytes, vec![0x02]);
            assert_eq!(vs.advanced_state_bytes, vec![0xBB]);
        }
        other => panic!("unexpected payload: {:?}", other),
    }
}

#[test]
fn command_responses_do_not_replace_latest_ble_state() {
    drain_tx_channels();
    reset_latest_ble_state_for_tests();
    init(PLATFORM_ID);
    let payload = VehicleStatePayload {
        basic: vec![0x01],
        advanced: vec![],
        car_data_at_ms: None,
    };
    embassy_futures::block_on(publish_single_state(payload, TS));
    embassy_futures::block_on(route_single_response(Transport::Ble, make_response(4), TS));
    drain_tx_channels();
    assert!(matches!(
        latest_ble_state().and_then(|m| m.payload),
        Some(proto::device_to_app::Payload::StateUpdate(_))
    ));
}

// ── State ages ────────────────────────────────────────────────────────────────

fn publish_and_take(basic: u8, car_data_at_ms: Option<u64>, at: u64) -> proto::VehicleState {
    let payload = VehicleStatePayload {
        basic: vec![basic],
        advanced: vec![at as u8],
        car_data_at_ms,
    };
    embassy_futures::block_on(publish_single_state(payload, at));
    match BLE_STATE_TX.try_take().expect("no state").payload {
        Some(proto::device_to_app::Payload::StateUpdate(update)) => update.vehicle_state.unwrap(),
        other => panic!("unexpected payload: {:?}", other),
    }
}

#[test]
fn a_state_says_how_long_its_basic_state_is_unchanged() {
    drain_tx_channels();
    reset_latest_ble_state_for_tests();
    init(PLATFORM_ID);
    // The first state after boot is a change.
    assert_eq!(
        publish_and_take(1, None, 1_000).basic_state_unchanged_ms,
        Some(0)
    );
    // The same basic state again (the advanced one differs): unchanged since the first.
    assert_eq!(
        publish_and_take(1, None, 6_000).basic_state_unchanged_ms,
        Some(5_000)
    );
    assert_eq!(
        publish_and_take(1, None, 11_000).basic_state_unchanged_ms,
        Some(10_000)
    );
    // Another basic state restarts it.
    assert_eq!(
        publish_and_take(2, None, 12_000).basic_state_unchanged_ms,
        Some(0)
    );
    assert_eq!(state_ages_at(15_000).basic_state_unchanged_ms, Some(3_000));
}

#[test]
fn a_state_says_how_long_ago_the_car_last_sent_data() {
    drain_tx_channels();
    reset_latest_ble_state_for_tests();
    init(PLATFORM_ID);
    // Nothing from the car yet.
    assert_eq!(publish_and_take(1, None, 1_000).car_data_age_ms, None);
    assert_eq!(
        publish_and_take(1, Some(1_900), 2_000).car_data_age_ms,
        Some(100)
    );
    // The car went quiet: the age grows with each heartbeat.
    assert_eq!(
        publish_and_take(1, Some(1_900), 7_000).car_data_age_ms,
        Some(5_100)
    );
    // A frame after the state was encoded counts as age 0.
    assert_eq!(
        publish_and_take(1, Some(8_000), 7_500).car_data_age_ms,
        Some(0)
    );
    assert_eq!(state_ages_at(10_000).car_data_age_ms, Some(2_000));
}
