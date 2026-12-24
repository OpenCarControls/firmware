use core_interface::{
    Availability, BLE_TX_CHANNEL, COMMAND_AVAILABILITY_REPEAT_MS, CommandKind, REPORT_MAX_AGE_MS,
    Rejection, approve_can_read_write, command_availability_at, confirm_car_fingerprint,
    confirm_car_identity, init, proto, publish_command_availability,
    report_command_availability_at, resend_command_availability, reset_can_access_for_tests,
    reset_command_availability_for_tests, revoke_car_identity, set_can_dev_write_unlocked,
    set_can_read_only,
};
use proto::CommandAvailabilityState as State;

const PLATFORM_ID: u32 = 0xDEAD_BEEF;

fn drain_tx() {
    while BLE_TX_CHANNEL.try_receive().is_ok() {}
}

/// Boot state: read-only, nothing reported.
fn boot() {
    init(PLATFORM_ID);
    revoke_car_identity();
    reset_can_access_for_tests();
    reset_command_availability_for_tests();
    embassy_futures::block_on(core_interface::clear_paired_phones());
    core_interface::reset_phone_trust_for_tests();
    set_can_read_only(true);
    core_interface::set_link_up(core_interface::Transport::Ble, true);
    drain_tx();
}

const PHONE: &[u8] = b"ble:\x01\x02\x03\x04\x05\x06";

/// Read-write, with a validated phone connected over BLE.
fn read_write() {
    boot();
    confirm_car_identity();
    assert!(confirm_car_fingerprint(b"KNAC381AAP5000001"));
    approve_can_read_write().unwrap();
    set_can_dev_write_unlocked(true).unwrap();
    assert!(!set_can_read_only(false));
    embassy_futures::block_on(core_interface::add_paired_phone(PHONE));
    assert!(core_interface::validate_phone_for_tests(PHONE));
    core_interface::set_ble_peer(Some(PHONE));
}

fn sent_availability() -> Option<proto::CommandAvailability> {
    match BLE_TX_CHANNEL.try_receive().ok()?.payload {
        Some(proto::device_to_app::Payload::StateUpdate(update)) => {
            assert!(update.vehicle_state.is_none());
            update.system_state?.command_availability
        }
        other => panic!("unexpected message {other:?}"),
    }
}

const DRIVING: Rejection = Rejection::Unmet("command rejected: the car is driving");

fn state(code: i32) -> State {
    State::try_from(code).unwrap()
}

#[test]
fn nothing_is_published_before_the_vehicle_reports() {
    read_write();
    assert_eq!(command_availability_at(0), None);
    assert!(!publish_command_availability(0));
    assert!(BLE_TX_CHANNEL.try_receive().is_err());
}

#[test]
fn a_report_is_published_as_reported_while_read_write() {
    read_write();
    report_command_availability_at(
        CommandKind::Basic,
        &[
            (1, Availability::Available),
            (2, Availability::Unavailable(DRIVING)),
        ],
        1_000,
    );
    report_command_availability_at(
        CommandKind::Advanced,
        &[(1, Availability::Available)],
        1_000,
    );
    assert!(publish_command_availability(1_000));
    let sent = sent_availability().expect("availability");
    assert_eq!(state(sent.basic[&1]), State::Available);
    assert_eq!(state(sent.basic[&2]), State::Unavailable);
    assert_eq!(state(sent.advanced[&1]), State::Available);
}

#[test]
fn everything_is_unavailable_while_read_only() {
    boot();
    report_command_availability_at(CommandKind::Basic, &[(1, Availability::Available)], 1_000);
    let shown = command_availability_at(1_000).unwrap();
    assert_eq!(state(shown.basic[&1]), State::Unavailable);
}

#[test]
fn an_unsupported_command_stays_unsupported_while_read_only() {
    boot();
    report_command_availability_at(
        CommandKind::Basic,
        &[(1, Availability::Available), (2, Availability::Unsupported)],
        1_000,
    );
    let shown = command_availability_at(1_000).unwrap();
    assert_eq!(state(shown.basic[&1]), State::Unavailable);
    assert_eq!(state(shown.basic[&2]), State::Unsupported);
}

#[test]
fn a_report_that_is_too_old_is_not_trusted() {
    read_write();
    report_command_availability_at(CommandKind::Basic, &[(1, Availability::Available)], 1_000);
    let fresh = command_availability_at(1_000 + REPORT_MAX_AGE_MS).unwrap();
    assert_eq!(state(fresh.basic[&1]), State::Available);
    let old = command_availability_at(1_000 + REPORT_MAX_AGE_MS + 1).unwrap();
    assert_eq!(state(old.basic[&1]), State::Unavailable);
}

#[test]
fn a_change_is_published_at_once_and_an_unchanged_state_only_after_the_repeat() {
    read_write();
    report_command_availability_at(CommandKind::Basic, &[(1, Availability::Available)], 1_000);
    assert!(publish_command_availability(1_000));
    assert!(sent_availability().is_some());

    // Unchanged: nothing until the repeat interval has passed.
    report_command_availability_at(CommandKind::Basic, &[(1, Availability::Available)], 2_000);
    assert!(!publish_command_availability(2_000));
    assert!(BLE_TX_CHANNEL.try_receive().is_err());
    report_command_availability_at(
        CommandKind::Basic,
        &[(1, Availability::Available)],
        1_000 + COMMAND_AVAILABILITY_REPEAT_MS,
    );
    assert!(publish_command_availability(
        1_000 + COMMAND_AVAILABILITY_REPEAT_MS
    ));
    drain_tx();

    // A change goes out at once.
    let now = 1_000 + COMMAND_AVAILABILITY_REPEAT_MS + 100;
    report_command_availability_at(
        CommandKind::Basic,
        &[(1, Availability::Unavailable(DRIVING))],
        now,
    );
    assert!(publish_command_availability(now));
    let sent = sent_availability().unwrap();
    assert_eq!(state(sent.basic[&1]), State::Unavailable);
}

#[test]
fn going_read_only_is_published_without_a_new_report() {
    read_write();
    report_command_availability_at(CommandKind::Basic, &[(1, Availability::Available)], 1_000);
    assert!(publish_command_availability(1_000));
    drain_tx();

    set_can_read_only(true);
    assert!(publish_command_availability(1_100));
    let sent = sent_availability().unwrap();
    assert_eq!(state(sent.basic[&1]), State::Unavailable);
}

#[test]
fn resend_publishes_again_even_if_unchanged() {
    read_write();
    report_command_availability_at(CommandKind::Basic, &[(1, Availability::Available)], 1_000);
    assert!(publish_command_availability(1_000));
    drain_tx();
    assert!(!publish_command_availability(1_100));
    resend_command_availability();
    assert!(publish_command_availability(1_100));
    assert!(sent_availability().is_some());
}

#[test]
fn a_full_queue_is_retried_on_the_next_call() {
    read_write();
    report_command_availability_at(CommandKind::Basic, &[(1, Availability::Available)], 1_000);
    for _ in 0..4 {
        BLE_TX_CHANNEL
            .try_send(proto::DeviceToApp::default())
            .unwrap();
    }
    assert!(!publish_command_availability(1_000));
    drain_tx();
    assert!(publish_command_availability(1_100));
}

#[test]
fn a_new_report_replaces_the_previous_one_for_that_kind() {
    read_write();
    report_command_availability_at(
        CommandKind::Basic,
        &[(1, Availability::Available), (2, Availability::Available)],
        1_000,
    );
    report_command_availability_at(CommandKind::Basic, &[(1, Availability::Available)], 1_100);
    let shown = command_availability_at(1_100).unwrap();
    assert_eq!(shown.basic.len(), 1);
}

#[test]
fn an_unavailable_command_carries_the_vehicles_reason() {
    read_write();
    report_command_availability_at(
        CommandKind::Basic,
        &[
            (1, Availability::Available),
            (2, Availability::Unavailable(DRIVING)),
            (3, Availability::Unsupported),
        ],
        1_000,
    );
    report_command_availability_at(
        CommandKind::Advanced,
        &[(1, Availability::Unavailable(Rejection::StaleState))],
        1_000,
    );
    let shown = command_availability_at(1_000).unwrap();
    assert_eq!(
        shown
            .basic_unavailable_reasons
            .into_iter()
            .collect::<Vec<_>>(),
        [(2, "The car is driving.".to_string())]
    );
    assert_eq!(
        shown.advanced_unavailable_reasons[&1],
        "Car state is out of date (car asleep or CAN bus silent)."
    );
}

#[test]
fn a_command_held_back_by_the_device_carries_no_reason() {
    read_write();
    let entries = [(1, Availability::Unavailable(DRIVING))];
    report_command_availability_at(CommandKind::Basic, &entries, 1_000);
    report_command_availability_at(CommandKind::Advanced, &entries, 1_000);
    let reasons = |now_ms| {
        let shown = command_availability_at(now_ms).unwrap();
        shown.basic_unavailable_reasons.len() + shown.advanced_unavailable_reasons.len()
    };
    assert_eq!(reasons(1_000), 2);
    assert_eq!(
        reasons(1_000 + REPORT_MAX_AGE_MS + 1),
        0,
        "the vehicle stopped"
    );
    set_can_read_only(true);
    assert_eq!(reasons(1_000), 0, "read-only");
}

#[test]
fn a_reason_that_changes_is_published_at_once() {
    read_write();
    let report = |rejection| {
        report_command_availability_at(
            CommandKind::Basic,
            &[(1, Availability::Unavailable(rejection))],
            1_000,
        );
    };
    report(DRIVING);
    assert!(publish_command_availability(1_000));
    drain_tx();
    report(Rejection::NoCarData);
    assert!(publish_command_availability(1_100));
    let sent = sent_availability().unwrap();
    assert_eq!(
        sent.basic_unavailable_reasons[&1],
        "No data from the car yet."
    );
}
