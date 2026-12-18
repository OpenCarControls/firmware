//! The device's WiFi network (docs/device-network.md in the contracts): a validated phone
//! sets it over BLE (the only way: none is built in), anything invalid is refused and keeps
//! the old one, the password is never reported back, a scan is answered once the board's
//! scan is done, and the BLE system state carries the WiFi and LTE status.

use core::future::Future;
use core_interface::{
    BLE_TX_CHANNEL, ScannedWifiNetwork, add_paired_phone, clear_paired_phones,
    clear_wifi_network_settings, confirm_car_fingerprint, confirm_car_identity,
    encode_wifi_network, finish_wifi_scan, handle_ble_message, init, lte_state, proto,
    reset_can_access_for_tests, reset_phone_trust_for_tests, reset_phone_validation_for_tests,
    reset_wifi_for_tests, restore_wifi_network, revoke_car_identity, set_lte_connection,
    set_wifi_connection, set_wifi_supported, try_take_wifi_network_to_store,
    validate_phone_for_tests, wifi_network, wifi_network_generation, wifi_scan_pending, wifi_state,
};
use proto::app_to_device::Payload;
use proto::system_command::Action;
use proto::system_command_result::Result as Data;

const PLATFORM_ID: u32 = 0xDEAD_BEEF;
const CAR: &[u8] = b"KNAC381AAP5000001";
const OWNER: &[u8] = b"ble:\x01\x02\x03\x04\x05\x06";
const BONDED: &[u8] = b"ble:\x0A\x0B\x0C\x0D\x0E\x0F";

/// The car identified, the owner validated and a second phone only bonded; a board with
/// WiFi, its stored network restored (none).
fn boot() {
    init(PLATFORM_ID);
    revoke_car_identity();
    reset_can_access_for_tests();
    embassy_futures::block_on(clear_paired_phones());
    reset_phone_trust_for_tests();
    reset_phone_validation_for_tests();
    reset_wifi_for_tests();
    core_interface::set_link_up(core_interface::Transport::Ble, true);
    core_interface::reset_recent_commands_for_tests();
    while BLE_TX_CHANNEL.try_receive().is_ok() {}
    for phone in [OWNER, BONDED] {
        embassy_futures::block_on(add_paired_phone(phone));
    }
    confirm_car_identity();
    assert!(confirm_car_fingerprint(CAR));
    assert!(validate_phone_for_tests(OWNER));
    set_wifi_supported(true);
    assert!(!restore_wifi_network(&[]));
}

fn next_message_id() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

fn send(source: &[u8], action: Action) -> u64 {
    let message_id = next_message_id();
    let msg = proto::AppToDevice {
        message_id,
        platform_id: PLATFORM_ID,
        source_device_id: source.to_vec(),
        payload: Some(Payload::SystemCommand(proto::SystemCommand {
            action: Some(action),
        })),
    };
    embassy_futures::block_on(handle_ble_message(msg));
    message_id
}

fn next_response() -> Option<proto::CommandResponse> {
    while let Ok(msg) = BLE_TX_CHANNEL.try_receive() {
        if let Some(proto::device_to_app::Payload::CommandResponse(resp)) = msg.payload {
            return Some(resp);
        }
    }
    None
}

fn system(source: &[u8], action: Action) -> proto::CommandResponse {
    send(source, action);
    next_response().expect("no BLE response")
}

fn set_wifi(ssid: &str, password: Option<&str>) -> Action {
    Action::SetWifiNetwork(proto::SetWifiNetworkCommand {
        ssid: ssid.into(),
        password: password.map(Into::into),
    })
}

fn result(resp: &proto::CommandResponse) -> Option<&Data> {
    match &resp.response_data {
        Some(proto::command_response::ResponseData::SystemResult(r)) => r.result.as_ref(),
        _ => None,
    }
}

fn assert_refused(resp: &proto::CommandResponse, reason: proto::WifiRefusalReason) {
    assert!(!resp.success);
    assert_eq!(resp.status_code, proto::CommandStatusCode::Failed as i32);
    match result(resp) {
        Some(Data::WifiRefusal(r)) => assert_eq!(r.reason, reason as i32),
        other => panic!("expected a WiFi refusal, got {other:?}"),
    }
}

#[test]
fn a_validated_phone_sets_the_network_and_the_board_stores_it() {
    boot();
    let generation = wifi_network_generation();
    let resp = system(OWNER, set_wifi("Home", Some("secret123")));
    assert!(resp.success, "{}", resp.error_message);
    let network = wifi_network().unwrap();
    assert_eq!(
        (network.ssid.as_str(), network.password.as_str()),
        ("Home", "secret123")
    );
    assert_ne!(wifi_network_generation(), generation);
    let stored = try_take_wifi_network_to_store().expect("nothing to store");
    assert_eq!(stored, encode_wifi_network());

    // A restart restores it.
    reset_wifi_for_tests();
    set_wifi_supported(true);
    assert!(restore_wifi_network(&stored));
    assert_eq!(wifi_network().unwrap().ssid, "Home");

    // Clearing it erases what the board stored.
    let resp = system(OWNER, Action::ClearWifiNetwork(Default::default()));
    assert!(resp.success);
    assert!(wifi_network().is_none());
    assert_eq!(try_take_wifi_network_to_store(), Some(Vec::new()));
}

#[test]
fn only_a_validated_phone_changes_the_network() {
    boot();
    let resp = system(BONDED, set_wifi("Home", Some("secret123")));
    assert_eq!(
        resp.status_code,
        proto::CommandStatusCode::RejectedNotValidated as i32
    );
    let resp = system(BONDED, Action::ScanWifiNetworks(Default::default()));
    assert_eq!(
        resp.status_code,
        proto::CommandStatusCode::RejectedNotValidated as i32
    );
    assert!(wifi_network().is_none());
    assert!(!wifi_scan_pending());
}

#[test]
fn an_invalid_network_is_refused_and_keeps_the_old_one() {
    boot();
    assert!(system(OWNER, set_wifi("Home", Some("secret123"))).success);
    let _ = try_take_wifi_network_to_store();

    assert_refused(
        &system(OWNER, set_wifi("", Some("secret123"))),
        proto::WifiRefusalReason::InvalidSsid,
    );
    assert_refused(
        &system(OWNER, set_wifi("Cabin", Some("short"))),
        proto::WifiRefusalReason::InvalidPassword,
    );
    // No password for another network: the stored one is Home's.
    assert_refused(
        &system(OWNER, set_wifi("Cabin", None)),
        proto::WifiRefusalReason::InvalidPassword,
    );
    assert_eq!(wifi_network().unwrap().ssid, "Home");
    assert_eq!(try_take_wifi_network_to_store(), None);

    // No password for the same network keeps it.
    assert!(system(OWNER, set_wifi("Home", None)).success);
    assert_eq!(wifi_network().unwrap().password, "secret123");
}

#[test]
fn a_board_without_wifi_refuses_the_commands_and_reports_nothing() {
    boot();
    set_wifi_supported(false);
    assert_refused(
        &system(OWNER, set_wifi("Home", Some("secret123"))),
        proto::WifiRefusalReason::NotSupported,
    );
    assert_refused(
        &system(OWNER, Action::ScanWifiNetworks(Default::default())),
        proto::WifiRefusalReason::NotSupported,
    );
    assert_eq!(wifi_state(), None);
}

#[test]
fn the_state_never_carries_the_password() {
    boot();
    assert_eq!(
        wifi_state().unwrap().connection,
        Some(proto::WifiConnection::NotConfigured as i32)
    );
    assert!(system(OWNER, set_wifi("Home", Some("secret123"))).success);
    let state = wifi_state().unwrap();
    assert_eq!(state.ssid.as_deref(), Some("Home"));
    assert_eq!(state.password_set, Some(true));
    assert_eq!(
        state.connection,
        Some(proto::WifiConnection::Connecting as i32)
    );
    assert_eq!(state.ip_address, None);
    assert!(!format!("{state:?}").contains("secret123"));
    assert!(!format!("{:?}", wifi_network().unwrap()).contains("secret123"));

    set_wifi_connection(
        proto::WifiConnection::Connected,
        Some(-55),
        Some("192.168.1.20"),
    );
    let state = wifi_state().unwrap();
    assert_eq!(
        state.connection,
        Some(proto::WifiConnection::Connected as i32)
    );
    assert_eq!(state.rssi_dbm, Some(-55));
    assert_eq!(state.ip_address.as_deref(), Some("192.168.1.20"));

    // The address and the signal only while connected.
    set_wifi_connection(
        proto::WifiConnection::WrongPassword,
        Some(-55),
        Some("192.168.1.20"),
    );
    let state = wifi_state().unwrap();
    assert_eq!(state.rssi_dbm, None);
    assert_eq!(state.ip_address, None);

    // The bond reset forgets it.
    clear_wifi_network_settings();
    assert_eq!(
        wifi_state().unwrap().connection,
        Some(proto::WifiConnection::NotConfigured as i32)
    );
}

#[test]
fn a_scan_is_answered_when_the_board_is_done() {
    boot();
    let first = send(OWNER, Action::ScanWifiNetworks(Default::default()));
    let second = send(OWNER, Action::ScanWifiNetworks(Default::default()));
    assert!(next_response().is_none(), "answered before the scan");
    assert!(wifi_scan_pending());

    let found = [
        ScannedWifiNetwork {
            ssid: "Home".into(),
            rssi_dbm: -60,
            secured: true,
            unsupported: false,
        },
        ScannedWifiNetwork {
            ssid: "Cafe".into(),
            rssi_dbm: -40,
            secured: false,
            unsupported: false,
        },
    ];
    embassy_futures::block_on(finish_wifi_scan(Some(&found)));
    for message_id in [first, second] {
        let resp = next_response().expect("no scan answer");
        assert_eq!(resp.message_id, message_id);
        assert!(resp.success);
        match result(&resp) {
            Some(Data::WifiNetworks(n)) => {
                let names: Vec<_> = n.networks.iter().map(|n| n.ssid.as_str()).collect();
                assert_eq!(names, ["Cafe", "Home"]);
            }
            other => panic!("expected networks, got {other:?}"),
        }
    }
    assert!(!wifi_scan_pending());

    // A failed scan answers with a failure.
    let id = send(OWNER, Action::ScanWifiNetworks(Default::default()));
    embassy_futures::block_on(finish_wifi_scan(None));
    let resp = next_response().unwrap();
    assert_eq!(resp.message_id, id);
    assert_eq!(resp.status_code, proto::CommandStatusCode::Failed as i32);
}

#[test]
fn the_ble_system_state_carries_wifi_and_lte() {
    boot();
    assert_eq!(lte_state(), None);
    set_lte_connection(proto::LteConnection::Connected, Some(-85));
    let update = core_interface::can_access_state_update(0);
    let Some(proto::device_to_app::Payload::StateUpdate(update)) = update.payload else {
        panic!("not a state update");
    };
    let system = update.system_state.unwrap();
    assert_eq!(
        system.wifi.unwrap().connection,
        Some(proto::WifiConnection::NotConfigured as i32)
    );
    let lte = system.lte.unwrap();
    assert_eq!(lte.connection, Some(proto::LteConnection::Connected as i32));
    assert_eq!(lte.rssi_dbm, Some(-85));
}

#[test]
fn the_wifi_task_joins_each_network_once() {
    use core::pin::pin;
    use core::task::{Context, Waker};
    let changed_pending = || {
        let mut changed = pin!(core_interface::wifi_network_changed());
        let mut cx = Context::from_waker(Waker::noop());
        changed.as_mut().poll(&mut cx).is_pending()
    };

    boot();
    system(OWNER, set_wifi("Home", Some("secret123")));
    let stored = encode_wifi_network();
    boot();
    // Restoring at boot isn't a change: the task's first join is the only one.
    assert!(restore_wifi_network(&stored));
    let (network, generation) = core_interface::take_wifi_network();
    assert_eq!(network.unwrap().ssid, "Home");
    assert!(changed_pending());

    // A change while joining moves the generation on, so the task drops that join's
    // result; taking the new network clears the change it announced.
    system(OWNER, set_wifi("Cabin", Some("password1")));
    assert_ne!(wifi_network_generation(), generation);
    assert!(!changed_pending());
    let (network, _) = core_interface::take_wifi_network();
    assert_eq!(network.unwrap().ssid, "Cabin");
    assert!(changed_pending());
}
