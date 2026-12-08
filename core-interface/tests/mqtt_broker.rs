//! The MQTT relay's broker settings (docs/mqtt-relay.md in the contracts, "Broker
//! settings"): a validated phone sets them over BLE, they replace the built-in broker,
//! anything invalid is refused and keeps the old ones, and the password and the key are
//! never reported back.

use core_interface::{
    BLE_TX_CHANNEL, MqttCertBytes, MqttClientCert, MqttTls, MqttTrust, add_paired_phone,
    certificate_public_key_sha256, certificate_spki, clear_mqtt_broker_settings,
    clear_paired_phones, confirm_car_fingerprint, confirm_car_identity, encode_mqtt_broker,
    handle_ble_message, init, mqtt_broker, mqtt_broker_generation, mqtt_broker_state,
    parse_broker_url, proto, reset_can_access_for_tests, reset_mqtt_broker_for_tests,
    reset_phone_trust_for_tests, reset_phone_validation_for_tests, restore_mqtt_broker,
    revoke_car_identity, set_builtin_mqtt_broker, set_mqtt_broker_connection, set_mqtt_tls_support,
    try_take_mqtt_broker_to_store, validate_phone_for_tests,
};
use proto::app_to_device::Payload;
use proto::mqtt_broker_trust::Mode;
use proto::system_command::Action;
use proto::system_command_result::Result as Data;

const PLATFORM_ID: u32 = 0xDEAD_BEEF;
const CAR: &[u8] = b"KNAC381AAP5000001";
const OWNER: &[u8] = b"ble:\x01\x02\x03\x04\x05\x06";
const BONDED: &[u8] = b"ble:\x0A\x0B\x0C\x0D\x0E\x0F";

/// A self-signed P-256 certificate for `broker.test`, and its key (test only).
const CERT: &[u8] = include_bytes!("fixtures/broker-selfsigned.der");
const KEY: &[u8] = include_bytes!("fixtures/broker-selfsigned-key.der");
/// `openssl x509 -pubkey | openssl pkey -pubin -outform DER | openssl dgst -sha256`.
const CERT_SPKI_SHA256: &str = "92d70ae6947d808845035b72a34253b378bbdfc2262f0173adaa2d40561d5e18";

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

/// The car identified, the owner validated and a second phone only bonded; a WiFi build
/// with TLS and no built-in broker, its stored settings restored (none).
fn boot() {
    init(PLATFORM_ID);
    revoke_car_identity();
    reset_can_access_for_tests();
    embassy_futures::block_on(clear_paired_phones());
    reset_phone_trust_for_tests();
    reset_phone_validation_for_tests();
    reset_mqtt_broker_for_tests();
    core_interface::set_link_up(core_interface::Transport::Ble, true);
    core_interface::reset_recent_commands_for_tests();
    while BLE_TX_CHANNEL.try_receive().is_ok() {}
    for phone in [OWNER, BONDED] {
        embassy_futures::block_on(add_paired_phone(phone));
    }
    confirm_car_identity();
    assert!(confirm_car_fingerprint(CAR));
    assert!(validate_phone_for_tests(OWNER));
    set_mqtt_tls_support(true, false);
    assert!(!restore_mqtt_broker(&[]));
}

fn next_message_id() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

fn system(source: &[u8], action: Action) -> proto::CommandResponse {
    let msg = proto::AppToDevice {
        message_id: next_message_id(),
        platform_id: PLATFORM_ID,
        source_device_id: source.to_vec(),
        payload: Some(Payload::SystemCommand(proto::SystemCommand {
            action: Some(action),
        })),
    };
    embassy_futures::block_on(handle_ble_message(msg));
    loop {
        let msg = BLE_TX_CHANNEL.try_receive().expect("no BLE response");
        if let Some(proto::device_to_app::Payload::CommandResponse(resp)) = msg.payload {
            return resp;
        }
    }
}

fn set_broker(url: &str, password: Option<&str>, mode: Option<Mode>) -> Action {
    Action::SetMqttBroker(proto::SetMqttBrokerCommand {
        url: url.into(),
        username: "car".into(),
        password: password.map(Into::into),
        trust: mode.map(|mode| proto::MqttBrokerTrust { mode: Some(mode) }),
    })
}

fn public_roots() -> Option<Mode> {
    Some(Mode::PublicRoots(Default::default()))
}

fn refusal(resp: &proto::CommandResponse) -> Option<proto::MqttBrokerRefusalReason> {
    match &resp.response_data {
        Some(proto::command_response::ResponseData::SystemResult(r)) => match &r.result {
            Some(Data::MqttBrokerRefusal(r)) => r.reason.try_into().ok(),
            _ => None,
        },
        _ => None,
    }
}

fn assert_refused(resp: &proto::CommandResponse, reason: proto::MqttBrokerRefusalReason) {
    assert!(!resp.success);
    assert_eq!(resp.status_code, proto::CommandStatusCode::Failed as i32);
    assert_eq!(refusal(resp), Some(reason));
}

const BUILT_IN_CA: &[u8] = b"-----BEGIN CERTIFICATE-----\n...\n-----END CERTIFICATE-----\n";

// ── Parsing ───────────────────────────────────────────────────────────────────

#[test]
fn urls_parse_with_default_ports() {
    assert_eq!(
        parse_broker_url("mqtts://broker.example.com"),
        Some((true, "broker.example.com".into(), 8883))
    );
    assert_eq!(
        parse_broker_url("mqtt://192.168.0.10"),
        Some((false, "192.168.0.10".into(), 1883))
    );
    assert_eq!(
        parse_broker_url("mqtts://b.example:9883"),
        Some((true, "b.example".into(), 9883))
    );
    for bad in [
        "http://b.example",
        "mqtt://",
        "mqtt://b.example:",
        "mqtt://b.example:0",
        "mqtt://b.example:70000",
        "mqtt://user@b.example",
        "mqtt://b.example/path",
        "mqtt://[::1]:1883",
        "mqtt://-b.example",
    ] {
        assert_eq!(parse_broker_url(bad), None, "{bad}");
    }
}

#[test]
fn the_public_key_hash_is_that_of_the_spki() {
    assert_eq!(
        certificate_public_key_sha256(CERT).unwrap().to_vec(),
        hex(CERT_SPKI_SHA256)
    );
    assert!(certificate_spki(&CERT[..CERT.len() - 1]).is_none());
    assert!(certificate_spki(KEY).is_none());
}

// ── Built-in and stored settings ──────────────────────────────────────────────

#[test]
fn the_built_in_broker_is_used_until_one_is_set() {
    boot();
    assert!(mqtt_broker().is_none());
    assert_eq!(
        mqtt_broker_state().source,
        Some(proto::MqttBrokerSource::None as i32)
    );
    assert_eq!(
        mqtt_broker_state().connection,
        Some(proto::MqttBrokerConnection::NotConfigured as i32)
    );

    let tls = MqttTls {
        ca_pem: BUILT_IN_CA,
        client: None,
    };
    assert!(set_builtin_mqtt_broker(
        "mqtts://dev.example",
        "dev",
        "secret",
        Some(tls)
    ));
    let broker = mqtt_broker().unwrap();
    assert_eq!(broker.host, "dev.example");
    assert_eq!(
        broker.trust,
        Some(MqttTrust::Ca(MqttCertBytes::Pem(BUILT_IN_CA)))
    );
    let state = mqtt_broker_state();
    assert_eq!(state.source, Some(proto::MqttBrokerSource::BuiltIn as i32));
    assert_eq!(state.password_set, Some(true));

    let resp = system(
        OWNER,
        set_broker("mqtts://b.example", Some("pw"), public_roots()),
    );
    assert!(resp.success, "{}", resp.error_message);
    let broker = mqtt_broker().unwrap();
    assert_eq!(broker.host, "b.example");
    assert_eq!(broker.trust, Some(MqttTrust::PublicRoots));
    assert_eq!(
        mqtt_broker_state().source,
        Some(proto::MqttBrokerSource::SetOverBle as i32)
    );

    // Clearing goes back to the built-in broker.
    assert!(system(OWNER, Action::ClearMqttBroker(Default::default())).success);
    assert_eq!(mqtt_broker().unwrap().host, "dev.example");
    assert_eq!(try_take_mqtt_broker_to_store(), Some(Vec::new()));
}

#[test]
fn a_built_in_url_that_does_not_match_its_tls_is_ignored() {
    boot();
    assert!(!set_builtin_mqtt_broker(
        "mqtt://dev.example",
        "",
        "",
        Some(MqttTls {
            ca_pem: BUILT_IN_CA,
            client: Some(MqttClientCert {
                cert_pem: BUILT_IN_CA,
                key_pem: BUILT_IN_CA,
            }),
        })
    ));
    assert!(!set_builtin_mqtt_broker("ftp://dev.example", "", "", None));
    assert!(mqtt_broker().is_none());
}

#[test]
fn settings_are_stored_and_restored() {
    boot();
    let pinned = certificate_public_key_sha256(CERT).unwrap().to_vec();
    let resp = system(
        OWNER,
        set_broker(
            "mqtts://10.0.0.5:8884",
            Some("pw"),
            Some(Mode::PinnedPublicKeySha256(pinned.clone())),
        ),
    );
    assert!(resp.success, "{}", resp.error_message);
    let resp = system(
        OWNER,
        Action::SetMqttClientCertificate(proto::SetMqttClientCertificateCommand {
            certificate_der: CERT.to_vec(),
            private_key_der: KEY.to_vec(),
        }),
    );
    assert!(resp.success, "{}", resp.error_message);

    let stored = try_take_mqtt_broker_to_store().unwrap();
    assert_eq!(stored, encode_mqtt_broker());
    let before = mqtt_broker().unwrap();

    reset_mqtt_broker_for_tests();
    assert!(restore_mqtt_broker(&stored));
    assert_eq!(mqtt_broker().unwrap(), before);
    assert_eq!(before.port, 8884);
    assert_eq!(before.password, "pw");
    assert!(before.client.is_some());

    // Anything malformed reads as no settings.
    reset_mqtt_broker_for_tests();
    assert!(!restore_mqtt_broker(&stored[..stored.len() - 1]));
    assert!(mqtt_broker().is_none());
}

#[test]
fn the_state_never_carries_the_password_or_the_key() {
    boot();
    let resp = system(
        OWNER,
        set_broker(
            "mqtts://b.example",
            Some("hunter2"),
            Some(Mode::CaCertificateDer(CERT.to_vec())),
        ),
    );
    assert!(resp.success);
    system(
        OWNER,
        Action::SetMqttClientCertificate(proto::SetMqttClientCertificateCommand {
            certificate_der: CERT.to_vec(),
            private_key_der: KEY.to_vec(),
        }),
    );
    let state = mqtt_broker_state();
    assert_eq!(state.url.as_deref(), Some("mqtts://b.example"));
    assert_eq!(state.username.as_deref(), Some("car"));
    assert_eq!(state.password_set, Some(true));
    assert_eq!(state.client_certificate_set, Some(true));
    assert_eq!(
        state.trust_kind,
        Some(proto::MqttBrokerTrustKind::CaCertificate as i32)
    );
    let encoded = prost::Message::encode_to_vec(&state);
    assert!(!encoded.windows(7).any(|w| w == b"hunter2"));
    assert!(!encoded.windows(KEY.len()).any(|w| w == KEY));
    assert!(!format!("{:?}", mqtt_broker().unwrap()).contains("hunter2"));
}

#[test]
fn an_unset_password_keeps_the_stored_one() {
    boot();
    assert!(
        system(
            OWNER,
            set_broker("mqtts://b.example", Some("pw"), public_roots())
        )
        .success
    );
    assert!(system(OWNER, set_broker("mqtts://c.example", None, public_roots())).success);
    let broker = mqtt_broker().unwrap();
    assert_eq!(broker.host, "c.example");
    assert_eq!(broker.password, "pw");
    // Set and empty removes it.
    assert!(
        system(
            OWNER,
            set_broker("mqtts://c.example", Some(""), public_roots())
        )
        .success
    );
    assert_eq!(mqtt_broker().unwrap().password, "");
}

#[test]
fn a_change_bumps_the_generation_and_reports_connecting() {
    boot();
    set_mqtt_broker_connection(proto::MqttBrokerConnection::Unreachable);
    let generation = mqtt_broker_generation();
    assert!(system(OWNER, set_broker("mqtts://b.example", None, public_roots())).success);
    assert_ne!(mqtt_broker_generation(), generation);
    assert_eq!(
        mqtt_broker_state().connection,
        Some(proto::MqttBrokerConnection::Connecting as i32)
    );
}

#[test]
fn the_bond_reset_forgets_the_settings() {
    boot();
    assert!(system(OWNER, set_broker("mqtts://b.example", None, public_roots())).success);
    clear_mqtt_broker_settings();
    assert!(mqtt_broker().is_none());
}

// ── Refusals ──────────────────────────────────────────────────────────────────

#[test]
fn only_a_validated_phone_sets_the_broker() {
    boot();
    for action in [
        set_broker("mqtts://b.example", None, public_roots()),
        Action::ClearMqttBroker(Default::default()),
        Action::SetMqttClientCertificate(Default::default()),
    ] {
        let resp = system(BONDED, action);
        assert!(!resp.success);
        assert_eq!(
            resp.status_code,
            proto::CommandStatusCode::RejectedNotValidated as i32
        );
    }
    assert!(mqtt_broker().is_none());
}

#[test]
fn invalid_settings_are_refused_and_keep_the_old_ones() {
    use proto::MqttBrokerRefusalReason as R;
    boot();
    assert!(
        system(
            OWNER,
            set_broker("mqtts://good.example", None, public_roots())
        )
        .success
    );
    try_take_mqtt_broker_to_store();

    let long = "x".repeat(300);
    let cases = [
        (
            set_broker("https://b.example", None, public_roots()),
            R::InvalidUrl,
        ),
        (
            set_broker(&format!("mqtts://{long}.example"), None, public_roots()),
            R::InvalidUrl,
        ),
        (set_broker("mqtts://b.example", None, None), R::InvalidTrust),
        (
            set_broker("mqtt://b.example", None, public_roots()),
            R::InvalidTrust,
        ),
        (
            set_broker(
                "mqtts://b.example",
                None,
                Some(Mode::CaCertificateDer(vec![0x30, 0x03, 0x02, 0x01, 0x01])),
            ),
            R::InvalidCertificate,
        ),
        (
            set_broker(
                "mqtts://b.example",
                None,
                Some(Mode::PinnedPublicKeySha256(vec![0; 31])),
            ),
            R::InvalidPinnedKey,
        ),
        (
            set_broker("mqtts://b.example", Some(long.as_str()), public_roots()),
            R::InvalidLogin,
        ),
    ];
    for (action, reason) in cases {
        assert_refused(&system(OWNER, action), reason);
    }
    assert_eq!(mqtt_broker().unwrap().host, "good.example");
    assert_eq!(try_take_mqtt_broker_to_store(), None);
}

#[test]
fn lte_needs_tls_and_tls_needs_support() {
    use proto::MqttBrokerRefusalReason as R;
    boot();
    set_mqtt_tls_support(true, true);
    assert_refused(
        &system(OWNER, set_broker("mqtt://b.example", None, None)),
        R::TlsRequired,
    );
    assert!(system(OWNER, set_broker("mqtts://b.example", None, public_roots())).success);

    set_mqtt_tls_support(false, false);
    assert_refused(
        &system(OWNER, set_broker("mqtts://b.example", None, public_roots())),
        R::TlsNotSupported,
    );
    assert!(system(OWNER, set_broker("mqtt://b.example", None, None)).success);
}

#[test]
fn a_client_certificate_needs_a_tls_broker_set_over_ble() {
    use proto::MqttBrokerRefusalReason as R;
    boot();
    let cert = || {
        Action::SetMqttClientCertificate(proto::SetMqttClientCertificateCommand {
            certificate_der: CERT.to_vec(),
            private_key_der: KEY.to_vec(),
        })
    };
    assert_refused(&system(OWNER, cert()), R::NoTlsBroker);
    assert!(system(OWNER, set_broker("mqtt://b.example", None, None)).success);
    assert_refused(&system(OWNER, cert()), R::NoTlsBroker);

    assert!(system(OWNER, set_broker("mqtts://b.example", None, public_roots())).success);
    assert_refused(
        &system(
            OWNER,
            Action::SetMqttClientCertificate(proto::SetMqttClientCertificateCommand {
                certificate_der: CERT.to_vec(),
                private_key_der: KEY[1..].to_vec(),
            }),
        ),
        R::InvalidPrivateKey,
    );
    assert!(system(OWNER, cert()).success);
    // New broker settings keep it; both empty removes it.
    assert!(system(OWNER, set_broker("mqtts://c.example", None, public_roots())).success);
    assert!(mqtt_broker().unwrap().client.is_some());
    assert!(system(OWNER, Action::SetMqttClientCertificate(Default::default())).success);
    assert!(mqtt_broker().unwrap().client.is_none());
}
