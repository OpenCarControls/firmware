//! The MQTT relay's broker settings (docs/mqtt-relay.md in the contracts, "Broker
//! settings"): where the board's MQTT driver connects, with which login, and how it trusts
//! the broker's certificate.
//!
//! A validated phone sets them over BLE (`SetMqttBrokerCommand`,
//! `SetMqttClientCertificateCommand`, `ClearMqttBrokerCommand`, handled by the dispatcher).
//! The broker compiled into the firmware from `[network.mqtt]` is only a development
//! default, used while none is set ([`set_builtin_mqtt_broker`]).
//!
//! The board's driver stays dumb: it waits for [`mqtt_broker_ready`], takes
//! [`mqtt_broker`] on each connection, reports how it went with
//! [`set_mqtt_broker_connection`], and reconnects when [`mqtt_broker_changed`] fires. The
//! board persists [`mqtt_broker_to_store`] and gives it back with [`restore_mqtt_broker`]
//! at boot.
//!
//! The password and the client private key are write-only: never reported, never logged.

use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use portable_atomic::{AtomicBool, AtomicI32, AtomicU32, Ordering};
use sha2::{Digest, Sha256};

use crate::proto;

include!(concat!(env!("OUT_DIR"), "/broker_settings.rs"));

/// Format version of [`encode_mqtt_broker`]; an unknown one reads as no settings.
const BROKER_FORMAT_VERSION: u8 = 1;

/// Certificate or key bytes: PEM compiled into the firmware (the built-in broker), or DER
/// set over BLE.
#[derive(Clone, PartialEq, Eq)]
pub enum MqttCertBytes {
    /// PEM text, from `config.toml` through xtask.
    Pem(&'static [u8]),
    /// DER, set over BLE.
    Der(Vec<u8>),
}

impl core::fmt::Debug for MqttCertBytes {
    // Only the length: this may be a private key.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Pem(b) => write!(f, "Pem({} bytes)", b.len()),
            Self::Der(b) => write!(f, "Der({} bytes)", b.len()),
        }
    }
}

impl MqttCertBytes {
    fn len(&self) -> usize {
        match self {
            Self::Pem(b) => b.len(),
            Self::Der(b) => b.len(),
        }
    }
}

/// How the device trusts the broker's TLS certificate. There is no mode without
/// verification.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MqttTrust {
    /// The certificate chains to one of the public roots the board ships with, and names
    /// the host.
    PublicRoots,
    /// The certificate chains to this CA, and names the host.
    Ca(MqttCertBytes),
    /// The SHA-256 of the certificate's DER SubjectPublicKeyInfo. Neither the chain nor
    /// the name is checked.
    PinnedKey([u8; 32]),
}

/// The device's own certificate and key, for mTLS.
#[derive(Clone, PartialEq, Eq)]
pub struct MqttClientIdentity {
    pub certificate: MqttCertBytes,
    pub private_key: MqttCertBytes,
}

impl core::fmt::Debug for MqttClientIdentity {
    // Never prints the key.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("MqttClientIdentity")
            .field("certificate", &self.certificate.len())
            .finish_non_exhaustive()
    }
}

/// The broker the MQTT driver connects to.
#[derive(Clone, PartialEq, Eq)]
pub struct MqttBroker {
    /// The URL, as set.
    pub url: String,
    pub host: String,
    pub port: u16,
    /// Empty for none.
    pub username: String,
    /// Empty for none.
    pub password: String,
    /// `None` for `mqtt://` (plain TCP), set for `mqtts://`.
    pub trust: Option<MqttTrust>,
    /// mTLS, `mqtts://` only.
    pub client: Option<MqttClientIdentity>,
}

impl MqttBroker {
    /// `mqtts://`.
    pub fn tls(&self) -> bool {
        self.trust.is_some()
    }
}

impl core::fmt::Debug for MqttBroker {
    // Never prints the password or the key.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("MqttBroker")
            .field("url", &self.url)
            .field("username", &self.username)
            .field("tls", &self.tls())
            .field("mtls", &self.client.is_some())
            .finish_non_exhaustive()
    }
}

struct BrokerSettings {
    /// From `config.toml`, used while nothing is set over BLE.
    built_in: Option<MqttBroker>,
    /// Set over BLE.
    stored: Option<MqttBroker>,
}

static SETTINGS: Mutex<CriticalSectionRawMutex, RefCell<BrokerSettings>> =
    Mutex::new(RefCell::new(BrokerSettings {
        built_in: None,
        stored: None,
    }));

/// Bumped whenever the broker the driver should use changes.
static GENERATION: AtomicU32 = AtomicU32::new(0);
static CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// The board restored what it stored (or had nothing): the driver may start.
static READY: AtomicBool = AtomicBool::new(false);
static READY_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static TLS_SUPPORTED: AtomicBool = AtomicBool::new(false);
static TLS_REQUIRED: AtomicBool = AtomicBool::new(false);
static CONNECTION: AtomicI32 = AtomicI32::new(proto::MqttBrokerConnection::NotConfigured as i32);

/// The stored settings the board has to persist ([`encode_mqtt_broker`]), empty to erase
/// them. Only the latest value matters.
static TO_STORE: Signal<CriticalSectionRawMutex, Vec<u8>> = Signal::new();

fn changed() {
    GENERATION.fetch_add(1, Ordering::Relaxed);
    CHANGED.signal(());
    crate::can_access::CAN_ACCESS_CHANGED.signal(());
}

// ── The board's side ──────────────────────────────────────────────────────────

/// Which TLS the board can do: `supported` when the firmware has TLS (`mqtts://`),
/// `required` when the device has LTE, so only a `mqtts://` broker is accepted. Called once
/// at boot, before [`set_builtin_mqtt_broker`].
pub fn set_mqtt_tls_support(supported: bool, required: bool) {
    TLS_SUPPORTED.store(supported, Ordering::Relaxed);
    TLS_REQUIRED.store(required, Ordering::Relaxed);
}

/// The broker compiled into the firmware (`[network.mqtt]`), a development default used
/// while none is set over BLE. `tls` is `Some` for a `mqtts://` URL: the CA it trusts and
/// the client certificate, in PEM. Returns `false` (and uses no built-in broker) if the URL
/// doesn't parse.
pub fn set_builtin_mqtt_broker(
    url: &str,
    username: &str,
    password: &str,
    tls: Option<crate::MqttTls>,
) -> bool {
    let Some((tls_url, host, port)) = parse_broker_url(url) else {
        return false;
    };
    if tls_url != tls.is_some() {
        return false;
    }
    let broker = MqttBroker {
        url: url.into(),
        host,
        port,
        username: username.into(),
        password: password.into(),
        trust: tls.map(|t| MqttTrust::Ca(MqttCertBytes::Pem(t.ca_pem))),
        client: tls.and_then(|t| t.client).map(|c| MqttClientIdentity {
            certificate: MqttCertBytes::Pem(c.cert_pem),
            private_key: MqttCertBytes::Pem(c.key_pem),
        }),
    };
    SETTINGS.lock(|s| s.borrow_mut().built_in = Some(broker));
    changed();
    true
}

/// The broker to connect to: the one set over BLE, else the built-in one. `None` while
/// there is none (the relay is off).
pub fn mqtt_broker() -> Option<MqttBroker> {
    SETTINGS.lock(|s| {
        let s = s.borrow();
        s.stored.clone().or_else(|| s.built_in.clone())
    })
}

/// Changes whenever [`mqtt_broker`] does: the driver compares it with the one it connected
/// with.
pub fn mqtt_broker_generation() -> u32 {
    GENERATION.load(Ordering::Relaxed)
}

/// Waits for the next change of [`mqtt_broker`]. One waiter: the MQTT driver.
pub async fn mqtt_broker_changed() {
    CHANGED.wait().await
}

/// How long new settings must stay unchanged before the driver reconnects to them. One
/// save in the app is two commands (the broker, then its client certificate), and a
/// handshake begun between them would only be dropped.
pub const MQTT_BROKER_SETTLE: embassy_time::Duration = embassy_time::Duration::from_millis(1500);

/// Waits until [`mqtt_broker`] has stayed the same for [`MQTT_BROKER_SETTLE`]. For the
/// driver, after a change.
pub async fn mqtt_broker_settled() {
    use embassy_futures::select::{Either, select};
    loop {
        let generation = mqtt_broker_generation();
        let changed = async {
            while mqtt_broker_generation() == generation {
                mqtt_broker_changed().await;
            }
        };
        let quiet = embassy_time::Timer::after(MQTT_BROKER_SETTLE);
        if let Either::First(()) = select(quiet, changed).await {
            return;
        }
    }
}

/// Waits until the board restored the stored settings ([`restore_mqtt_broker`]), so the
/// driver doesn't connect to the built-in broker first.
pub async fn mqtt_broker_ready() {
    while !READY.load(Ordering::Acquire) {
        READY_SIGNAL.wait().await;
    }
}

/// How the driver's last connection went. Reported to the app (`MqttBrokerState`), and
/// republished when it changes.
pub fn set_mqtt_broker_connection(connection: proto::MqttBrokerConnection) {
    let old = CONNECTION.swap(connection as i32, Ordering::Relaxed);
    if old != connection as i32 {
        crate::can_access::CAN_ACCESS_CHANGED.signal(());
    }
}

/// What the app reads back (`SystemState.mqtt_broker`). Never the password or the key.
pub fn mqtt_broker_state() -> proto::MqttBrokerState {
    let (source, broker) = SETTINGS.lock(|s| {
        let s = s.borrow();
        match (&s.stored, &s.built_in) {
            (Some(b), _) => (proto::MqttBrokerSource::SetOverBle, Some(b.clone())),
            (None, Some(b)) => (proto::MqttBrokerSource::BuiltIn, Some(b.clone())),
            (None, None) => (proto::MqttBrokerSource::None, None),
        }
    });
    let connection = if broker.is_none() {
        proto::MqttBrokerConnection::NotConfigured as i32
    } else {
        CONNECTION.load(Ordering::Relaxed)
    };
    let mut state = proto::MqttBrokerState {
        source: Some(source as i32),
        connection: Some(connection),
        tls_supported: Some(TLS_SUPPORTED.load(Ordering::Relaxed)),
        tls_required: Some(TLS_REQUIRED.load(Ordering::Relaxed)),
        ..Default::default()
    };
    if let Some(b) = broker {
        let (kind, fingerprint) = match &b.trust {
            None => (proto::MqttBrokerTrustKind::None, None),
            Some(MqttTrust::PublicRoots) => (proto::MqttBrokerTrustKind::PublicRoots, None),
            Some(MqttTrust::Ca(MqttCertBytes::Der(der))) => (
                proto::MqttBrokerTrustKind::CaCertificate,
                Some(Sha256::digest(der).to_vec()),
            ),
            // A built-in PEM CA: no fingerprint to compare with the phone's.
            Some(MqttTrust::Ca(MqttCertBytes::Pem(_))) => {
                (proto::MqttBrokerTrustKind::CaCertificate, None)
            }
            Some(MqttTrust::PinnedKey(hash)) => (
                proto::MqttBrokerTrustKind::PinnedPublicKey,
                Some(hash.to_vec()),
            ),
        };
        state.url = Some(b.url);
        state.username = Some(b.username);
        state.password_set = Some(!b.password.is_empty());
        state.trust_kind = Some(kind as i32);
        state.trust_fingerprint = fingerprint;
        state.client_certificate_set = Some(b.client.is_some());
    }
    state
}

// ── Commands (BLE only, from a validated phone) ───────────────────────────────

/// Why broker settings were refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum BrokerError {
    NotValidated,
    Refused(proto::MqttBrokerRefusalReason),
}

impl BrokerError {
    pub(crate) fn message(self) -> &'static str {
        use proto::MqttBrokerRefusalReason as R;
        match self {
            Self::NotValidated => {
                "command rejected: only a phone validated in this car can set the broker"
            }
            Self::Refused(reason) => match reason {
                R::InvalidUrl => "command rejected: the broker URL is invalid",
                R::TlsRequired => {
                    "command rejected: this device has LTE and needs a mqtts:// broker"
                }
                R::TlsNotSupported => "command rejected: this firmware was built without TLS",
                R::InvalidTrust => {
                    "command rejected: mqtts:// needs a trust mode, mqtt:// takes none"
                }
                R::InvalidCertificate => "command rejected: the certificate is invalid",
                R::InvalidPinnedKey => "command rejected: the pinned key hash must be 32 bytes",
                R::InvalidPrivateKey => "command rejected: the private key is invalid",
                R::NoTlsBroker => {
                    "command rejected: a client certificate needs a mqtts:// broker set over BLE"
                }
                R::InvalidLogin => "command rejected: the username or the password is too long",
                R::StorageFailed => "command failed: the settings couldn't be stored",
                R::Unspecified => "command rejected",
            },
        }
    }

    /// The refusal data the app gets, if any.
    pub(crate) fn refusal(self) -> Option<proto::MqttBrokerRefusal> {
        match self {
            Self::NotValidated => None,
            Self::Refused(reason) => Some(proto::MqttBrokerRefusal {
                reason: reason as i32,
            }),
        }
    }
}

fn refused(reason: proto::MqttBrokerRefusalReason) -> BrokerError {
    BrokerError::Refused(reason)
}

/// Checks `cmd` and turns it into a broker, keeping `previous`'s password when `cmd` has
/// none, and its client certificate. Pure: no global state.
fn broker_from_command(
    cmd: &proto::SetMqttBrokerCommand,
    previous: Option<&MqttBroker>,
    tls_supported: bool,
    tls_required: bool,
) -> Result<MqttBroker, BrokerError> {
    use proto::MqttBrokerRefusalReason as R;
    use proto::mqtt_broker_trust::Mode;

    if cmd.url.len() > MQTT_MAX_URL_BYTES {
        return Err(refused(R::InvalidUrl));
    }
    let (tls, host, port) = parse_broker_url(&cmd.url).ok_or(refused(R::InvalidUrl))?;
    if !tls && tls_required {
        return Err(refused(R::TlsRequired));
    }
    if tls && !tls_supported {
        return Err(refused(R::TlsNotSupported));
    }
    let password = match &cmd.password {
        Some(p) => p.clone(),
        None => previous.map(|p| p.password.clone()).unwrap_or_default(),
    };
    if cmd.username.len() > MQTT_MAX_USERNAME_BYTES || password.len() > MQTT_MAX_PASSWORD_BYTES {
        return Err(refused(R::InvalidLogin));
    }
    let mode = cmd.trust.as_ref().and_then(|t| t.mode.as_ref());
    let trust = match (tls, mode) {
        (false, None) => None,
        (false, Some(_)) | (true, None) => return Err(refused(R::InvalidTrust)),
        (true, Some(Mode::PublicRoots(_))) => Some(MqttTrust::PublicRoots),
        (true, Some(Mode::CaCertificateDer(der))) => {
            if der.len() > MQTT_MAX_CA_CERTIFICATE_BYTES || certificate_spki(der).is_none() {
                return Err(refused(R::InvalidCertificate));
            }
            Some(MqttTrust::Ca(MqttCertBytes::Der(der.clone())))
        }
        (true, Some(Mode::PinnedPublicKeySha256(hash))) => Some(MqttTrust::PinnedKey(
            hash.as_slice()
                .try_into()
                .map_err(|_| refused(R::InvalidPinnedKey))?,
        )),
    };
    // A client certificate only goes with TLS, and with settings set over BLE.
    let client = if tls {
        previous.and_then(|p| p.client.clone())
    } else {
        None
    };
    Ok(MqttBroker {
        url: cmd.url.clone(),
        host,
        port,
        username: cmd.username.clone(),
        password,
        trust,
        client,
    })
}

/// Checks a client certificate and key, and returns them. Both empty removes the client
/// certificate (`Ok(None)`).
fn client_identity_from_command(
    cmd: &proto::SetMqttClientCertificateCommand,
) -> Result<Option<MqttClientIdentity>, BrokerError> {
    use proto::MqttBrokerRefusalReason as R;
    if cmd.certificate_der.is_empty() && cmd.private_key_der.is_empty() {
        return Ok(None);
    }
    if cmd.certificate_der.len() > MQTT_MAX_CLIENT_CERTIFICATE_BYTES
        || certificate_spki(&cmd.certificate_der).is_none()
    {
        return Err(refused(R::InvalidCertificate));
    }
    // Whether the key matches the certificate shows when connecting (TLS_FAILED).
    if cmd.private_key_der.len() > MQTT_MAX_CLIENT_PRIVATE_KEY_BYTES
        || !is_der_sequence(&cmd.private_key_der)
    {
        return Err(refused(R::InvalidPrivateKey));
    }
    Ok(Some(MqttClientIdentity {
        certificate: MqttCertBytes::Der(cmd.certificate_der.clone()),
        private_key: MqttCertBytes::Der(cmd.private_key_der.clone()),
    }))
}

fn stored_broker() -> Option<MqttBroker> {
    SETTINGS.lock(|s| s.borrow().stored.clone())
}

fn replace_stored(broker: Option<MqttBroker>) {
    SETTINGS.lock(|s| s.borrow_mut().stored = broker);
    TO_STORE.signal(encode_mqtt_broker());
    set_mqtt_broker_connection(proto::MqttBrokerConnection::Connecting);
    changed();
}

/// `SetMqttBrokerCommand` from `source_device_id` (stamped by the BLE transport).
pub(crate) fn set_mqtt_broker(
    source_device_id: &[u8],
    cmd: &proto::SetMqttBrokerCommand,
) -> Result<(), BrokerError> {
    if !crate::phone_trust::is_phone_validated(source_device_id) {
        return Err(BrokerError::NotValidated);
    }
    let broker = broker_from_command(
        cmd,
        stored_broker().as_ref(),
        TLS_SUPPORTED.load(Ordering::Relaxed),
        TLS_REQUIRED.load(Ordering::Relaxed),
    )?;
    replace_stored(Some(broker));
    Ok(())
}

/// `ClearMqttBrokerCommand` from `source_device_id`.
pub(crate) fn clear_mqtt_broker(source_device_id: &[u8]) -> Result<(), BrokerError> {
    if !crate::phone_trust::is_phone_validated(source_device_id) {
        return Err(BrokerError::NotValidated);
    }
    if stored_broker().is_some() {
        replace_stored(None);
    }
    Ok(())
}

/// `SetMqttClientCertificateCommand` from `source_device_id`.
pub(crate) fn set_mqtt_client_certificate(
    source_device_id: &[u8],
    cmd: &proto::SetMqttClientCertificateCommand,
) -> Result<(), BrokerError> {
    if !crate::phone_trust::is_phone_validated(source_device_id) {
        return Err(BrokerError::NotValidated);
    }
    let Some(mut broker) = stored_broker().filter(|b| b.tls()) else {
        return Err(refused(proto::MqttBrokerRefusalReason::NoTlsBroker));
    };
    broker.client = client_identity_from_command(cmd)?;
    replace_stored(Some(broker));
    Ok(())
}

/// Forgets the settings set over BLE, for the bond reset: the device goes back to the
/// built-in broker. The board erases what it stored itself.
pub fn clear_mqtt_broker_settings() {
    SETTINGS.lock(|s| s.borrow_mut().stored = None);
    changed();
}

// ── Persistence ───────────────────────────────────────────────────────────────

fn push_bytes(out: &mut Vec<u8>, bytes: &[u8]) {
    out.extend_from_slice(&(bytes.len() as u16).to_le_bytes());
    out.extend_from_slice(bytes);
}

fn take<'a>(rest: &mut &'a [u8], len: usize) -> Option<&'a [u8]> {
    if rest.len() < len {
        return None;
    }
    let (head, tail) = rest.split_at(len);
    *rest = tail;
    Some(head)
}

fn take_bytes<'a>(rest: &mut &'a [u8]) -> Option<&'a [u8]> {
    let len = u16::from_le_bytes(take(rest, 2)?.try_into().ok()?) as usize;
    take(rest, len)
}

fn take_string(rest: &mut &[u8]) -> Option<String> {
    core::str::from_utf8(take_bytes(rest)?)
        .ok()
        .map(String::from)
}

/// The settings set over BLE, in the format the board stores: version, URL, username,
/// password, trust (kind, then its bytes), then the client certificate and key (empty when
/// there is none), each with a 2-byte length. Empty when nothing is set over BLE. Holds the
/// password and the private key: the board keeps it in its own flash only.
pub fn encode_mqtt_broker() -> Vec<u8> {
    let Some(b) = stored_broker() else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity(64 + b.url.len());
    out.push(BROKER_FORMAT_VERSION);
    push_bytes(&mut out, b.url.as_bytes());
    push_bytes(&mut out, b.username.as_bytes());
    push_bytes(&mut out, b.password.as_bytes());
    match &b.trust {
        None => out.push(0),
        Some(MqttTrust::PublicRoots) => out.push(1),
        Some(MqttTrust::Ca(MqttCertBytes::Der(der))) => {
            out.push(2);
            push_bytes(&mut out, der);
        }
        // Only the built-in broker has PEM, and it isn't stored.
        Some(MqttTrust::Ca(MqttCertBytes::Pem(_))) => return Vec::new(),
        Some(MqttTrust::PinnedKey(hash)) => {
            out.push(3);
            out.extend_from_slice(hash);
        }
    }
    match &b.client {
        Some(MqttClientIdentity {
            certificate: MqttCertBytes::Der(cert),
            private_key: MqttCertBytes::Der(key),
        }) => {
            push_bytes(&mut out, cert);
            push_bytes(&mut out, key);
        }
        _ => {
            push_bytes(&mut out, &[]);
            push_bytes(&mut out, &[]);
        }
    }
    out
}

fn decode_mqtt_broker(bytes: &[u8]) -> Option<MqttBroker> {
    let mut rest = bytes;
    if take(&mut rest, 1)?[0] != BROKER_FORMAT_VERSION {
        return None;
    }
    let url = take_string(&mut rest)?;
    let (tls, host, port) = parse_broker_url(&url)?;
    let username = take_string(&mut rest)?;
    let password = take_string(&mut rest)?;
    let trust = match take(&mut rest, 1)?[0] {
        0 => None,
        1 => Some(MqttTrust::PublicRoots),
        2 => Some(MqttTrust::Ca(MqttCertBytes::Der(
            take_bytes(&mut rest)?.to_vec(),
        ))),
        3 => Some(MqttTrust::PinnedKey(take(&mut rest, 32)?.try_into().ok()?)),
        _ => return None,
    };
    if trust.is_some() != tls {
        return None;
    }
    let cert = take_bytes(&mut rest)?;
    let key = take_bytes(&mut rest)?;
    let client = (!cert.is_empty() && !key.is_empty()).then(|| MqttClientIdentity {
        certificate: MqttCertBytes::Der(cert.to_vec()),
        private_key: MqttCertBytes::Der(key.to_vec()),
    });
    rest.is_empty().then_some(MqttBroker {
        url,
        host,
        port,
        username,
        password,
        trust,
        client,
    })
}

/// Loads the settings the board persisted ([`encode_mqtt_broker`]), empty if none, and
/// lets the driver start ([`mqtt_broker_ready`]). Called once at boot. Anything malformed
/// reads as no settings. Returns whether any were restored.
pub fn restore_mqtt_broker(bytes: &[u8]) -> bool {
    let broker = decode_mqtt_broker(bytes);
    let restored = broker.is_some();
    SETTINGS.lock(|s| s.borrow_mut().stored = broker);
    changed();
    READY.store(true, Ordering::Release);
    READY_SIGNAL.signal(());
    restored
}

/// Waits for the next change the board has to persist: the encoded settings, empty to
/// erase them.
pub async fn mqtt_broker_to_store() -> Vec<u8> {
    TO_STORE.wait().await
}

/// Non-blocking [`mqtt_broker_to_store`]: `None` if nothing is pending.
pub fn try_take_mqtt_broker_to_store() -> Option<Vec<u8>> {
    TO_STORE.try_take()
}

/// Clears every setting and flag. For tests only.
pub fn reset_mqtt_broker_for_tests() {
    SETTINGS.lock(|s| {
        let mut s = s.borrow_mut();
        s.built_in = None;
        s.stored = None;
    });
    READY.store(false, Ordering::Relaxed);
    TLS_SUPPORTED.store(false, Ordering::Relaxed);
    TLS_REQUIRED.store(false, Ordering::Relaxed);
    CONNECTION.store(
        proto::MqttBrokerConnection::NotConfigured as i32,
        Ordering::Relaxed,
    );
    TO_STORE.reset();
    CHANGED.reset();
}

// ── Parsing ───────────────────────────────────────────────────────────────────

/// Parses `mqtt://host[:port]` or `mqtts://host[:port]` into (TLS, host, port), with port
/// 1883 or 8883 by default. The host is a DNS name or an IPv4 address; nothing may follow
/// the port. `None` if it isn't one of these.
pub fn parse_broker_url(url: &str) -> Option<(bool, String, u16)> {
    let (tls, rest) = if let Some(r) = url.strip_prefix("mqtts://") {
        (true, r)
    } else if let Some(r) = url.strip_prefix("mqtt://") {
        (false, r)
    } else {
        return None;
    };
    let (host, port) = match rest.rsplit_once(':') {
        Some((host, port)) => {
            if port.is_empty() || !port.bytes().all(|b| b.is_ascii_digit()) {
                return None;
            }
            let port: u16 = port.parse().ok()?;
            (host, port)
        }
        None => (rest, if tls { 8883 } else { 1883 }),
    };
    let valid_host = !host.is_empty()
        && host.len() <= 253
        && !host.starts_with(['.', '-'])
        && !host.ends_with('-')
        && !host.contains("..")
        && host
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'.' || b == b'-');
    (valid_host && port != 0).then(|| (tls, String::from(host), port))
}

/// One DER element: (tag, the whole element, its contents), and what follows it.
fn der_element(bytes: &[u8]) -> Option<(u8, &[u8], &[u8], &[u8])> {
    let tag = *bytes.first()?;
    let first = *bytes.get(1)?;
    let (len, header) = if first < 0x80 {
        (first as usize, 2)
    } else {
        let n = (first & 0x7f) as usize;
        if n == 0 || n > 3 {
            return None;
        }
        let mut len = 0usize;
        for i in 0..n {
            len = (len << 8) | *bytes.get(2 + i)? as usize;
        }
        (len, 2 + n)
    };
    let end = header.checked_add(len)?;
    if bytes.len() < end {
        return None;
    }
    Some((tag, &bytes[..end], &bytes[header..end], &bytes[end..]))
}

/// `bytes` is exactly one DER SEQUENCE.
fn is_der_sequence(bytes: &[u8]) -> bool {
    matches!(der_element(bytes), Some((0x30, _, _, rest)) if rest.is_empty())
}

/// The fields of an X.509 certificate in DER that are read here: its subject and its
/// SubjectPublicKeyInfo, each a whole DER element. `None` if it doesn't have the shape of
/// a certificate.
fn certificate_fields(cert_der: &[u8]) -> Option<(&[u8], &[u8])> {
    let (tag, _, cert, rest) = der_element(cert_der)?;
    if tag != 0x30 || !rest.is_empty() {
        return None;
    }
    let (tag, _, tbs, _) = der_element(cert)?;
    if tag != 0x30 {
        return None;
    }
    let mut rest = tbs;
    // [0] EXPLICIT version, optional.
    let (tag, _, _, after) = der_element(rest)?;
    if tag == 0xa0 {
        rest = after;
    }
    // serialNumber, signature, issuer, validity.
    for expected in [0x02, 0x30, 0x30, 0x30] {
        let (tag, _, _, after) = der_element(rest)?;
        if tag != expected {
            return None;
        }
        rest = after;
    }
    let (tag, subject, _, after) = der_element(rest)?;
    if tag != 0x30 {
        return None;
    }
    let (tag, spki, _, _) = der_element(after)?;
    (tag == 0x30).then_some((subject, spki))
}

/// The DER SubjectPublicKeyInfo of an X.509 certificate in DER, or `None` if it doesn't
/// have the shape of one.
pub fn certificate_spki(cert_der: &[u8]) -> Option<&[u8]> {
    certificate_fields(cert_der).map(|(_, spki)| spki)
}

/// The DER subject name of an X.509 certificate in DER (the whole SEQUENCE), to find the
/// root that issued a certificate by its issuer name.
pub fn certificate_subject(cert_der: &[u8]) -> Option<&[u8]> {
    certificate_fields(cert_der).map(|(subject, _)| subject)
}

/// The SHA-256 of a DER SubjectPublicKeyInfo: what `MqttTrust::PinnedKey` holds.
pub fn public_key_sha256(spki: &[u8]) -> [u8; 32] {
    Sha256::digest(spki).into()
}

/// The SHA-256 of a DER certificate's SubjectPublicKeyInfo: what
/// `MqttTrust::PinnedKey` holds.
pub fn certificate_public_key_sha256(cert_der: &[u8]) -> Option<[u8; 32]> {
    certificate_spki(cert_der).map(public_key_sha256)
}
