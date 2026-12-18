//! The device's WiFi network (docs/device-network.md in the contracts): the one network
//! the board joins, and whether it is on it.
//!
//! A validated phone sets it over BLE (`SetWifiNetworkCommand`, `ClearWifiNetworkCommand`,
//! handled by the dispatcher). That is the only way: no network is compiled into the
//! firmware, so WiFi stays off until a phone sets one. The phone can also ask the board to
//! scan for networks (`ScanWifiNetworksCommand`).
//!
//! The board's WiFi task stays dumb: it waits for [`wifi_network_ready`], takes
//! [`wifi_network`], reports how joining goes with [`set_wifi_connection`], and joins again
//! when [`wifi_network_changed`] fires. It scans when [`wifi_scan_requested`] fires and
//! hands the result to [`finish_wifi_scan`]. The board persists [`wifi_network_to_store`]
//! and gives it back with [`restore_wifi_network`] at boot.
//!
//! The password is write-only: never reported, never logged.

use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use portable_atomic::{AtomicBool, AtomicI32, AtomicU32, Ordering};

use crate::proto;

include!(concat!(env!("OUT_DIR"), "/wifi_settings.rs"));

/// Format version of [`encode_wifi_network`]; an unknown one reads as no network.
const WIFI_FORMAT_VERSION: u8 = 1;

/// The network the board joins.
#[derive(Clone, PartialEq, Eq)]
pub struct WifiNetwork {
    pub ssid: String,
    /// Empty for an open network.
    pub password: String,
}

impl core::fmt::Debug for WifiNetwork {
    // Never prints the password.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("WifiNetwork")
            .field("ssid", &self.ssid)
            .field("open", &self.password.is_empty())
            .finish_non_exhaustive()
    }
}

/// A network the board's scan found, before [`finish_wifi_scan`] sorts and trims them.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScannedWifiNetwork {
    pub ssid: String,
    pub rssi_dbm: i32,
    /// Needs a password.
    pub secured: bool,
    /// Enterprise, WEP or another security the board can't join.
    pub unsupported: bool,
}

/// The board has WiFi ([`set_wifi_supported`]). Without it, `SystemState.wifi` isn't sent
/// and the commands are refused.
static SUPPORTED: AtomicBool = AtomicBool::new(false);

/// The network set over BLE, `None` while there is none (WiFi off).
static SETTINGS: Mutex<CriticalSectionRawMutex, RefCell<Option<WifiNetwork>>> =
    Mutex::new(RefCell::new(None));

/// Bumped whenever the network the board should join changes.
static GENERATION: AtomicU32 = AtomicU32::new(0);
static CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// The board restored what it stored (or had nothing): its WiFi task may start.
static READY: AtomicBool = AtomicBool::new(false);
static READY_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// What the board reported about joining, with the signal and address while connected.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Link {
    connection: proto::WifiConnection,
    rssi_dbm: Option<i32>,
    ip_address: Option<String>,
}

static LINK: Mutex<CriticalSectionRawMutex, RefCell<Link>> = Mutex::new(RefCell::new(Link {
    connection: proto::WifiConnection::NotConfigured,
    rssi_dbm: None,
    ip_address: None,
}));

/// The stored network the board has to persist ([`encode_wifi_network`]), empty to erase
/// it. Only the latest value matters.
static TO_STORE: Signal<CriticalSectionRawMutex, Vec<u8>> = Signal::new();

/// The scans the phone asked for and not answered yet, by `message_id`. A scan already
/// running answers every request queued while it ran.
static SCAN_PENDING: Mutex<CriticalSectionRawMutex, RefCell<Vec<u64>>> =
    Mutex::new(RefCell::new(Vec::new()));
static SCAN_REQUESTED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// Most scan requests waiting at once; more are refused, the phone retries.
const MAX_PENDING_SCANS: usize = 4;

/// The LTE uplink's status ([`set_lte_connection`]); unspecified on a board without LTE.
static LTE_CONNECTION: AtomicI32 = AtomicI32::new(proto::LteConnection::Unspecified as i32);
/// `i32::MIN` while the modem reported no signal.
static LTE_RSSI: AtomicI32 = AtomicI32::new(i32::MIN);

fn state_changed() {
    crate::can_access::CAN_ACCESS_CHANGED.signal(());
}

fn changed() {
    GENERATION.fetch_add(1, Ordering::Relaxed);
    CHANGED.signal(());
    state_changed();
}

// ── The board's side ──────────────────────────────────────────────────────────

/// The board has WiFi. Called once at boot, before [`restore_wifi_network`].
pub fn set_wifi_supported(supported: bool) {
    SUPPORTED.store(supported, Ordering::Relaxed);
    state_changed();
}

fn supported() -> bool {
    SUPPORTED.load(Ordering::Relaxed)
}

/// The network to join: the one set over BLE. `None` while there is none (WiFi off).
pub fn wifi_network() -> Option<WifiNetwork> {
    SETTINGS.lock(|s| s.borrow().clone())
}

/// Changes whenever [`wifi_network`] does: the WiFi task compares it with the one it
/// joined.
pub fn wifi_network_generation() -> u32 {
    GENERATION.load(Ordering::Relaxed)
}

/// The network to join and its [`wifi_network_generation`], for the board's WiFi task
/// before each join. Clears a pending [`wifi_network_changed`]: what it announced is what
/// this returns, so the join that follows isn't thrown away at once.
pub fn take_wifi_network() -> (Option<WifiNetwork>, u32) {
    CHANGED.reset();
    let generation = wifi_network_generation();
    (wifi_network(), generation)
}

/// Waits for the next change of [`wifi_network`]. One waiter: the board's WiFi task.
pub async fn wifi_network_changed() {
    CHANGED.wait().await
}

/// Waits until the board restored the stored network ([`restore_wifi_network`]).
pub async fn wifi_network_ready() {
    while !READY.load(Ordering::Acquire) {
        READY_SIGNAL.wait().await;
    }
}

/// How joining goes, with the signal and the IPv4 address while connected. Reported to
/// the app (`WifiState`), and republished when it changes.
pub fn set_wifi_connection(
    connection: proto::WifiConnection,
    rssi_dbm: Option<i32>,
    ip_address: Option<&str>,
) {
    let link = Link {
        connection,
        rssi_dbm,
        ip_address: ip_address.map(String::from),
    };
    let changed = LINK.lock(|l| {
        let mut l = l.borrow_mut();
        if *l == link {
            return false;
        }
        *l = link;
        true
    });
    if changed {
        state_changed();
    }
}

/// What the app reads back (`SystemState.wifi`), `None` on a board without WiFi. Never
/// the password.
pub fn wifi_state() -> Option<proto::WifiState> {
    if !supported() {
        return None;
    }
    let network = wifi_network();
    let link = LINK.lock(|l| l.borrow().clone());
    let Some(network) = network else {
        return Some(proto::WifiState {
            connection: Some(proto::WifiConnection::NotConfigured as i32),
            ..Default::default()
        });
    };
    let connected = link.connection == proto::WifiConnection::Connected;
    Some(proto::WifiState {
        ssid: Some(network.ssid),
        password_set: Some(!network.password.is_empty()),
        connection: Some(link.connection as i32),
        rssi_dbm: link.rssi_dbm.filter(|_| connected),
        ip_address: link.ip_address.filter(|_| connected),
    })
}

/// The LTE uplink's status, from the board's modem task. Republished when it changes.
pub fn set_lte_connection(connection: proto::LteConnection, rssi_dbm: Option<i32>) {
    let old_connection = LTE_CONNECTION.swap(connection as i32, Ordering::Relaxed);
    let rssi = rssi_dbm.unwrap_or(i32::MIN);
    let old_rssi = LTE_RSSI.swap(rssi, Ordering::Relaxed);
    if old_connection != connection as i32 || old_rssi != rssi {
        state_changed();
    }
}

/// What the app reads back (`SystemState.lte`), `None` on a board without LTE (one that
/// never reported it).
pub fn lte_state() -> Option<proto::LteState> {
    let connection = LTE_CONNECTION.load(Ordering::Relaxed);
    if connection == proto::LteConnection::Unspecified as i32 {
        return None;
    }
    let rssi = LTE_RSSI.load(Ordering::Relaxed);
    Some(proto::LteState {
        connection: Some(connection),
        rssi_dbm: (rssi != i32::MIN).then_some(rssi),
    })
}

// ── Commands (BLE only, from a validated phone) ───────────────────────────────

/// Why a WiFi command was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum WifiError {
    NotValidated,
    Refused(proto::WifiRefusalReason),
    /// Too many scans waiting.
    Busy,
}

impl WifiError {
    pub(crate) fn message(self) -> &'static str {
        use proto::WifiRefusalReason as R;
        match self {
            Self::NotValidated => {
                "command rejected: only a phone validated in this car can change the WiFi network"
            }
            Self::Busy => "command failed: a WiFi scan is already running, try again",
            Self::Refused(reason) => match reason {
                R::InvalidSsid => "command rejected: the WiFi network name is invalid",
                R::InvalidPassword => "command rejected: the WiFi password is invalid",
                R::NotSupported => "command rejected: this device has no WiFi",
                R::StorageFailed => "command failed: the WiFi network couldn't be stored",
                R::Unspecified => "command rejected",
            },
        }
    }

    /// The refusal data the app gets, if any.
    pub(crate) fn refusal(self) -> Option<proto::WifiRefusal> {
        match self {
            Self::NotValidated | Self::Busy => None,
            Self::Refused(reason) => Some(proto::WifiRefusal {
                reason: reason as i32,
            }),
        }
    }
}

fn refused(reason: proto::WifiRefusalReason) -> WifiError {
    WifiError::Refused(reason)
}

/// Checks `cmd` and turns it into a network, keeping `previous`'s password when `cmd` has
/// none and names the same SSID. Pure: no global state.
fn network_from_command(
    cmd: &proto::SetWifiNetworkCommand,
    previous: Option<&WifiNetwork>,
) -> Result<WifiNetwork, WifiError> {
    use proto::WifiRefusalReason as R;
    if cmd.ssid.is_empty() || cmd.ssid.len() > WIFI_MAX_SSID_BYTES || cmd.ssid.contains('\0') {
        return Err(refused(R::InvalidSsid));
    }
    let password = match &cmd.password {
        Some(p) => p.clone(),
        None => match previous {
            Some(p) if p.ssid == cmd.ssid => p.password.clone(),
            _ => return Err(refused(R::InvalidPassword)),
        },
    };
    if !password_is_valid(&password) {
        return Err(refused(R::InvalidPassword));
    }
    Ok(WifiNetwork {
        ssid: cmd.ssid.clone(),
        password,
    })
}

/// Empty (an open network), a WPA passphrase of 8 to 63 printable ASCII characters, or a
/// raw key of 64 hex digits.
fn password_is_valid(password: &str) -> bool {
    if password.is_empty() {
        return true;
    }
    let len = password.len();
    if len < WIFI_MIN_PASSWORD_BYTES || len > WIFI_MAX_PASSWORD_BYTES {
        return false;
    }
    if len == 64 {
        return password.bytes().all(|b| b.is_ascii_hexdigit());
    }
    password.bytes().all(|b| (0x20..0x7f).contains(&b))
}

fn replace_stored(network: Option<WifiNetwork>) {
    let connection = if network.is_some() {
        proto::WifiConnection::Connecting
    } else {
        proto::WifiConnection::NotConfigured
    };
    SETTINGS.lock(|s| *s.borrow_mut() = network);
    TO_STORE.signal(encode_wifi_network());
    set_wifi_connection(connection, None, None);
    changed();
}

/// `SetWifiNetworkCommand` from `source_device_id` (stamped by the BLE transport).
pub(crate) fn set_wifi_network(
    source_device_id: &[u8],
    cmd: &proto::SetWifiNetworkCommand,
) -> Result<(), WifiError> {
    if !crate::phone_trust::is_phone_validated(source_device_id) {
        return Err(WifiError::NotValidated);
    }
    if !supported() {
        return Err(refused(proto::WifiRefusalReason::NotSupported));
    }
    let network = network_from_command(cmd, wifi_network().as_ref())?;
    if wifi_network().as_ref() == Some(&network) {
        // The same network: nothing to store, and no reason to drop the connection.
        return Ok(());
    }
    replace_stored(Some(network));
    Ok(())
}

/// `ClearWifiNetworkCommand` from `source_device_id`.
pub(crate) fn clear_wifi_network(source_device_id: &[u8]) -> Result<(), WifiError> {
    if !crate::phone_trust::is_phone_validated(source_device_id) {
        return Err(WifiError::NotValidated);
    }
    if !supported() {
        return Err(refused(proto::WifiRefusalReason::NotSupported));
    }
    if wifi_network().is_some() {
        replace_stored(None);
    }
    Ok(())
}

/// Forgets the network set over BLE, for the bond reset: WiFi turns off. The board erases
/// what it stored itself.
pub fn clear_wifi_network_settings() {
    SETTINGS.lock(|s| *s.borrow_mut() = None);
    set_wifi_connection(proto::WifiConnection::NotConfigured, None, None);
    changed();
}

// ── Scanning ──────────────────────────────────────────────────────────────────

/// `ScanWifiNetworksCommand` from `source_device_id`: queues `message_id` for the board's
/// next scan, which [`finish_wifi_scan`] answers.
pub(crate) fn request_wifi_scan(source_device_id: &[u8], message_id: u64) -> Result<(), WifiError> {
    if !crate::phone_trust::is_phone_validated(source_device_id) {
        return Err(WifiError::NotValidated);
    }
    if !supported() {
        return Err(refused(proto::WifiRefusalReason::NotSupported));
    }
    SCAN_PENDING.lock(|p| {
        let mut p = p.borrow_mut();
        if p.len() >= MAX_PENDING_SCANS {
            return Err(WifiError::Busy);
        }
        p.push(message_id);
        Ok(())
    })?;
    SCAN_REQUESTED.signal(());
    Ok(())
}

/// Waits until a phone asks for a scan. One waiter: the board's WiFi task.
pub async fn wifi_scan_requested() {
    loop {
        if SCAN_PENDING.lock(|p| !p.borrow().is_empty()) {
            return;
        }
        SCAN_REQUESTED.wait().await;
    }
}

/// Whether a phone is waiting for a scan, for a board that only checks now and then.
pub fn wifi_scan_pending() -> bool {
    SCAN_PENDING.lock(|p| !p.borrow().is_empty())
}

/// The networks to answer with: hidden ones left out, one entry per SSID (its strongest
/// access point), strongest first, at most [`WIFI_MAX_SCAN_RESULTS`].
pub fn wifi_scan_answer(found: &[ScannedWifiNetwork]) -> proto::WifiNetworks {
    let mut networks: Vec<proto::WifiNetwork> = Vec::new();
    for n in found {
        if n.ssid.is_empty() || n.ssid.len() > WIFI_MAX_SSID_BYTES {
            continue;
        }
        let entry = proto::WifiNetwork {
            ssid: n.ssid.clone(),
            rssi_dbm: n.rssi_dbm,
            secured: n.secured,
            unsupported: n.unsupported,
        };
        match networks.iter_mut().find(|e| e.ssid == n.ssid) {
            // A supported access point beats an unsupported one with the same name, then
            // the stronger wins.
            Some(e) => {
                let better = (e.unsupported && !entry.unsupported)
                    || (e.unsupported == entry.unsupported && entry.rssi_dbm > e.rssi_dbm);
                if better {
                    *e = entry;
                }
            }
            None => networks.push(entry),
        }
    }
    networks.sort_by(|a, b| b.rssi_dbm.cmp(&a.rssi_dbm));
    networks.truncate(WIFI_MAX_SCAN_RESULTS);
    proto::WifiNetworks { networks }
}

/// The board's scan is done: answers every phone that asked for it, with the networks it
/// found, or a failure (`None`).
pub async fn finish_wifi_scan(found: Option<&[ScannedWifiNetwork]>) {
    let pending = SCAN_PENDING.lock(|p| core::mem::take(&mut *p.borrow_mut()));
    for message_id in pending {
        crate::dispatch::answer_wifi_scan(message_id, found.map(wifi_scan_answer)).await;
    }
}

// ── Persistence ───────────────────────────────────────────────────────────────

fn push_bytes(out: &mut Vec<u8>, bytes: &[u8]) {
    out.push(bytes.len() as u8);
    out.extend_from_slice(bytes);
}

fn take_string(rest: &mut &[u8]) -> Option<String> {
    let (&len, tail) = rest.split_first()?;
    let len = len as usize;
    if tail.len() < len {
        return None;
    }
    let (head, tail) = tail.split_at(len);
    *rest = tail;
    core::str::from_utf8(head).ok().map(String::from)
}

/// The network set over BLE, in the format the board stores: version, SSID, password,
/// each with a 1-byte length. Empty when none is set. Holds the password: the board keeps
/// it in its own flash only.
pub fn encode_wifi_network() -> Vec<u8> {
    let Some(n) = wifi_network() else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity(3 + n.ssid.len() + n.password.len());
    out.push(WIFI_FORMAT_VERSION);
    push_bytes(&mut out, n.ssid.as_bytes());
    push_bytes(&mut out, n.password.as_bytes());
    out
}

fn decode_wifi_network(bytes: &[u8]) -> Option<WifiNetwork> {
    let (&version, mut rest) = bytes.split_first()?;
    if version != WIFI_FORMAT_VERSION {
        return None;
    }
    let ssid = take_string(&mut rest)?;
    let password = take_string(&mut rest)?;
    let valid =
        !ssid.is_empty() && ssid.len() <= WIFI_MAX_SSID_BYTES && password_is_valid(&password);
    (rest.is_empty() && valid).then_some(WifiNetwork { ssid, password })
}

/// Loads the network the board persisted ([`encode_wifi_network`]), empty if none, and
/// lets the WiFi task start ([`wifi_network_ready`]). Called once at boot. Anything
/// malformed reads as no network. Returns whether one was restored.
pub fn restore_wifi_network(bytes: &[u8]) -> bool {
    let network = decode_wifi_network(bytes);
    let restored = network.is_some();
    let connection = if restored {
        proto::WifiConnection::Connecting
    } else {
        proto::WifiConnection::NotConfigured
    };
    SETTINGS.lock(|s| *s.borrow_mut() = network);
    set_wifi_connection(connection, None, None);
    // Not a change for the WiFi task, which only starts once this returns.
    GENERATION.fetch_add(1, Ordering::Relaxed);
    state_changed();
    READY.store(true, Ordering::Release);
    READY_SIGNAL.signal(());
    restored
}

/// Waits for the next change the board has to persist: the encoded network, empty to
/// erase it.
pub async fn wifi_network_to_store() -> Vec<u8> {
    TO_STORE.wait().await
}

/// Non-blocking [`wifi_network_to_store`]: `None` if nothing is pending.
pub fn try_take_wifi_network_to_store() -> Option<Vec<u8>> {
    TO_STORE.try_take()
}

/// Clears every setting and flag. For tests only.
pub fn reset_wifi_for_tests() {
    SETTINGS.lock(|s| *s.borrow_mut() = None);
    SUPPORTED.store(false, Ordering::Relaxed);
    READY.store(false, Ordering::Relaxed);
    LINK.lock(|l| {
        *l.borrow_mut() = Link {
            connection: proto::WifiConnection::NotConfigured,
            rssi_dbm: None,
            ip_address: None,
        }
    });
    SCAN_PENDING.lock(|p| p.borrow_mut().clear());
    LTE_CONNECTION.store(proto::LteConnection::Unspecified as i32, Ordering::Relaxed);
    LTE_RSSI.store(i32::MIN, Ordering::Relaxed);
    TO_STORE.reset();
    CHANGED.reset();
    SCAN_REQUESTED.reset();
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::string::ToString;

    fn cmd(ssid: &str, password: Option<&str>) -> proto::SetWifiNetworkCommand {
        proto::SetWifiNetworkCommand {
            ssid: ssid.to_string(),
            password: password.map(String::from),
        }
    }

    fn network(ssid: &str, password: &str) -> WifiNetwork {
        WifiNetwork {
            ssid: ssid.to_string(),
            password: password.to_string(),
        }
    }

    #[test]
    fn a_network_needs_a_valid_ssid() {
        use proto::WifiRefusalReason as R;
        assert_eq!(
            network_from_command(&cmd("", Some("")), None),
            Err(WifiError::Refused(R::InvalidSsid))
        );
        assert_eq!(
            network_from_command(&cmd(&"a".repeat(33), Some("")), None),
            Err(WifiError::Refused(R::InvalidSsid))
        );
        assert_eq!(
            network_from_command(&cmd(&"a".repeat(32), Some("")), None),
            Ok(network(&"a".repeat(32), ""))
        );
    }

    #[test]
    fn passwords_are_open_a_passphrase_or_a_raw_key() {
        assert!(password_is_valid(""));
        assert!(!password_is_valid("1234567"));
        assert!(password_is_valid("12345678"));
        assert!(password_is_valid(&"p".repeat(63)));
        assert!(password_is_valid(&"0123456789abcdEF".repeat(4)));
        assert!(!password_is_valid(&"g".repeat(64)));
        assert!(!password_is_valid(&"p".repeat(65)));
        assert!(!password_is_valid("caf\u{e9}1234"));
    }

    #[test]
    fn no_password_keeps_the_stored_one_for_the_same_ssid_only() {
        let stored = network("Home", "secret123");
        assert_eq!(
            network_from_command(&cmd("Home", None), Some(&stored)),
            Ok(stored.clone())
        );
        assert_eq!(
            network_from_command(&cmd("Cabin", None), Some(&stored)),
            Err(WifiError::Refused(
                proto::WifiRefusalReason::InvalidPassword
            ))
        );
        assert_eq!(
            network_from_command(&cmd("Home", Some("")), Some(&stored)),
            Ok(network("Home", ""))
        );
    }

    #[test]
    fn the_stored_format_round_trips() {
        SETTINGS.lock(|s| *s.borrow_mut() = Some(network("Home \u{1f3e0}", "secret123")));
        let bytes = encode_wifi_network();
        assert_eq!(
            decode_wifi_network(&bytes),
            Some(network("Home \u{1f3e0}", "secret123"))
        );
        // Truncated, trailing bytes, or another version: none.
        assert_eq!(decode_wifi_network(&bytes[..bytes.len() - 1]), None);
        let mut longer = bytes.clone();
        longer.push(0);
        assert_eq!(decode_wifi_network(&longer), None);
        let mut other = bytes.clone();
        other[0] = 2;
        assert_eq!(decode_wifi_network(&other), None);
        assert_eq!(decode_wifi_network(&[]), None);
        SETTINGS.lock(|s| *s.borrow_mut() = None);
    }

    fn scanned(ssid: &str, rssi_dbm: i32, unsupported: bool) -> ScannedWifiNetwork {
        ScannedWifiNetwork {
            ssid: ssid.to_string(),
            rssi_dbm,
            secured: true,
            unsupported,
        }
    }

    #[test]
    fn a_scan_answers_each_network_once_strongest_first() {
        let answer = wifi_scan_answer(&[
            scanned("Home", -70, false),
            scanned("", -30, false),
            scanned("Neighbour", -50, false),
            scanned("Home", -40, false),
            scanned("Office", -45, true),
            scanned("Office", -80, false),
        ]);
        let got: Vec<(&str, i32, bool)> = answer
            .networks
            .iter()
            .map(|n| (n.ssid.as_str(), n.rssi_dbm, n.unsupported))
            .collect();
        assert_eq!(
            got,
            [
                ("Home", -40, false),
                ("Neighbour", -50, false),
                ("Office", -80, false)
            ]
        );
    }

    #[test]
    fn a_scan_answers_at_most_the_limit() {
        let found: Vec<_> = (0..40)
            .map(|i| scanned(&alloc::format!("net{i}"), -i, false))
            .collect();
        let answer = wifi_scan_answer(&found);
        assert_eq!(answer.networks.len(), WIFI_MAX_SCAN_RESULTS);
        assert_eq!(answer.networks[0].ssid, "net0");
    }
}
