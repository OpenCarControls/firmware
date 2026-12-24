use alloc::vec::Vec;

// ── Shared Types ──────────────────────────────────────────────────────────────

/// Identifies which transport protocol an inbound command arrived on, allowing
/// the vehicle task to route the response back to the same transport.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Transport {
    Ble,
    /// A session of the secure channel, whichever transport carries its frames (see
    /// `secure_channel.rs`). Its messages go to its LAN connection's queue (`lan.rs`), or to
    /// `SECURE_TX_CHANNEL` for the relay.
    Secure(crate::secure_channel::SessionHandle),
}

/// A decoded inbound command payload forwarded to a vehicle task.
pub struct InboundCommand {
    /// Original `message_id` from `AppToDevice`, for matching the response.
    pub message_id: u64,
    /// Which transport delivered this command.
    pub transport: Transport,
    /// The transport-verified sender: the BLE source device, or the secure channel
    /// client's ID (a phone's `ble:` ID).
    pub source_device_id: Vec<u8>,
    /// Raw encoded bytes of the vehicle-specific command proto message.
    pub bytes: Vec<u8>,
    /// Set by the dispatcher for a command from a phone validated for this car: what the
    /// vehicle needs to send the command's frames ([`crate::CanTxFrame::command`]).
    pub authorization: Option<crate::can_tx::CommandAuthorization>,
}

/// A system command the dispatcher let through, for the board to act on.
#[derive(Clone, Debug, PartialEq)]
pub struct SystemRequest {
    /// Original `message_id` from `AppToDevice`. The board answers a phone management
    /// command with it once done (`answer_system_request`); a restart is answered already.
    pub message_id: u64,
    pub command: crate::proto::SystemCommand,
}

/// A CAN frame received from or to be sent on a CAN bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CanFrame {
    /// Index into the `[[can_buses]]` config array (0-based). Identifies which
    /// physical bus this frame belongs to.
    pub bus_id: u8,
    /// The CAN identifier (standard 11-bit or extended 29-bit).
    pub id: embedded_can::Id,
    /// Frame payload bytes.
    pub data: [u8; 8],
    /// Data length code — number of valid bytes in `data` (0–8).
    pub dlc: u8,
}

/// A CAN hardware acceptance filter. The frame passes if:
///   `(frame_id_raw & mask) == (filter_id_raw & mask)`
/// where `mask` bit = 1 means that bit must match.
/// Use `mask = 0x7FF` for exact standard-ID match, `mask = u32::MAX` for exact
/// extended-ID match, `mask = 0` to accept every frame on this bus.
pub struct CanFilter {
    /// Which bus this filter applies to (matches `CanFrame::bus_id`).
    pub bus_id: u8,
    /// The CAN identifier pattern to match against.
    pub id: embedded_can::Id,
    /// Acceptance mask — bits set to 1 must match between frame ID and filter ID.
    pub mask: u32,
}

/// Encoded vehicle state produced by the vehicle crate and consumed by
/// `publish_state_task` to build outbound `DeviceToApp` messages.
pub struct VehicleStatePayload {
    /// Encoded `BasicState` bytes — sent over BLE and the secure channel.
    pub basic: Vec<u8>,
    /// Encoded `AdvancedState` bytes — sent over BLE only.
    pub advanced: Vec<u8>,
    /// Uptime (ms) when the vehicle last received a frame from the car (one that matches
    /// its filters), `None` if it hasn't since boot or doesn't know. Sent as
    /// `VehicleState.car_data_age_ms` (docs/state-freshness.md in the contracts).
    pub car_data_at_ms: Option<u64>,
}

/// How old a basic state is, counted back from the time of the message that carries it
/// (`VehicleState.basic_state_unchanged_ms` and `car_data_age_ms`, docs/state-freshness.md
/// in the contracts).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StateAges {
    /// Time since the basic state last changed.
    pub basic_state_unchanged_ms: Option<u64>,
    /// Time since the car last sent a frame.
    pub car_data_age_ms: Option<u64>,
}
