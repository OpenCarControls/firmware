//! What each E-GMP command needs from the car before it may run. The generic check lives in
//! `core_interface` (`CommandRequirements`); this module declares the E-GMP requirements and
//! reports which commands are available. The table of requirements per command is in
//! `docs/commands.md`.
//!
//! Every command needs the device not to be read-only and the car to have been heard from
//! recently. Battery preconditioning and the charge limits add their own requirements; the
//! other commands aren't implemented yet (firmware#37 to #41), and each one's PR adds the requirements it has, here,
//! with its minimum interval between two runs (`CommandRequirements::min_interval`).

use alloc::vec::Vec;
use core_interface::{
    ActivityClock, Availability, CommandKind, CommandRequirements, Rejection, RepeatGuard,
    Requirement, Snapshot, report_command_availability,
};
use embassy_time::Duration;

use crate::CAR_STATE;
use crate::EgmpCarState;
use crate::proto::{
    self, advanced_state::Gear, basic_command::Action, charge_limit_command::ChargerType,
};

/// When a CAN frame that matched the vehicle filters last arrived (touched by `can_rx_task`).
/// Any matching frame counts, not only the ones that feed the fact a command needs; this is
/// the "is the bus alive" input, not a per-signal age (see firmware#11).
pub(crate) static CAR_ACTIVITY: ActivityClock = ActivityClock::new();

/// When each command was last admitted, for the minimum interval between two runs.
pub(crate) static COMMAND_REPEATS: RepeatGuard = RepeatGuard::new();

/// A command is refused when the car has been silent for longer than this. The car sends
/// several of the filtered messages every second while awake, so a gap this long means it is
/// asleep or the bus is silent. Provisional: confirm against a log of the car falling asleep.
pub const MAX_STATE_AGE: Duration = Duration::from_secs(10);

// ── Requirements ──────────────────────────────────────────────────────────────

/// Requirements of a basic command, evaluated against `state`. A command's own requirements
/// (the car is not driving, the doors are not already locked, ...) are added in the PR that
/// implements it, from `state`.
pub fn basic_requirements(action: &Action, state: &EgmpCarState) -> CommandRequirements {
    let base = CommandRequirements::new(MAX_STATE_AGE);
    match action {
        Action::DoorLockCommand(_)
        | Action::ChargePortCommand(_)
        | Action::FlashLightsCommand(_)
        | Action::ClimateControlCommand(_)
        | Action::WindowCommand(_) => base,
        // No minimum interval: AC and DC are often set one after the other, and a limit
        // can't be changed again while the car is still applying it (`charge_limits.rs`).
        Action::ChargeLimitCommand(command) => {
            const UNKNOWN: &str = "command rejected: the car's charge limit is not known yet";
            const INVALID: &str =
                "command rejected: the charge limit must be 50 to 100 % in steps of 10";
            let current = match command.charger_type() {
                ChargerType::Dc => state.dc_charge_limit_percent,
                ChargerType::Ac | ChargerType::Unspecified => state.ac_charge_limit_percent,
            };
            base.require(Requirement::new(
                Some(crate::charge_limits::is_valid_percent(
                    command.limit_percent,
                )),
                INVALID,
                INVALID,
            ))
            // The car's report is what confirms the change.
            .require(Requirement::new(current.map(|_| true), UNKNOWN, UNKNOWN))
        }
    }
}

/// Manual preconditioning isn't started on a battery at least this warm: the car would stop it
/// at once. From wicant-i-precondition, which uses the coldest module; provisional until
/// checked on our car.
pub const PRECONDITIONING_MAX_BATTERY_TEMPERATURE_C: f32 = 21.0;
/// Nor below this state of charge, which wicant-i-precondition also uses.
pub const PRECONDITIONING_MIN_SOC_PERCENT: u32 = 20;
/// Between two preconditioning commands, so a double tap doesn't start and stop it at once.
pub const PRECONDITIONING_MIN_INTERVAL: Duration = Duration::from_secs(1);

/// Requirements of an advanced command, see [`basic_requirements`]. `manual_requested` is
/// whether the device's own preconditioning session is running.
pub fn advanced_requirements(
    action: &proto::advanced_command::Action,
    state: &EgmpCarState,
    manual_requested: bool,
) -> CommandRequirements {
    use proto::advanced_state::{PowerState, PreconditioningState};
    let base = CommandRequirements::new(MAX_STATE_AGE);
    match action {
        proto::advanced_command::Action::BatteryPreconditioningCommand(command) => {
            let base = base.min_interval(PRECONDITIONING_MIN_INTERVAL);
            if !command.enable {
                return base.require(Requirement::new(
                    Some(manual_requested),
                    crate::preconditioning::NOT_ON,
                    crate::preconditioning::NOT_ON,
                ));
            }
            if manual_requested {
                // Already on: starting again changes nothing.
                return base;
            }
            base.require(Requirement::new(
                state.power_state.map(|p| p == PowerState::Ready),
                "command rejected: the car isn't in Ready",
                "command rejected: the car's power state is not known yet",
            ))
            .require(Requirement::new(
                state.preconditioning_state.map(|p| {
                    !matches!(
                        p,
                        PreconditioningState::Preparing | PreconditioningState::Heating
                    )
                }),
                "command rejected: the car is already preconditioning the battery on its own",
                "command rejected: the car's preconditioning state is not known yet",
            ))
            .require(Requirement::new(
                state
                    .battery_minimum_temperature
                    .map(|t| t < PRECONDITIONING_MAX_BATTERY_TEMPERATURE_C),
                "command rejected: the battery is already warm",
                "command rejected: the battery temperature is not known yet",
            ))
            .require(Requirement::new(
                state
                    .battery_soc
                    .map(|soc| soc >= PRECONDITIONING_MIN_SOC_PERCENT),
                "command rejected: the battery charge is too low",
                "command rejected: the battery charge is not known yet",
            ))
        }
    }
}

// ── Availability ──────────────────────────────────────────────────────────────

/// The commands as the app identifies them: the field number in the `BasicCommand` /
/// `AdvancedCommand` oneof of `egmp.proto`. A test pins them to the wire.
pub mod command_id {
    pub const DOOR_LOCK: u32 = 1;
    pub const CHARGE_PORT: u32 = 2;
    pub const FLASH_LIGHTS: u32 = 3;
    pub const CLIMATE_CONTROL: u32 = 4;
    pub const WINDOW: u32 = 5;
    pub const CHARGE_LIMIT: u32 = 6;
    pub const BATTERY_PRECONDITIONING: u32 = 1;
}

/// The id of a basic command, see [`command_id`].
pub fn basic_command_id(action: &Action) -> u32 {
    use command_id::*;
    match action {
        Action::DoorLockCommand(_) => DOOR_LOCK,
        Action::ChargePortCommand(_) => CHARGE_PORT,
        Action::FlashLightsCommand(_) => FLASH_LIGHTS,
        Action::ClimateControlCommand(_) => CLIMATE_CONTROL,
        Action::WindowCommand(_) => WINDOW,
        Action::ChargeLimitCommand(_) => CHARGE_LIMIT,
    }
}

/// The id of an advanced command, see [`command_id`].
pub fn advanced_command_id(action: &proto::advanced_command::Action) -> u32 {
    match action {
        proto::advanced_command::Action::BatteryPreconditioningCommand(_) => {
            command_id::BATTERY_PRECONDITIONING
        }
    }
}

/// A request to set one of the charge limits.
fn charge_limit(charger: ChargerType, limit_percent: u32) -> Action {
    Action::ChargeLimitCommand(proto::ChargeLimitCommand {
        charger_type: charger as i32,
        limit_percent,
    })
}

/// Each basic command with the requests the app can make of it. A command is available when
/// at least one of them would be accepted, so a command whose requirements depend on the
/// request (locking and unlocking, say) lists each one. When all are refused, the app is told
/// why the first one is.
fn basic_variants() -> Vec<(u32, Vec<Action>)> {
    use command_id::*;
    alloc::vec![
        (
            DOOR_LOCK,
            alloc::vec![Action::DoorLockCommand(proto::DoorLockCommand::default())]
        ),
        (
            CHARGE_PORT,
            alloc::vec![Action::ChargePortCommand(
                proto::ChargePortCommand::default()
            )]
        ),
        (
            FLASH_LIGHTS,
            alloc::vec![Action::FlashLightsCommand(proto::FlashLightsCommand {})]
        ),
        (
            CLIMATE_CONTROL,
            alloc::vec![Action::ClimateControlCommand(
                proto::ClimateControlCommand::default()
            )]
        ),
        (
            WINDOW,
            alloc::vec![Action::WindowCommand(proto::WindowCommand::default())]
        ),
        (
            CHARGE_LIMIT,
            [ChargerType::Ac, ChargerType::Dc]
                .map(|charger| charge_limit(charger, 80))
                .into()
        ),
    ]
}

/// The availability of a command from the check of each request the app can make of it:
/// available when one passes, otherwise unavailable for the first one's reason. A command
/// the app can make no request of is one the car doesn't have.
fn availability(checks: impl IntoIterator<Item = Result<(), Rejection>>) -> Availability {
    checks
        .into_iter()
        .reduce(|first, check| check.or(first))
        .map_or(Availability::Unsupported, Availability::from)
}

/// What the app is told about each basic command: available exactly when
/// [`basic_requirements`] would let the command through.
pub fn basic_availability(state: &EgmpCarState, snapshot: &Snapshot) -> Vec<(u32, Availability)> {
    basic_variants()
        .into_iter()
        .map(|(id, actions)| {
            let checks = actions
                .iter()
                .map(|action| basic_requirements(action, state).check(snapshot));
            (id, availability(checks))
        })
        .collect()
}

/// What the app is told about each advanced command, see [`basic_availability`]. Starting
/// and stopping preconditioning are one command: available when either would be accepted,
/// otherwise unavailable for the reason it can't start.
pub fn advanced_availability(
    state: &EgmpCarState,
    manual_requested: bool,
    snapshot: &Snapshot,
) -> Vec<(u32, Availability)> {
    let checks = [true, false].into_iter().map(|enable| {
        let action = proto::advanced_command::Action::BatteryPreconditioningCommand(
            proto::BatteryPreconditioningCommand { enable },
        );
        advanced_requirements(&action, state, manual_requested).check(snapshot)
    });
    alloc::vec![(command_id::BATTERY_PRECONDITIONING, availability(checks))]
}

/// Whether the car is in park, for the firmware update, which waits for it
/// (`core_interface::report_car_parked`). `None` with no car: the bus is quiet, and the gear
/// was last in park or never seen. A bus that goes quiet in another gear is not a parked
/// car, and neither is a car awake whose gear isn't known yet.
fn car_parked(gear: Option<Gear>, state_age: Option<Duration>) -> Option<bool> {
    let awake = state_age.is_some_and(|age| age <= MAX_STATE_AGE);
    match gear {
        Some(Gear::Park) => awake.then_some(true),
        Some(_) => Some(false),
        None => awake.then_some(false),
    }
}

/// Evaluates every command against the live car state and tells `core-interface`, which
/// publishes it to the app, and whether the car is in park. Called about once a second by
/// `state_update_task`.
pub async fn report_availability() {
    let snapshot = Snapshot::capture(&CAR_ACTIVITY);
    let manual_requested = crate::preconditioning::is_requested();
    let (basic, advanced) = {
        let state = CAR_STATE.lock().await;
        core_interface::report_car_parked(car_parked(state.gear, snapshot.state_age));
        (
            basic_availability(&state, &snapshot),
            advanced_availability(&state, manual_requested, &snapshot),
        )
    };
    report_command_availability(CommandKind::Basic, &basic);
    report_command_availability(CommandKind::Advanced, &advanced);
}

// ── Admission ─────────────────────────────────────────────────────────────────

/// Runs the check for a basic command against the live car state and gate, then its repeat
/// limit. An admitted command starts its interval.
pub async fn admit_basic(action: &Action) -> Result<(), Rejection> {
    // Build the requirements under the lock, but check after releasing it.
    let requirements = basic_requirements(action, &*CAR_STATE.lock().await);
    requirements.admit(
        &Snapshot::capture(&CAR_ACTIVITY),
        &COMMAND_REPEATS,
        (CommandKind::Basic, basic_command_id(action)),
    )
}

/// Runs the check for an advanced command against the live car state and gate, then its
/// repeat limit.
pub async fn admit_advanced(action: &proto::advanced_command::Action) -> Result<(), Rejection> {
    let manual_requested = crate::preconditioning::is_requested();
    let requirements = advanced_requirements(action, &*CAR_STATE.lock().await, manual_requested);
    requirements.admit(
        &Snapshot::capture(&CAR_ACTIVITY),
        &COMMAND_REPEATS,
        (CommandKind::Advanced, advanced_command_id(action)),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::basic_command::Action;
    use core_interface::{CMD_RESP_CHANNEL, CommandError, Transport, respond_to_command};
    use embassy_futures::block_on;
    use embassy_time::Instant;
    use prost::Message;

    fn open_gate() -> Snapshot {
        Snapshot {
            read_only_reason: None,
            state_age: Some(Duration::from_secs(1)),
        }
    }

    fn stale() -> Snapshot {
        Snapshot {
            state_age: Some(MAX_STATE_AGE + Duration::from_secs(1)),
            ..open_gate()
        }
    }

    fn read_only() -> Snapshot {
        Snapshot {
            read_only_reason: Some("the car is not identified yet"),
            ..open_gate()
        }
    }

    fn flash_lights() -> Action {
        Action::FlashLightsCommand(proto::FlashLightsCommand {})
    }

    fn every_basic_action() -> alloc::vec::Vec<Action> {
        basic_variants().into_iter().flat_map(|(_, a)| a).collect()
    }

    // ── Requirements ──

    #[test]
    fn the_commands_not_implemented_yet_need_only_the_gate() {
        // Per-command requirements arrive with each command (firmware#37 to #41).
        let state = EgmpCarState::new();
        for action in every_basic_action() {
            if matches!(action, Action::ChargeLimitCommand(_)) {
                continue;
            }
            assert_eq!(
                basic_requirements(&action, &state).check(&open_gate()),
                Ok(())
            );
        }
    }

    #[test]
    fn no_basic_command_limits_its_repeats_yet() {
        // Each command sets its interval in its own PR, from how the car behaves.
        let state = EgmpCarState::new();
        for action in every_basic_action() {
            assert_eq!(
                basic_requirements(&action, &state).min_interval,
                Duration::from_ticks(0)
            );
        }
        assert_eq!(
            advanced_requirements(&precondition(true), &state, false).min_interval,
            PRECONDITIONING_MIN_INTERVAL
        );
    }

    #[test]
    fn a_charge_limit_needs_a_step_the_car_offers_and_a_known_limit() {
        let known = EgmpCarState {
            ac_charge_limit_percent: Some(90),
            ..EgmpCarState::new()
        };
        let check = |action: Action| {
            basic_requirements(&action, &known)
                .check(&open_gate())
                .map_err(|r| r.message())
        };
        assert_eq!(check(charge_limit(ChargerType::Ac, 50)), Ok(()));
        for percent in [0, 40, 85, 110, 228, u32::MAX] {
            assert_eq!(
                check(charge_limit(ChargerType::Ac, percent)).unwrap_err(),
                "command rejected: the charge limit must be 50 to 100 % in steps of 10"
            );
        }
        assert_eq!(
            check(charge_limit(ChargerType::Dc, 80)).unwrap_err(),
            "command rejected: the car's charge limit is not known yet"
        );
    }

    fn precondition(enable: bool) -> proto::advanced_command::Action {
        proto::advanced_command::Action::BatteryPreconditioningCommand(
            proto::BatteryPreconditioningCommand { enable },
        )
    }

    /// In Ready, not preconditioning, with a cold battery and enough charge.
    fn ready_and_cold() -> EgmpCarState {
        use proto::advanced_state::{PowerState, PreconditioningState};
        EgmpCarState {
            power_state: Some(PowerState::Ready),
            preconditioning_state: Some(PreconditioningState::Off),
            battery_minimum_temperature: Some(5.0),
            battery_soc: Some(60),
            ..EgmpCarState::new()
        }
    }

    fn start_check(state: &EgmpCarState) -> Result<(), alloc::string::String> {
        advanced_requirements(&precondition(true), state, false)
            .check(&open_gate())
            .map_err(|r| r.message())
    }

    #[test]
    fn preconditioning_starts_in_ready_with_a_cold_battery_and_enough_charge() {
        use proto::advanced_state::{PowerState, PreconditioningState};
        assert_eq!(start_check(&ready_and_cold()), Ok(()));
        let refused = |state: EgmpCarState| start_check(&state).unwrap_err();
        assert_eq!(
            refused(EgmpCarState {
                power_state: Some(PowerState::On),
                ..ready_and_cold()
            }),
            "command rejected: the car isn't in Ready"
        );
        assert_eq!(
            refused(EgmpCarState {
                battery_minimum_temperature: Some(21.0),
                ..ready_and_cold()
            }),
            "command rejected: the battery is already warm"
        );
        assert_eq!(
            refused(EgmpCarState {
                battery_soc: Some(19),
                ..ready_and_cold()
            }),
            "command rejected: the battery charge is too low"
        );
        for running in [
            PreconditioningState::Preparing,
            PreconditioningState::Heating,
        ] {
            assert_eq!(
                refused(EgmpCarState {
                    preconditioning_state: Some(running),
                    ..ready_and_cold()
                }),
                "command rejected: the car is already preconditioning the battery on its own"
            );
        }
        assert!(
            refused(EgmpCarState::new()).contains("not known yet"),
            "an unknown state fails"
        );
    }

    #[test]
    fn stopping_needs_the_devices_own_session() {
        let state = ready_and_cold();
        let stop = |requested| {
            advanced_requirements(&precondition(false), &state, requested).check(&open_gate())
        };
        assert_eq!(stop(true), Ok(()));
        assert_eq!(
            stop(false).map_err(|r| r.message()),
            Err(crate::preconditioning::NOT_ON.into())
        );
    }

    #[test]
    fn starting_a_running_session_needs_nothing_more() {
        use proto::advanced_state::PreconditioningState;
        let heating = EgmpCarState {
            preconditioning_state: Some(PreconditioningState::Heating),
            battery_minimum_temperature: Some(30.0),
            ..ready_and_cold()
        };
        assert_eq!(
            advanced_requirements(&precondition(true), &heating, true).check(&open_gate()),
            Ok(())
        );
    }

    #[test]
    fn preconditioning_is_unavailable_while_the_car_does_it_on_its_own() {
        use proto::advanced_state::PreconditioningState;
        let heating = EgmpCarState {
            preconditioning_state: Some(PreconditioningState::Heating),
            ..ready_and_cold()
        };
        let available = |state: &EgmpCarState, requested| {
            avail(
                &advanced_availability(state, requested, &open_gate()),
                command_id::BATTERY_PRECONDITIONING,
            )
        };
        assert_eq!(available(&ready_and_cold(), false), Availability::Available);
        assert_eq!(
            available(&heating, false),
            Availability::Unavailable(Rejection::Unmet(
                "command rejected: the car is already preconditioning the battery on its own"
            )),
            "the car's own"
        );
        assert_eq!(
            available(&heating, true),
            Availability::Available,
            "ours: can stop"
        );
    }

    #[test]
    fn unavailable_preconditioning_says_why_it_cannot_start() {
        let reason = |state: EgmpCarState| {
            let list = advanced_availability(&state, false, &open_gate());
            match avail(&list, command_id::BATTERY_PRECONDITIONING) {
                Availability::Unavailable(rejection) => rejection.unavailable_reason(),
                _ => None,
            }
        };
        assert_eq!(reason(ready_and_cold()), None);
        assert_eq!(
            reason(EgmpCarState {
                power_state: Some(proto::advanced_state::PowerState::On),
                ..ready_and_cold()
            })
            .as_deref(),
            Some("The car isn't in Ready.")
        );
        assert_eq!(
            reason(EgmpCarState {
                battery_minimum_temperature: Some(PRECONDITIONING_MAX_BATTERY_TEMPERATURE_C),
                ..ready_and_cold()
            })
            .as_deref(),
            Some("The battery is already warm.")
        );
        assert_eq!(
            reason(EgmpCarState {
                battery_soc: Some(PRECONDITIONING_MIN_SOC_PERCENT - 1),
                ..ready_and_cold()
            })
            .as_deref(),
            Some("The battery charge is too low.")
        );
    }

    /// Every command unavailable with a reason must still fit in one BLE message
    /// (`BLE_MAX_MESSAGE_BYTES`): an oversized update is dropped on the device.
    #[test]
    fn every_reason_at_once_fits_ble_message() {
        let state = EgmpCarState::new();
        let reasons = |list: Vec<(u32, Availability)>| {
            list.into_iter()
                .filter_map(|(id, a)| match a {
                    Availability::Unavailable(rejection) => {
                        Some((id, rejection.unavailable_reason()?))
                    }
                    _ => None,
                })
                .collect::<alloc::collections::BTreeMap<_, _>>()
        };
        let availability = core_interface::proto::CommandAvailability {
            basic_unavailable_reasons: reasons(basic_availability(&state, &stale())),
            advanced_unavailable_reasons: reasons(advanced_availability(&state, false, &stale())),
            ..Default::default()
        };
        assert_eq!(availability.basic_unavailable_reasons.len(), 6);
        assert_eq!(availability.advanced_unavailable_reasons.len(), 1);
        // The states themselves take 4 bytes per command: leave them plenty of room.
        let msg = core_interface::command_availability_state_update(u64::MAX, availability);
        assert!(msg.encoded_len() <= core_interface::ble::BLE_MAX_MESSAGE_BYTES / 2);
    }

    #[test]
    fn command_ids_match_the_availability_list() {
        for (id, actions) in basic_variants() {
            for action in actions {
                assert_eq!(basic_command_id(&action), id);
            }
        }
    }

    #[test]
    fn a_read_only_or_silent_device_rejects_every_command() {
        let state = EgmpCarState::new();
        for action in every_basic_action() {
            assert!(matches!(
                basic_requirements(&action, &state).check(&read_only()),
                Err(Rejection::ReadOnly(_))
            ));
            assert_eq!(
                basic_requirements(&action, &state).check(&stale()),
                Err(Rejection::StaleState)
            );
            assert_eq!(
                basic_requirements(&action, &state).check(&Snapshot {
                    state_age: None,
                    ..open_gate()
                }),
                Err(Rejection::NoCarData)
            );
        }
    }

    // ── Through the handlers (shares the process-global policy) ──

    /// Boot state: nothing identified, approved or unlocked, so the device is read-only.
    fn boot() {
        core_interface::reset_can_access_for_tests();
        core_interface::revoke_car_identity();
        core_interface::set_can_read_only(true);
        while CMD_RESP_CHANNEL.try_receive().is_ok() {}
    }

    /// Every condition of the read-write policy met, and the car heard just now.
    fn open_the_gate() {
        boot();
        core_interface::confirm_car_identity();
        assert!(core_interface::confirm_car_fingerprint(b"TEST-CAR"));
        core_interface::approve_can_read_write().unwrap();
        core_interface::set_can_dev_write_unlocked(true).unwrap();
        assert!(!core_interface::set_can_read_only(false));
        CAR_ACTIVITY.touch_at(Instant::now());
    }

    #[test]
    fn only_a_car_in_park_or_no_car_counts_as_parked() {
        let awake = Some(Duration::from_secs(1));
        let asleep = Some(MAX_STATE_AGE + Duration::from_secs(1));
        assert_eq!(car_parked(Some(Gear::Park), awake), Some(true));
        assert_eq!(car_parked(Some(Gear::Park), asleep), None);
        assert_eq!(car_parked(None, None), None);
        assert_eq!(car_parked(None, awake), Some(false));
        for age in [awake, asleep] {
            assert_eq!(car_parked(Some(Gear::Drive), age), Some(false));
            assert_eq!(car_parked(Some(Gear::Neutral), age), Some(false));
        }
    }

    fn encode(action: Action) -> alloc::vec::Vec<u8> {
        proto::BasicCommand {
            action: Some(action),
        }
        .encode_to_vec()
    }

    fn error_message(result: Result<(), CommandError>) -> alloc::string::String {
        match result {
            Err(CommandError::Rejected(r)) => r.message(),
            Err(CommandError::Failed(m)) => alloc::string::String::from(m),
            Ok(()) => alloc::string::String::from("ok"),
        }
    }

    async fn process(bytes: &[u8]) -> Result<(), CommandError> {
        crate::process_basic_command(bytes, None, (Transport::Ble, 0))
            .await
            .map(|_| ())
    }

    #[test]
    fn handler_rejects_before_not_implemented_while_read_only() {
        boot();
        let bytes = encode(flash_lights());
        let message = error_message(block_on(process(&bytes)));
        assert_eq!(
            message,
            "command rejected: the device is read-only: the car platform is not recognised yet"
        );
    }

    #[test]
    fn handler_reaches_not_implemented_when_the_gate_is_open() {
        open_the_gate();
        let bytes = encode(flash_lights());
        let message = error_message(block_on(process(&bytes)));
        assert_eq!(message, "Not implemented");
        boot();
    }

    #[test]
    fn handler_rejects_when_the_bus_was_never_heard() {
        open_the_gate();
        CAR_ACTIVITY.reset();
        let bytes = encode(flash_lights());
        let message = error_message(block_on(process(&bytes)));
        assert_eq!(message, Rejection::NoCarData.message());
        boot();
    }

    #[test]
    fn a_charge_limit_goes_out_as_command_frames_and_is_answered_when_the_car_reports_it() {
        use core_interface::{CanFrame, CommandAuthorization, standard_id};
        open_the_gate();
        crate::charge_limits::reset_charge_limits_for_tests();
        let tx = core_interface::can_tx_channel(0).unwrap();
        while tx.try_receive().is_ok() {}
        // CHARGE_LIMITS from log_30: AC 50 %, DC 100 %.
        let report = || {
            block_on(crate::can::handle_can_frame(CanFrame {
                bus_id: 0,
                id: standard_id(337),
                data: [0xB9, 0xA3, 0x36, 0x64, 0xC8, 0x00, 0x28, 0x09],
                dlc: 8,
            }))
        };
        report();
        let send = |charger, percent, authorized: bool| {
            let bytes = encode(charge_limit(charger, percent));
            let authorization =
                authorized.then(|| CommandAuthorization::for_tests(b"ble:\x01\x02\x03"));
            block_on(crate::process_basic_command(
                &bytes,
                authorization,
                (Transport::Ble, 5),
            ))
        };
        let refused = send(ChargerType::Ac, 80, false).map(|_| ());
        assert_eq!(
            error_message(refused),
            "command rejected: no validated phone sent it"
        );
        assert_eq!(
            send(ChargerType::Ac, 50, true),
            Ok(crate::Progress::Done),
            "already the car's limit"
        );
        report();
        assert!(tx.try_receive().is_err(), "nothing was sent so far");

        assert_eq!(
            send(ChargerType::Ac, 80, true),
            Ok(crate::Progress::Started)
        );
        report();
        let frame = tx.try_receive().expect("the first frame");
        assert!(frame.is_command());
        assert_eq!(frame.frame().id, standard_id(0x4C5));
        assert_eq!(
            frame.frame().data,
            [0xFF, 0xFF, 0x3F, 0xFF, 0xA0, 0xFF, 0xFF, 0xFF]
        );
        assert!(
            crate::charge_limits::OUTCOMES.try_receive().is_err(),
            "not answered before the car reports it"
        );
        crate::charge_limits::reset_charge_limits_for_tests();
        boot();
    }

    #[test]
    fn rejected_command_is_always_answered() {
        boot();
        let bytes = encode(flash_lights());
        block_on(respond_to_command(
            Transport::Ble,
            9,
            block_on(process(&bytes)),
        ));
        let (_, response) = CMD_RESP_CHANNEL.try_receive().expect("a response");
        assert_eq!(response.message_id, 9);
        assert!(!response.success);
        assert!(
            response
                .error_message
                .starts_with("command rejected: the device is read-only")
        );
    }

    // ── Availability ──

    fn avail(list: &[(u32, Availability)], id: u32) -> Availability {
        list.iter()
            .find(|(i, _)| *i == id)
            .expect("command listed")
            .1
    }

    #[test]
    fn command_ids_are_the_wire_field_numbers() {
        use command_id::*;
        let first_field = |bytes: alloc::vec::Vec<u8>| u32::from(bytes[0] >> 3);
        let basic = |action| first_field(encode(action));
        assert_eq!(
            basic(Action::DoorLockCommand(proto::DoorLockCommand {
                lock: true
            })),
            DOOR_LOCK
        );
        assert_eq!(
            basic(Action::ChargePortCommand(proto::ChargePortCommand {
                open: true
            })),
            CHARGE_PORT
        );
        assert_eq!(basic(flash_lights()), FLASH_LIGHTS);
        assert_eq!(
            basic(Action::ClimateControlCommand(
                proto::ClimateControlCommand::default()
            )),
            CLIMATE_CONTROL
        );
        assert_eq!(
            basic(Action::WindowCommand(proto::WindowCommand::default())),
            WINDOW
        );
        assert_eq!(basic(charge_limit(ChargerType::Ac, 80)), CHARGE_LIMIT);
        let advanced = proto::AdvancedCommand {
            action: Some(
                proto::advanced_command::Action::BatteryPreconditioningCommand(
                    proto::BatteryPreconditioningCommand { enable: true },
                ),
            ),
        }
        .encode_to_vec();
        assert_eq!(first_field(advanced), BATTERY_PRECONDITIONING);
    }

    #[test]
    fn every_basic_command_is_listed() {
        let ids: alloc::vec::Vec<u32> = basic_availability(&EgmpCarState::new(), &open_gate())
            .iter()
            .map(|(id, _)| *id)
            .collect();
        assert_eq!(ids, [1, 2, 3, 4, 5, 6]);
    }

    #[test]
    fn everything_is_available_while_the_gate_is_open() {
        let state = EgmpCarState {
            dc_charge_limit_percent: Some(100),
            ..EgmpCarState::new()
        };
        let list = basic_availability(&state, &open_gate());
        assert!(list.iter().all(|(_, a)| *a == Availability::Available));
        assert_eq!(
            advanced_availability(&ready_and_cold(), false, &open_gate()),
            [(command_id::BATTERY_PRECONDITIONING, Availability::Available)]
        );
    }

    #[test]
    fn a_silent_or_read_only_device_makes_everything_unavailable() {
        for snapshot in [stale(), read_only()] {
            let basic = basic_availability(&EgmpCarState::new(), &snapshot);
            let unavailable = |a: &Availability| matches!(a, Availability::Unavailable(_));
            assert!(basic.iter().all(|(_, a)| unavailable(a)));
            assert!(
                advanced_availability(&ready_and_cold(), true, &snapshot)
                    .iter()
                    .all(|(_, a)| unavailable(a))
            );
            assert!(unavailable(&avail(&basic, command_id::DOOR_LOCK)));
        }
    }

    #[test]
    fn availability_matches_what_the_handler_accepts() {
        // The app greys out exactly the commands the handler would reject.
        let state = EgmpCarState::new();
        for snapshot in [open_gate(), stale(), read_only()] {
            let list = basic_availability(&state, &snapshot);
            for (id, variants) in basic_variants() {
                let accepted = variants
                    .iter()
                    .any(|a| basic_requirements(a, &state).check(&snapshot).is_ok());
                assert_eq!(avail(&list, id) == Availability::Available, accepted);
            }
        }
    }

    #[test]
    fn reported_availability_reaches_core_and_follows_the_policy() {
        use core_interface::{command_availability, proto::CommandAvailabilityState as State};
        core_interface::reset_command_availability_for_tests();
        open_the_gate();
        block_on(report_availability());
        let shown = command_availability().expect("reported");
        assert_eq!(
            shown.basic[&command_id::FLASH_LIGHTS],
            State::Available as i32
        );

        // Read-only again: core holds everything back without waiting for a new report.
        boot();
        let shown = command_availability().expect("reported");
        assert!(
            shown
                .basic
                .values()
                .all(|a| *a == State::Unavailable as i32)
        );
    }
}
