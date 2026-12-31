#![cfg_attr(not(test), no_std)]
#![allow(unexpected_cfgs)]
#![allow(unused_imports)]
extern crate alloc;

pub mod can;
mod charge_limits;
mod cluster_code;
pub mod commands;
mod identity;
mod platform;
mod preconditioning;
use alloc::string::String;
pub use can::{CAN_FILTERS, can_rx_task};
pub use cluster_code::{METHOD_ID as CLUSTER_CODE_METHOD_ID, VALIDATION_METHODS};
use core_interface::{
    ADVANCED_CMD_CHANNEL, BASIC_CMD_CHANNEL, CMD_RESP_CHANNEL, VEHICLE_STATE_CHANNEL,
    VehicleStatePayload,
};
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use prost::Message;

pub mod proto {
    include!(concat!(env!("OUT_DIR"), "/opencar.cars.egmp.v1.rs"));
}

// ── Vehicle State ─────────────────────────────────────────────────────────────

/// How the regenerative braking level is chosen. Tracked for a later feature that sets the
/// regen from the app; not in the proto yet, so it isn't published.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RegenMode {
    /// A fixed level chosen with the paddles.
    Manual,
    /// The car adjusts the level to the traffic ahead.
    Auto,
    /// One-pedal driving, at the maximum level.
    IPedal,
}

#[derive(Clone, PartialEq)]
pub struct EgmpCarState {
    pub odometer: Option<u32>,
    pub is_driving: Option<bool>,
    pub speed: Option<i32>,
    pub outdoor_temperature: Option<f32>,
    pub indoor_temperature: Option<f32>,
    pub is_climate_on: Option<bool>,
    pub target_climate_temperature: Option<f32>,
    pub is_windshield_defrost_on: Option<bool>,
    pub is_rear_window_defrost_on: Option<bool>,
    pub is_steering_wheel_heater_on: Option<bool>,
    pub battery_soc: Option<u32>,
    pub battery_range_km: Option<u32>,
    pub charge_port_state: Option<proto::basic_state::ChargePortState>,
    pub power_flow_watt: Option<i32>,
    pub time_remaining_minutes: Option<u32>,
    pub are_doors_locked: Option<bool>,
    pub is_driver_door_open: Option<bool>,
    pub driver_window_position: Option<proto::basic_state::WindowPosition>,
    pub is_passenger_door_open: Option<bool>,
    pub passenger_window_position: Option<proto::basic_state::WindowPosition>,
    pub is_rear_left_door_open: Option<bool>,
    pub rear_left_window_position: Option<proto::basic_state::WindowPosition>,
    pub is_rear_right_door_open: Option<bool>,
    pub rear_right_window_position: Option<proto::basic_state::WindowPosition>,
    pub is_frunk_open: Option<bool>,
    pub is_trunk_open: Option<bool>,
    pub are_lights_on: Option<bool>,
    pub are_hazard_lights_on: Option<bool>,
    pub lights_flash_timestamp: Option<u64>,
    pub ac_charge_limit_percent: Option<u32>,
    pub dc_charge_limit_percent: Option<u32>,
    pub time_to_80_percent_minutes: Option<u32>,
    pub temperature_unit: Option<proto::basic_state::TemperatureUnit>,
    pub driver_seat_climate: Option<proto::basic_state::SeatClimate>,
    pub passenger_seat_climate: Option<proto::basic_state::SeatClimate>,
    pub distance_unit: Option<proto::basic_state::DistanceUnit>,
    pub auxiliary_battery_voltage: Option<f32>,
    pub front_left_tire_pressure_kpa: Option<f32>,
    pub front_right_tire_pressure_kpa: Option<f32>,
    pub rear_left_tire_pressure_kpa: Option<f32>,
    pub rear_right_tire_pressure_kpa: Option<f32>,
    pub tire_pressure_unit: Option<proto::basic_state::TirePressureUnit>,

    pub battery_voltage: Option<u32>,
    pub instantaneous_power_watt: Option<i32>,
    pub battery_minimum_temperature: Option<f32>,
    pub battery_maximum_temperature: Option<f32>,
    pub preconditioning_state: Option<proto::advanced_state::PreconditioningState>,
    pub gear: Option<proto::advanced_state::Gear>,
    pub power_state: Option<proto::advanced_state::PowerState>,
    pub is_manual_preconditioning_requested: Option<bool>,
    // Not published (see `RegenMode`).
    pub regen_mode: Option<RegenMode>,
    /// 0 to 3 for the paddle levels, 4 for the maximum.
    pub regen_level: Option<u32>,
}

impl Default for EgmpCarState {
    fn default() -> Self {
        Self::new()
    }
}

impl EgmpCarState {
    /// Nothing is known about the car until the matching CAN frame has been seen, so every
    /// field starts as `None` and is left out of the published state.
    pub const fn new() -> Self {
        Self {
            odometer: None,
            is_driving: None,
            speed: None,
            outdoor_temperature: None,
            indoor_temperature: None,
            is_climate_on: None,
            target_climate_temperature: None,
            is_windshield_defrost_on: None,
            is_rear_window_defrost_on: None,
            is_steering_wheel_heater_on: None,
            battery_soc: None,
            battery_range_km: None,
            charge_port_state: None,
            power_flow_watt: None,
            time_remaining_minutes: None,
            are_doors_locked: None,
            is_driver_door_open: None,
            driver_window_position: None,
            is_passenger_door_open: None,
            passenger_window_position: None,
            is_rear_left_door_open: None,
            rear_left_window_position: None,
            is_rear_right_door_open: None,
            rear_right_window_position: None,
            is_frunk_open: None,
            is_trunk_open: None,
            are_lights_on: None,
            are_hazard_lights_on: None,
            lights_flash_timestamp: None,
            ac_charge_limit_percent: None,
            dc_charge_limit_percent: None,
            time_to_80_percent_minutes: None,
            temperature_unit: None,
            driver_seat_climate: None,
            passenger_seat_climate: None,
            distance_unit: None,
            auxiliary_battery_voltage: None,
            front_left_tire_pressure_kpa: None,
            front_right_tire_pressure_kpa: None,
            rear_left_tire_pressure_kpa: None,
            rear_right_tire_pressure_kpa: None,
            tire_pressure_unit: None,
            battery_voltage: None,
            instantaneous_power_watt: None,
            battery_minimum_temperature: None,
            battery_maximum_temperature: None,
            preconditioning_state: None,
            gear: None,
            power_state: None,
            is_manual_preconditioning_requested: None,
            regen_mode: None,
            regen_level: None,
        }
    }

    /// Plausible values for the debug simulation, which only overwrites a subset of them.
    #[cfg(debug_assertions)]
    fn simulated() -> Self {
        Self {
            odometer: Some(0),
            is_driving: Some(false),
            speed: Some(0),
            outdoor_temperature: Some(20.0),
            indoor_temperature: Some(22.0),
            is_climate_on: Some(false),
            target_climate_temperature: Some(22.0),
            is_windshield_defrost_on: Some(false),
            is_rear_window_defrost_on: Some(false),
            is_steering_wheel_heater_on: Some(false),
            battery_soc: Some(100),
            battery_range_km: Some(400),
            charge_port_state: Some(proto::basic_state::ChargePortState::Unspecified),
            power_flow_watt: Some(0),
            time_remaining_minutes: Some(0),
            are_doors_locked: Some(false),
            is_driver_door_open: Some(false),
            driver_window_position: Some(proto::basic_state::WindowPosition::Closed),
            is_passenger_door_open: Some(false),
            passenger_window_position: Some(proto::basic_state::WindowPosition::Closed),
            is_rear_left_door_open: Some(false),
            rear_left_window_position: Some(proto::basic_state::WindowPosition::Closed),
            is_rear_right_door_open: Some(false),
            rear_right_window_position: Some(proto::basic_state::WindowPosition::Closed),
            is_frunk_open: Some(false),
            is_trunk_open: Some(false),
            are_lights_on: Some(false),
            are_hazard_lights_on: Some(false),
            lights_flash_timestamp: Some(0),
            ac_charge_limit_percent: Some(100),
            dc_charge_limit_percent: Some(100),
            time_to_80_percent_minutes: Some(0),
            temperature_unit: Some(proto::basic_state::TemperatureUnit::Celsius),
            driver_seat_climate: Some(proto::basic_state::SeatClimate::Off),
            passenger_seat_climate: Some(proto::basic_state::SeatClimate::Off),
            distance_unit: Some(proto::basic_state::DistanceUnit::Kilometers),
            auxiliary_battery_voltage: Some(12.6),
            front_left_tire_pressure_kpa: Some(241.0),
            front_right_tire_pressure_kpa: Some(241.0),
            rear_left_tire_pressure_kpa: Some(241.0),
            rear_right_tire_pressure_kpa: Some(241.0),
            tire_pressure_unit: Some(proto::basic_state::TirePressureUnit::Kpa),

            battery_voltage: Some(400),
            instantaneous_power_watt: Some(0),
            battery_minimum_temperature: Some(25.0),
            battery_maximum_temperature: Some(26.0),
            preconditioning_state: Some(proto::advanced_state::PreconditioningState::Off),
            gear: Some(proto::advanced_state::Gear::Park),
            power_state: Some(proto::advanced_state::PowerState::Off),
            is_manual_preconditioning_requested: Some(false),
            regen_mode: Some(RegenMode::Manual),
            regen_level: Some(3),
        }
    }
}

pub(crate) static CAR_STATE: Mutex<CriticalSectionRawMutex, EgmpCarState> =
    Mutex::new(EgmpCarState::new());

/// Raised by the CAN handler whenever `CAR_STATE` changes. `state_update_task` coalesces
/// these so a busy bus produces at most one publish per `STATE_MIN_PUBLISH_INTERVAL`.
pub(crate) static STATE_CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Upper bound on how often state is pushed to BLE and the secure channel while CAN data is changing.
const STATE_MIN_PUBLISH_INTERVAL: Duration = Duration::from_millis(250);
/// State is re-published at this interval even when nothing changed.
const STATE_HEARTBEAT_INTERVAL: Duration = Duration::from_secs(5);
/// How often the command availability is evaluated and reported.
const AVAILABILITY_INTERVAL: Duration = Duration::from_secs(1);

pub fn encode_state(state: &EgmpCarState) -> VehicleStatePayload {
    let basic = proto::BasicState {
        odometer: state.odometer,
        is_driving: state.is_driving,
        speed: state.speed,
        outdoor_temperature: state.outdoor_temperature,
        indoor_temperature: state.indoor_temperature,
        is_climate_on: state.is_climate_on,
        target_climate_temperature: state.target_climate_temperature,
        is_windshield_defrost_on: state.is_windshield_defrost_on,
        is_rear_window_defrost_on: state.is_rear_window_defrost_on,
        is_steering_wheel_heater_on: state.is_steering_wheel_heater_on,
        battery_soc: state.battery_soc,
        battery_range_km: state.battery_range_km,
        charge_port_state: state.charge_port_state.map(|s| s as i32),
        power_flow_watt: state.power_flow_watt,
        time_remaining_minutes: state.time_remaining_minutes,
        are_doors_locked: state.are_doors_locked,
        is_driver_door_open: state.is_driver_door_open,
        driver_window_position: state.driver_window_position.map(|p| p as i32),
        is_passenger_door_open: state.is_passenger_door_open,
        passenger_window_position: state.passenger_window_position.map(|p| p as i32),
        is_rear_left_door_open: state.is_rear_left_door_open,
        rear_left_window_position: state.rear_left_window_position.map(|p| p as i32),
        is_rear_right_door_open: state.is_rear_right_door_open,
        rear_right_window_position: state.rear_right_window_position.map(|p| p as i32),
        is_frunk_open: state.is_frunk_open,
        is_trunk_open: state.is_trunk_open,
        are_lights_on: state.are_lights_on,
        are_hazard_lights_on: state.are_hazard_lights_on,
        lights_flash_timestamp: state.lights_flash_timestamp,
        ac_charge_limit_percent: state.ac_charge_limit_percent,
        dc_charge_limit_percent: state.dc_charge_limit_percent,
        time_to_80_percent_minutes: state.time_to_80_percent_minutes,
        temperature_unit: state.temperature_unit.map(|u| u as i32),
        driver_seat_climate: state.driver_seat_climate.map(|s| s as i32),
        passenger_seat_climate: state.passenger_seat_climate.map(|s| s as i32),
        distance_unit: state.distance_unit.map(|u| u as i32),
        auxiliary_battery_voltage: state.auxiliary_battery_voltage,
        front_left_tire_pressure_kpa: state.front_left_tire_pressure_kpa,
        front_right_tire_pressure_kpa: state.front_right_tire_pressure_kpa,
        rear_left_tire_pressure_kpa: state.rear_left_tire_pressure_kpa,
        rear_right_tire_pressure_kpa: state.rear_right_tire_pressure_kpa,
        tire_pressure_unit: state.tire_pressure_unit.map(|u| u as i32),
    };
    let advanced = proto::AdvancedState {
        battery_voltage: state.battery_voltage,
        instantaneous_power_watt: state.instantaneous_power_watt,
        battery_minimum_temperature: state.battery_minimum_temperature,
        battery_maximum_temperature: state.battery_maximum_temperature,
        preconditioning_state: state.preconditioning_state.map(|s| s as i32),
        gear: state.gear.map(|g| g as i32),
        power_state: state.power_state.map(|p| p as i32),
        is_manual_preconditioning_requested: state.is_manual_preconditioning_requested,
    };
    VehicleStatePayload {
        basic: basic.encode_to_vec(),
        advanced: advanced.encode_to_vec(),
        car_data_at_ms: None,
    }
}

#[embassy_executor::task]
pub async fn handle_basic_commands_task() {
    loop {
        let ((transport, message_id), result) = match select(
            BASIC_CMD_CHANNEL.receiver().receive(),
            charge_limits::OUTCOMES.receive(),
        )
        .await
        {
            Either::First(inbound) => {
                let reply = (inbound.transport, inbound.message_id);
                match process_basic_command(&inbound.bytes, inbound.authorization, reply).await {
                    Ok(Progress::Started) => continue,
                    Ok(Progress::Done) => (reply, Ok(())),
                    Err(error) => (reply, Err(error)),
                }
            }
            Either::Second((reply, result)) => {
                (reply, result.map_err(core_interface::CommandError::Failed))
            }
        };
        core_interface::respond_to_command(transport, message_id, result).await;
    }
}

/// How far an accepted command got.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    /// Done: answer it now.
    Done,
    /// The car still has to take it: the answer comes later, so other commands don't wait.
    Started,
}

/// Decodes a basic command, checks its requirements (`commands::basic_requirements`) and only
/// then runs it. `authorization` is the one the command came with: `None` (no validated phone)
/// can't send the command's frames, so the command fails. `reply` is where the answer of a
/// command that takes time goes.
pub async fn process_basic_command(
    bytes: &[u8],
    authorization: Option<core_interface::CommandAuthorization>,
    reply: (core_interface::Transport, u64),
) -> Result<Progress, core_interface::CommandError> {
    use core_interface::CommandError;
    let cmd = proto::BasicCommand::decode(bytes)
        .map_err(|_| CommandError::Failed("Failed to decode BasicCommand"))?;
    let action = cmd
        .action
        .ok_or(CommandError::Failed("No action in BasicCommand"))?;
    commands::admit_basic(&action)
        .await
        .map_err(CommandError::Rejected)?;
    match action {
        proto::basic_command::Action::DoorLockCommand(_) => {
            Err(CommandError::Failed("Not implemented"))
        }
        proto::basic_command::Action::ChargePortCommand(_) => {
            Err(CommandError::Failed("Not implemented"))
        }
        proto::basic_command::Action::FlashLightsCommand(_) => {
            Err(CommandError::Failed("Not implemented"))
        }
        proto::basic_command::Action::ClimateControlCommand(_) => {
            Err(CommandError::Failed("Not implemented"))
        }
        proto::basic_command::Action::WindowCommand(_) => {
            Err(CommandError::Failed("Not implemented"))
        }
        proto::basic_command::Action::ChargeLimitCommand(command) => {
            let authorization = authorization.ok_or(CommandError::Failed(
                "command rejected: no validated phone sent it",
            ))?;
            let limit = charge_limits::Limit::from_charger_type(command.charger_type())
                .ok_or(CommandError::Failed("Unknown charger type"))?;
            let current = {
                let state = CAR_STATE.lock().await;
                match limit {
                    charge_limits::Limit::Ac => state.ac_charge_limit_percent,
                    charge_limits::Limit::Dc => state.dc_charge_limit_percent,
                }
            };
            if current == Some(command.limit_percent) && !charge_limits::is_running() {
                return Ok(Progress::Done);
            }
            // The frames are sent from the CAN RX path, which also sees the car's answer.
            charge_limits::request(charge_limits::Change {
                limit,
                percent: command.limit_percent,
                reply,
                authorization,
            })
            .map_err(CommandError::Failed)?;
            Ok(Progress::Started)
        }
    }
}

#[embassy_executor::task]
pub async fn handle_advanced_commands_task() {
    loop {
        let inbound = ADVANCED_CMD_CHANNEL.receiver().receive().await;
        let result =
            process_advanced_command(inbound.bytes.as_slice(), inbound.authorization).await;
        core_interface::respond_to_command(inbound.transport, inbound.message_id, result).await;
    }
}

/// Decodes an advanced command, checks its requirements
/// (`commands::advanced_requirements`) and only then runs it. `authorization` is the one the
/// command came with: `None` (no validated phone) can't send the command's frames, so the command fails.
pub async fn process_advanced_command(
    bytes: &[u8],
    authorization: Option<core_interface::CommandAuthorization>,
) -> Result<(), core_interface::CommandError> {
    use core_interface::CommandError;
    let cmd = proto::AdvancedCommand::decode(bytes)
        .map_err(|_| CommandError::Failed("Failed to decode AdvancedCommand"))?;
    let action = cmd
        .action
        .ok_or(CommandError::Failed("No action in AdvancedCommand"))?;
    commands::admit_advanced(&action)
        .await
        .map_err(CommandError::Rejected)?;
    match action {
        proto::advanced_command::Action::BatteryPreconditioningCommand(command) => {
            let authorization = authorization.ok_or(CommandError::Failed(
                "command rejected: no validated phone sent it",
            ))?;
            // The session sends its frames from the CAN RX path, as the car answers.
            preconditioning::request(command.enable, authorization)
                .map_err(CommandError::Failed)?;
            // Tell the app now rather than on the next CAN frame.
            CAR_STATE.lock().await.is_manual_preconditioning_requested =
                Some(preconditioning::is_requested());
            STATE_CHANGED.signal(());
            Ok(())
        }
    }
}

/// Advances the simulated vehicle state by one 5-second tick.
#[cfg(debug_assertions)]
pub fn tick_simulation(state: &mut EgmpCarState, tick: u64) {
    let phase = (tick % 100) as i32;

    // Base state for each tick
    state.speed = Some(0);
    state.is_driving = Some(false);
    state.gear = Some(proto::advanced_state::Gear::Park);
    state.power_state = Some(proto::advanced_state::PowerState::Off);
    state.charge_port_state = Some(proto::basic_state::ChargePortState::Unspecified);
    state.power_flow_watt = Some(0);
    state.is_driver_door_open = Some(false);
    state.is_passenger_door_open = Some(false);
    state.is_rear_left_door_open = Some(false);
    state.is_rear_right_door_open = Some(false);

    if phase < 15 {
        // 0-14: Parked, doors sequence
        if phase > 1 && phase < 13 {
            state.is_driver_door_open = Some(true);
        }
        if phase > 3 && phase < 11 {
            state.is_passenger_door_open = Some(true);
        }
        if phase > 5 && phase < 9 {
            state.is_rear_left_door_open = Some(true);
            state.is_rear_right_door_open = Some(true);
        }
    } else if phase < 50 {
        // 15-49: Driving
        let drive_phase = phase - 15;
        let speed = match drive_phase {
            0..=4 => drive_phase * 16,
            5..=25 => 80,
            26..=30 => (30 - drive_phase) * 16,
            _ => 0,
        };
        state.speed = Some(speed);
        state.is_driving = Some(speed > 0);
        state.gear = Some(if speed > 0 {
            proto::advanced_state::Gear::Drive
        } else {
            proto::advanced_state::Gear::Park
        });
        state.power_state = Some(proto::advanced_state::PowerState::Ready);

        if speed > 0 {
            state.power_flow_watt = Some(-25000); // Discharging 25kW
            if drive_phase % 4 == 0 {
                let soc = state.battery_soc.unwrap_or(100);
                if soc > 0 {
                    state.battery_soc = Some(soc - 1);
                }
            }
        }

        if drive_phase == 34 {
            state.odometer = Some(state.odometer.unwrap_or(0).saturating_add(2));
        }
    } else if phase < 80 {
        // 50-79: Charging
        let charge_phase = phase - 50;
        if charge_phase < 1 {
            state.charge_port_state = Some(proto::basic_state::ChargePortState::Open);
        } else if charge_phase < 2 {
            state.charge_port_state = Some(proto::basic_state::ChargePortState::DcConnected);
        } else if charge_phase < 28 {
            state.charge_port_state = Some(proto::basic_state::ChargePortState::DcCharging);
            state.power_flow_watt = Some(50000); // Charging at 50kW
            if charge_phase % 2 == 0 {
                let soc = state.battery_soc.unwrap_or(0);
                if soc < 100 {
                    state.battery_soc = Some(soc + 1);
                }
            }
        } else if charge_phase < 29 {
            state.charge_port_state = Some(proto::basic_state::ChargePortState::DcConnected);
        } else {
            state.charge_port_state = Some(proto::basic_state::ChargePortState::Open)
        }
    } else {
        // 80-99: Idle
        state.charge_port_state = Some(proto::basic_state::ChargePortState::Closed);
    }
}

/// Waits for a CAN-driven state change (`false`) or the heartbeat (`true`). On the way it
/// reports the command availability every `AVAILABILITY_INTERVAL`, which also covers what
/// changes without a CAN frame: the car going silent, or the read-write policy.
async fn wait_for_state_change_or_heartbeat() -> bool {
    let deadline = Instant::now() + STATE_HEARTBEAT_INTERVAL;
    loop {
        commands::report_availability().await;
        charge_limits::give_up_if_silent();
        let left = deadline.saturating_duration_since(Instant::now());
        if left == Duration::MIN {
            return true;
        }
        if with_timeout(left.min(AVAILABILITY_INTERVAL), STATE_CHANGED.wait())
            .await
            .is_ok()
        {
            commands::report_availability().await;
            return false;
        }
    }
}

/// Publishes the vehicle state on every heartbeat, and shortly after CAN-driven changes
/// (rate-limited to one publish per `STATE_MIN_PUBLISH_INTERVAL`). Declares the validation
/// methods first.
#[embassy_executor::task]
pub async fn state_update_task() {
    core_interface::declare_validation_methods(&VALIDATION_METHODS);
    #[allow(unused_variables, unused_mut)]
    let mut tick: u64 = 0;
    #[cfg(debug_assertions)]
    let mut was_simulating = false;
    loop {
        #[allow(unused_variables)]
        let is_heartbeat = wait_for_state_change_or_heartbeat().await;
        let payload = {
            #[allow(unused_mut)]
            let mut state = CAR_STATE.lock().await;
            #[cfg(debug_assertions)]
            {
                let simulating = core_interface::is_simulation_enabled();
                if simulating && !was_simulating {
                    *state = EgmpCarState::simulated();
                    tick = 0;
                } else if !simulating && was_simulating {
                    *state = EgmpCarState::new();
                }
                was_simulating = simulating;
                if simulating && is_heartbeat {
                    tick_simulation(&mut state, tick);
                    tick = tick.wrapping_add(1);
                }
            }
            #[allow(unused_mut)]
            let mut payload = encode_state(&state);
            payload.car_data_at_ms = commands::CAR_ACTIVITY.last().map(|at| at.as_millis());
            // A simulated car is always awake.
            #[cfg(debug_assertions)]
            if core_interface::is_simulation_enabled() {
                payload.car_data_at_ms = Some(Instant::now().as_millis());
            }
            payload
        };
        VEHICLE_STATE_CHANNEL.sender().send(payload).await;
        Timer::after(STATE_MIN_PUBLISH_INTERVAL).await;
    }
}

// ── Unit Tests ────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use prost::Message;

    #[test]
    fn new_state_has_no_known_values() {
        let payload = encode_state(&EgmpCarState::new());
        assert!(payload.basic.is_empty());
        assert!(payload.advanced.is_empty());
    }

    #[test]
    #[cfg(debug_assertions)]
    fn simulated_state_has_fields_present() {
        let payload = encode_state(&EgmpCarState::simulated());
        let basic = proto::BasicState::decode(payload.basic.as_slice()).unwrap();
        let advanced = proto::AdvancedState::decode(payload.advanced.as_slice()).unwrap();

        assert_eq!(basic.odometer, Some(0));
        assert_eq!(basic.is_driving, Some(false));
        assert_eq!(basic.speed, Some(0));
        assert_eq!(basic.battery_soc, Some(100));
        assert_eq!(basic.are_doors_locked, Some(false));
        assert_eq!(basic.auxiliary_battery_voltage, Some(12.6));
        assert_eq!(basic.front_left_tire_pressure_kpa, Some(241.0));

        assert_eq!(advanced.battery_voltage, Some(400));
        assert_eq!(
            advanced.gear,
            Some(proto::advanced_state::Gear::Park as i32)
        );
    }

    /// The largest state update this vehicle can produce must fit in one
    /// reassembled BLE message (`BLE_MAX_MESSAGE_BYTES`): an oversized update
    /// is dropped on the device. Every field is set to the value with the longest
    /// protobuf encoding (negative ints take 10 bytes). The struct is built
    /// without `..` on purpose: a new state field won't compile until it's
    /// covered here.
    #[test]
    fn worst_case_state_update_fits_ble_message() {
        use proto::advanced_state::Gear;
        use proto::basic_state::ChargePortState;

        let state = EgmpCarState {
            odometer: Some(u32::MAX),
            is_driving: Some(true),
            speed: Some(i32::MIN),
            outdoor_temperature: Some(f32::MIN),
            indoor_temperature: Some(f32::MIN),
            is_climate_on: Some(true),
            target_climate_temperature: Some(f32::MIN),
            is_windshield_defrost_on: Some(true),
            is_rear_window_defrost_on: Some(true),
            is_steering_wheel_heater_on: Some(true),
            battery_soc: Some(u32::MAX),
            battery_range_km: Some(u32::MAX),
            charge_port_state: Some(ChargePortState::V2lError),
            power_flow_watt: Some(i32::MIN),
            time_remaining_minutes: Some(u32::MAX),
            are_doors_locked: Some(true),
            is_driver_door_open: Some(true),
            driver_window_position: Some(proto::basic_state::WindowPosition::FullyOpen),
            is_passenger_door_open: Some(true),
            passenger_window_position: Some(proto::basic_state::WindowPosition::FullyOpen),
            is_rear_left_door_open: Some(true),
            rear_left_window_position: Some(proto::basic_state::WindowPosition::FullyOpen),
            is_rear_right_door_open: Some(true),
            rear_right_window_position: Some(proto::basic_state::WindowPosition::FullyOpen),
            is_frunk_open: Some(true),
            is_trunk_open: Some(true),
            are_lights_on: Some(true),
            are_hazard_lights_on: Some(true),
            lights_flash_timestamp: Some(u64::MAX),
            ac_charge_limit_percent: Some(u32::MAX),
            dc_charge_limit_percent: Some(u32::MAX),
            time_to_80_percent_minutes: Some(u32::MAX),
            temperature_unit: Some(proto::basic_state::TemperatureUnit::Fahrenheit),
            driver_seat_climate: Some(proto::basic_state::SeatClimate::HeatLevel3),
            passenger_seat_climate: Some(proto::basic_state::SeatClimate::HeatLevel3),
            distance_unit: Some(proto::basic_state::DistanceUnit::Miles),
            auxiliary_battery_voltage: Some(f32::MIN),
            front_left_tire_pressure_kpa: Some(f32::MIN),
            front_right_tire_pressure_kpa: Some(f32::MIN),
            rear_left_tire_pressure_kpa: Some(f32::MIN),
            rear_right_tire_pressure_kpa: Some(f32::MIN),
            tire_pressure_unit: Some(proto::basic_state::TirePressureUnit::Bar),
            battery_voltage: Some(u32::MAX),
            instantaneous_power_watt: Some(i32::MIN),
            battery_minimum_temperature: Some(f32::MIN),
            battery_maximum_temperature: Some(f32::MIN),
            preconditioning_state: Some(proto::advanced_state::PreconditioningState::Heating),
            gear: Some(Gear::Drive),
            power_state: Some(proto::advanced_state::PowerState::Ready),
            is_manual_preconditioning_requested: Some(true),
            regen_mode: Some(RegenMode::IPedal),
            regen_level: Some(u32::MAX),
        };

        let ages = core_interface::StateAges {
            basic_state_unchanged_ms: Some(u64::MAX),
            car_data_age_ms: Some(u64::MAX),
        };
        let msg = core_interface::ble_state_update(u64::MAX, u32::MAX, encode_state(&state), ages);
        let limit = core_interface::ble::BLE_MAX_MESSAGE_BYTES;
        assert!(
            msg.encoded_len() <= limit,
            "worst-case E-GMP state update is {} bytes, BLE limit is {limit}",
            msg.encoded_len()
        );
    }
}
