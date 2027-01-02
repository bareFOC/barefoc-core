//! # bareFOC::safety — Unified `#![no_std]` Safety Supervisor
//!
//! Runs in `O(1)` per control tick across DC, BLDC, Stepper, and HybridStepper
//! actuators without heap allocation. Evaluates:
//! - Soft travel limits (`min_position`, `max_position`) with pre-drive target clamping
//! - Kinematic stall + startup/reversal breakaway grace (distinguishing heavy moving loads from hard-stop/gear-slip stalls)
//! - `I²t` thermal current accumulation + instantaneous peak current ceiling
//! - Bus-voltage derating and `OVERVOLTAGE` / `UNDERVOLTAGE` disarm
//! - 3-zone `OVERHEAT` (`MOSFET`, `MCU`, `MOTOR`) disarm
//! - `DRIVER_FAULT`, closed-loop `SENSOR_FAULT`, stepper `DESYNC`, and host `COMM_TIMEOUT` watchdog

use crate::control_table::{error_flags, ControlTable, ThermalReadings};
use crate::motor::enums::MotionControlType;
use crate::traits::sensor::SensorStatus;

/// Configuration parameters for [`SafetySupervisor`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SafetyConfig {
    /// Minimum soft position limit in radians. Disabled when `min_position >= max_position`.
    pub min_position: f32,
    /// Maximum soft position limit in radians. Disabled when `min_position >= max_position`.
    pub max_position: f32,
    /// Optional velocity limit (rad/s). Disabled when `<= 0.0`.
    pub velocity_limit: f32,
    /// Nominal configured voltage limit (V).
    pub voltage_limit: f32,
    /// Minimum safe bus voltage (V). Disabled when `<= 0.0`.
    pub min_bus_voltage: f32,
    /// Maximum safe bus voltage (V). Disabled when `<= 0.0`.
    pub max_bus_voltage: f32,
    /// Continuous current rating `I_cont` for `I²t` accumulation (A). Disabled when `<= 0.0`.
    pub i_cont: f32,
    /// `I²t` thermal energy trip threshold (`A²·s`). Disabled when `<= 0.0`.
    pub i2t_limit: f32,
    /// Instantaneous peak current ceiling `I_peak_max` (A). Disabled when `<= 0.0`.
    pub i_peak_max: f32,
    /// Optional hardware-envelope instantaneous overcurrent trip (A), evaluated
    /// independently of runtime `i_peak_max`. Disabled when `<= 0.0`.
    pub hard_overcurrent_a: f32,
    /// MOSFET stage thermal limit (°C). Disabled when `<= 0.0`.
    pub temp_limit_mosfet: f32,
    /// MCU silicon thermal limit (°C). Disabled when `<= 0.0`.
    pub temp_limit_mcu: f32,
    /// Motor winding thermal limit (°C). Disabled when `<= 0.0`.
    pub temp_limit_motor: f32,
    /// Kinematic stall window (ms). Disabled when `0`.
    pub stall_timeout_ms: u32,
    /// Startup / drive-reversal breakaway grace period (ms).
    pub startup_grace_ms: u32,
    /// Minimum `|applied_voltage|` (V) considered sustained drive effort for stall detection.
    pub v_stall_min: f32,
    /// Velocity threshold (rad/s) below which the shaft is considered stationary.
    pub v_zero_thresh: f32,
    /// Angular displacement threshold (rad) over the stall window.
    pub delta_pos_eps: f32,
    /// Stepper following-error desync threshold (rad). Disabled when `<= 0.0`.
    pub desync_limit_rad: f32,
    /// Host communication watchdog timeout (ms). Disabled when `0`.
    pub comm_timeout_ms: u32,
    /// Maximum single-tick sensor angle jump while enabled in closed-loop (rad). Disabled when `<= 0.0`.
    pub max_angle_jump_rad: f32,
    /// Maximum `|target - angle|` step allowed on `enabled: false -> true` edge in `angle` mode (rad). Disabled when `<= 0.0`.
    pub max_enable_step_rad: f32,
    /// Sustained wrong-direction motion timeout in `angle` mode (ms). Disabled when `0`.
    pub runaway_timeout_ms: u32,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            min_position: 0.0,
            max_position: 0.0,
            velocity_limit: 0.0,
            voltage_limit: 12.0,
            min_bus_voltage: 4.5,
            max_bus_voltage: 18.0,
            i_cont: 0.6,
            i2t_limit: 2.0,
            i_peak_max: 2.5,
            hard_overcurrent_a: 0.0,
            temp_limit_mosfet: 85.0,
            temp_limit_mcu: 105.0,
            temp_limit_motor: 90.0,
            stall_timeout_ms: 200,
            startup_grace_ms: 50,
            v_stall_min: 1.0,
            v_zero_thresh: 0.1,
            delta_pos_eps: 0.02,
            desync_limit_rad: 0.0,
            comm_timeout_ms: 0,
            max_angle_jump_rad: 1.5,
            max_enable_step_rad: 0.0,
            runaway_timeout_ms: 0,
        }
    }
}

impl SafetyConfig {
    /// Construct a [`SafetyConfig`] seeded from a [`ControlTable`]'s limit registers.
    pub fn from_control_table(ct: &ControlTable) -> Self {
        let mut cfg = Self::default();
        cfg.min_position = ct.min_position_limit();
        cfg.max_position = ct.max_position_limit();
        cfg.velocity_limit = ct.velocity_limit();
        cfg.voltage_limit = ct.voltage_limit();
        cfg.min_bus_voltage = ct.min_bus_voltage();
        cfg.max_bus_voltage = ct.max_bus_voltage();
        cfg.i_peak_max = ct.current_limit();
        cfg.i_cont = if cfg.i_peak_max > 0.0 {
            cfg.i_peak_max * 0.6
        } else {
            0.0
        };
        cfg.temp_limit_mosfet = ct.temp_limit_mosfet();
        cfg.temp_limit_mcu = ct.temp_limit_mcu();
        cfg.temp_limit_motor = ct.temp_limit_motor();
        cfg
    }
}

/// Per-tick telemetry and command snapshot fed to [`SafetySupervisor::evaluate`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SafetyInput {
    /// Elapsed tick duration in microseconds.
    pub dt_us: u32,
    /// Whether the motor channel is currently enabled.
    pub enabled: bool,
    /// Active motion control mode.
    pub control_mode: MotionControlType,
    /// Requested setpoint (rad, rad/s, or V/A depending on `control_mode`).
    pub target: f32,
    /// Measured shaft angle (rad).
    pub angle: f32,
    /// Measured shaft velocity (rad/s).
    pub velocity: f32,
    /// Voltage currently applied to the motor (V).
    pub applied_voltage: f32,
    /// Measured motor or DC bus current (A).
    pub current_a: f32,
    /// Measured DC bus supply voltage (V).
    pub bus_voltage: f32,
    /// 3-zone thermal readings (°C; `f32::NAN` for unequipped zones).
    pub temps: ThermalReadings,
    /// Health status reported by the active position sensor.
    pub sensor_status: SensorStatus,
    /// Hardware gate-driver fault input (e.g. `nFAULT` or SPI fault).
    pub driver_fault: bool,
    /// Time elapsed since last valid host command (ms).
    pub comm_age_ms: u32,
    /// Optional stepper following error `(commanded_angle - measured_angle)` in radians.
    pub stepper_error_rad: Option<f32>,
}

impl Default for SafetyInput {
    fn default() -> Self {
        Self {
            dt_us: 1000,
            enabled: false,
            control_mode: MotionControlType::torque,
            target: 0.0,
            angle: 0.0,
            velocity: 0.0,
            applied_voltage: 0.0,
            current_a: 0.0,
            bus_voltage: 12.0,
            temps: ThermalReadings::unequipped(),
            sensor_status: SensorStatus::Ok,
            driver_fault: false,
            comm_age_ms: 0,
            stepper_error_rad: None,
        }
    }
}

/// Per-tick safety decision returned by [`SafetySupervisor::evaluate`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SafetyOutputBits(pub u16);

/// Per-tick safety decision returned by [`SafetySupervisor::evaluate`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SafetyOutput {
    /// Target clamped to `[min_position, max_position]` in position modes.
    pub clamped_target: f32,
    /// Bus-voltage-derated effective voltage limit (V).
    pub effective_voltage_limit: f32,
    /// `true` when any latched disarm fault is active and the bridge must coast.
    pub disarm: bool,
    /// Active fault bitmask matching [`crate::control_table::error_flags`].
    pub fault_flags: u16,
}

/// Fault bits that require disarming the power bridge into Coast mode.
const DISARM_FAULT_MASK: u16 = error_flags::OVERCURRENT
    | error_flags::OVERHEAT
    | error_flags::OVERVOLTAGE
    | error_flags::UNDERVOLTAGE
    | error_flags::DRIVER_FAULT
    | error_flags::STALL
    | error_flags::SENSOR_FAULT
    | error_flags::COMM_TIMEOUT
    | error_flags::DESYNC;

/// Fault bits that apply board-wide across all actuator channels when asserted
/// by any motor or latched in the control table.
pub const BOARD_GLOBAL_ERROR_MASK: u16 = error_flags::FLASH_CORRUPT
    | error_flags::DRIVER_FAULT
    | error_flags::OVERHEAT_MCU
    | error_flags::UNDERVOLTAGE
    | error_flags::OVERVOLTAGE;

/// Board-global fault bits that remain latched in the control table even when
/// no individual motor supervisor currently asserts them.
pub const LATCHED_GLOBAL_ERROR_MASK: u16 =
    error_flags::FLASH_CORRUPT | error_flags::DRIVER_FAULT;

/// Result of aggregating per-motor supervisor fault bitmasks with existing
/// control-table global latch bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AggregatedFaults {
    /// Fault bits that propagate to every motor channel's `hardware_error_status`.
    pub board_global: u16,
    /// Combined fault bitmask to publish into the shared `ControlTable`.
    pub control_table: u16,
}

/// Aggregate per-motor fault flags with latched board-global bits from the
/// existing `ControlTable::hardware_error_status()`.
///
/// - Bits in [`LATCHED_GLOBAL_ERROR_MASK`] are preserved from `existing_ct_err`
///   even when all `motor_faults` are `0`.
/// - Non-latched bits in `existing_ct_err` (e.g. a cleared per-motor
///   `SENSOR_FAULT`) are dropped when no motor currently asserts them.
/// - Any bit in [`BOARD_GLOBAL_ERROR_MASK`] asserted by any motor promotes into
///   `board_global`.
/// - `control_table` equals `board_global | union(motor_faults)`.
#[inline]
pub fn aggregate_hardware_faults(existing_ct_err: u16, motor_faults: &[u16]) -> AggregatedFaults {
    let mut all_motor_faults = 0u16;
    for &f in motor_faults {
        all_motor_faults |= f;
    }
    let latched_global = existing_ct_err & LATCHED_GLOBAL_ERROR_MASK;
    let board_global = latched_global | (all_motor_faults & BOARD_GLOBAL_ERROR_MASK);
    let control_table = board_global | all_motor_faults;
    AggregatedFaults {
        board_global,
        control_table,
    }
}

/// Sub-cause code recorded when [`error_flags::SENSOR_FAULT`] is latched.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SensorFaultCause {
    /// No sensor fault recorded since initialization or `clear_faults()`.
    #[default]
    None = 0,
    /// Communication bus NACK, timeout, or peripheral disconnected.
    Disconnected = 1,
    /// Frame CRC / parity check failed.
    CrcError = 2,
    /// Magnetic field out of range (too weak / too strong / loss of magnet).
    MagFieldFault = 3,
    /// Sensor angle was `NaN` or `Inf`.
    NonFinite = 4,
    /// Single-tick angle delta exceeded `max_angle_jump_rad`.
    AngleJump = 5,
    /// Consecutive samples frozen despite commanded motion or stale timestamp.
    FrozenSample = 6,
}

impl SensorFaultCause {
    /// Map a [`SensorStatus`] to its corresponding [`SensorFaultCause`].
    #[inline]
    pub const fn from_sensor_status(status: SensorStatus) -> Self {
        match status {
            SensorStatus::Ok => Self::None,
            SensorStatus::Disconnected => Self::Disconnected,
            SensorStatus::CrcError => Self::CrcError,
            SensorStatus::MagFieldFault => Self::MagFieldFault,
            SensorStatus::FrozenSample => Self::FrozenSample,
        }
    }
}

/// Stateful, zero-heap, `O(1)` per-tick safety supervisor.
#[derive(Debug, Clone)]
pub struct SafetySupervisor {
    config: SafetyConfig,
    latched_faults: u16,
    last_sensor_fault_cause: u8,
    i2t_energy: f32,
    was_enabled: bool,
    prev_drive_sign: i8,
    grace_remaining_us: u32,
    stall_elapsed_us: u32,
    anchor_angle: f32,
    prev_angle: f32,
    has_prev_angle: bool,
    runaway_elapsed_us: u32,
    runaway_ref_err: f32,
    prev_runaway_err: f32,
    has_runaway_ref: bool,
}

impl SafetySupervisor {
    /// Create a new [`SafetySupervisor`] with the given configuration.
    pub const fn new(config: SafetyConfig) -> Self {
        Self {
            config,
            latched_faults: 0,
            last_sensor_fault_cause: 0,
            i2t_energy: 0.0,
            was_enabled: false,
            prev_drive_sign: 0,
            grace_remaining_us: 0,
            stall_elapsed_us: 0,
            anchor_angle: 0.0,
            prev_angle: 0.0,
            has_prev_angle: false,
            runaway_elapsed_us: 0,
            runaway_ref_err: 0.0,
            prev_runaway_err: 0.0,
            has_runaway_ref: false,
        }
    }

    /// Borrow the active [`SafetyConfig`].
    #[inline]
    pub const fn config(&self) -> &SafetyConfig {
        &self.config
    }

    /// Mutably borrow the active [`SafetyConfig`].
    #[inline]
    pub fn config_mut(&mut self) -> &mut SafetyConfig {
        &mut self.config
    }

    /// Replace the active [`SafetyConfig`].
    #[inline]
    pub fn set_config(&mut self, config: SafetyConfig) {
        self.config = config;
    }

    /// Return the currently latched fault bitmask.
    #[inline]
    pub const fn fault_flags(&self) -> u16 {
        self.latched_faults
    }

    /// Return the accumulated `I²t` thermal energy (`A²·s`).
    #[inline]
    pub const fn i2t_energy(&self) -> f32 {
        self.i2t_energy
    }

    /// Return the first [`SensorFaultCause`] code latched since boot or
    /// [`Self::clear_faults`].
    #[inline]
    pub const fn last_sensor_fault_cause(&self) -> u8 {
        self.last_sensor_fault_cause
    }

    /// Reset the previous-angle sample used by the single-tick angle-jump guard.
    /// Call whenever the reported shaft angle frame changes discontinuously
    /// (e.g. `sensor_direction` flip or mechanical zero update) while enabled.
    #[inline]
    pub fn reset_angle_tracking(&mut self) {
        self.has_prev_angle = false;
    }

    /// Record a [`SensorFaultCause`] if no earlier cause is already latched.
    #[inline]
    fn record_sensor_fault_cause(&mut self, cause: SensorFaultCause) {
        if self.last_sensor_fault_cause == SensorFaultCause::None as u8 {
            self.last_sensor_fault_cause = cause as u8;
        }
    }

    /// Clear all latched faults and reset internal accumulators/timers.
    pub fn clear_faults(&mut self) {
        self.latched_faults = 0;
        self.last_sensor_fault_cause = 0;
        self.i2t_energy = 0.0;
        self.stall_elapsed_us = 0;
        self.grace_remaining_us = 0;
        self.has_prev_angle = false;
        self.runaway_elapsed_us = 0;
        self.runaway_ref_err = 0.0;
        self.prev_runaway_err = 0.0;
        self.has_runaway_ref = false;
    }

    /// Evaluate one control tick in `O(1)` time.
    pub fn evaluate(&mut self, input: &SafetyInput) -> SafetyOutput {
        let dt_s = (input.dt_us as f32) * 1e-6;
        let mut tick_flags: u16 = 0;

        // 1. Soft position limits (pre-drive target clamping in position modes)
        let mut clamped_target = input.target;
        let has_soft_limits = self.config.min_position < self.config.max_position;
        if has_soft_limits
            && matches!(
                input.control_mode,
                MotionControlType::angle
                    | MotionControlType::angle_nocascade
                    | MotionControlType::angle_openloop
            )
        {
            if input.target < self.config.min_position {
                clamped_target = self.config.min_position;
                tick_flags |= error_flags::POSITION_LIMIT;
            } else if input.target > self.config.max_position {
                clamped_target = self.config.max_position;
                tick_flags |= error_flags::POSITION_LIMIT;
            }
        }

        // 2. Velocity limit monitoring (non-disarming advisory flag)
        if self.config.velocity_limit > 0.0
            && libm::fabsf(input.velocity) > self.config.velocity_limit
        {
            tick_flags |= error_flags::VELOCITY_LIMIT;
        }

        // 3. Bus-voltage derating & under/overvoltage protection
        let effective_voltage_limit = if input.bus_voltage > 0.5 {
            if self.config.voltage_limit > 0.0 {
                self.config.voltage_limit.min(input.bus_voltage)
            } else {
                input.bus_voltage
            }
        } else {
            self.config.voltage_limit
        };

        if self.config.min_bus_voltage > 0.0 && input.bus_voltage < self.config.min_bus_voltage {
            self.latched_faults |= error_flags::UNDERVOLTAGE;
        }
        if self.config.max_bus_voltage > 0.0 && input.bus_voltage > self.config.max_bus_voltage {
            self.latched_faults |= error_flags::OVERVOLTAGE;
        }

        // 4. I²t thermal current protection + instantaneous peak & hard ceiling
        let abs_i = libm::fabsf(input.current_a);
        if self.config.i_peak_max > 0.0 && abs_i > self.config.i_peak_max {
            self.latched_faults |= error_flags::OVERCURRENT;
        }
        if self.config.hard_overcurrent_a > 0.0 && abs_i > self.config.hard_overcurrent_a {
            self.latched_faults |= error_flags::OVERCURRENT;
        }
        if self.config.i_cont > 0.0 && self.config.i2t_limit > 0.0 && dt_s > 0.0 {
            let delta_e =
                (input.current_a * input.current_a - self.config.i_cont * self.config.i_cont)
                    * dt_s;
            self.i2t_energy = (self.i2t_energy + delta_e).clamp(0.0, self.config.i2t_limit * 1.1);
            if self.i2t_energy >= self.config.i2t_limit {
                self.latched_faults |= error_flags::OVERCURRENT;
            }
        }

        // 5. 3-zone thermal shutdown (NaN marks unequipped zones)
        for (temp, limit, zone_flag) in [
            (
                input.temps.mosfet,
                self.config.temp_limit_mosfet,
                error_flags::OVERHEAT_MOSFET,
            ),
            (
                input.temps.mcu,
                self.config.temp_limit_mcu,
                error_flags::OVERHEAT_MCU,
            ),
            (
                input.temps.motor,
                self.config.temp_limit_motor,
                error_flags::OVERHEAT_MOTOR,
            ),
        ] {
            if limit > 0.0 && !temp.is_nan() && temp > limit {
                self.latched_faults |= error_flags::OVERHEAT | zone_flag;
            }
        }

        // 6. Hardware gate driver fault
        if input.driver_fault {
            self.latched_faults |= error_flags::DRIVER_FAULT;
        }

        // 7. Sensor health check in closed-loop modes
        let is_closed_loop = matches!(
            input.control_mode,
            MotionControlType::torque
                | MotionControlType::velocity
                | MotionControlType::angle
                | MotionControlType::angle_nocascade
        );
        if input.enabled && is_closed_loop && input.sensor_status != SensorStatus::Ok {
            self.latched_faults |= error_flags::SENSOR_FAULT;
            self.record_sensor_fault_cause(SensorFaultCause::from_sensor_status(
                input.sensor_status,
            ));
        }

        // 8. Stepper following-error desync guard
        if input.enabled && self.config.desync_limit_rad > 0.0 {
            if let Some(err) = input.stepper_error_rad {
                if libm::fabsf(err) > self.config.desync_limit_rad {
                    self.latched_faults |= error_flags::DESYNC;
                }
            }
        }

        // 9. Host communication watchdog
        if input.enabled
            && self.config.comm_timeout_ms > 0
            && input.comm_age_ms > self.config.comm_timeout_ms
        {
            self.latched_faults |= error_flags::COMM_TIMEOUT;
        }

        // 10. Enable-edge target step guard in position mode
        let rising_enable = !self.was_enabled && input.enabled;
        if rising_enable
            && self.config.max_enable_step_rad > 0.0
            && matches!(
                input.control_mode,
                MotionControlType::angle | MotionControlType::angle_nocascade
            )
        {
            if !clamped_target.is_finite()
                || !input.angle.is_finite()
                || libm::fabsf(clamped_target - input.angle) > self.config.max_enable_step_rad
            {
                self.latched_faults |= error_flags::DESYNC;
            }
        }

        // 11. Single-tick sensor angle jump guard in closed-loop modes
        if input.enabled && is_closed_loop && self.config.max_angle_jump_rad > 0.0 {
            if !input.angle.is_finite() {
                self.latched_faults |= error_flags::SENSOR_FAULT;
                self.record_sensor_fault_cause(SensorFaultCause::NonFinite);
            } else {
                if self.has_prev_angle
                    && libm::fabsf(input.angle - self.prev_angle) > self.config.max_angle_jump_rad
                {
                    self.latched_faults |= error_flags::SENSOR_FAULT;
                    self.record_sensor_fault_cause(SensorFaultCause::AngleJump);
                }
                self.prev_angle = input.angle;
                self.has_prev_angle = true;
            }
        } else if !input.enabled {
            self.has_prev_angle = false;
        }

        // 12. Wrong-direction / runaway guard in angle mode
        self.evaluate_runaway(input, clamped_target);

        // 13. Kinematic stall detector with startup / reversal breakaway grace
        self.evaluate_stall(input);

        let fault_flags = self.latched_faults | tick_flags;
        let disarm = (self.latched_faults & DISARM_FAULT_MASK) != 0;

        SafetyOutput {
            clamped_target,
            effective_voltage_limit,
            disarm,
            fault_flags,
        }
    }

    fn evaluate_runaway(&mut self, input: &SafetyInput, clamped_target: f32) {
        if !input.enabled
            || self.config.runaway_timeout_ms == 0
            || !matches!(
                input.control_mode,
                MotionControlType::angle | MotionControlType::angle_nocascade
            )
        {
            self.runaway_elapsed_us = 0;
            self.runaway_ref_err = 0.0;
            self.prev_runaway_err = 0.0;
            self.has_runaway_ref = false;
            return;
        }

        let err = libm::fabsf(clamped_target - input.angle);
        let drive_active = libm::fabsf(input.applied_voltage) >= self.config.v_stall_min;
        if !drive_active || !err.is_finite() {
            self.runaway_elapsed_us = 0;
            self.runaway_ref_err = 0.0;
            self.prev_runaway_err = 0.0;
            self.has_runaway_ref = false;
            return;
        }

        if !self.has_runaway_ref {
            self.runaway_ref_err = err;
            self.prev_runaway_err = err;
            self.has_runaway_ref = true;
            self.runaway_elapsed_us = 0;
            return;
        }

        if err < self.prev_runaway_err {
            // Error is shrinking (motor converging toward target) -> reset window.
            self.runaway_ref_err = err;
            self.prev_runaway_err = err;
            self.runaway_elapsed_us = 0;
        } else {
            self.prev_runaway_err = err;
            if err > self.runaway_ref_err + self.config.delta_pos_eps {
                self.runaway_elapsed_us = self.runaway_elapsed_us.saturating_add(input.dt_us);
                let limit_us = self.config.runaway_timeout_ms.saturating_mul(1000);
                if self.runaway_elapsed_us >= limit_us {
                    self.latched_faults |= error_flags::DESYNC;
                }
            }
        }
    }

    fn evaluate_stall(&mut self, input: &SafetyInput) {
        if !input.enabled || self.config.stall_timeout_ms == 0 {
            self.was_enabled = input.enabled;
            self.stall_elapsed_us = 0;
            self.grace_remaining_us = 0;
            self.prev_drive_sign = 0;
            self.anchor_angle = input.angle;
            return;
        }

        let drive_active = libm::fabsf(input.applied_voltage) >= self.config.v_stall_min;
        let drive_sign = if !drive_active {
            0
        } else if input.applied_voltage > 0.0 {
            1
        } else {
            -1
        };

        // Start breakaway grace on enable rising edge or drive-polarity reversal
        let rising_enable = !self.was_enabled && input.enabled;
        let reversed = drive_sign != 0 && self.prev_drive_sign != 0 && drive_sign != self.prev_drive_sign;
        if rising_enable || reversed {
            self.grace_remaining_us = self.config.startup_grace_ms.saturating_mul(1000);
            self.stall_elapsed_us = 0;
            self.anchor_angle = input.angle;
        }

        self.was_enabled = input.enabled;
        if drive_sign != 0 {
            self.prev_drive_sign = drive_sign;
        }

        if self.grace_remaining_us > 0 {
            self.grace_remaining_us = self.grace_remaining_us.saturating_sub(input.dt_us);
            self.anchor_angle = input.angle;
            return;
        }

        if !drive_active {
            self.stall_elapsed_us = 0;
            self.anchor_angle = input.angle;
            return;
        }

        let moving_vel = libm::fabsf(input.velocity) > self.config.v_zero_thresh;
        let moved_pos = libm::fabsf(input.angle - self.anchor_angle) > self.config.delta_pos_eps;

        if moving_vel || moved_pos {
            self.stall_elapsed_us = 0;
            self.anchor_angle = input.angle;
        } else {
            self.stall_elapsed_us = self.stall_elapsed_us.saturating_add(input.dt_us);
            let limit_us = self.config.stall_timeout_ms.saturating_mul(1000);
            if self.stall_elapsed_us >= limit_us {
                self.latched_faults |= error_flags::STALL;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_input() -> SafetyInput {
        SafetyInput {
            dt_us: 1000,
            enabled: true,
            control_mode: MotionControlType::angle,
            target: 0.0,
            angle: 0.0,
            velocity: 0.0,
            applied_voltage: 0.0,
            current_a: 0.1,
            bus_voltage: 12.0,
            temps: ThermalReadings::unequipped(),
            sensor_status: SensorStatus::Ok,
            driver_fault: false,
            comm_age_ms: 0,
            stepper_error_rad: None,
        }
    }

    #[test]
    fn test_soft_limits_clamp_without_disarming() {
        let mut cfg = SafetyConfig::default();
        cfg.min_position = -1.5;
        cfg.max_position = 1.5;
        let mut sup = SafetySupervisor::new(cfg);

        let mut inp = base_input();
        inp.target = 2.4;
        let out = sup.evaluate(&inp);
        assert_eq!(out.clamped_target, 1.5);
        assert_ne!(out.fault_flags & error_flags::POSITION_LIMIT, 0);
        assert!(!out.disarm);

        inp.target = -3.0;
        let out = sup.evaluate(&inp);
        assert_eq!(out.clamped_target, -1.5);
        assert_ne!(out.fault_flags & error_flags::POSITION_LIMIT, 0);
        assert!(!out.disarm);

        // Inside limits clears advisory flag
        inp.target = 0.5;
        let out = sup.evaluate(&inp);
        assert_eq!(out.clamped_target, 0.5);
        assert_eq!(out.fault_flags & error_flags::POSITION_LIMIT, 0);
    }

    #[test]
    fn test_dc_heavy_moving_load_does_not_false_trip_stall() {
        let mut cfg = SafetyConfig::default();
        cfg.stall_timeout_ms = 200;
        cfg.startup_grace_ms = 50;
        cfg.i_cont = 0.5;
        cfg.i2t_limit = 5.0; // enough thermal headroom for test
        let mut sup = SafetySupervisor::new(cfg);

        let mut inp = base_input();
        inp.applied_voltage = 6.0;
        inp.current_a = 0.8; // heavy load > i_cont, but moving!
        inp.velocity = 1.5;

        for step in 0..400 {
            inp.angle = (step as f32) * 0.0015;
            let out = sup.evaluate(&inp);
            assert!(!out.disarm, "heavy moving load tripped at step {step}");
            assert_eq!(out.fault_flags & error_flags::STALL, 0);
        }
    }

    #[test]
    fn test_dc_hard_stop_stall_and_startup_grace() {
        let mut cfg = SafetyConfig::default();
        cfg.stall_timeout_ms = 100;
        cfg.startup_grace_ms = 50;
        let mut sup = SafetySupervisor::new(cfg);

        let mut inp = base_input();
        inp.applied_voltage = 5.0;
        inp.current_a = 0.035; // N20 gear-slip current (~35 mA)
        inp.velocity = 0.0;
        inp.angle = 0.5;

        // First 50 ms = startup grace, plus 99 ms = 149 ms -> still armed
        for _ in 0..149 {
            let out = sup.evaluate(&inp);
            assert!(!out.disarm);
        }

        // At 150 ms (50 ms grace + 100 ms stall window) -> STALL trips!
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::STALL, 0);
    }

    #[test]
    fn test_i2t_allows_transient_peak_and_trips_sustained_overload() {
        let mut cfg = SafetyConfig::default();
        cfg.i_cont = 1.0;
        cfg.i2t_limit = 0.5; // A^2 * s
        cfg.i_peak_max = 4.0;
        cfg.stall_timeout_ms = 0; // isolate I2t
        let mut sup = SafetySupervisor::new(cfg);

        let mut inp = base_input();
        // 2.0 A -> (4 - 1) = 3.0 A^2/s. Over 100 ms = 0.3 A^2*s < 0.5 -> allowed
        inp.current_a = 2.0;
        for _ in 0..100 {
            let out = sup.evaluate(&inp);
            assert!(!out.disarm);
        }

        // Continue for another 100 ms -> 0.6 > 0.5 -> OVERCURRENT!
        let mut tripped = false;
        for _ in 0..100 {
            let out = sup.evaluate(&inp);
            if out.disarm {
                assert_ne!(out.fault_flags & error_flags::OVERCURRENT, 0);
                tripped = true;
                break;
            }
        }
        assert!(tripped);

        // Instantaneous peak ceiling trips in 1 tick
        sup.clear_faults();
        inp.current_a = 4.5;
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::OVERCURRENT, 0);
    }

    #[test]
    fn hard_overcurrent_trips_independent_of_i_peak_max() {
        let mut cfg = SafetyConfig::default();
        cfg.i_peak_max = 5.0;
        cfg.hard_overcurrent_a = 0.6;
        let mut sup = SafetySupervisor::new(cfg);
        let mut inp = base_input();
        inp.current_a = 0.65;
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::OVERCURRENT, 0);
    }

    #[test]
    fn test_voltage_derating_and_over_undervoltage_disarm() {
        let mut cfg = SafetyConfig::default();
        cfg.voltage_limit = 12.0;
        cfg.min_bus_voltage = 6.0;
        cfg.max_bus_voltage = 16.0;
        let mut sup = SafetySupervisor::new(cfg);

        let mut inp = base_input();
        inp.bus_voltage = 8.4;
        let out = sup.evaluate(&inp);
        assert!(!out.disarm);
        assert!((out.effective_voltage_limit - 8.4).abs() < 1e-4);

        inp.bus_voltage = 5.0;
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::UNDERVOLTAGE, 0);

        sup.clear_faults();
        inp.bus_voltage = 17.5;
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::OVERVOLTAGE, 0);
    }

    #[test]
    fn test_sensor_fault_disarms_closed_loop_only() {
        let mut sup = SafetySupervisor::new(SafetyConfig::default());

        // Open-loop ignores sensor fault
        let mut inp = base_input();
        inp.control_mode = MotionControlType::velocity_openloop;
        inp.sensor_status = SensorStatus::Disconnected;
        let out = sup.evaluate(&inp);
        assert!(!out.disarm);
        assert_eq!(out.fault_flags & error_flags::SENSOR_FAULT, 0);

        // Closed-loop disarms on CRC / disconnect / magnet fault
        inp.control_mode = MotionControlType::angle;
        inp.sensor_status = SensorStatus::CrcError;
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::SENSOR_FAULT, 0);
    }

    #[test]
    fn test_stepper_desync_driver_fault_thermal_and_comm_watchdog() {
        let mut cfg = SafetyConfig::default();
        cfg.desync_limit_rad = 0.25;
        cfg.comm_timeout_ms = 50;
        let mut sup = SafetySupervisor::new(cfg);

        let mut inp = base_input();
        inp.stepper_error_rad = Some(0.30);
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::DESYNC, 0);

        sup.clear_faults();
        inp.stepper_error_rad = None;
        inp.comm_age_ms = 60;
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::COMM_TIMEOUT, 0);

        sup.clear_faults();
        inp.comm_age_ms = 0;
        inp.driver_fault = true;
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::DRIVER_FAULT, 0);

        sup.clear_faults();
        inp.driver_fault = false;
        inp.temps.motor = 95.0;
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(
            out.fault_flags & (error_flags::OVERHEAT | error_flags::OVERHEAT_MOTOR),
            0
        );
    }

    #[test]
    fn test_enable_step_guard_disarms_on_excessive_target_or_nan() {
        let mut cfg = SafetyConfig::default();
        cfg.max_enable_step_rad = 0.5;
        let mut sup = SafetySupervisor::new(cfg);

        // Disabled -> Enabled with small step: allowed
        let mut inp = base_input();
        inp.enabled = false;
        inp.angle = 1.0;
        inp.target = 1.2;
        assert!(!sup.evaluate(&inp).disarm);

        inp.enabled = true;
        assert!(!sup.evaluate(&inp).disarm);

        // Disable, then re-enable with excessive step -> disarms
        inp.enabled = false;
        assert!(!sup.evaluate(&inp).disarm);
        inp.enabled = true;
        inp.target = 2.5;
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::DESYNC, 0);

        // Non-finite target on enable edge -> disarms
        sup.clear_faults();
        inp.enabled = false;
        assert!(!sup.evaluate(&inp).disarm);
        inp.enabled = true;
        inp.target = f32::NAN;
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
    }

    #[test]
    fn test_angle_jump_guard_disarms_with_sensor_fault() {
        let mut cfg = SafetyConfig::default();
        cfg.max_angle_jump_rad = 1.0;
        let mut sup = SafetySupervisor::new(cfg);

        let mut inp = base_input();
        inp.angle = 0.2;
        assert!(!sup.evaluate(&inp).disarm);

        inp.angle = 0.5;
        assert!(!sup.evaluate(&inp).disarm);

        // Sudden 2.0 rad jump in 1 ms -> SENSOR_FAULT (AngleJump)
        inp.angle = 2.5;
        let out = sup.evaluate(&inp);
        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::SENSOR_FAULT, 0);
        assert_eq!(sup.last_sensor_fault_cause(), SensorFaultCause::AngleJump as u8);

        // First cause is preserved even if a later CrcError arrives before clear_faults()
        inp.sensor_status = SensorStatus::CrcError;
        let _ = sup.evaluate(&inp);
        assert_eq!(sup.last_sensor_fault_cause(), SensorFaultCause::AngleJump as u8);

        // clear_faults() resets sub-cause to None
        sup.clear_faults();
        assert_eq!(sup.last_sensor_fault_cause(), SensorFaultCause::None as u8);
    }

    #[test]
    fn test_sensor_fault_causes_and_reset_angle_tracking() {
        let mut cfg = SafetyConfig::default();
        cfg.max_angle_jump_rad = 1.0;
        let mut sup = SafetySupervisor::new(cfg);
        let mut inp = base_input();

        // reset_angle_tracking prevents false AngleJump when angle frame flips
        inp.angle = 1.2;
        assert!(!sup.evaluate(&inp).disarm);
        sup.reset_angle_tracking();
        inp.angle = -1.2;
        assert!(!sup.evaluate(&inp).disarm);
        assert_eq!(sup.last_sensor_fault_cause(), SensorFaultCause::None as u8);

        // NonFinite -> cause 4
        inp.angle = f32::NAN;
        assert!(sup.evaluate(&inp).disarm);
        assert_eq!(sup.last_sensor_fault_cause(), SensorFaultCause::NonFinite as u8);

        // Status mappings
        for (status, expected) in [
            (SensorStatus::Disconnected, SensorFaultCause::Disconnected),
            (SensorStatus::CrcError, SensorFaultCause::CrcError),
            (SensorStatus::MagFieldFault, SensorFaultCause::MagFieldFault),
            (SensorStatus::FrozenSample, SensorFaultCause::FrozenSample),
        ] {
            sup.clear_faults();
            let mut s_inp = base_input();
            s_inp.sensor_status = status;
            let out = sup.evaluate(&s_inp);
            assert!(out.disarm);
            assert_ne!(out.fault_flags & error_flags::SENSOR_FAULT, 0);
            assert_eq!(sup.last_sensor_fault_cause(), expected as u8);
        }
    }

    #[test]
    fn test_runaway_guard_disarms_on_sustained_wrong_direction_motion() {
        let mut cfg = SafetyConfig::default();
        cfg.stall_timeout_ms = 0; // isolate runaway guard
        cfg.runaway_timeout_ms = 50;
        cfg.v_stall_min = 1.0;
        cfg.delta_pos_eps = 0.02;
        let mut sup = SafetySupervisor::new(cfg);

        let mut inp = base_input();
        inp.control_mode = MotionControlType::angle;
        inp.target = 0.5;
        inp.angle = 0.0;
        inp.applied_voltage = 3.0;

        // Converging motion does not trip
        for step in 0..80 {
            inp.angle = (step as f32) * 0.005;
            assert!(!sup.evaluate(&inp).disarm);
        }

        // Now reverse direction: angle moves away from target 0.5
        let start_angle = inp.angle;
        let mut tripped = false;
        for step in 1..100 {
            inp.angle = start_angle - (step as f32) * 0.01;
            let out = sup.evaluate(&inp);
            if out.disarm {
                tripped = true;
                break;
            }
        }
        assert!(tripped);
    }

    #[test]
    fn aggregate_hardware_faults_preserves_latched_and_drops_cleared_bits() {
        // 1. Latched global bits persist even when all motor_faults are 0.
        let existing = error_flags::FLASH_CORRUPT | error_flags::DRIVER_FAULT;
        let agg = aggregate_hardware_faults(existing, &[0, 0, 0]);
        assert_eq!(agg.board_global, existing);
        assert_eq!(agg.control_table, existing);

        // 2. Non-latched bits in existing_ct_err (e.g. cleared SENSOR_FAULT) are dropped.
        let existing_with_stale =
            error_flags::FLASH_CORRUPT | error_flags::SENSOR_FAULT | error_flags::STALL;
        let agg = aggregate_hardware_faults(existing_with_stale, &[0, 0, 0]);
        assert_eq!(agg.board_global, error_flags::FLASH_CORRUPT);
        assert_eq!(agg.control_table, error_flags::FLASH_CORRUPT);
        assert_eq!(agg.control_table & error_flags::SENSOR_FAULT, 0);
        assert_eq!(agg.control_table & error_flags::STALL, 0);

        // 3. Motor-local faults stay out of board_global; supply/MCU thermal faults promote.
        let faults = [
            error_flags::SENSOR_FAULT,
            error_flags::UNDERVOLTAGE | error_flags::STALL,
            error_flags::OVERVOLTAGE | error_flags::OVERHEAT_MCU,
        ];
        let agg = aggregate_hardware_faults(0, &faults);
        let expected_global =
            error_flags::UNDERVOLTAGE | error_flags::OVERVOLTAGE | error_flags::OVERHEAT_MCU;
        let union = faults[0] | faults[1] | faults[2];
        assert_eq!(agg.board_global, expected_global);
        assert_eq!(agg.board_global & error_flags::SENSOR_FAULT, 0);
        assert_eq!(agg.board_global & error_flags::STALL, 0);

        // 4. control_table == board_global | union(motor_faults).
        assert_eq!(agg.control_table, agg.board_global | union);
    }
}
