//! # calibration::autonomous — 1-call autonomous on-device calibration
//!
//! Automatically discovers mechanical limits via stall detection, samples transmission
//! transfer functions, validates monotonicity, constructs uniform [`LutTransmission`] models,
//! and packs 64-byte aligned [`FlashCalibrationData`] blocks.

use crate::common::time::Clock;
use crate::traits::sensor::Sensor;
use crate::kinematics::actuator::motor::MotorControl;
use crate::kinematics::calibration::storage::FlashCalibrationData;
use crate::kinematics::transmission::lut::LutTransmission;
use super::{CalibCommand, CalibState};

/// Calibration errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationError {
    /// Actuator failed to reach stall or timed out.
    StallTimeout,
    /// Minimum limit is greater than or equal to maximum limit.
    InvalidLimits,
    /// Measured output trajectory is not monotonic.
    NonMonotonic,
    /// Mechanical endstop or sensor error during sweep.
    HardwareFault,
    /// Calibration not started or invalid sequence.
    InvalidState,
}

/// Configuration parameters for autonomous calibration routine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CalibrationConfig {
    /// Safe velocity for limit discovery sweep (rad/s).
    pub sweep_velocity: f32,
    /// Motor current or voltage limit during limit probing.
    pub probe_limit: f32,
    /// Probing current ceiling (A) when closed-loop current sensing is available.
    pub probe_current_a: f32,
    /// Probing voltage ceiling (V) when falling back to voltage-mode probing.
    pub probe_voltage_v: f32,
    /// Velocity threshold below which stall is declared (rad/s).
    pub stall_vel_threshold: f32,
    /// Number of successive stall samples required to confirm endstop.
    pub stall_confirm_samples: usize,
    /// Maximum search timeout in microseconds.
    pub timeout_us: u32,
    /// When `true`, `step_discover_limits` drives raw voltage (`±probe_voltage_v`)
    /// in torque mode instead of closed-loop velocity (`±sweep_velocity`), so
    /// geared/high-stiction DC joints reach their mechanical stops reliably.
    pub use_voltage_probe: bool,
}

impl Default for CalibrationConfig {
    fn default() -> Self {
        Self {
            sweep_velocity: 1.0,
            probe_limit: 2.0,
            probe_current_a: 0.35,
            probe_voltage_v: 4.2,
            stall_vel_threshold: 0.05,
            stall_confirm_samples: 50,
            timeout_us: 10_000_000, // 10 seconds
            use_voltage_probe: false,
        }
    }
}

impl CalibrationConfig {
    /// Compute the effective probing limit based on current-sense availability.
    ///
    /// - With current sensing (`TorqueControlType::dc_current`):
    ///   `current_limit.min(self.probe_current_a).max(0.05)`
    /// - Without current sensing (`TorqueControlType::voltage` fallback):
    ///   `(voltage_limit * 0.8).min(self.probe_voltage_v).max(0.5)`
    pub fn effective_probe_limit(
        &self,
        has_current_sense: bool,
        current_limit: f32,
        voltage_limit: f32,
    ) -> f32 {
        if has_current_sense {
            current_limit.min(self.probe_current_a).max(0.05)
        } else {
            (voltage_limit * 0.8).min(self.probe_voltage_v).max(0.5)
        }
    }

    /// Compute and store `self.probe_limit` based on current-sense availability.
    pub fn resolve_probe_limit(
        &mut self,
        has_current_sense: bool,
        current_limit: f32,
        voltage_limit: f32,
    ) -> f32 {
        let lim = self.effective_probe_limit(has_current_sense, current_limit, voltage_limit);
        self.probe_limit = lim;
        lim
    }
}

/// Result of an autonomous calibration run.
#[derive(Clone, Debug, PartialEq)]
pub struct CalibrationResult<const N: usize> {
    /// Monotonic uniform LUT transmission.
    pub lut: LutTransmission<N>,
    /// Flash configuration header.
    pub config: FlashCalibrationData,
    /// Minimum discovered motor angle (rad).
    pub mot_min: f32,
    /// Maximum discovered motor angle (rad).
    pub mot_max: f32,
    /// Output joint angle at `mot_min` (rad).
    pub joint_min: f32,
    /// Output joint angle at `mot_max` (rad).
    pub joint_max: f32,
}

/// Phase of a non-blocking 1-DOF limit discovery sweep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LimitPhase {
    Idle,
    SeekMin,
    SeekMax,
}

/// Autonomous 1-call calibrator.
pub struct AutonomousCalibrator {
    pub config: CalibrationConfig,
    pub state: CalibState,
    pub progress: u8,
    pub aborted: bool,
    limit_phase: LimitPhase,
    limit_start_us: u32,
    limit_stall_cnt: usize,
    limit_mot_min: f32,
    stall_ref_angle: f32,
    stall_ref_us: u32,
    stall_ref_init: bool,
}

impl AutonomousCalibrator {
    /// Create a new autonomous calibrator with configuration.
    pub fn new(config: CalibrationConfig) -> Self {
        Self {
            config,
            state: CalibState::Idle,
            progress: 0,
            aborted: false,
            limit_phase: LimitPhase::Idle,
            limit_start_us: 0,
            limit_stall_cnt: 0,
            limit_mot_min: 0.0,
            stall_ref_angle: 0.0,
            stall_ref_us: 0,
            stall_ref_init: false,
        }
    }

    /// Process a calibration command trigger.
    pub fn handle_command(&mut self, cmd: CalibCommand) -> Result<CalibState, CalibrationError> {
        match cmd {
            CalibCommand::StartAutonomous => {
                self.aborted = false;
                self.state = CalibState::Running;
                self.progress = 0;
                Ok(self.state)
            }
            CalibCommand::Abort => {
                self.abort();
                Ok(self.state)
            }
            CalibCommand::Reset => {
                self.reset();
                Ok(self.state)
            }
            CalibCommand::None => Ok(self.state),
            _ => Err(CalibrationError::InvalidState),
        }
    }

    /// Abort active calibration routine.
    pub fn abort(&mut self) {
        self.aborted = true;
        self.limit_phase = LimitPhase::Idle;
        self.state = CalibState::Idle;
        self.progress = 0;
    }

    /// Reset calibrator state to Idle.
    pub fn reset(&mut self) {
        self.aborted = false;
        self.limit_phase = LimitPhase::Idle;
        self.state = CalibState::Idle;
        self.progress = 0;
    }

    /// Returns true if a non-blocking 1-DOF limit discovery is active.
    #[inline]
    pub fn is_discovering_limits(&self) -> bool {
        self.limit_phase != LimitPhase::Idle
    }

    /// Start a non-blocking 1-DOF limit discovery sweep.
    pub fn start_discover_limits(&mut self, now_us: u32) {
        self.aborted = false;
        self.state = CalibState::Running;
        self.progress = 10;
        self.limit_phase = LimitPhase::SeekMin;
        self.limit_start_us = now_us;
        self.limit_stall_cnt = 0;
        self.limit_mot_min = 0.0;
        self.stall_ref_init = false;
    }

    /// Advance non-blocking 1-DOF limit discovery by one control tick.
    pub fn step_discover_limits<M, C>(
        &mut self,
        motor: &mut M,
        clock: &C,
    ) -> Result<Option<(f32, f32)>, CalibrationError>
    where
        M: MotorControl<C>,
        C: Clock,
    {
        if self.aborted {
            self.limit_phase = LimitPhase::Idle;
            self.state = CalibState::Idle;
            return Err(CalibrationError::InvalidState);
        }
        let drive_cmd = if self.config.use_voltage_probe {
            self.config.probe_voltage_v
        } else {
            self.config.sweep_velocity
        };
        let target_cmd = match self.limit_phase {
            LimitPhase::Idle => return Ok(None),
            LimitPhase::SeekMin => -drive_cmd,
            LimitPhase::SeekMax => drive_cmd,
        };
        motor.move_motor(target_cmd, clock);
        motor.loop_foc(clock);

        let now_us = clock.now_us();
        let elapsed_us = now_us.wrapping_sub(self.limit_start_us);
        // Allow 500 ms to break static friction before declaring a stall (skipped
        // for ultra-short unit-test timeouts so mock tests stay instant).
        let min_move_us = if self.config.timeout_us > 500_000 { 500_000 } else { 0 };
        let stalled = if self.config.use_voltage_probe {
            // Sensor-based windowed angle-delta stall check: immune to TMAG5273
            // derivative velocity jitter so the joint stops promptly at the wall.
            let ang = motor.shaft_angle();
            if !self.stall_ref_init {
                self.stall_ref_angle = ang;
                self.stall_ref_us = now_us;
                self.stall_ref_init = true;
                false
            } else if (ang - self.stall_ref_angle).abs() >= 0.03 {
                self.stall_ref_angle = ang;
                self.stall_ref_us = now_us;
                false
            } else {
                elapsed_us >= min_move_us && now_us.wrapping_sub(self.stall_ref_us) >= 450_000
            }
        } else if elapsed_us >= min_move_us && motor.shaft_velocity().abs() < self.config.stall_vel_threshold {
            self.limit_stall_cnt += 1;
            self.limit_stall_cnt >= self.config.stall_confirm_samples
        } else {
            if elapsed_us >= min_move_us {
                self.limit_stall_cnt = 0;
            }
            false
        };

        if stalled {
            let ang = motor.shaft_angle();
            match self.limit_phase {
                LimitPhase::SeekMin => {
                    self.limit_mot_min = ang;
                    self.limit_phase = LimitPhase::SeekMax;
                    self.limit_start_us = now_us;
                    self.limit_stall_cnt = 0;
                    self.stall_ref_init = false;
                    self.progress = 50;
                }
                LimitPhase::SeekMax => {
                    self.limit_phase = LimitPhase::Idle;
                    self.stall_ref_init = false;
                    let lo = self.limit_mot_min.min(ang);
                    let hi = self.limit_mot_min.max(ang);
                    if (hi - lo) <= 1e-4 {
                        self.state = CalibState::Error;
                        return Err(CalibrationError::InvalidLimits);
                    }
                    self.progress = 100;
                    self.state = CalibState::Done;
                    return Ok(Some((lo, hi)));
                }
                LimitPhase::Idle => {}
            }
            return Ok(None);
        }

        if elapsed_us > self.config.timeout_us {
            self.limit_phase = LimitPhase::Idle;
            self.state = CalibState::Error;
            return Err(CalibrationError::StallTimeout);
        }
        Ok(None)
    }

    /// Returns true if abort was requested.
    pub fn is_aborted(&self) -> bool {
        self.aborted
    }

    /// Autonomous limit discovery lifecycle routine.
    /// Finds negative limit, positive limit, and verifies limits.
    pub fn discover_limits<M, C>(
        &mut self,
        motor: &mut M,
        clock: &C,
    ) -> Result<(f32, f32), CalibrationError>
    where
        M: MotorControl<C>,
        C: Clock,
    {
        if self.aborted {
            return Err(CalibrationError::InvalidState);
        }
        self.state = CalibState::Running;
        self.progress = 10;

        let mot_min = match self.find_endstop(motor, clock, -self.config.sweep_velocity) {
            Ok(min) => min,
            Err(e) => {
                self.state = CalibState::Error;
                return Err(e);
            }
        };

        if self.aborted {
            self.state = CalibState::Idle;
            return Err(CalibrationError::InvalidState);
        }
        self.progress = 50;

        let mot_max = match self.find_endstop(motor, clock, self.config.sweep_velocity) {
            Ok(max) => max,
            Err(e) => {
                self.state = CalibState::Error;
                return Err(e);
            }
        };

        if self.aborted {
            self.state = CalibState::Idle;
            return Err(CalibrationError::InvalidState);
        }

        if mot_max <= mot_min {
            self.state = CalibState::Error;
            return Err(CalibrationError::InvalidLimits);
        }

        self.progress = 100;
        self.state = CalibState::Done;
        Ok((mot_min, mot_max))
    }

    /// Autonomous limit homing lifecycle routine.
    /// Drives actuator in direction (+1.0 or -1.0) until stall endstop is confirmed.
    pub fn home_to_limit<M, C>(
        &mut self,
        motor: &mut M,
        clock: &C,
        direction: f32,
    ) -> Result<f32, CalibrationError>
    where
        M: MotorControl<C>,
        C: Clock,
    {
        if self.aborted {
            return Err(CalibrationError::InvalidState);
        }
        self.state = CalibState::Running;
        let vel = if direction < 0.0 {
            -self.config.sweep_velocity.abs()
        } else {
            self.config.sweep_velocity.abs()
        };
        let limit = match self.find_endstop(motor, clock, vel) {
            Ok(l) => l,
            Err(e) => {
                self.state = CalibState::Error;
                return Err(e);
            }
        };
        self.state = CalibState::Done;
        Ok(limit)
    }

    /// Fit a monotonic LUT transmission and pack flash configuration directly
    /// from known or measured mechanical limits and a sampling closure.
    pub fn fit_table<const N: usize, F>(
        &self,
        mot_min: f32,
        mot_max: f32,
        mut sample_fn: F,
    ) -> Result<CalibrationResult<N>, CalibrationError>
    where
        F: FnMut(f32) -> f32,
    {
        if N < 2 || mot_max <= mot_min {
            return Err(CalibrationError::InvalidLimits);
        }

        let delta = (mot_max - mot_min) / ((N - 1) as f32);
        let mut table = [0.0f32; N];

        for (i, slot) in table.iter_mut().enumerate() {
            let mot_angle = mot_min + (i as f32) * delta;
            *slot = sample_fn(mot_angle);
        }

        let lut = LutTransmission::new(mot_min, mot_max, table);
        if !lut.validate_monotonicity() {
            return Err(CalibrationError::NonMonotonic);
        }

        let joint_min = table[0];
        let joint_max = table[N - 1];

        let mut flash_cfg = FlashCalibrationData {
            joint_min,
            joint_max,
            lut_mot_min: mot_min,
            lut_mot_max: mot_max,
            lut_points: N as u16,
            ..Default::default()
        };
        flash_cfg.update_checksum();

        Ok(CalibrationResult {
            lut,
            config: flash_cfg,
            mot_min,
            mot_max,
            joint_min,
            joint_max,
        })
    }

    /// Execute a simulated or automated sweep given known motor limits and an output sensor.
    pub fn sweep_and_fit<const N: usize, S, C>(
        &self,
        mot_min: f32,
        mot_max: f32,
        sensor: &mut S,
        clock: &C,
        mut move_to: impl FnMut(f32),
    ) -> Result<CalibrationResult<N>, CalibrationError>
    where
        S: Sensor<C>,
        C: Clock,
    {
        if N < 2 || mot_max <= mot_min {
            return Err(CalibrationError::InvalidLimits);
        }

        let delta = (mot_max - mot_min) / ((N - 1) as f32);
        let mut table = [0.0f32; N];

        for (i, slot) in table.iter_mut().enumerate() {
            let mot_angle = mot_min + (i as f32) * delta;
            move_to(mot_angle);
            sensor.update(clock);
            *slot = sensor.get_angle();
        }

        let lut = LutTransmission::new(mot_min, mot_max, table);
        if !lut.validate_monotonicity() {
            return Err(CalibrationError::NonMonotonic);
        }

        let joint_min = table[0];
        let joint_max = table[N - 1];

        let mut flash_cfg = FlashCalibrationData {
            joint_min,
            joint_max,
            lut_mot_min: mot_min,
            lut_mot_max: mot_max,
            lut_points: N as u16,
            ..Default::default()
        };
        flash_cfg.update_checksum();

        Ok(CalibrationResult {
            lut,
            config: flash_cfg,
            mot_min,
            mot_max,
            joint_min,
            joint_max,
        })
    }

    /// Full end-to-end 1-call autonomous calibration routine on live motor and sensor.
    pub fn auto_calibrate<const N: usize, M, C, SOut>(
        &mut self,
        motor: &mut M,
        sensor: &mut SOut,
        clock: &C,
    ) -> Result<CalibrationResult<N>, CalibrationError>
    where
        M: MotorControl<C>,
        C: Clock,
        SOut: Sensor<C>,
    {
        if self.aborted {
            return Err(CalibrationError::InvalidState);
        }
        self.state = CalibState::Running;
        self.progress = 5;

        // 1. Discover negative endstop (mot_min)
        let mot_min = match self.find_endstop(motor, clock, -self.config.sweep_velocity) {
            Ok(min) => min,
            Err(e) => {
                self.state = CalibState::Error;
                return Err(e);
            }
        };

        if self.aborted {
            self.state = CalibState::Idle;
            return Err(CalibrationError::InvalidState);
        }
        self.progress = 35;

        // 2. Discover positive endstop (mot_max)
        let mot_max = match self.find_endstop(motor, clock, self.config.sweep_velocity) {
            Ok(max) => max,
            Err(e) => {
                self.state = CalibState::Error;
                return Err(e);
            }
        };

        if self.aborted {
            self.state = CalibState::Idle;
            return Err(CalibrationError::InvalidState);
        }
        self.progress = 65;

        if mot_max <= mot_min {
            self.state = CalibState::Error;
            return Err(CalibrationError::InvalidLimits);
        }

        // 3. Sweep across discovered range and sample
        let delta = (mot_max - mot_min) / ((N - 1) as f32);
        let mut table = [0.0f32; N];

        for (i, slot) in table.iter_mut().enumerate() {
            if self.aborted {
                self.state = CalibState::Idle;
                return Err(CalibrationError::InvalidState);
            }
            let target_mot = mot_min + (i as f32) * delta;
            motor.move_motor(target_mot, clock);
            motor.loop_foc(clock);
            sensor.update(clock);
            *slot = sensor.get_angle();
            self.progress = (65 + (i * 30 / N) as u8).min(95);
        }

        let lut = LutTransmission::new(mot_min, mot_max, table);
        if !lut.validate_monotonicity() {
            self.state = CalibState::Error;
            return Err(CalibrationError::NonMonotonic);
        }

        let joint_min = table[0];
        let joint_max = table[N - 1];

        let mut flash_cfg = FlashCalibrationData {
            joint_min,
            joint_max,
            lut_mot_min: mot_min,
            lut_mot_max: mot_max,
            lut_points: N as u16,
            ..Default::default()
        };
        flash_cfg.update_checksum();

        self.progress = 100;
        self.state = CalibState::Done;

        Ok(CalibrationResult {
            lut,
            config: flash_cfg,
            mot_min,
            mot_max,
            joint_min,
            joint_max,
        })
    }

    fn find_endstop<M, C>(
        &self,
        motor: &mut M,
        clock: &C,
        velocity: f32,
    ) -> Result<f32, CalibrationError>
    where
        M: MotorControl<C>,
        C: Clock,
    {
        let start_time = clock.now_us();
        let mut stall_count = 0;

        loop {
            motor.move_motor(velocity, clock);
            motor.loop_foc(clock);

            let vel = motor.shaft_velocity().abs();
            if vel < self.config.stall_vel_threshold {
                stall_count += 1;
                if stall_count >= self.config.stall_confirm_samples {
                    // Confirmed stall limit
                    return Ok(motor.shaft_angle());
                }
            } else {
                stall_count = 0;
            }

            let elapsed = clock.now_us().wrapping_sub(start_time);
            if elapsed > self.config.timeout_us {
                return Err(CalibrationError::StallTimeout);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::PhaseCurrent;
    use crate::motor::dc::{DCMotor, DummyCurrentSense};
    use crate::motor::enums::{MotionControlType, TorqueControlType};
    use crate::traits::current_sense::{CurrentSense, CurrentSenseBase};
    use crate::traits::driver::{DCDriver, DCDriverParams};
    use crate::traits::sensor::{Sensor, SensorBase};
    use core::cell::Cell;

    struct TestClock(Cell<u32>);
    impl TestClock {
        fn new() -> Self {
            Self(Cell::new(0))
        }
        fn tick(&self, us: u32) {
            self.0.set(self.0.get().wrapping_add(us));
        }
    }
    impl Clock for TestClock {
        fn now_us(&self) -> u32 {
            self.0.get()
        }
    }

    struct SimDCDriver {
        params: DCDriverParams,
        voltage: f32,
        max_abs_voltage: f32,
    }
    impl SimDCDriver {
        fn new() -> Self {
            Self {
                params: DCDriverParams::default(),
                voltage: 0.0,
                max_abs_voltage: 0.0,
            }
        }
    }
    impl DCDriver for SimDCDriver {
        fn init(&mut self) -> Result<(), ()> {
            self.params.initialized = true;
            Ok(())
        }
        fn enable(&mut self) {}
        fn disable(&mut self) {}
        fn set_pwm(&mut self, u: f32) {
            self.voltage = u;
            let a = u.abs();
            if a > self.max_abs_voltage {
                self.max_abs_voltage = a;
            }
        }
        fn params(&self) -> &DCDriverParams {
            &self.params
        }
        fn params_mut(&mut self) -> &mut DCDriverParams {
            &mut self.params
        }
    }

    struct SimSensor {
        base: SensorBase,
        angle: f32,
        vel: f32,
    }
    impl SimSensor {
        fn new() -> Self {
            Self {
                base: SensorBase::default(),
                angle: 0.0,
                vel: 0.0,
            }
        }
    }
    impl<C: Clock> Sensor<C> for SimSensor {
        fn base(&self) -> &SensorBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut SensorBase {
            &mut self.base
        }
        fn get_sensor_angle(&self) -> f32 {
            self.angle.rem_euclid(crate::math::_2PI)
        }
        fn get_velocity(&mut self) -> f32 {
            self.vel
        }
    }

    struct SimCurrentSense {
        base: CurrentSenseBase,
        measured_a: f32,
    }
    impl SimCurrentSense {
        fn new() -> Self {
            Self {
                base: CurrentSenseBase::default(),
                measured_a: 0.0,
            }
        }
    }
    impl CurrentSense for SimCurrentSense {
        type Error = ();
        fn base(&self) -> &CurrentSenseBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut CurrentSenseBase {
            &mut self.base
        }
        fn init(&mut self) -> Result<(), Self::Error> {
            self.base.initialized = true;
            Ok(())
        }
        fn get_phase_currents(&mut self) -> PhaseCurrent {
            PhaseCurrent {
                a: self.measured_a,
                b: 0.0,
                c: 0.0,
            }
        }
    }

    #[test]
    fn calibration_config_probe_limit_selects_current_or_lower_voltage_fallback() {
        let mut cfg = CalibrationConfig::default();
        assert!((cfg.effective_probe_limit(true, 1.0, 5.0) - 0.35).abs() < 1e-6);
        assert!((cfg.effective_probe_limit(true, 0.2, 5.0) - 0.2).abs() < 1e-6);
        // Without current sense: (5.0 * 0.8).min(4.2) = 4.0 V
        assert!((cfg.effective_probe_limit(false, 1.0, 5.0) - 4.0).abs() < 1e-6);
        // On 6.0 V rail: (6.0 * 0.8).min(4.2) = 4.2 V
        assert!((cfg.resolve_probe_limit(false, 1.0, 6.0) - 4.2).abs() < 1e-6);
        assert!((cfg.probe_limit - 4.2).abs() < 1e-6);
    }

    #[test]
    fn limit_discovery_respects_dc_current_probe_limit() {
        let clock = TestClock::new();
        let mut motor = DCMotor::new(&clock);
        motor.link_driver(SimDCDriver::new());
        motor.link_sensor(SimSensor::new());
        motor.link_current_sense(SimCurrentSense::new());

        let mut calib = AutonomousCalibrator::new(CalibrationConfig {
            sweep_velocity: 1.0,
            stall_vel_threshold: 0.05,
            stall_confirm_samples: 20,
            ..Default::default()
        });
        let probe_i = calib.config.resolve_probe_limit(true, 1.0, 5.0);
        assert!((probe_i - 0.35).abs() < 1e-6);

        motor.controller = MotionControlType::velocity;
        motor.torque_controller = TorqueControlType::dc_current;
        motor.current_limit = probe_i;
        motor.voltage_limit = 5.0;
        motor.LPF_current_q.set_tf(0.0);
        motor.LPF_velocity.set_tf(0.0);
        motor.PID_current_q.set_p(2.0);
        motor.PID_current_q.set_i(0.0);
        motor.PID_velocity.set_p(1.0);
        motor.PID_velocity.set_i(0.0);
        let _ = motor.init();
        motor.enable();

        calib.start_discover_limits(clock.now_us());
        let mut limits = None;
        for _ in 0..8000 {
            clock.tick(1000);
            // Simulate a 4-ohm motor hitting stops at [-1.0, +1.2] rad
            let v = motor.driver().map(|d| d.voltage).unwrap_or(0.0);
            if let Some(cs) = motor.current_sense_mut() {
                cs.measured_a = v / 4.0;
            }
            if let Some(s) = motor.sensor_mut() {
                let next_ang = (s.angle + v * 0.001).clamp(-1.0, 1.2);
                s.vel = (next_ang - s.angle) / 0.001;
                s.angle = next_ang;
            }
            if let Some(res) = calib.step_discover_limits(&mut motor, &clock).unwrap() {
                limits = Some(res);
                break;
            }
            let clamped_i_sp = core::ops::Deref::deref(&motor).current_sp;
            assert!(
                clamped_i_sp.abs() <= probe_i + 1e-5,
                "current_sp {} exceeded probe_i {}",
                clamped_i_sp,
                probe_i
            );
        }
        let (min_p, max_p) = limits.expect("should discover 1-DOF limits");
        assert!((min_p - (-1.0)).abs() < 0.05, "min_p={min_p}, max_p={max_p}");
        assert!((max_p - 1.2).abs() < 0.05, "min_p={min_p}, max_p={max_p}");
    }

    #[test]
    fn limit_discovery_voltage_fallback_caps_voltage_below_bus() {
        let clock = TestClock::new();
        let mut motor = DCMotor::new(&clock);
        motor.link_driver(SimDCDriver::new());
        motor.link_sensor(SimSensor::new());
        motor.link_current_sense(DummyCurrentSense::new());

        let mut calib = AutonomousCalibrator::new(CalibrationConfig {
            sweep_velocity: 1.0,
            stall_vel_threshold: 0.05,
            stall_confirm_samples: 20,
            ..Default::default()
        });
        let probe_v = calib.config.resolve_probe_limit(false, 1.0, 5.0);
        assert!((probe_v - 4.0).abs() < 1e-6);

        motor.controller = MotionControlType::velocity;
        motor.torque_controller = TorqueControlType::voltage;
        motor.voltage_limit = probe_v;
        motor.LPF_velocity.set_tf(0.0);
        motor.PID_velocity.set_p(0.5);
        motor.PID_velocity.set_i(0.0);
        let _ = motor.init();
        motor.enable();

        calib.start_discover_limits(clock.now_us());
        let mut limits = None;
        for _ in 0..8000 {
            clock.tick(1000);
            let v = motor.driver().map(|d| d.voltage).unwrap_or(0.0);
            if let Some(s) = motor.sensor_mut() {
                let next_ang = (s.angle + v * 0.001).clamp(-0.8, 0.9);
                s.vel = (next_ang - s.angle) / 0.001;
                s.angle = next_ang;
            }
            if let Some(res) = calib.step_discover_limits(&mut motor, &clock).unwrap() {
                limits = Some(res);
                break;
            }
        }
        let (min_p, max_p) = limits.expect("should discover 1-DOF limits in voltage fallback");
        assert!((min_p - (-0.8)).abs() < 0.05);
        assert!((max_p - 0.9).abs() < 0.05);
        let max_v = motor.driver().map(|d| d.max_abs_voltage).unwrap_or(0.0);
        assert!(max_v <= 4.0 + 1e-5, "voltage {} exceeded fallback limit 4.0V", max_v);
    }
}
