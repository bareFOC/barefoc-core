//! Guided runtime motor and sensor calibration state machine.
//!
//! Provides a non-blocking and interactive calibration engine:
//! 1. `ALIGN_PHASE_A`: Applies low-voltage safe clamp (`CALIBRATION_VOLTAGE`, default 1.5 V)
//!    to hold stator angle at 0 rad electrical without high current surges or violent jumps.
//! 2. `STEP_CW`: Moves 1 electrical radian forward to determine phase direction (`+1` or `-1`).
//! 3. `DETECT_PP`: Moves through an electrical revolution to verify motor pole pair count.
//! 4. `SAVE_AND_LOCK`: Persists measured zero electrical angle and direction to the ControlTable
//!    and non-volatile storage, marking `CALIBRATION_VALID = 0x01` and transitioning the motor
//!    to `Ready` for silent fast-boot on subsequent power cycles.

use crate::common::time::Clock;
use crate::control_table::ControlTable;
use crate::math::{self, _2PI};
use crate::motor::base::FOCMotor;
use crate::motor::enums::FOCMotorStatus;
use crate::traits::current_sense::CurrentSense;
use crate::traits::driver::FOCDriver;
use crate::traits::sensor::{Direction, Sensor};
use crate::traits::storage::ConfigStorage;

/// Active step of the guided calibration state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationStep {
    /// Inactive / ready to initiate.
    Idle,
    /// Energizing phase A with safety clamp voltage to establish zero electrical angle.
    AlignPhaseA,
    /// Stepping 1 electrical radian forward to detect rotation direction.
    StepCw,
    /// Rotating through an electrical cycle to verify pole pairs.
    DetectPolePairs,
    /// Locking calibration into ControlTable and persisting to non-volatile storage.
    SaveAndLock,
    /// Calibration successfully completed; motor ready for closed-loop FOC.
    Complete,
    /// Calibration failed due to a hardware or detection error.
    Failed(CalibrationError),
}

/// Potential failure reasons encountered during guided calibration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationError {
    /// Motor has no linked position sensor.
    NoSensor,
    /// Motor has no linked inverter driver.
    NoDriver,
    /// Rotor movement was below detection threshold (rotor blocked or clamp voltage too low).
    MovementTooSmall,
    /// Measured electrical-to-mechanical ratio did not match configured pole pairs.
    PolePairsMismatch,
    /// Non-volatile storage write failed.
    StorageFailed,
}

/// Interactive, non-blocking guided calibration state machine.
pub struct CalibrationStateMachine {
    step: CalibrationStep,
    voltage_clamp: f32,
    align_angle_start: f32,
    step_cw_angle: f32,
    detected_direction: Direction,
    measured_pole_pairs: i32,
    zero_electric_angle: f32,
    substep: u32,
}

impl Default for CalibrationStateMachine {
    fn default() -> Self {
        Self::new()
    }
}

impl CalibrationStateMachine {
    /// Create a new calibration state machine in `Idle` state.
    pub const fn new() -> Self {
        Self {
            step: CalibrationStep::Idle,
            voltage_clamp: 1.5,
            align_angle_start: 0.0,
            step_cw_angle: 0.0,
            detected_direction: Direction::UNKNOWN,
            measured_pole_pairs: 0,
            zero_electric_angle: 0.0,
            substep: 0,
        }
    }

    /// Current step of the state machine.
    pub fn current_step(&self) -> CalibrationStep {
        self.step
    }

    /// Reset state machine to `Idle`.
    pub fn reset(&mut self) {
        self.step = CalibrationStep::Idle;
        self.voltage_clamp = 1.5;
        self.align_angle_start = 0.0;
        self.step_cw_angle = 0.0;
        self.detected_direction = Direction::UNKNOWN;
        self.measured_pole_pairs = 0;
        self.zero_electric_angle = 0.0;
        self.substep = 0;
    }

    /// Execute a non-blocking step of the calibration state machine.
    ///
    /// Advances the state machine according to the current step and substep counter.
    /// Clamps phase voltage to `CALIBRATION_VOLTAGE` (default 1.5 V).
    pub fn step<M, S, D, CS, C, ST>(
        &mut self,
        motor: &mut M,
        table: &mut ControlTable,
        axis_index: usize,
        mut storage: Option<&mut ST>,
        clock: &C,
    ) -> CalibrationStep
    where
        M: FOCMotor<S, D, CS, C>,
        S: Sensor<C>,
        D: FOCDriver,
        CS: CurrentSense,
        C: Clock,
        ST: ConfigStorage,
    {
        if motor.sensor().is_none() {
            self.step = CalibrationStep::Failed(CalibrationError::NoSensor);
            return self.step;
        }
        if motor.driver().is_none() {
            self.step = CalibrationStep::Failed(CalibrationError::NoDriver);
            return self.step;
        }

        match self.step {
            CalibrationStep::Idle => {
                // Read safe voltage clamp from ControlTable
                let user_clamp = table.calibration_voltage();
                let limit = motor.cfg().voltage_limit;
                self.voltage_clamp = if user_clamp > 0.0 {
                    user_clamp.min(limit)
                } else {
                    1.5f32.min(limit)
                };

                motor.enable();
                motor.cfg_mut().motor_status = FOCMotorStatus::motor_calibrating;
                self.substep = 0;
                self.step = CalibrationStep::AlignPhaseA;
                self.step
            }

            CalibrationStep::AlignPhaseA => {
                // Apply safe clamp voltage to Phase A (electrical angle = _3PI_2 in SimpleFOC coordinates)
                motor.set_phase_voltage(self.voltage_clamp, 0.0, math::_3PI_2);
                if let Some(s) = motor.sensor_mut() {
                    s.update(clock);
                }

                self.substep += 1;
                if self.substep >= 5 {
                    // Settle and record baseline angle
                    if let Some(s) = motor.sensor_mut() {
                        s.update(clock);
                    }
                    self.align_angle_start = motor.sensor().unwrap().get_angle();
                    self.substep = 0;
                    self.step = CalibrationStep::StepCw;
                }
                self.step
            }

            CalibrationStep::StepCw => {
                // Step 1.0 electrical radian forward with low voltage clamp
                motor.set_phase_voltage(self.voltage_clamp, 0.0, math::_3PI_2 + 1.0);
                if let Some(s) = motor.sensor_mut() {
                    s.update(clock);
                }

                self.substep += 1;
                if self.substep >= 5 {
                    if let Some(s) = motor.sensor_mut() {
                        s.update(clock);
                    }
                    self.step_cw_angle = motor.sensor().unwrap().get_angle();
                    let moved = self.step_cw_angle - self.align_angle_start;

                    if math::abs(moved) < math::MIN_ANGLE_DETECT_MOVEMENT {
                        motor.set_phase_voltage(0.0, 0.0, 0.0);
                        motor.disable();
                        motor.cfg_mut().motor_status = FOCMotorStatus::CalibFailed;
                        self.step = CalibrationStep::Failed(CalibrationError::MovementTooSmall);
                        return self.step;
                    }

                    if moved > 0.0 {
                        self.detected_direction = Direction::CW;
                    } else {
                        self.detected_direction = Direction::CCW;
                    }
                    motor.cfg_mut().sensor_direction = self.detected_direction;

                    self.substep = 0;
                    self.step = CalibrationStep::DetectPolePairs;
                }
                self.step
            }

            CalibrationStep::DetectPolePairs => {
                // Rotate through electrical cycle to evaluate pole pairs
                let pp = motor.cfg().pole_pairs;
                let steps_total = 100;
                let fraction = (self.substep as f32) / (steps_total as f32);
                let elec_angle = math::_3PI_2 + 1.0 + _2PI * fraction;

                motor.set_phase_voltage(self.voltage_clamp, 0.0, elec_angle);
                if let Some(s) = motor.sensor_mut() {
                    s.update(clock);
                }

                self.substep += 1;
                if self.substep >= steps_total {
                    if let Some(s) = motor.sensor_mut() {
                        s.update(clock);
                    }
                    let end_angle = motor.sensor().unwrap().get_angle();
                    let mechanical_moved = math::abs(end_angle - self.step_cw_angle);

                    // Verify electrical cycle * pole_pairs ≈ 2*PI mechanical movement
                    let expected_mech = _2PI / (pp as f32);
                    let ratio_err = math::abs(mechanical_moved - expected_mech);

                    if ratio_err > 0.8 * expected_mech && pp > 0 {
                        // Estimate pole pairs if check failed
                        let est_pp = libm::roundf(_2PI / mechanical_moved) as i32;
                        if est_pp > 0 && est_pp < 64 {
                            self.measured_pole_pairs = est_pp;
                        } else {
                            motor.set_phase_voltage(0.0, 0.0, 0.0);
                            motor.disable();
                            motor.cfg_mut().motor_status = FOCMotorStatus::CalibFailed;
                            self.step = CalibrationStep::Failed(CalibrationError::PolePairsMismatch);
                            return self.step;
                        }
                    } else {
                        self.measured_pole_pairs = pp;
                    }

                    // Compute zero electrical angle offset
                    motor.cfg_mut().zero_electric_angle = 0.0;
                    self.zero_electric_angle = motor.electrical_angle();
                    self.substep = 0;
                    self.step = CalibrationStep::SaveAndLock;
                }
                self.step
            }

            CalibrationStep::SaveAndLock => {
                // De-energize phase voltage
                motor.set_phase_voltage(0.0, 0.0, 0.0);

                // Update motor configuration
                motor.cfg_mut().zero_electric_angle = self.zero_electric_angle;
                motor.cfg_mut().sensor_direction = self.detected_direction;
                motor.cfg_mut().pole_pairs = self.measured_pole_pairs;
                motor.cfg_mut().calibrated = true;
                motor.cfg_mut().motor_status = FOCMotorStatus::Ready;
                motor.cfg_mut().enabled = 1;

                // Sync to ControlTable
                table.set_motor_zero_electric_angle(axis_index, self.zero_electric_angle);
                let dir_byte = match self.detected_direction {
                    Direction::CW => 1,
                    Direction::CCW => 255,
                    Direction::UNKNOWN => 0,
                };
                table.set_motor_sensor_direction(axis_index, dir_byte);
                table.set_motor_pole_pairs(axis_index, self.measured_pole_pairs as u16);
                table.set_calibration_valid(true);

                // Commit to non-volatile flash storage if available
                if let Some(ref mut st) = storage {
                    if st.save_config(table).is_err() {
                        self.step = CalibrationStep::Failed(CalibrationError::StorageFailed);
                        return self.step;
                    }
                }

                self.step = CalibrationStep::Complete;
                self.step
            }

            CalibrationStep::Complete => CalibrationStep::Complete,
            CalibrationStep::Failed(err) => CalibrationStep::Failed(err),
        }
    }

    /// Execute a guided calibration until completion or failure.
    pub fn run<M, S, D, CS, C, ST>(
        &mut self,
        motor: &mut M,
        table: &mut ControlTable,
        axis_index: usize,
        mut storage: Option<&mut ST>,
        clock: &C,
    ) -> Result<(), CalibrationError>
    where
        M: FOCMotor<S, D, CS, C>,
        S: Sensor<C>,
        D: FOCDriver,
        CS: CurrentSense,
        C: Clock,
        ST: ConfigStorage,
    {
        self.reset();
        loop {
            match self.step(motor, table, axis_index, storage.as_deref_mut(), clock) {
                CalibrationStep::Complete => return Ok(()),
                CalibrationStep::Failed(err) => return Err(err),
                _ => {}
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::PhaseCurrent;
    use crate::motor::bldc::BLDCMotor;
    use crate::traits::current_sense::{CurrentSense, CurrentSenseBase};
    use crate::traits::driver::{BLDCDriver, DriverType, FocDriverParams, PhaseState};
    use crate::traits::sensor::{Sensor, SensorBase};

    struct MockClock;
    impl Clock for MockClock {
        fn now_us(&self) -> u32 {
            1000
        }
    }

    struct MockSensor {
        base: SensorBase,
        angle: f32,
    }
    impl MockSensor {
        fn new(angle: f32) -> Self {
            Self {
                base: SensorBase::default(),
                angle,
            }
        }
    }
    impl Sensor<MockClock> for MockSensor {
        fn base(&self) -> &SensorBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut SensorBase {
            &mut self.base
        }
        fn get_sensor_angle(&self) -> f32 {
            self.angle
        }
    }

    struct MockDriver {
        params: FocDriverParams,
        last_voltage: f32,
    }
    impl MockDriver {
        fn new() -> Self {
            let mut params = FocDriverParams::default();
            params.initialized = true;
            params.voltage_limit = 12.0;
            params.voltage_power_supply = 12.0;
            Self {
                params,
                last_voltage: 0.0,
            }
        }
    }
    impl FOCDriver for MockDriver {
        type Error = ();
        fn params(&self) -> &FocDriverParams {
            &self.params
        }
        fn params_mut(&mut self) -> &mut FocDriverParams {
            &mut self.params
        }
        fn driver_type(&self) -> DriverType {
            DriverType::BLDC
        }
        fn init(&mut self) -> Result<(), ()> {
            Ok(())
        }
        fn enable(&mut self) {}
        fn disable(&mut self) {}
    }
    impl BLDCDriver for MockDriver {
        fn set_pwm(&mut self, ua: f32, ub: f32, uc: f32) {
            let max_v = ua.max(ub).max(uc);
            self.last_voltage = max_v;
        }
        fn set_phase_state(&mut self, _sa: PhaseState, _sb: PhaseState, _sc: PhaseState) {}
    }

    struct DummyCurrentSense(CurrentSenseBase);
    impl CurrentSense for DummyCurrentSense {
        type Error = ();
        fn base(&self) -> &CurrentSenseBase {
            &self.0
        }
        fn base_mut(&mut self) -> &mut CurrentSenseBase {
            &mut self.0
        }
        fn init(&mut self) -> Result<(), ()> {
            Ok(())
        }
        fn get_phase_currents(&mut self) -> PhaseCurrent {
            PhaseCurrent::default()
        }
    }

    struct MockFlash {
        saved: bool,
    }
    impl MockFlash {
        fn new() -> Self {
            Self { saved: false }
        }
    }
    impl ConfigStorage for MockFlash {
        type Error = ();
        fn load_config(&mut self, _table: &mut ControlTable) -> Result<(), ()> {
            Ok(())
        }
        fn save_config(&mut self, _table: &ControlTable) -> Result<(), ()> {
            self.saved = true;
            Ok(())
        }
        fn factory_reset(&mut self, _table: &mut ControlTable) -> Result<(), ()> {
            Ok(())
        }
    }

    type TestBLDC<'a> = BLDCMotor<'a, MockSensor, MockDriver, DummyCurrentSense, MockClock>;

    #[test]
    fn test_calibration_state_machine_full_lifecycle() {
        let clock = MockClock;
        let mut motor: TestBLDC = BLDCMotor::new(7, 0.5, 120.0, 0.001, 0.001, &clock);
        motor.link_driver(MockDriver::new());

        let mut sensor = MockSensor::new(0.5);
        sensor.init(&clock);
        motor.link_sensor(sensor);

        let mut table = ControlTable::new();
        table.set_calibration_voltage(1.8);
        let mut flash = MockFlash::new();

        let mut sm = CalibrationStateMachine::new();
        assert_eq!(sm.current_step(), CalibrationStep::Idle);

        // Advance steps: Idle -> AlignPhaseA
        let step = sm.step(&mut motor, &mut table, 0, Some(&mut flash), &clock);
        assert_eq!(step, CalibrationStep::AlignPhaseA);
        assert_eq!(motor.cfg().motor_status, FOCMotorStatus::motor_calibrating);
        assert!((sm.voltage_clamp - 1.8).abs() < 1e-6);

        // Simulate rotor moving forward during StepCw
        for _ in 0..5 {
            sm.step(&mut motor, &mut table, 0, Some(&mut flash), &clock);
        }
        assert_eq!(sm.current_step(), CalibrationStep::StepCw);

        // Update sensor angle simulate CW movement
        if let Some(s) = motor.sensor_mut() {
            s.angle = 0.65;
        }

        for _ in 0..5 {
            sm.step(&mut motor, &mut table, 0, Some(&mut flash), &clock);
        }
        assert_eq!(sm.current_step(), CalibrationStep::DetectPolePairs);
        assert_eq!(sm.detected_direction, Direction::CW);

        // Simulate electrical cycle revolution
        if let Some(s) = motor.sensor_mut() {
            s.angle = 0.65 + (_2PI / 7.0);
        }

        for _ in 0..100 {
            sm.step(&mut motor, &mut table, 0, Some(&mut flash), &clock);
        }
        assert_eq!(sm.current_step(), CalibrationStep::SaveAndLock);

        // Step SaveAndLock -> Complete
        let final_step = sm.step(&mut motor, &mut table, 0, Some(&mut flash), &clock);
        assert_eq!(final_step, CalibrationStep::Complete);
        assert!(motor.cfg().calibrated);
        assert_eq!(motor.cfg().motor_status, FOCMotorStatus::Ready);
        assert_eq!(motor.cfg().enabled, 1);
        assert!(table.is_calibration_valid());
        assert!(flash.saved);
    }

    #[test]
    fn test_calibration_state_machine_movement_too_small() {
        let clock = MockClock;
        let mut motor: TestBLDC = BLDCMotor::new(7, 0.5, 120.0, 0.001, 0.001, &clock);
        motor.link_driver(MockDriver::new());

        let mut sensor = MockSensor::new(0.5);
        sensor.init(&clock);
        motor.link_sensor(sensor);

        let mut table = ControlTable::new();
        let mut flash = MockFlash::new();

        let mut sm = CalibrationStateMachine::new();
        sm.step(&mut motor, &mut table, 0, Some(&mut flash), &clock);

        // Align
        for _ in 0..5 {
            sm.step(&mut motor, &mut table, 0, Some(&mut flash), &clock);
        }

        // Sensor angle stays unchanged (rotor stalled)
        for _ in 0..5 {
            sm.step(&mut motor, &mut table, 0, Some(&mut flash), &clock);
        }
        assert_eq!(
            sm.current_step(),
            CalibrationStep::Failed(CalibrationError::MovementTooSmall)
        );
        assert_eq!(motor.cfg().motor_status, FOCMotorStatus::CalibFailed);
    }
}
