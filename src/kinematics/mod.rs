//! # barefoc-kinematics
//!
//! Robotic joint kinematics, non-linear transmissions, cascaded dual-loop actuators,
//! and on-device auto-calibration for the BareFOC ecosystem.
//!
//! # Architecture
//!
//! - **[`transmission`]**: Generic [`Transmission<M, J>`] trait mapping between $M$ motor
//!   axes and $J$ joint axes with forward kinematics, inverse kinematics, and instantaneous
//!   Jacobians. Includes [`LinearGear`], [`LutTransmission`], [`AnalyticalLinkage`]
//!   ([`FourBarLinkage`], [`EccentricCam`]), and [`CoupledDifferential`].
//! - **[`sensor`]**: Multi-axis synchronous [`Sensor2D`] trait and 1D adapter views.
//! - **[`actuator`]**: Single-loop joint controllers ([`Joint1DOF`], [`Joint2DOF`], no
//!   output encoder required) and optional cascaded dual-loop controllers
//!   ([`Actuator1DOF`] / [`DualLoop1DOF`], [`Actuator2DOF`] / [`DualLoop2DOF`])
//!   combining high-speed inner motor FOC with medium-speed outer joint position control
//!   and Jacobian gain scheduling ($K_{p,\text{eff}} = K_p / J(\theta)$).
//! - **[`calibration`]**: 1-call [`AutonomousCalibrator`] and step-by-step
//!   [`InteractiveCalibrator`] state machines with 64-byte quadword-aligned
//!   [`FlashCalibrationData`] serialization.

pub mod actuator;
pub mod assembly;
pub mod calibration;
pub mod config;
pub mod sensor;
pub mod servo_state;
pub mod trajectory;
pub mod transmission;

pub use servo_state::{
    apply_manual_zero, apply_midpoint_zero, build_dynamic_transmission, DcRunnerState,
    DynamicTransmissionSpec, SetZeroMode, SharedServoDefaults, SharedServoState,
    ZeroPositionError, ZeroPositionResult, CMD_SET_ZERO_MANUAL, CMD_SET_ZERO_MIDPOINT,
    CMD_SET_ZERO_NONE,
};

pub use actuator::{Actuator1DOF, DualLoop1DOF, Joint1DOF, MotorChannel, MotorControl, OuterController};
#[cfg(feature = "kinematics-2dof")]
pub use actuator::{Actuator2DOF, DualLoop2DOF, Joint2DOF};
pub use assembly::{
    clamp_coupling_mask, clamp_coupling_mask_for_motors, ActuatorAssembly, CalibTelemetry,
    JointPidState, JointTelemetry, MotorAxisTelemetry, TopologyConfig, COUPLING_PAIRS,
};
pub use calibration::{
    load_from_flash, save_to_flash, AutonomousCalibrator, CalibCommand, CalibState,
    CalibrationConfig, CalibrationError, CalibrationResult, FlashCalibrationData,
    InteractiveCalibrator, InteractiveState, StorageError,
};
#[cfg(feature = "kinematics-2dof")]
pub use calibration::{
    bin_perimeter_points_conservative, fill_unvisited_conservative, polygon_centroid,
    recover_absolute_once, wrap_pi, Autonomous2DCalibrator, Calib2DConfig, Calib2DResult,
    HomingMode, Unwrap2D, PERIM_SAMPLES,
};
pub use config::KinematicsConfig;
pub use sensor::{AxisView, DualSensorAdapter, MockSensor2D, Sensor2D};
pub use trajectory::{MultiTurnAccumulator, TrapezoidalTrajectory};
pub use transmission::{
    AnalyticalLinkage, CoupledDifferential, DynamicTransmission, EccentricCam, FourBarBranch,
    FourBarLinkage, LinearGear, LutTransmission, Transmission,
};
#[cfg(feature = "kinematics-2dof")]
pub use transmission::BoundaryLut2D;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::pid::PIDController;
    use crate::common::time::Clock;
    use crate::traits::sensor::{Sensor, SensorBase};

    // -----------------------------------------------------------------------
    // Test mocks
    // -----------------------------------------------------------------------

    struct MockClock {
        us: core::cell::Cell<u32>,
    }

    impl MockClock {
        fn new() -> Self {
            Self {
                us: core::cell::Cell::new(1000),
            }
        }
        fn advance(&self, dt_us: u32) {
            self.us.set(self.us.get() + dt_us);
        }
    }

    impl Clock for MockClock {
        fn now_us(&self) -> u32 {
            self.us.get()
        }
    }

    struct SimpleMockSensor {
        base: SensorBase,
        angle: core::cell::Cell<f32>,
    }

    impl SimpleMockSensor {
        fn new(initial_angle: f32) -> Self {
            Self {
                base: SensorBase::new(),
                angle: core::cell::Cell::new(initial_angle),
            }
        }
    }

    impl<C: Clock> Sensor<C> for SimpleMockSensor {
        fn base(&self) -> &SensorBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut SensorBase {
            &mut self.base
        }
        fn get_sensor_angle(&self) -> f32 {
            self.angle.get()
        }
    }

    struct MockMotor {
        angle: f32,
        velocity: f32,
        velocity_limit: f32,
        loop_foc_count: usize,
    }

    impl MockMotor {
        fn new() -> Self {
            Self {
                angle: 0.0,
                velocity: 0.0,
                velocity_limit: 50.0,
                loop_foc_count: 0,
            }
        }
    }

    impl<C: Clock> MotorControl<C> for MockMotor {
        fn shaft_angle(&self) -> f32 {
            self.angle
        }
        fn shaft_velocity(&mut self) -> f32 {
            self.velocity
        }
        fn velocity_limit(&self) -> f32 {
            self.velocity_limit
        }
        fn move_motor(&mut self, target: f32, _clock: &C) {
            self.velocity = target;
        }
        fn loop_foc(&mut self, _clock: &C) {
            self.loop_foc_count += 1;
        }
    }

    // -----------------------------------------------------------------------
    // LinearGear Tests
    // -----------------------------------------------------------------------

    #[test]
    fn test_linear_gear_kinematics() {
        let gear = LinearGear::new(21.0)
            .with_zero_offset(1.0)
            .with_inverted(false);

        // Forward: (mot - offset) / ratio
        let mot = 43.0;
        let joint = gear.forward_1d(mot);
        assert!((joint - (43.0 - 1.0) / 21.0).abs() < 1e-6);

        // Inverse: joint * ratio + offset
        let mot_inv = gear.inverse_1d(joint);
        assert!((mot_inv - mot).abs() < 1e-6);

        // Jacobian: 1 / 21
        let jac = gear.jacobian_1d();
        assert!((jac - 1.0 / 21.0).abs() < 1e-6);

        // Transmission trait forward/inverse/jacobian
        let forward_trait = gear.forward(&[mot]);
        assert!((forward_trait[0] - joint).abs() < 1e-6);
        let inverse_trait = gear.inverse(&[joint]);
        assert!((inverse_trait[0] - mot).abs() < 1e-6);
        let jac_trait = gear.jacobian(&[mot]);
        assert!((jac_trait[0][0] - jac).abs() < 1e-6);
    }

    #[test]
    fn test_linear_gear_inversion() {
        let gear = LinearGear::new(10.0).with_inverted(true);
        assert_eq!(gear.sign(), -1.0);

        let joint = gear.forward_1d(20.0);
        assert!((joint - (-2.0)).abs() < 1e-6);
        let mot = gear.inverse_1d(-2.0);
        assert!((mot - 20.0).abs() < 1e-6);
    }

    #[test]
    fn test_linear_gear_backlash_compensation() {
        let gear = LinearGear::new(1.0).with_backlash(0.02, 0.05);

        // At zero velocity, backlash offset is 0
        let comp_zero = gear.backlash_compensation(0.0);
        assert!(comp_zero.abs() < 1e-6);

        // At high positive velocity, comp -> +delta
        let comp_pos = gear.backlash_compensation(5.0);
        assert!((comp_pos - 0.02).abs() < 1e-4);

        // At high negative velocity, comp -> -delta
        let comp_neg = gear.backlash_compensation(-5.0);
        assert!((comp_neg - (-0.02)).abs() < 1e-4);
    }

    #[test]
    fn test_linear_gear_elasticity_deflection() {
        let gear = LinearGear::new(1.0).with_torsional_stiffness(500.0); // 500 Nm/rad

        let torque = 5.0; // 5 Nm
        let deflection = gear.elasticity_deflection(torque);
        assert!((deflection - 0.01).abs() < 1e-6); // 5 / 500 = 0.01 rad

        let compensated = gear.compensate_forward(1.0, 0.0, torque);
        assert!((compensated - 1.01).abs() < 1e-6);
    }

    // -----------------------------------------------------------------------
    // LutTransmission Tests
    // -----------------------------------------------------------------------

    #[test]
    fn test_lut_piecewise_linear() {
        // Table of y = 2 * x + 1 for x in [0.0, 4.0] with 5 points: x = [0, 1, 2, 3, 4]
        let table = [1.0, 3.0, 5.0, 7.0, 9.0];
        let lut = LutTransmission::new(0.0, 4.0, table);

        assert!(lut.validate_monotonicity());

        // Exact grid points
        assert!((lut.forward_1d(0.0) - 1.0).abs() < 1e-6);
        assert!((lut.forward_1d(2.0) - 5.0).abs() < 1e-6);
        assert!((lut.forward_1d(4.0) - 9.0).abs() < 1e-6);

        // Midpoints
        assert!((lut.forward_1d(0.5) - 2.0).abs() < 1e-6);
        assert!((lut.forward_1d(2.5) - 6.0).abs() < 1e-6);

        // Bounds clamping
        assert!((lut.forward_1d(-1.0) - 1.0).abs() < 1e-6);
        assert!((lut.forward_1d(5.0) - 9.0).abs() < 1e-6);

        // Jacobian: dy/dx = 2.0 everywhere
        assert!((lut.jacobian_1d(0.5) - 2.0).abs() < 1e-5);
        assert!((lut.jacobian_1d(3.2) - 2.0).abs() < 1e-5);

        // Inverse kinematics
        assert!((lut.inverse_1d(1.0) - 0.0).abs() < 1e-6);
        assert!((lut.inverse_1d(5.0) - 2.0).abs() < 1e-6);
        assert!((lut.inverse_1d(6.0) - 2.5).abs() < 1e-6);
        assert!((lut.inverse_1d(9.0) - 4.0).abs() < 1e-6);
    }

    #[test]
    fn test_lut_monotonicity_validation() {
        let valid_table = [1.0, 2.0, 3.0, 4.0];
        let valid_lut = LutTransmission::new(0.0, 3.0, valid_table);
        assert!(valid_lut.validate_monotonicity());

        let non_monotonic_table = [1.0, 3.0, 2.0, 4.0];
        let invalid_lut = LutTransmission::new(0.0, 3.0, non_monotonic_table);
        assert!(!invalid_lut.validate_monotonicity());
    }

    // -----------------------------------------------------------------------
    // AnalyticalLinkage Tests
    // -----------------------------------------------------------------------

    #[test]
    fn test_four_bar_linkage() {
        // Equal link lengths L1 = L2 = L3 = L4 = 1.0 (parallelogram linkage)
        let fb = FourBarLinkage::new(1.0, 1.0, 1.0, 1.0, FourBarBranch::Open);

        let angle_in = 0.5; // rad
        let angle_out = fb.forward_1d(angle_in);
        // In open parallelogram branch, angle_out == angle_in
        assert!((angle_out - angle_in).abs() < 1e-3);

        let inv = fb.inverse_1d(angle_out);
        assert!((inv - angle_in).abs() < 1e-3);

        // Analytical Jacobian d(out)/d(in) should be 1.0
        let jac = fb.jacobian_1d(angle_in);
        assert!((jac - 1.0).abs() < 1e-2);
    }

    #[test]
    fn test_eccentric_cam() {
        let cam = EccentricCam::new(0.2, 1.0); // e = 0.2, L = 1.0

        let theta_in = 0.3;
        let theta_out = cam.forward_1d(theta_in);
        let theta_inv = cam.inverse_1d(theta_out);
        assert!((theta_inv - theta_in).abs() < 1e-5);

        // Analytical Jacobian vs numerical finite difference
        let jac = cam.jacobian_1d(theta_in);
        let eps = 1e-4;
        let num_jac = (cam.forward_1d(theta_in + eps) - cam.forward_1d(theta_in - eps)) / (2.0 * eps);
        assert!((jac - num_jac).abs() < 1e-4);
    }

    // -----------------------------------------------------------------------
    // CoupledDifferential Tests
    // -----------------------------------------------------------------------

    #[test]
    fn test_coupled_differential_kinematics_and_effort() {
        let diff = CoupledDifferential::symmetric(2.0); // R = 2.0

        let mot = [4.0, 2.0];
        // alpha = (m1 + m2)/(2R) = 6.0 / 4.0 = 1.5
        // beta = (m1 - m2)/(2R) = 2.0 / 4.0 = 0.5
        let joints = diff.forward_2d(mot);
        assert!((joints[0] - 1.5).abs() < 1e-6);
        assert!((joints[1] - 0.5).abs() < 1e-6);

        // Inverse
        let mot_inv = diff.inverse_2d(joints);
        assert!((mot_inv[0] - mot[0]).abs() < 1e-6);
        assert!((mot_inv[1] - mot[1]).abs() < 1e-6);

        // Effort reflection: tau_m = J^T * tau_j
        let joint_torques = [1.0, 2.0];
        let mot_torques = diff.reflect_torques(joint_torques);
        // tau_m1 = 0.25 * 1.0 + 0.25 * 2.0 = 0.75
        // tau_m2 = 0.25 * 1.0 - 0.25 * 2.0 = -0.25
        assert!((mot_torques[0] - 0.75).abs() < 1e-6);
        assert!((mot_torques[1] - (-0.25)).abs() < 1e-6);

        // Power balance verification: tau_m . v_m == tau_j . v_j
        let mot_vel = [10.0, 5.0];
        let joint_vel = diff.forward_velocity(&mot, &mot_vel);
        let power_joint = joint_torques[0] * joint_vel[0] + joint_torques[1] * joint_vel[1];
        let power_mot = mot_torques[0] * mot_vel[0] + mot_torques[1] * mot_vel[1];
        assert!((power_joint - power_mot).abs() < 1e-5);
    }

    // -----------------------------------------------------------------------
    // Sensor2D & Adapters Tests
    // -----------------------------------------------------------------------

    #[test]
    fn test_sensor_2d_and_adapters() {
        let clock = MockClock::new();
        let s1 = SimpleMockSensor::new(1.23);
        let s2 = SimpleMockSensor::new(4.56);
        let mut adapter = DualSensorAdapter::new(s1, s2);

        adapter.update_2d(&clock);
        let angles = adapter.get_angles();
        assert!((angles[0] - 1.23).abs() < 1e-6);
        assert!((angles[1] - 4.56).abs() < 1e-6);

        // 1D AxisView
        let axis0 = AxisView::new(&adapter, 0);
        assert!((axis0.get_sensor_angle() - 1.23).abs() < 1e-6);
        let axis1 = AxisView::new(&adapter, 1);
        assert!((axis1.get_sensor_angle() - 4.56).abs() < 1e-6);
    }

    // -----------------------------------------------------------------------
    // Actuator1DOF Tests
    // -----------------------------------------------------------------------

    #[test]
    fn test_actuator_1dof_cascaded_control_and_gain_scheduling() {
        let clock = MockClock::new();
        let motor = MockMotor::new();
        let gear = LinearGear::new(10.0); // J = 0.1
        let out_sensor = SimpleMockSensor::new(0.0);
        let pid_pos = PIDController::new(
            2.0,
            0.0,
            0.0,
            crate::math::NOT_SET,
            100.0,
            crate::math::NOT_SET,
            &clock,
        );

        let mut actuator = Actuator1DOF::new(motor, gear, out_sensor, pid_pos);

        // Command joint target = 0.5 rad (current joint = 0.0)
        // Error = 0.5
        // v_joint_raw = P * error = 2.0 * 0.5 = 1.0 rad/s
        // Gain scheduling: J = 0.1, v_mot_cmd = v_joint_raw / J = 1.0 / 0.1 = 10.0 rad/s!
        clock.advance(1000);
        let v_cmd = actuator.step_outer(0.5, &clock);
        assert!((v_cmd - 10.0).abs() < 1e-4);
        assert!((actuator.motor.velocity - 10.0).abs() < 1e-4);

        // Step FOC
        actuator.step_foc(&clock);
        assert_eq!(actuator.motor.loop_foc_count, 1);
    }

    #[test]
    fn test_actuator_1dof_adrc_selection_matches_first_tick_law() {
        let clock = MockClock::new();
        let mut motor = MockMotor::new();
        motor.velocity_limit = 1000.0;
        let gear = LinearGear::new(1.0); // J = 1
        let out_sensor = SimpleMockSensor::new(0.0);
        let pid_pos = PIDController::new(
            2.0,
            0.0,
            0.0,
            crate::math::NOT_SET,
            100.0,
            crate::math::NOT_SET,
            &clock,
        );
        let mut actuator = Actuator1DOF::new(motor, gear, out_sensor, pid_pos);
        // Default is PID (behaviour-identical to pre-ADRC firmware).
        assert_eq!(actuator.outer_controller, OuterController::Pid);

        assert!(actuator.configure_adrc(15.0, 60.0, 1.0, crate::math::NOT_SET));
        assert!(!actuator.configure_adrc(0.0, 60.0, 1.0, 10.0), "invalid tuning rejected");
        assert_eq!(actuator.adrc.omega_c(), 15.0);
        actuator.set_outer_controller(OuterController::Adrc, 0.0);

        clock.advance(1000);
        let v_cmd = actuator.step_outer(0.5, &clock);
        // First ADRC tick (observer reset to meas=0): u = kp·0.5/b0 = 112.5.
        assert!((v_cmd - 112.5).abs() < 1e-3, "v_cmd={v_cmd}");

        // Switching back to PID restores the historical P path exactly.
        actuator.set_outer_controller(OuterController::Pid, 0.0);
        clock.advance(1000);
        let v_pid = actuator.step_outer(0.5, &clock);
        assert!((v_pid - 1.0).abs() < 1e-4, "v_pid={v_pid}");
    }

    #[cfg(feature = "kinematics-2dof")]
    #[test]
    fn test_actuator_2dof_adrc_alpha_only_beta_stays_pid() {
        let clock = MockClock::new();
        let mut m1 = MockMotor::new();
        let mut m2 = MockMotor::new();
        m1.velocity_limit = 1000.0;
        m2.velocity_limit = 1000.0;
        let diff = CoupledDifferential::symmetric(1.0);
        let sensor2d = MockSensor2D::new([0.0, 0.0]);
        let pid_a = PIDController::new(
            1.0,
            0.0,
            0.0,
            crate::math::NOT_SET,
            100.0,
            crate::math::NOT_SET,
            &clock,
        );
        let pid_b = PIDController::new(
            1.0,
            0.0,
            0.0,
            crate::math::NOT_SET,
            100.0,
            crate::math::NOT_SET,
            &clock,
        );
        let mut act2 = Actuator2DOF::new(m1, m2, diff, sensor2d, pid_a, pid_b);
        assert_eq!(act2.outer_controllers, [OuterController::Pid; 2]);

        assert!(act2.configure_adrc_axis(0, 15.0, 60.0, 1.0, crate::math::NOT_SET));
        act2.set_outer_controller_axis(0, OuterController::Adrc, [0.0, 0.0]);
        assert_eq!(act2.outer_controllers[1], OuterController::Pid);

        clock.advance(1000);
        let v_cmds = act2.step_outer([1.0, 0.0], &clock);
        // α ADRC first tick: uα = kp·1/b0 = 225; β PID: 0. R=1 inverse
        // Jacobian maps [225, 0] → m1 = m2 = 225.
        assert!((v_cmds[0] - 225.0).abs() < 1e-3, "v={v_cmds:?}");
        assert!((v_cmds[1] - 225.0).abs() < 1e-3, "v={v_cmds:?}");
    }

    // -----------------------------------------------------------------------
    // Actuator2DOF Tests
    // -----------------------------------------------------------------------

    #[cfg(feature = "kinematics-2dof")]
    #[test]
    fn test_actuator_2dof_decoupling() {
        let clock = MockClock::new();
        let m1 = MockMotor::new();
        let m2 = MockMotor::new();
        let diff = CoupledDifferential::symmetric(1.0); // 1:1 ratio
        let sensor2d = MockSensor2D::new([0.0, 0.0]);

        let pid_a = PIDController::new(
            1.0,
            0.0,
            0.0,
            crate::math::NOT_SET,
            100.0,
            crate::math::NOT_SET,
            &clock,
        );
        let pid_b = PIDController::new(
            1.0,
            0.0,
            0.0,
            crate::math::NOT_SET,
            100.0,
            crate::math::NOT_SET,
            &clock,
        );

        let mut act2 = Actuator2DOF::new(m1, m2, diff, sensor2d, pid_a, pid_b);

        // Command Pitch alpha = 2.0, Roll beta = 0.0
        // Joint target velocities: v_alpha = 2.0, v_beta = 0.0
        // Differential inverse: m1 = R*(alpha + beta) = 2.0, m2 = R*(alpha - beta) = 2.0
        clock.advance(1000);
        let v_cmds = act2.step_outer([2.0, 0.0], &clock);
        assert!((v_cmds[0] - 2.0).abs() < 1e-4);
        assert!((v_cmds[1] - 2.0).abs() < 1e-4);

        // Step FOC
        act2.step_foc(&clock);
        assert_eq!(act2.motor1.loop_foc_count, 1);
        assert_eq!(act2.motor2.loop_foc_count, 1);
    }

    // -----------------------------------------------------------------------
    // Single-Loop Joint1DOF & Joint2DOF Tests (No Output Encoder)
    // -----------------------------------------------------------------------

    #[test]
    fn test_joint_1dof_single_loop_without_output_encoder() {
        let clock = MockClock::new();
        let mut motor = MockMotor::new();
        motor.angle = 5.0; // Rotor at 5.0 rad -> joint angle = 5.0 / 10.0 = 0.5 rad
        let gear = LinearGear::new(10.0);

        let mut joint = Joint1DOF::new(motor, gear);

        // Command joint target = 1.2 rad -> motor target = 1.2 * 10.0 = 12.0 rad
        let mot_target = joint.step_joint(1.2, &clock);
        assert!((mot_target - 12.0).abs() < 1e-5);
        assert!((joint.motor.velocity - 12.0).abs() < 1e-5);
        assert!((joint.get_joint_angle() - 0.5).abs() < 1e-5);
        assert!((joint.joint_angle::<MockClock>() - 0.5).abs() < 1e-5);

        // Joint velocity from motor velocity (12.0 rad/s / 10.0 = 1.2 rad/s)
        assert!((joint.get_joint_velocity::<MockClock>() - 1.2).abs() < 1e-5);

        // Combined step calls both step_joint and step_foc
        joint.step(0.8, &clock);
        assert!((joint.last_motor_target - 8.0).abs() < 1e-5);
        assert_eq!(joint.motor.loop_foc_count, 1);
    }

    #[cfg(feature = "kinematics-2dof")]
    #[test]
    fn test_joint_2dof_gimbal_coupled_differential_without_output_encoder() {
        let clock = MockClock::new();
        let mut m1 = MockMotor::new();
        let mut m2 = MockMotor::new();
        // Rotor angles: m1 = 3.0, m2 = 1.0 with symmetric ratio 2.0
        // pitch = (3.0 + 1.0) / (2 * 2.0) = 1.0 rad
        // roll  = (3.0 - 1.0) / (2 * 2.0) = 0.5 rad
        m1.angle = 3.0;
        m2.angle = 1.0;

        let diff = CoupledDifferential::symmetric(2.0);
        let mut gimbal = Joint2DOF::new(m1, m2, diff);

        // Command pitch = 0.5 rad, roll = -0.25 rad
        // Inverse: m1 = 2.0 * (0.5 + (-0.25)) = 0.5 rad
        //          m2 = 2.0 * (0.5 - (-0.25)) = 1.5 rad
        let mot_targets = gimbal.step_joint([0.5, -0.25], &clock);
        assert!((mot_targets[0] - 0.5).abs() < 1e-5);
        assert!((mot_targets[1] - 1.5).abs() < 1e-5);
        assert!((gimbal.motor1.velocity - 0.5).abs() < 1e-5);
        assert!((gimbal.motor2.velocity - 1.5).abs() < 1e-5);

        // Verify forward kinematics joint angle feedback without any Sensor2D
        let measured = gimbal.get_joint_angles();
        assert!((measured[0] - 1.0).abs() < 1e-5);
        assert!((measured[1] - 0.5).abs() < 1e-5);

        // Combined step runs both motors' FOC loops
        gimbal.step([0.4, 0.1], &clock);
        assert_eq!(gimbal.motor1.loop_foc_count, 1);
        assert_eq!(gimbal.motor2.loop_foc_count, 1);

        // BoundaryLut2D clamps out-of-bounds target before inverse()
        let boundary = BoundaryLut2D::<16>::new([0.0, 0.0], [0.5; 16], 0.05);
        gimbal.boundary = boundary;
        let clamped_mot = gimbal.step_joint([2.0, 0.0], &clock);
        // Clamped target = [0.45, 0.0] -> m1 = 2.0 * 0.45 = 0.9, m2 = 0.9
        assert!((clamped_mot[0] - 0.9).abs() < 1e-4);
        assert!((clamped_mot[1] - 0.9).abs() < 1e-4);
    }

    // -----------------------------------------------------------------------
    // Calibration & Storage Tests
    // -----------------------------------------------------------------------

    #[test]
    fn test_flash_storage_serialization_and_checksum() {
        let mut data = FlashCalibrationData {
            gear_ratio: 21.0,
            zero_offset: 0.123,
            joint_min: -1.5,
            joint_max: 1.5,
            ..Default::default()
        };
        data.update_checksum();

        // 64-byte alignment and size check
        assert_eq!(core::mem::size_of::<FlashCalibrationData>(), 64);
        assert_eq!(core::mem::align_of::<FlashCalibrationData>(), 64);

        let bytes = data.to_bytes();
        assert_eq!(bytes.len(), 64);

        let restored = FlashCalibrationData::from_bytes(&bytes).expect("valid deserialization");
        assert_eq!(restored.gear_ratio, 21.0);
        assert_eq!(restored.zero_offset, 0.123);
        assert_eq!(restored.joint_min, -1.5);
        assert_eq!(restored.joint_max, 1.5);

        // Tamper test
        let mut corrupted = bytes;
        corrupted[10] ^= 0xFF;
        assert_eq!(
            FlashCalibrationData::from_bytes(&corrupted).unwrap_err(),
            StorageError::ChecksumMismatch
        );
    }

    #[test]
    fn test_autonomous_calibrator_fitting() {
        let config = CalibrationConfig::default();
        let calibrator = AutonomousCalibrator::new(config);

        // Sample a non-linear cam mechanism: y = sin(x / 4) + x * 0.5 for x in [0.0, 4.0]
        let res: CalibrationResult<16> = calibrator
            .fit_table(0.0, 4.0, |x| libm::sinf(x * 0.25) + x * 0.5)
            .expect("calibration fitting must succeed");

        assert_eq!(res.mot_min, 0.0);
        assert_eq!(res.mot_max, 4.0);
        assert!(res.lut.validate_monotonicity());
        assert_eq!(res.config.lut_points, 16);
    }

    #[test]
    fn test_interactive_calibrator_state_machine() {
        let mut calib: InteractiveCalibrator<4> = InteractiveCalibrator::new();
        assert_eq!(calib.state, InteractiveState::Idle);

        // 1. calib start
        let msg = calib.handle_command("calib start", 0.0, 0.0).unwrap();
        assert!(msg.contains("started"));
        assert_eq!(calib.state, InteractiveState::SettingMin);

        // 2. calib min at mot = -2.0, joint = -0.5
        let _ = calib.handle_command("calib min", -2.0, -0.5).unwrap();
        assert_eq!(calib.state, InteractiveState::SettingMax);
        assert_eq!(calib.mot_min, -2.0);

        // 3. calib max at mot = 2.0, joint = 0.5
        let _ = calib.handle_command("calib max", 2.0, 0.5).unwrap();
        assert_eq!(calib.state, InteractiveState::ReadyToSweep);
        assert_eq!(calib.mot_max, 2.0);

        // 4. calib sweep
        let _ = calib.handle_command("calib sweep", 0.0, 0.0).unwrap();
        assert_eq!(calib.state, InteractiveState::Sweeping);

        // 5. Feed 4 monotonic samples
        let n1 = calib.step_sample(-0.5).unwrap(); // sample 0
        assert!(n1.is_some());
        let n2 = calib.step_sample(-0.1).unwrap(); // sample 1
        assert!(n2.is_some());
        let n3 = calib.step_sample(0.2).unwrap(); // sample 2
        assert!(n3.is_some());
        let n4 = calib.step_sample(0.5).unwrap(); // sample 3 (final)
        assert!(n4.is_none());

        // State is now Completed
        assert_eq!(calib.state, InteractiveState::Completed);

        // 6. calib save
        let save_msg = calib.handle_command("calib save", 0.0, 0.0).unwrap();
        assert!(save_msg.contains("saved"));

        let result = calib.get_result().expect("result available");
        assert!(result.lut.validate_monotonicity());
    }

    #[test]
    fn test_dynamic_transmission_all_variants_and_switching() {
        // 1. Linear variant
        let linear = LinearGear::new(10.0);
        let mut dyn_tx = DynamicTransmission::<4>::from(linear);
        let mot = [20.0, 5.0];
        let joint = dyn_tx.forward(&mot);
        assert!((joint[0] - 2.0).abs() < 1e-5);
        assert!((joint[1] - 5.0).abs() < 1e-5);
        let inv = dyn_tx.inverse(&joint);
        assert!((inv[0] - 20.0).abs() < 1e-5);
        assert!((inv[1] - 5.0).abs() < 1e-5);
        let jac = dyn_tx.jacobian(&mot);
        assert!((jac[0][0] - 0.1).abs() < 1e-5);
        assert_eq!(jac[0][1], 0.0);
        assert_eq!(jac[1][0], 0.0);
        assert_eq!(jac[1][1], 1.0);

        // 1-DOF Transmission trait
        let j1: [f32; 1] = <DynamicTransmission<4> as Transmission<1, 1>>::forward(&dyn_tx, &[20.0]);
        assert!((j1[0] - 2.0).abs() < 1e-5);

        // 2. Switch to Differential
        let diff = CoupledDifferential::symmetric(2.0);
        dyn_tx = DynamicTransmission::Differential(diff);
        let diff_mot = [4.0, 2.0];
        let diff_joint = dyn_tx.forward(&diff_mot);
        assert!((diff_joint[0] - 1.5).abs() < 1e-5);
        assert!((diff_joint[1] - 0.5).abs() < 1e-5);
        let diff_inv = dyn_tx.inverse(&diff_joint);
        assert!((diff_inv[0] - 4.0).abs() < 1e-5);
        assert!((diff_inv[1] - 2.0).abs() < 1e-5);

        // 3. Switch to LUT
        let lut = LutTransmission::new(0.0, 3.0, [0.0, 1.0, 2.0, 3.0]);
        dyn_tx = DynamicTransmission::Lut(lut);
        let lut_joint = dyn_tx.forward(&[1.5, 3.0]);
        assert!((lut_joint[0] - 1.5).abs() < 1e-5);
        assert!((lut_joint[1] - 3.0).abs() < 1e-5);
        let lut_inv = dyn_tx.inverse(&lut_joint);
        assert!((lut_inv[0] - 1.5).abs() < 1e-5);

        // 4. Switch to FourBarLinkage
        let fb = FourBarLinkage::new(100.0, 30.0, 90.0, 40.0, FourBarBranch::Open);
        dyn_tx = DynamicTransmission::FourBar(fb);
        let fb_joint = dyn_tx.forward(&[0.5, 1.2]);
        let expected_fb = fb.forward_1d(0.5);
        assert!((fb_joint[0] - expected_fb).abs() < 1e-5);
        assert!((fb_joint[1] - 1.2).abs() < 1e-5);
        let fb_inv = dyn_tx.inverse(&fb_joint);
        assert!((fb_inv[0] - 0.5).abs() < 1e-3);

        // 5. Switch to Cam
        let cam = EccentricCam::new(20.0, 5.0);
        dyn_tx = DynamicTransmission::Cam(cam);
        let cam_joint = dyn_tx.forward(&[0.0, 4.0]);
        let expected_cam = cam.forward_1d(0.0);
        assert!((cam_joint[0] - expected_cam).abs() < 1e-5);
        assert!((cam_joint[1] - 4.0).abs() < 1e-5);
        let cam_jac = dyn_tx.jacobian(&[0.0, 4.0]);
        assert!((cam_jac[0][0] - cam.jacobian_1d(0.0)).abs() < 1e-5);
    }

    #[test]
    fn test_flash_storage_block_serialization_and_crc32() {
        let mut data = FlashCalibrationData {
            gear_ratio: 15.5,
            zero_offset: 0.456,
            backlash_delta: 0.02,
            torsional_stiffness: 120.0,
            joint_min: -2.0,
            joint_max: 2.0,
            lut_mot_min: 0.0,
            lut_mot_max: 4.0,
            lut_points: 32,
            ..Default::default()
        };
        data.update_checksum();

        // serialize_to_block & deserialize_from_block
        let block = data.serialize_to_block();
        assert_eq!(block.len(), 64);

        let restored = FlashCalibrationData::deserialize_from_block(&block).expect("deserialization ok");
        assert_eq!(restored.gear_ratio, 15.5);
        assert_eq!(restored.zero_offset, 0.456);
        assert_eq!(restored.backlash_delta, 0.02);
        assert_eq!(restored.torsional_stiffness, 120.0);
        assert_eq!(restored.joint_min, -2.0);
        assert_eq!(restored.joint_max, 2.0);
        assert_eq!(restored.lut_points, 32);

        // save_to_flash & load_from_flash helper functions
        let saved_block = save_to_flash(&data);
        let loaded = load_from_flash(&saved_block).expect("load_from_flash ok");
        assert_eq!(loaded, restored);

        // CRC32 mismatch detection
        let mut corrupted_crc = block;
        corrupted_crc[15] ^= 0x55;
        assert_eq!(
            load_from_flash(&corrupted_crc).unwrap_err(),
            StorageError::ChecksumMismatch
        );

        // Magic mismatch detection
        let mut corrupted_magic = block;
        corrupted_magic[0] ^= 0x01;
        assert_eq!(
            load_from_flash(&corrupted_magic).unwrap_err(),
            StorageError::InvalidMagic
        );

        // Buffer too small detection
        let short_buffer = [0u8; 40];
        assert_eq!(
            load_from_flash(&short_buffer).unwrap_err(),
            StorageError::BufferTooSmall
        );
    }

    #[test]
    fn test_calibration_command_dispatch_and_lifecycles() {
        // AutonomousCalibrator lifecycle commands
        let mut auto_calib = AutonomousCalibrator::new(CalibrationConfig::default());
        assert_eq!(auto_calib.state, CalibState::Idle);
        assert_eq!(auto_calib.progress, 0);
        assert!(!auto_calib.is_aborted());

        // StartAutonomous
        assert_eq!(
            auto_calib.handle_command(CalibCommand::StartAutonomous).unwrap(),
            CalibState::Running
        );
        assert_eq!(auto_calib.state, CalibState::Running);

        // Abort
        assert_eq!(
            auto_calib.handle_command(CalibCommand::Abort).unwrap(),
            CalibState::Idle
        );
        assert!(auto_calib.is_aborted());

        // Reset
        assert_eq!(
            auto_calib.handle_command(CalibCommand::Reset).unwrap(),
            CalibState::Idle
        );
        assert!(!auto_calib.is_aborted());

        // InteractiveCalibrator bus command dispatch
        let mut inter_calib: InteractiveCalibrator<4> = InteractiveCalibrator::new();
        assert_eq!(inter_calib.state, InteractiveState::Idle);

        // StartInteractive command
        let st = inter_calib
            .handle_calib_command(CalibCommand::StartInteractive, 0.0, 0.0)
            .unwrap();
        assert_eq!(st, InteractiveState::SettingMin);

        // SetMin command
        let st = inter_calib
            .handle_calib_command(CalibCommand::SetMin, -1.5, -0.8)
            .unwrap();
        assert_eq!(st, InteractiveState::SettingMax);
        assert_eq!(inter_calib.mot_min, -1.5);
        assert_eq!(inter_calib.joint_min, -0.8);

        // SetMax command
        let st = inter_calib
            .handle_calib_command(CalibCommand::SetMax, 1.5, 0.8)
            .unwrap();
        assert_eq!(st, InteractiveState::ReadyToSweep);
        assert_eq!(inter_calib.mot_max, 1.5);
        assert_eq!(inter_calib.joint_max, 0.8);

        // Sweep command
        let st = inter_calib
            .handle_calib_command(CalibCommand::Sweep, 0.0, 0.0)
            .unwrap();
        assert_eq!(st, InteractiveState::Sweeping);

        // Feed samples
        let _ = inter_calib.step_sample(-0.8).unwrap();
        let _ = inter_calib.step_sample(-0.2).unwrap();
        let _ = inter_calib.step_sample(0.3).unwrap();
        let _ = inter_calib.step_sample(0.8).unwrap();
        assert_eq!(inter_calib.state, InteractiveState::Completed);

        // SaveFlash command
        let st = inter_calib
            .handle_calib_command(CalibCommand::SaveFlash, 0.0, 0.0)
            .unwrap();
        assert_eq!(st, InteractiveState::Completed);

        // Interactive homing step
        let home = inter_calib.step_homing(0.25);
        assert_eq!(home, 0.25);

        // Interactive backlash measurement step
        let backlash = inter_calib.step_backlash(1.08, 0.92);
        assert!((backlash - 0.08).abs() < 1e-5);

        let cfg = inter_calib.flash_config.expect("flash config exists");
        assert_eq!(cfg.zero_offset, 0.25);
        assert!((cfg.backlash_delta - 0.08).abs() < 1e-5);
        assert!(cfg.validate().is_ok());
    }

    // -----------------------------------------------------------------------
    // ActuatorAssembly & Coupling Mask Tests
    // -----------------------------------------------------------------------

    #[test]
    fn test_topology_config_serialization() {
        let default_cfg = TopologyConfig::default();
        assert_eq!(default_cfg.sensor_map, [0, 1, 2, 3]);
        assert_eq!(default_cfg.coupling_mask, 0x00);

        let cfg = TopologyConfig {
            sensor_map: [3, 2, 1, 0],
            coupling_mask: 0x03,
        };
        let bytes = cfg.to_bytes();
        assert_eq!(bytes.len(), 5);
        assert_eq!(bytes[0..4], [3, 2, 1, 0]);
        assert_eq!(bytes[4], 0x03);

        let restored = TopologyConfig::from_bytes(&bytes);
        assert_eq!(restored, cfg);
    }

    #[test]
    fn test_flash_storage_with_topology_config() {
        let mut data = FlashCalibrationData {
            gear_ratio: 21.0,
            zero_offset: 0.123,
            topology: TopologyConfig {
                sensor_map: [2, 3, 0, 1],
                coupling_mask: 0x03,
            },
            ..Default::default()
        };
        data.update_checksum();

        assert_eq!(data.version, 2);
        assert_eq!(core::mem::size_of::<FlashCalibrationData>(), 64);
        assert_eq!(core::mem::align_of::<FlashCalibrationData>(), 64);

        let block = data.serialize_to_block();
        // 5-byte topology at 42..47, 13 reserved bytes at 47..60, CRC at 60..64.
        assert_eq!(block[42..47], [2, 3, 0, 1, 0x03]);
        assert_eq!(&block[47..60], &[0u8; 13]);

        let restored = FlashCalibrationData::deserialize_from_block(&block).expect("valid block");
        assert_eq!(restored.topology.sensor_map, [2, 3, 0, 1]);
        assert_eq!(restored.topology.coupling_mask, 0x03);
        assert_eq!(restored.reserved, [0u8; 13]);

        // Tampering with a topology byte must invalidate the CRC over 0..60.
        let mut corrupted = block;
        corrupted[46] ^= 0xFF;
        assert_eq!(
            FlashCalibrationData::from_bytes(&corrupted).unwrap_err(),
            StorageError::ChecksumMismatch
        );
    }

    #[test]
    fn test_actuator_assembly_all_1dof_coupling() {
        let clock = MockClock::new();
        let mut assembly = ActuatorAssembly::<4, 4>::new().with_downsample(1);
        assert_eq!(assembly.coupling_mask(), 0x00);

        let mut motors = [
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
        ];
        let mut sensors = [
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
        ];

        // Configure joint P gains
        for j in assembly.joints.iter_mut() {
            j.pid_p = 2.0;
            j.gear_ratio = 1.0;
        }

        // Set targets
        assembly.set_joint_target(0, 1.0);
        assembly.set_joint_target(1, 2.0);
        assembly.set_joint_target(2, -1.5);
        assembly.set_joint_target(3, -0.5);

        clock.advance(1000);
        assembly.step_all(&mut motors, &mut sensors, &clock);

        // Errors: [1.0, 2.0, -1.5, -0.5] * P(2.0) = [2.0, 4.0, -3.0, -1.0]
        assert!((motors[0].velocity - 2.0).abs() < 1e-4);
        assert!((motors[1].velocity - 4.0).abs() < 1e-4);
        assert!((motors[2].velocity - (-3.0)).abs() < 1e-4);
        assert!((motors[3].velocity - (-1.0)).abs() < 1e-4);

        // FOC loop should have run on all 4 motors
        for m in motors.iter() {
            assert_eq!(m.loop_foc_count, 1);
        }

        // Joint angles report present sensor angles
        assert_eq!(assembly.joint_angle(0), 0.0);
        assert_eq!(assembly.joint_angle(1), 0.0);
        assert_eq!(assembly.joint_angle(2), 0.0);
        assert_eq!(assembly.joint_angle(3), 0.0);
    }

    #[test]
    fn test_actuator_assembly_two_2dof_coupling() {
        let clock = MockClock::new();
        let mut assembly = ActuatorAssembly::<4, 4>::new().with_downsample(1);
        assembly.set_coupling_mask(0x03);
        assert_eq!(assembly.coupling_mask(), 0x03);

        let mut motors = [
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
        ];
        let mut sensors = [
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
        ];

        for j in assembly.joints.iter_mut() {
            j.pid_p = 1.0;
            j.gear_ratio = 1.0;
        }

        // Pair 0: joint 0 (alpha) = 2.0, joint 1 (beta) = 0.0
        assembly.set_joint_target(0, 2.0);
        assembly.set_joint_target(1, 0.0);

        // Pair 1: joint 2 (pitch) = 0.0, joint 3 (roll) = 3.0
        assembly.set_joint_target(2, 0.0);
        assembly.set_joint_target(3, 3.0);

        clock.advance(1000);
        assembly.step_all(&mut motors, &mut sensors, &clock);

        // Pair 0 decoupled: v_m0 = R*(v_a + v_b) = 1.0*(2.0 + 0.0) = 2.0
        //                   v_m1 = R*(v_a - v_b) = 1.0*(2.0 - 0.0) = 2.0
        assert!((motors[0].velocity - 2.0).abs() < 1e-4);
        assert!((motors[1].velocity - 2.0).abs() < 1e-4);

        // Pair 1 decoupled: v_m2 = R*(v_p + v_r) = 1.0*(0.0 + 3.0) = 3.0
        //                   v_m3 = R*(v_p - v_r) = 1.0*(0.0 - 3.0) = -3.0
        assert!((motors[2].velocity - 3.0).abs() < 1e-4);
        assert!((motors[3].velocity - (-3.0)).abs() < 1e-4);
    }

    #[test]
    fn test_actuator_assembly_one_1dof_one_2dof_coupling() {
        let clock = MockClock::new();
        let mut assembly = ActuatorAssembly::<4, 4>::new().with_downsample(1);
        assembly.set_coupling_mask(0x04);
        assert_eq!(assembly.coupling_mask(), 0x04);

        let mut motors = [
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
        ];
        let mut sensors = [
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
        ];

        for j in assembly.joints.iter_mut() {
            j.pid_p = 1.0;
            j.gear_ratio = 1.0;
        }

        // Joint 0 (1-DOF): target = 1.5
        assembly.set_joint_target(0, 1.5);
        // Joints 1 & 2 (2-DOF pair): targets = [1.0, 0.5]
        assembly.set_joint_target(1, 1.0);
        assembly.set_joint_target(2, 0.5);

        clock.advance(1000);
        assembly.step_all(&mut motors, &mut sensors, &clock);

        // Motor 0: 1.5
        assert!((motors[0].velocity - 1.5).abs() < 1e-4);
        // Motors 1 & 2: v_m1 = 1.0 + 0.5 = 1.5, v_m2 = 1.0 - 0.5 = 0.5
        assert!((motors[1].velocity - 1.5).abs() < 1e-4);
        assert!((motors[2].velocity - 0.5).abs() < 1e-4);
    }

    #[test]
    fn test_actuator_assembly_two_1dof_one_2dof_coupling() {
        let clock = MockClock::new();
        let mut assembly = ActuatorAssembly::<4, 4>::new().with_downsample(1);
        assembly.set_coupling_mask(0x02);
        assert_eq!(assembly.coupling_mask(), 0x02);

        let mut motors = [
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
        ];
        let mut sensors = [
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
        ];

        for j in assembly.joints.iter_mut() {
            j.pid_p = 1.0;
            j.gear_ratio = 1.0;
        }

        // Joint 0 (1-DOF): 1.0
        assembly.set_joint_target(0, 1.0);
        // Joint 1 (1-DOF): 2.0
        assembly.set_joint_target(1, 2.0);
        // Joints 2 & 3 (2-DOF pair): targets = [2.0, 1.0]
        assembly.set_joint_target(2, 2.0);
        assembly.set_joint_target(3, 1.0);

        clock.advance(1000);
        assembly.step_all(&mut motors, &mut sensors, &clock);

        assert!((motors[0].velocity - 1.0).abs() < 1e-4);
        assert!((motors[1].velocity - 2.0).abs() < 1e-4);
        // Motors 2 & 3: v_m2 = 2.0 + 1.0 = 3.0, v_m3 = 2.0 - 1.0 = 1.0
        assert!((motors[2].velocity - 3.0).abs() < 1e-4);
        assert!((motors[3].velocity - 1.0).abs() < 1e-4);
    }

    #[test]
    fn test_actuator_assembly_single_pair_and_invalid_mask_clamp() {
        let clock = MockClock::new();
        let mut assembly = ActuatorAssembly::<4, 4>::new().with_downsample(1);
        assembly.set_coupling_mask(0x01);
        assert_eq!(assembly.coupling_mask(), 0x01);

        let mut motors = [
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
        ];
        let mut sensors = [
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
        ];
        for j in assembly.joints.iter_mut() {
            j.pid_p = 1.0;
            j.gear_ratio = 1.0;
        }
        // Pair (0, 1): v_m0 = 2+0 = 2, v_m1 = 2-0 = 2. Others are 1-DOF.
        assembly.set_joint_target(0, 2.0);
        assembly.set_joint_target(1, 0.0);
        assembly.set_joint_target(2, -1.5);
        assembly.set_joint_target(3, 1.0);

        clock.advance(1000);
        assembly.step_all(&mut motors, &mut sensors, &clock);
        assert!((motors[0].velocity - 2.0).abs() < 1e-4);
        assert!((motors[1].velocity - 2.0).abs() < 1e-4);
        assert!((motors[2].velocity - (-1.5)).abs() < 1e-4);
        assert!((motors[3].velocity - 1.0).abs() < 1e-4);

        // Overlapping bit 2 is cleared when bit 0 or bit 1 claims motor 1 or 2.
        assembly.set_coupling_mask(0x05);
        assert_eq!(assembly.coupling_mask(), 0x01);
        assembly.set_coupling_mask(0x06);
        assert_eq!(assembly.coupling_mask(), 0x02);
        assembly.set_coupling_mask(0x07);
        assert_eq!(assembly.coupling_mask(), 0x03);
        assembly.set_coupling_mask(0x04);
        assert_eq!(assembly.coupling_mask(), 0x04);
        // Bits outside 0x3F are ignored, and overlapping pairs are clamped in priority order.
        assembly.set_coupling_mask(0xF9);
        assert_eq!(assembly.coupling_mask(), 0x01);
        assembly.set_coupling_mask(0xC0);
        assert_eq!(assembly.coupling_mask(), 0x00);
        assembly.set_coupling_mask(0x09); // (0,1) | (0,2) -> (0,1) wins
        assert_eq!(assembly.coupling_mask(), 0x01);
        assembly.set_coupling_mask(0x28); // (0,2) | (1,3) -> disjoint, both kept
        assert_eq!(assembly.coupling_mask(), 0x28);
        assembly.set_coupling_mask(0x14); // (1,2) | (0,3) -> disjoint, both kept
        assert_eq!(assembly.coupling_mask(), 0x14);

        // Clamped 0x05 still dispatches pair (0, 1) as a 2-DOF joint.
        assembly.set_coupling_mask(0x05);
        let mut motors2 = [
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
        ];
        let mut sensors2 = [
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
        ];
        clock.advance(1000);
        assembly.step_all(&mut motors2, &mut sensors2, &clock);
        assert!((motors2[0].velocity - 2.0).abs() < 1e-4);
        assert!((motors2[1].velocity - 2.0).abs() < 1e-4);
        assert!((motors2[2].velocity - (-1.5)).abs() < 1e-4);
        assert!((motors2[3].velocity - 1.0).abs() < 1e-4);
    }

    #[test]
    fn test_actuator_assembly_non_adjacent_0_2_ankle_and_1_toe() {
        let clock = MockClock::new();
        // Right lower leg topology: Motor 0 & Motor 2 = 2-DOF ankle, Motor 1 = 1-DOF toe.
        let mut assembly = ActuatorAssembly::<4, 4>::new().with_downsample(1);
        assembly.set_coupling_mask(0x08);
        assert_eq!(assembly.coupling_mask(), 0x08);

        let mut motors = [
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
        ];
        let mut sensors = [
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
        ];

        // Configure 2-DOF ankle targets on joint 0 (alpha) and joint 2 (beta),
        // and 1-DOF toe target on joint 1.
        for i in 0..4 {
            assembly.joints[i].pid_p = 1.0;
            assembly.joints[i].gear_ratio = 1.0;
        }
        assembly.set_joint_target(0, 2.0); // ankle alpha
        assembly.set_joint_target(2, 0.5); // ankle beta
        assembly.set_joint_target(1, -1.25); // toe 1-DOF
        assembly.set_joint_target(3, 0.75); // spare 1-DOF

        clock.advance(1000);
        assembly.step_all(&mut motors, &mut sensors, &clock);

        // Coupled differential (0, 2): m0 = alpha + beta = 2.5, m2 = alpha - beta = 1.5
        assert!((motors[0].velocity - 2.5).abs() < 1e-4);
        assert!((motors[2].velocity - 1.5).abs() < 1e-4);
        // Independent 1-DOF toe on motor 1 & spare on motor 3
        assert!((motors[1].velocity - (-1.25)).abs() < 1e-4);
        assert!((motors[3].velocity - 0.75).abs() < 1e-4);

        // Also verify simultaneous disjoint non-adjacent pairs: (0, 2) + (1, 3) = 0x28
        assembly.set_coupling_mask(0x28);
        assert_eq!(assembly.coupling_mask(), 0x28);
        assembly.set_joint_target(1, 1.0); // pair (1,3) alpha
        assembly.set_joint_target(3, 0.25); // pair (1,3) beta
        clock.advance(1000);
        assembly.step_all(&mut motors, &mut sensors, &clock);
        assert!((motors[0].velocity - 2.5).abs() < 1e-4);
        assert!((motors[2].velocity - 1.5).abs() < 1e-4);
        assert!((motors[1].velocity - 1.25).abs() < 1e-4);
        assert!((motors[3].velocity - 0.75).abs() < 1e-4);
    }

    #[test]
    fn test_actuator_assembly_sensor_remapping() {
        let clock = MockClock::new();
        let mut assembly = ActuatorAssembly::<4, 4>::new().with_downsample(1);

        let mut motors = [
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
        ];
        let mut sensors = [
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(1.57),
            SimpleMockSensor::new(0.0),
        ];

        // Remap motor 0 to sensor channel 2
        assembly.set_sensor_mapping(0, 2);
        assert_eq!(assembly.topology.sensor_map[0], 2);
        assert_eq!(assembly.motors[0].sensor_channel, 2);

        clock.advance(1000);
        assembly.step_all(&mut motors, &mut sensors, &clock);

        // Joint 0 receives angle from sensor channel 2 (1.57)
        assert!((assembly.joint_angle(0) - 1.57).abs() < 1e-4);
    }

    #[test]
    fn test_actuator_assembly_adrc_joint_and_pid_fallback() {
        let clock = MockClock::new();
        let mut assembly = ActuatorAssembly::<4, 4>::new().with_downsample(1);
        let mut motors = [
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
            MockMotor::new(),
        ];
        for m in motors.iter_mut() {
            m.velocity_limit = 1000.0;
        }
        let mut sensors = [
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
            SimpleMockSensor::new(0.0),
        ];
        // Joint 0 on ADRC (unlimited), the rest stay PID with P=1.
        assembly.joints[0].outer_controller = OuterController::Adrc;
        assembly.joints[0].adrc_omega_c = 15.0;
        assembly.joints[0].adrc_omega_o = 60.0;
        assembly.joints[0].adrc_b0 = 1.0;
        assembly.joints[0].adrc_limit = 0.0;
        for j in assembly.joints.iter_mut().skip(1) {
            j.pid_p = 1.0;
            j.gear_ratio = 1.0;
        }
        assembly.joints[0].gear_ratio = 1.0;
        assembly.set_joint_target(0, 0.5);

        clock.advance(1000);
        assembly.step_all(&mut motors, &mut sensors, &clock);
        // First ADRC tick after mode-entry reset: u = kp·0.5/b0 = 112.5.
        assert!((motors[0].velocity - 112.5).abs() < 1e-3, "v0={}", motors[0].velocity);
        assert_eq!(assembly.joints[0].outer_controller, OuterController::Adrc);
        assert!(libm::fabsf(assembly.adrc_states[0].last_u_sat() - 112.5) < 1e-3);

        // Back to PID: the historical JointPidState path, exactly.
        assembly.joints[0].outer_controller = OuterController::Pid;
        assembly.joints[0].pid_p = 2.0;
        assembly.joints[0].pid_i = 0.0;
        assembly.joints[0].pid_d = 0.0;
        clock.advance(1000);
        assembly.step_all(&mut motors, &mut sensors, &clock);
        assert!((motors[0].velocity - 1.0).abs() < 1e-4, "v0={}", motors[0].velocity);
    }

    #[test]
    fn test_actuator_assembly_flash_persistence() {
        let mut assembly = ActuatorAssembly::<4, 4>::new();
        assembly.set_coupling_mask(0x03);
        assembly.set_sensor_mapping(0, 3);
        assembly.set_sensor_mapping(1, 2);

        let mut flash = FlashCalibrationData::default();
        assembly.save_to_flash(&mut flash);
        flash.update_checksum();

        let block = flash.serialize_to_block();
        let loaded_flash = FlashCalibrationData::deserialize_from_block(&block).unwrap();

        let mut restored_assembly = ActuatorAssembly::<4, 4>::new();
        restored_assembly.load_from_flash(&loaded_flash);

        assert_eq!(restored_assembly.coupling_mask(), 0x03);
        assert_eq!(restored_assembly.topology.sensor_map[0], 3);
        assert_eq!(restored_assembly.topology.sensor_map[1], 2);
        assert_eq!(restored_assembly.motors[0].sensor_channel, 3);
        assert_eq!(restored_assembly.motors[1].sensor_channel, 2);
    }

    #[test]
    fn test_actuator_assembly_joint_naming_and_control_table_sync() {
        let mut assembly = ActuatorAssembly::<4, 4>::new();
        assert_eq!(assembly.joint_name(0), "");
        assert_eq!(assembly.joint_addr(0), 0);

        assembly.set_joint_name(0, "wrist_pitch");
        assembly.set_joint_addr(0, 5);
        assert_eq!(assembly.joint_name(0), "wrist_pitch");
        assert_eq!(assembly.joint_addr(0), 5);

        // Address bounds clamping to 0-127
        assembly.set_joint_addr(1, 200);
        assert_eq!(assembly.joint_addr(1), 127);

        // Name truncation beyond 15 bytes
        assembly.set_joint_name(2, "a_very_long_joint_name_12345");
        assert_eq!(assembly.joint_name(2).len(), 15);
        assert_eq!(assembly.joint_name(2), &"a_very_long_joint_name_12345"[..15]);

        // Sync from ControlTable
        let mut table = crate::control_table::ControlTable::new();
        table.set_joint_addr(0, 10);
        table.set_joint_name(0, "arm_base");
        table.set_joint_addr(1, 11);
        table.set_joint_name(1, "arm_shoulder");
        table.set_joint_addr(2, 12);
        table.set_joint_name(2, "arm_elbow");
        table.set_joint_addr(3, 13);
        table.set_joint_name(3, "arm_wrist");

        assembly.sync_from_control_table(&table);

        assert_eq!(assembly.joint_addr(0), 10);
        assert_eq!(assembly.joint_name(0), "arm_base");
        assert_eq!(assembly.joint_addr(1), 11);
        assert_eq!(assembly.joint_name(1), "arm_shoulder");
        assert_eq!(assembly.joint_addr(2), 12);
        assert_eq!(assembly.joint_name(2), "arm_elbow");
        assert_eq!(assembly.joint_addr(3), 13);
        assert_eq!(assembly.joint_name(3), "arm_wrist");
    }

    #[cfg(feature = "kinematics-2dof")]
    #[test]
    fn test_actuator_assembly_2dof_direct_joint_feedback_and_diff_matrix() {
        let clock = MockClock::new();
        let mut assembly = ActuatorAssembly::<3, 3>::new().with_downsample(1);
        // Pair (0, 2) = bit 0x08 (FishyServo ankle topology)
        assembly.set_coupling_mask(0x08);
        assert_eq!(assembly.coupling_mask(), 0x08);

        let mut motors = [MockMotor::new(), MockMotor::new(), MockMotor::new()];
        // Motor 2 has DummySensor (0.0), but we feed unwrapped 2-DOF joint angles directly
        assembly.set_2dof_joint_angles(0, 2, [1.5, -2.0], [0.0, 0.0]);
        // Set an asymmetric empirical diff_matrix = [[0.5, 0.0], [0.0, 0.25]]
        // Inverse is [[2.0, 0.0], [0.0, 4.0]]
        assembly.set_2dof_diff_matrix([[0.5, 0.0], [0.0, 0.25]]);

        assembly.joints[0].pid_p = 2.0;
        assembly.joints[0].gear_ratio = 1.0;
        assembly.joints[2].pid_p = 1.5;
        assembly.joints[2].gear_ratio = 1.0;

        assembly.set_joint_target(0, 2.0); // err_alpha = +0.5 -> v_alpha = 1.0
        assembly.set_joint_target(2, -1.5); // err_beta = +0.5 -> v_beta = 0.75

        clock.advance(1000);
        assembly.step_motors(&mut motors, &clock);

        // v_m0 = 2.0 * 1.0 = 2.0; v_m2 = 4.0 * 0.75 = 3.0
        assert!((motors[0].velocity - 2.0).abs() < 1e-4);
        assert!((motors[2].velocity - 3.0).abs() < 1e-4);
        assert!((assembly.joint_angle(0) - 1.5).abs() < 1e-5);
        assert!((assembly.joint_angle(2) - (-2.0)).abs() < 1e-5);
    }
}
