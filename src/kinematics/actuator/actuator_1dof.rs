//! # actuator::actuator_1dof — 1-DOF cascaded dual-loop joint actuator
//!
//! Combines a high-speed inner motor FOC loop (5–10 kHz) with a medium-speed outer
//! joint position loop (200–500 Hz), output sensor tracking, and transmission Jacobian
//! gain scheduling ($K_{p,\text{eff}} = K_p / J(\theta)$).

use crate::common::adrc::AdrcController;
use crate::common::pid::PIDController;
use crate::common::time::Clock;
use crate::kinematics::actuator::{MotorControl, OuterController};
use crate::kinematics::transmission::Transmission;
use crate::traits::sensor::Sensor;

/// 1-DOF cascaded dual-loop robotic joint actuator.
pub struct Actuator1DOF<M, T, SOut, C: Clock> {
    /// Inner motor controller implementing [`MotorControl`].
    pub motor: M,
    /// 1-DOF transmission mapping rotor to joint coordinates.
    pub transmission: T,
    /// Output joint sensor mounted on the joint axis.
    pub output_sensor: SOut,
    /// Outer joint position PID controller.
    pub pid_position: PIDController<C>,
    /// Selected outer-loop controller ([`OuterController::Pid`] default).
    pub outer_controller: OuterController,
    /// ADRC outer-loop controller (used only when
    /// `outer_controller == OuterController::Adrc`); its parameters can be
    /// tuned via [`configure_adrc`](Self::configure_adrc) or directly.
    pub adrc: AdrcController,
    /// Last outer-loop timestamp (µs) for ADRC `dt` derivation.
    last_outer_us: u32,
    /// Whether `last_outer_us` holds a valid ADRC-branch timestamp.
    outer_ts_valid: bool,
    /// Downsample factor for outer position loop relative to inner FOC steps.
    pub outer_downsample: u32,
    /// Downsample counter.
    motion_cnt: u32,
    /// Target joint position in radians.
    pub target_joint_angle: f32,
    /// Last sampled joint angle in radians.
    pub current_joint_angle: f32,
    /// Last commanded motor velocity in rad/s.
    pub last_cmd_velocity: f32,
    /// Calibration state: 0=idle, 1=running, 2=done, 3=error.
    pub calib_state: u8,
    /// Calibration progress 0–100.
    pub calib_progress: u8,
}

impl<M, T, SOut, C: Clock> Actuator1DOF<M, T, SOut, C> {
    /// Create a new 1-DOF cascaded actuator.
    pub fn new(
        motor: M,
        transmission: T,
        output_sensor: SOut,
        pid_position: PIDController<C>,
    ) -> Self {
        Self {
            motor,
            transmission,
            output_sensor,
            pid_position,
            outer_controller: OuterController::Pid,
            adrc: AdrcController::default(),
            last_outer_us: 0,
            outer_ts_valid: false,
            outer_downsample: 10,
            motion_cnt: 0,
            target_joint_angle: 0.0,
            current_joint_angle: 0.0,
            last_cmd_velocity: 0.0,
            calib_state: 0,
            calib_progress: 0,
        }
    }

    /// Select the outer-loop controller. Switching to (or between modes
    /// involving) [`OuterController::Adrc`] re-seeds the ESO from `meas`
    /// via [`AdrcController::reset`] and invalidates the ADRC timestamp
    /// baseline, so the first ADRC tick uses the 1 ms fallback step.
    pub fn set_outer_controller(&mut self, mode: OuterController, meas: f32) {
        if mode != self.outer_controller {
            if mode == OuterController::Adrc || self.outer_controller == OuterController::Adrc {
                self.adrc.reset(meas);
                self.outer_ts_valid = false;
            }
            self.outer_controller = mode;
        }
    }

    /// Atomically configure the ADRC tuning (`ωc`, `ωo`, `b0`, `limit`);
    /// returns `false` (tuning untouched) when any value is invalid.
    /// `limit <= 0` / `NOT_SET` means unlimited output.
    pub fn configure_adrc(&mut self, omega_c: f32, omega_o: f32, b0: f32, limit: f32) -> bool {
        if AdrcController::try_new(omega_c, omega_o, b0, limit).is_none() {
            return false;
        }
        self.adrc.set_parameters(omega_c, omega_o, b0);
        self.adrc.set_limit(limit);
        true
    }

    /// Derive the ADRC step `dt` (seconds) from the clock, mirroring the
    /// PID fallback policy: first tick / non-positive / >0.5 s gaps use
    /// 1 ms. Only consulted on the ADRC branch, so the PID path's timing
    /// state is untouched.
    fn outer_dt(&mut self, clock: &C) -> f32 {
        let now = clock.now_us();
        if !self.outer_ts_valid {
            self.outer_ts_valid = true;
            self.last_outer_us = now;
            return 1e-3;
        }
        let dt = now.wrapping_sub(self.last_outer_us) as f32 * 1e-6;
        self.last_outer_us = now;
        if dt <= 0.0 || dt > 0.5 {
            1e-3
        } else {
            dt
        }
    }

    /// Set downsample ratio between inner FOC loop and outer position loop.
    pub fn with_downsample(mut self, downsample: u32) -> Self {
        self.outer_downsample = if downsample == 0 { 1 } else { downsample };
        self
    }
}

impl<M, T, SOut, C: Clock> Actuator1DOF<M, T, SOut, C>
where
    M: MotorControl<C>,
    T: Transmission<1, 1>,
    SOut: Sensor<C>,
{
    /// Execute the medium-speed outer position control loop.
    ///
    /// 1. Updates the joint output sensor.
    /// 2. Computes joint position error: $e = \theta_{\text{target}} - \theta_{\text{out}}$.
    /// 3. Reads motor shaft angle $\theta_{\text{mot}}$ and evaluates instantaneous Jacobian $J(\theta_{\text{mot}})$.
    /// 4. Computes gain-scheduled motor velocity command: $v_{\text{cmd}} = \frac{v_{\text{PID}}}{J(\theta_{\text{mot}})}$.
    /// 5. Feeds $v_{\text{cmd}}$ into the motor velocity controller.
    pub fn step_outer(&mut self, target_joint_angle: f32, clock: &C) -> f32 {
        self.target_joint_angle = target_joint_angle;
        self.output_sensor.update(clock);
        self.current_joint_angle = self.output_sensor.get_angle();

        let error = target_joint_angle - self.current_joint_angle;
        let v_joint_raw = match self.outer_controller {
            OuterController::Pid => self.pid_position.update(error, clock),
            OuterController::Adrc => {
                let dt = self.outer_dt(clock);
                self.adrc.update(target_joint_angle, self.current_joint_angle, dt)
            }
        };

        let mot_angle = self.motor.shaft_angle();
        let j = self.transmission.jacobian(&[mot_angle])[0][0];

        // Jacobian gain scheduling: v_mot = v_joint / J
        let abs_j = if j.abs() < 1e-4 { 1e-4 } else { j.abs() };
        let sign_j = if j < 0.0 { -1.0 } else { 1.0 };
        let v_mot_cmd = (v_joint_raw / abs_j) * sign_j;

        let v_limit = self.motor.velocity_limit();
        let v_clamped = if v_mot_cmd > v_limit {
            v_limit
        } else if v_mot_cmd < -v_limit {
            -v_limit
        } else {
            v_mot_cmd
        };

        self.last_cmd_velocity = v_clamped;
        self.motor.move_motor(v_clamped, clock);
        v_clamped
    }

    /// Execute the high-speed inner FOC commutation loop (5–10 kHz).
    #[inline]
    pub fn step_foc(&mut self, clock: &C) {
        self.motor.loop_foc(clock);
    }

    /// Combined step helper: updates the outer loop when decimated, and always runs the inner FOC loop.
    pub fn step(&mut self, target_joint_angle: f32, clock: &C) {
        self.motion_cnt += 1;
        if self.motion_cnt >= self.outer_downsample {
            self.motion_cnt = 0;
            self.step_outer(target_joint_angle, clock);
        }
        self.step_foc(clock);
    }

    /// Get current joint position in radians from the output sensor.
    #[inline]
    pub fn get_joint_angle(&self) -> f32 {
        self.current_joint_angle
    }

    /// Get current joint velocity in rad/s from the output sensor.
    #[inline]
    pub fn get_joint_velocity(&mut self) -> f32 {
        self.output_sensor.get_velocity()
    }
}

