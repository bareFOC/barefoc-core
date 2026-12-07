//! # actuator::actuator_2dof — 2-DOF coupled differential joint actuator
//!
//! Coordinates two BLDC motors, a 2-DOF transmission (such as a differential wrist
//! or gimbal), and a synchronous 2-axis sensor ([`Sensor2D`]) with multivariable
//! inverse-Jacobian trajectory resolution.

use crate::common::adrc::AdrcController;
use crate::common::pid::PIDController;
use crate::common::time::Clock;
use crate::kinematics::actuator::{MotorControl, OuterController};
use crate::kinematics::sensor::Sensor2D;
use crate::kinematics::transmission::{BoundaryLut2D, Transmission};

/// 2-DOF coupled differential robotic joint actuator.
pub struct Actuator2DOF<M1, M2, T, S2D, C: Clock> {
    /// Motor 1 (e.g. differential left / pitch motor).
    pub motor1: M1,
    /// Motor 2 (e.g. differential right / roll motor).
    pub motor2: M2,
    /// 2-DOF coupled transmission mechanism.
    pub transmission: T,
    /// Multi-axis synchronous 2D sensor.
    pub sensor_2d: S2D,
    /// Polar star-domain workspace boundary LUT.
    pub boundary: BoundaryLut2D<16>,
    /// Outer position PID for axis 0 (Pitch / $\alpha$).
    pub pid_alpha: PIDController<C>,
    /// Outer position PID for axis 1 (Roll / $\beta$).
    pub pid_beta: PIDController<C>,
    /// Per-axis outer-loop selectors `[α, β]` (default PID on both).
    pub outer_controllers: [OuterController; 2],
    /// Per-axis ADRC controllers `[α, β]` (used only on axes selected
    /// [`OuterController::Adrc`]).
    pub adrc_alpha: AdrcController,
    /// ADRC controller for the β axis (see `adrc_alpha`).
    pub adrc_beta: AdrcController,
    /// Last outer-loop timestamp (µs) for ADRC `dt` derivation (shared:
    /// both axes step on the same tick).
    last_outer_us: u32,
    /// Whether `last_outer_us` holds a valid ADRC-branch timestamp.
    outer_ts_valid: bool,
    /// Downsample ratio between inner FOC step and outer position loop.
    pub outer_downsample: u32,
    motion_cnt: u32,
    /// Target joint angles $[\alpha, \beta]$ in radians.
    pub target_joint_angles: [f32; 2],
    /// Current measured joint angles $[\alpha, \beta]$ in radians.
    pub current_joint_angles: [f32; 2],
    /// Last commanded motor velocities $[v_{m1}, v_{m2}]$ in rad/s.
    pub last_cmd_velocities: [f32; 2],
    /// Selected motor index for motor register window (0 = motor1, 1 = motor2).
    pub motor_selected: u8,
}

impl<M1, M2, T, S2D, C: Clock> Actuator2DOF<M1, M2, T, S2D, C> {
    /// Create a new 2-DOF coupled differential actuator.
    pub fn new(
        motor1: M1,
        motor2: M2,
        transmission: T,
        sensor_2d: S2D,
        pid_alpha: PIDController<C>,
        pid_beta: PIDController<C>,
    ) -> Self {
        Self {
            motor1,
            motor2,
            transmission,
            sensor_2d,
            boundary: BoundaryLut2D::disabled(),
            pid_alpha,
            pid_beta,
            outer_controllers: [OuterController::Pid; 2],
            adrc_alpha: AdrcController::default(),
            adrc_beta: AdrcController::default(),
            last_outer_us: 0,
            outer_ts_valid: false,
            outer_downsample: 10,
            motion_cnt: 0,
            target_joint_angles: [0.0, 0.0],
            current_joint_angles: [0.0, 0.0],
            last_cmd_velocities: [0.0, 0.0],
            motor_selected: 0,
        }
    }

    /// Attach a polar workspace boundary LUT.
    pub fn with_boundary(mut self, boundary: BoundaryLut2D<16>) -> Self {
        self.boundary = boundary;
        self
    }

    /// Set outer loop decimation factor.
    pub fn with_downsample(mut self, downsample: u32) -> Self {
        self.outer_downsample = if downsample == 0 { 1 } else { downsample };
        self
    }

    /// Select the outer-loop controller for one axis (`0` = α, `1` = β).
    /// Switching involving [`OuterController::Adrc`] re-seeds that axis's
    /// ESO from `meas[axis]`; out-of-range axes are ignored.
    pub fn set_outer_controller_axis(&mut self, axis: usize, mode: OuterController, meas: [f32; 2]) {
        if axis >= 2 || mode == self.outer_controllers[axis] {
            return;
        }
        if mode == OuterController::Adrc || self.outer_controllers[axis] == OuterController::Adrc {
            if axis == 0 {
                self.adrc_alpha.reset(meas[0]);
            } else {
                self.adrc_beta.reset(meas[1]);
            }
            self.outer_ts_valid = false;
        }
        self.outer_controllers[axis] = mode;
    }

    /// Atomically configure one axis's ADRC tuning (`ωc`, `ωo`, `b0`,
    /// `limit`); returns `false` (tuning untouched) for invalid values
    /// or an out-of-range axis.
    pub fn configure_adrc_axis(&mut self, axis: usize, omega_c: f32, omega_o: f32, b0: f32, limit: f32) -> bool {
        if axis >= 2 || AdrcController::try_new(omega_c, omega_o, b0, limit).is_none() {
            return false;
        }
        let ctrl = if axis == 0 {
            &mut self.adrc_alpha
        } else {
            &mut self.adrc_beta
        };
        ctrl.set_parameters(omega_c, omega_o, b0);
        ctrl.set_limit(limit);
        true
    }

    /// Derive the ADRC step `dt` (seconds) from the clock (1 ms fallback
    /// on the first tick or a non-positive / >0.5 s gap). Only consulted
    /// on ADRC axes, so PID timing state is untouched.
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
}

impl<M1, M2, T, S2D, C: Clock> Actuator2DOF<M1, M2, T, S2D, C>
where
    M1: MotorControl<C>,
    M2: MotorControl<C>,
    T: Transmission<2, 2>,
    S2D: Sensor2D<C>,
{
    /// Execute the medium-speed outer position control step for both axes simultaneously.
    ///
    /// 1. Synchronously reads joint angles $[\alpha, \beta]$.
    /// 2. Computes joint position tracking errors.
    /// 3. Computes joint velocity targets via separate axis PIDs.
    /// 4. Projects joint velocities into motor velocity targets using the inverse Jacobian $\mathbf{J}^{-1}$.
    /// 5. Clamps to motor velocity limits and dispatches commands.
    pub fn step_outer(&mut self, target_joint_angles: [f32; 2], clock: &C) -> [f32; 2] {
        let clamped = self.boundary.clamp(target_joint_angles);
        self.target_joint_angles = clamped;
        self.sensor_2d.update_2d(clock);
        self.current_joint_angles = self.sensor_2d.get_angles();

        let err_alpha = clamped[0] - self.current_joint_angles[0];
        let err_beta = clamped[1] - self.current_joint_angles[1];

        // One dt derivation per tick, shared by any ADRC axes (the value
        // is only consumed on the ADRC branch; PID axes keep their own
        // internal timing untouched).
        let adrc_dt = if self.outer_controllers.contains(&OuterController::Adrc) {
            self.outer_dt(clock)
        } else {
            1e-3
        };
        let v_alpha = match self.outer_controllers[0] {
            OuterController::Pid => self.pid_alpha.update(err_alpha, clock),
            OuterController::Adrc => {
                self.adrc_alpha.update(clamped[0], self.current_joint_angles[0], adrc_dt)
            }
        };
        let v_beta = match self.outer_controllers[1] {
            OuterController::Pid => self.pid_beta.update(err_beta, clock),
            OuterController::Adrc => {
                self.adrc_beta.update(clamped[1], self.current_joint_angles[1], adrc_dt)
            }
        };

        let mot_angles = [self.motor1.shaft_angle(), self.motor2.shaft_angle()];
        let jac = self.transmission.jacobian(&mot_angles);

        // 2x2 matrix inversion of Jacobian J:
        // [a b; c d]^-1 = 1/(ad - bc) * [d -b; -c a]
        let a = jac[0][0];
        let b = jac[0][1];
        let c = jac[1][0];
        let d = jac[1][1];

        let det = a * d - b * c;
        let (v_m1, v_m2) = if det.abs() > 1e-9 {
            let inv_det = 1.0 / det;
            (
                inv_det * (d * v_alpha - b * v_beta),
                inv_det * (-c * v_alpha + a * v_beta),
            )
        } else {
            (0.0, 0.0)
        };

        let lim1 = self.motor1.velocity_limit();
        let lim2 = self.motor2.velocity_limit();

        let v_m1_clamped = if v_m1 > lim1 {
            lim1
        } else if v_m1 < -lim1 {
            -lim1
        } else {
            v_m1
        };

        let v_m2_clamped = if v_m2 > lim2 {
            lim2
        } else if v_m2 < -lim2 {
            -lim2
        } else {
            v_m2
        };

        self.last_cmd_velocities = [v_m1_clamped, v_m2_clamped];
        self.motor1.move_motor(v_m1_clamped, clock);
        self.motor2.move_motor(v_m2_clamped, clock);

        [v_m1_clamped, v_m2_clamped]
    }

    /// Execute the inner FOC commutation loops for both motors.
    #[inline]
    pub fn step_foc(&mut self, clock: &C) {
        self.motor1.loop_foc(clock);
        self.motor2.loop_foc(clock);
    }

    /// Combined step helper: decimate outer loop and run both inner motor FOC loops.
    pub fn step(&mut self, target_joint_angles: [f32; 2], clock: &C) {
        self.motion_cnt += 1;
        if self.motion_cnt >= self.outer_downsample {
            self.motion_cnt = 0;
            self.step_outer(target_joint_angles, clock);
        }
        self.step_foc(clock);
    }

    /// Return measured joint angles $[\alpha, \beta]$.
    #[inline]
    pub fn get_joint_angles(&self) -> [f32; 2] {
        self.current_joint_angles
    }

    /// Return measured joint velocities from the 2D sensor.
    #[inline]
    pub fn get_joint_velocities(&self) -> [f32; 2] {
        self.sensor_2d.get_velocities()
    }
}
