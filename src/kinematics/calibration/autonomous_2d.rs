//! # calibration::autonomous_2d — Autonomous 2-DOF Calibration, Freedrive Trace & Coupled Homing
//!
//! Discovers coupled 2-DOF joint workspaces as a polar [`BoundaryLut2D`],
//! optionally identifies the $2 \times 2$ coupling matrix via [`Sensor2D`],
//! supports Freedrive "Teach & Trace" manual perimeter binning, and provides
//! [`HomingMode::AbsoluteOnce`] and two-stage orthogonal-hold [`HomingMode::CornerAtBoot`].

use super::autonomous::CalibrationError;
use super::{CalibCommand, CalibState};
use crate::common::time::Clock;
use crate::kinematics::actuator::motor::MotorControl;
use crate::kinematics::sensor::Sensor2D;
use crate::kinematics::transmission::{BoundaryLut2D, Transmission};
use crate::math::_2PI;

/// Boot-time homing strategy for coupled 2-DOF joints.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum HomingMode {
    /// Output `Sensor2D` is present or both motors travel $< 2\pi$ rad: recover pose on boot
    /// with zero homing motion.
    #[default]
    AbsoluteOnce = 0,
    /// Multi-turn geared motor encoders without `Sensor2D`: perform two-stage orthogonal-hold
    /// corner homing to the calibrated stop vertex on boot.
    CornerAtBoot = 1,
}

impl TryFrom<u8> for HomingMode {
    type Error = ();

    fn try_from(val: u8) -> Result<Self, Self::Error> {
        match val {
            0 => Ok(Self::AbsoluteOnce),
            1 => Ok(Self::CornerAtBoot),
            _ => Err(()),
        }
    }
}

/// Configuration for 2-DOF autonomous calibration and freedrive tracing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Calib2DConfig {
    /// Safe joint-space probing velocity (rad/s).
    pub sweep_velocity: f32,
    /// Motor torque/voltage limit during probing.
    pub probe_limit: f32,
    /// Joint-space speed below which stall is declared (rad/s).
    pub stall_vel_threshold: f32,
    /// Consecutive stall samples required to confirm a mechanical stop.
    pub stall_confirm_samples: usize,
    /// Safety maximum radius guard from `center` (rad).
    pub max_radius: f32,
    /// Inward safety margin subtracted from discovered boundary (rad).
    pub margin: f32,
    /// Per-ray timeout in microseconds.
    pub timeout_us: u32,
    /// Motor jog angle for `Sensor2D` coupling matrix discovery (rad).
    pub coupling_jog_rad: f32,
}

impl Default for Calib2DConfig {
    fn default() -> Self {
        Self {
            sweep_velocity: 0.8,
            probe_limit: 2.0,
            stall_vel_threshold: 0.05,
            stall_confirm_samples: 40,
            max_radius: 2.5,
            margin: 0.02,
            timeout_us: 5_000_000,
            coupling_jog_rad: 0.2,
        }
    }
}

/// Output of a completed 2-DOF calibration or Freedrive trace.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Calib2DResult<const K: usize> {
    /// Discovered polar workspace boundary LUT.
    pub boundary: BoundaryLut2D<K>,
    /// Auto-selected boot homing strategy.
    pub homing_mode: HomingMode,
    /// Motor shaft angles `[m1_0, m2_0]` at `boundary.center` (rad).
    pub m_zero: [f32; 2],
    /// Approach ray azimuth for `CornerAtBoot` homing (rad).
    pub corner_phi: f32,
    /// Joint-space coordinates of the `CornerAtBoot` stop vertex (rad).
    pub corner_stop: [f32; 2],
    /// Measured total motor travel `[m1_span, m2_span]` (rad).
    pub max_motor_travel: [f32; 2],
}

/// Wrap angle difference into `[-\pi, \pi]`.
#[inline]
pub fn wrap_pi(mut a: f32) -> f32 {
    a = libm::fmodf(a + crate::math::_PI, _2PI);
    if a < 0.0 {
        a += _2PI;
    }
    a - crate::math::_PI
}

/// Recover absolute 2-DOF joint pose `[alpha, beta]` with zero boot motion using saved
/// `m_zero` (valid when each motor travels $< 2\pi$ rad across the workspace).
#[inline]
pub fn recover_absolute_once<T: Transmission<2, 2>>(
    raw_mot: [f32; 2],
    m_zero: [f32; 2],
    tx: &T,
) -> [f32; 2] {
    let unwrapped = [
        m_zero[0] + wrap_pi(raw_mot[0] - m_zero[0]),
        m_zero[1] + wrap_pi(raw_mot[1] - m_zero[1]),
    ];
    tx.forward(&unwrapped)
}

/// Autonomous 2-DOF calibrator and Freedrive perimeter tracer.
pub struct Autonomous2DCalibrator<const K: usize> {
    pub config: Calib2DConfig,
    pub state: CalibState,
    pub progress: u8,
    pub current_ray: u8,
    pub aborted: bool,
    freedrive_center: [f32; 2],
    freedrive_r_max: [f32; K],
    freedrive_active: bool,
}

impl<const K: usize> Autonomous2DCalibrator<K> {
    /// Create a new 2-DOF calibrator.
    pub fn new(config: Calib2DConfig) -> Self {
        Self {
            config,
            state: CalibState::Idle,
            progress: 0,
            current_ray: 0,
            aborted: false,
            freedrive_center: [0.0, 0.0],
            freedrive_r_max: [0.0; K],
            freedrive_active: false,
        }
    }

    /// Handle a [`CalibCommand`] trigger.
    pub fn handle_command(&mut self, cmd: CalibCommand) -> Result<CalibState, CalibrationError> {
        match cmd {
            CalibCommand::StartAutonomous2D | CalibCommand::StartFreedrive2D => {
                self.aborted = false;
                self.state = CalibState::Running;
                self.progress = 0;
                self.current_ray = 0;
                Ok(self.state)
            }
            CalibCommand::Abort => {
                self.aborted = true;
                self.freedrive_active = false;
                self.state = CalibState::Idle;
                self.progress = 0;
                Ok(self.state)
            }
            CalibCommand::Reset => {
                self.aborted = false;
                self.freedrive_active = false;
                self.state = CalibState::Idle;
                self.progress = 0;
                self.current_ray = 0;
                Ok(self.state)
            }
            CalibCommand::None => Ok(self.state),
            _ => Err(CalibrationError::InvalidState),
        }
    }

    /// Optional coupling matrix discovery when an output [`Sensor2D`] is present.
    ///
    /// Jogs motor 1 by `coupling_jog_rad` (holding motor 2), then motor 2, returning
    /// the empirical $2 \times 2$ forward matrix $\mathbf{T}$.
    pub fn discover_coupling<M1, M2, S2D, C>(
        &mut self,
        m1: &mut M1,
        m2: &mut M2,
        sensor_2d: &mut S2D,
        clock: &C,
    ) -> Result<[[f32; 2]; 2], CalibrationError>
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
        S2D: Sensor2D<C>,
        C: Clock,
    {
        if self.config.coupling_jog_rad.abs() < 1e-4 {
            return Err(CalibrationError::InvalidLimits);
        }
        let jog = self.config.coupling_jog_rad;
        let m1_0 = m1.shaft_angle();
        let m2_0 = m2.shaft_angle();
        sensor_2d.update_2d(clock);
        let j0 = sensor_2d.get_angles();

        // Jog motor 1
        m1.move_motor(m1_0 + jog, clock);
        m2.move_motor(m2_0, clock);
        m1.loop_foc(clock);
        m2.loop_foc(clock);
        sensor_2d.update_2d(clock);
        let j1 = sensor_2d.get_angles();
        let dm1 = m1.shaft_angle() - m1_0;
        let col0 = if dm1.abs() > 1e-4 {
            [(j1[0] - j0[0]) / dm1, (j1[1] - j0[1]) / dm1]
        } else {
            return Err(CalibrationError::HardwareFault);
        };

        // Return motor 1, jog motor 2
        m1.move_motor(m1_0, clock);
        m2.move_motor(m2_0 + jog, clock);
        m1.loop_foc(clock);
        m2.loop_foc(clock);
        sensor_2d.update_2d(clock);
        let j2 = sensor_2d.get_angles();
        let dm2 = m2.shaft_angle() - m2_0;
        let col1 = if dm2.abs() > 1e-4 {
            [(j2[0] - j1[0]) / dm2, (j2[1] - j1[1]) / dm2]
        } else {
            return Err(CalibrationError::HardwareFault);
        };

        m1.move_motor(m1_0, clock);
        m2.move_motor(m2_0, clock);

        Ok([[col0[0], col1[0]], [col0[1], col1[1]]])
    }

    /// Drive along joint-space unit direction `(ux, uy)` from `origin` until stall or `max_radius`.
    fn probe_ray<M1, M2, T, C>(
        &self,
        m1: &mut M1,
        m2: &mut M2,
        tx: &T,
        clock: &C,
        origin: [f32; 2],
        ux: f32,
        uy: f32,
        m_min: &mut [f32; 2],
        m_max: &mut [f32; 2],
    ) -> Result<[f32; 2], CalibrationError>
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
        T: Transmission<2, 2>,
        C: Clock,
    {
        let start_us = clock.now_us();
        let mut last_us = start_us;
        let mut r = 0.0f32;
        let mut stall_cnt = 0usize;
        let mut prev_j = tx.forward(&[m1.shaft_angle(), m2.shaft_angle()]);

        loop {
            if self.aborted {
                return Err(CalibrationError::InvalidState);
            }
            let now = clock.now_us();
            if now.wrapping_sub(start_us) > self.config.timeout_us {
                return Err(CalibrationError::StallTimeout);
            }

            let dt = (now.wrapping_sub(last_us) as f32 * 1e-6).max(1e-4);
            last_us = now;
            r += self.config.sweep_velocity * dt;
            if r > self.config.max_radius {
                r = self.config.max_radius;
            }

            let target = [origin[0] + r * ux, origin[1] + r * uy];
            let mot_cmd = tx.inverse(&target);
            m1.move_motor(mot_cmd[0], clock);
            m2.move_motor(mot_cmd[1], clock);
            m1.loop_foc(clock);
            m2.loop_foc(clock);

            let ma = [m1.shaft_angle(), m2.shaft_angle()];
            for i in 0..2 {
                if ma[i] < m_min[i] {
                    m_min[i] = ma[i];
                }
                if ma[i] > m_max[i] {
                    m_max[i] = ma[i];
                }
            }

            let cur_j = tx.forward(&ma);
            let step_dist = libm::hypotf(cur_j[0] - prev_j[0], cur_j[1] - prev_j[1]);
            let vel = step_dist / dt;
            prev_j = cur_j;

            if vel.abs() < self.config.stall_vel_threshold {
                stall_cnt += 1;
                if stall_cnt >= self.config.stall_confirm_samples {
                    return Ok(cur_j);
                }
            } else {
                stall_cnt = 0;
            }

            if r >= self.config.max_radius && stall_cnt == 0 {
                return Ok(cur_j);
            }
        }
    }

    /// Run full autonomous 2-DOF centroid + $K$-ray star-domain boundary scan.
    pub fn run_star_scan<M1, M2, T, C>(
        &mut self,
        m1: &mut M1,
        m2: &mut M2,
        tx: &T,
        clock: &C,
        has_sensor_2d: bool,
    ) -> Result<Calib2DResult<K>, CalibrationError>
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
        T: Transmission<2, 2>,
        C: Clock,
    {
        if K < 4 {
            return Err(CalibrationError::InvalidLimits);
        }
        self.aborted = false;
        self.state = CalibState::Running;
        self.progress = 5;

        let init_m = [m1.shaft_angle(), m2.shaft_angle()];
        let mut m_min = init_m;
        let mut m_max = init_m;
        let j_start = tx.forward(&init_m);

        // 1. Centroid discovery along +/- alpha, then +/- beta
        let p_pos_a = self.probe_ray(m1, m2, tx, clock, j_start, 1.0, 0.0, &mut m_min, &mut m_max)?;
        let p_neg_a = self.probe_ray(m1, m2, tx, clock, j_start, -1.0, 0.0, &mut m_min, &mut m_max)?;
        let alpha_mid = 0.5 * (p_pos_a[0] + p_neg_a[0]);

        let mid_a = [alpha_mid, j_start[1]];
        let p_pos_b = self.probe_ray(m1, m2, tx, clock, mid_a, 0.0, 1.0, &mut m_min, &mut m_max)?;
        let p_neg_b = self.probe_ray(m1, m2, tx, clock, mid_a, 0.0, -1.0, &mut m_min, &mut m_max)?;
        let beta_mid = 0.5 * (p_pos_b[1] + p_neg_b[1]);

        let center = [alpha_mid, beta_mid];
        let m_zero = tx.inverse(&center);
        m1.move_motor(m_zero[0], clock);
        m2.move_motor(m_zero[1], clock);
        m1.loop_foc(clock);
        m2.loop_foc(clock);

        self.progress = 20;

        // 2. K-ray star scan around `center`
        let mut r_max = [0.0f32; K];
        for k in 0..K {
            self.current_ray = k as u8;
            let phi = _2PI * (k as f32) / (K as f32);
            let ux = libm::cosf(phi);
            let uy = libm::sinf(phi);
            let hit = self.probe_ray(m1, m2, tx, clock, center, ux, uy, &mut m_min, &mut m_max)?;
            r_max[k] = libm::hypotf(hit[0] - center[0], hit[1] - center[1]);

            // Retract to center between rays
            m1.move_motor(m_zero[0], clock);
            m2.move_motor(m_zero[1], clock);
            m1.loop_foc(clock);
            m2.loop_foc(clock);

            self.progress = 20 + (((k + 1) * 75) / K) as u8;
        }

        let boundary = BoundaryLut2D::new(center, r_max, self.config.margin);
        let (corner_phi, corner_stop) = boundary.sharpest_corner();
        let travel = [m_max[0] - m_min[0], m_max[1] - m_min[1]];
        let homing_mode = if has_sensor_2d || (travel[0] < _2PI - 0.2 && travel[1] < _2PI - 0.2) {
            HomingMode::AbsoluteOnce
        } else {
            HomingMode::CornerAtBoot
        };

        self.progress = 100;
        self.state = CalibState::Done;

        Ok(Calib2DResult {
            boundary,
            homing_mode,
            m_zero,
            corner_phi,
            corner_stop,
            max_motor_travel: travel,
        })
    }

    /// Start Freedrive "Teach & Trace" perimeter recording around `center`.
    pub fn start_freedrive(&mut self, center: [f32; 2]) {
        self.freedrive_center = center;
        self.freedrive_r_max = [0.0; K];
        self.freedrive_active = true;
        self.state = CalibState::Running;
        self.progress = 0;
    }

    /// Record a manually backdriven joint sample `[alpha, beta]` into the polar sector table.
    pub fn sample_freedrive(&mut self, joint_angles: [f32; 2]) {
        if !self.freedrive_active || K == 0 {
            return;
        }
        let dx = joint_angles[0] - self.freedrive_center[0];
        let dy = joint_angles[1] - self.freedrive_center[1];
        let r = libm::hypotf(dx, dy);
        if r < 1e-4 {
            return;
        }
        let mut phi = libm::atan2f(dy, dx);
        if phi < 0.0 {
            phi += _2PI;
        }
        let step = _2PI / (K as f32);
        let idx = ((phi / step) as usize) % K;
        if r > self.freedrive_r_max[idx] {
            self.freedrive_r_max[idx] = r;
        }
    }

    /// Finalize Freedrive "Teach & Trace" and produce [`Calib2DResult`].
    pub fn finish_freedrive(
        &mut self,
        m_zero: [f32; 2],
        has_sensor_2d: bool,
        max_motor_travel: [f32; 2],
    ) -> Calib2DResult<K> {
        self.freedrive_active = false;
        self.state = CalibState::Done;
        self.progress = 100;
        let boundary = BoundaryLut2D::new(
            self.freedrive_center,
            self.freedrive_r_max,
            self.config.margin,
        );
        let (corner_phi, corner_stop) = boundary.sharpest_corner();
        let homing_mode = if has_sensor_2d
            || (max_motor_travel[0] < _2PI - 0.2 && max_motor_travel[1] < _2PI - 0.2)
        {
            HomingMode::AbsoluteOnce
        } else {
            HomingMode::CornerAtBoot
        };
        Calib2DResult {
            boundary,
            homing_mode,
            m_zero,
            corner_phi,
            corner_stop,
            max_motor_travel,
        }
    }

    /// Two-stage orthogonal-hold corner homing for `HomingMode::CornerAtBoot`.
    ///
    /// Stage 1 drives along the primary axis of `corner_phi` until stall; Stage 2 maintains
    /// light preload on the primary axis while driving the orthogonal axis until stall,
    /// preventing tangential slip along smooth circular/elliptical walls.
    /// Returns `[offset_alpha, offset_beta]` to apply to `CoupledDifferential::joint_offsets`.
    pub fn home_corner_two_stage<M1, M2, T, C>(
        &self,
        m1: &mut M1,
        m2: &mut M2,
        tx: &T,
        clock: &C,
        corner_phi: f32,
        corner_stop: [f32; 2],
        center: [f32; 2],
    ) -> Result<[f32; 2], CalibrationError>
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
        T: Transmission<2, 2>,
        C: Clock,
    {
        let ux = libm::cosf(corner_phi);
        let uy = libm::sinf(corner_phi);
        let sx = if ux >= 0.0 { 1.0 } else { -1.0 };
        let sy = if uy >= 0.0 { 1.0 } else { -1.0 };

        let mut dummy_min = [0.0f32; 2];
        let mut dummy_max = [0.0f32; 2];
        let j0 = tx.forward(&[m1.shaft_angle(), m2.shaft_angle()]);

        // Stage 1: primary axis to stop
        let p1 = if libm::fabsf(ux) >= libm::fabsf(uy) {
            self.probe_ray(m1, m2, tx, clock, j0, sx, 0.0, &mut dummy_min, &mut dummy_max)?
        } else {
            self.probe_ray(m1, m2, tx, clock, j0, 0.0, sy, &mut dummy_min, &mut dummy_max)?
        };

        // Stage 2: orthogonal axis with light primary preload
        let (dx2, dy2) = if libm::fabsf(ux) >= libm::fabsf(uy) {
            (0.15 * sx, sy)
        } else {
            (sx, 0.15 * sy)
        };
        let norm = libm::hypotf(dx2, dy2);
        let _p2 = self.probe_ray(
            m1,
            m2,
            tx,
            clock,
            p1,
            dx2 / norm,
            dy2 / norm,
            &mut dummy_min,
            &mut dummy_max,
        )?;

        let measured = tx.forward(&[m1.shaft_angle(), m2.shaft_angle()]);
        let joint_offsets = [corner_stop[0] - measured[0], corner_stop[1] - measured[1]];

        // Retract to center
        let center_cmd = tx.inverse(&[center[0] - joint_offsets[0], center[1] - joint_offsets[1]]);
        m1.move_motor(center_cmd[0], clock);
        m2.move_motor(center_cmd[1], clock);
        m1.loop_foc(clock);
        m2.loop_foc(clock);

        Ok(joint_offsets)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::transmission::CoupledDifferential;
    use core::cell::Cell;

    struct StepClock {
        us: Cell<u32>,
    }
    impl StepClock {
        fn new() -> Self {
            Self { us: Cell::new(0) }
        }
    }
    impl Clock for StepClock {
        fn now_us(&self) -> u32 {
            let cur = self.us.get();
            self.us.set(cur + 10_000); // +10 ms per call
            cur
        }
    }

    /// Simulated 2-DOF motor constrained by a joint-space asymmetric boundary.
    struct SimGimbalMotor {
        idx: usize,
        angle: f32,
        other_angle: *const Cell<f32>,
        my_cell: Cell<f32>,
        vel: f32,
        gear: f32,
        rx_limit: f32,
        lx_limit: f32,
        y_limit: f32,
    }

    impl SimGimbalMotor {
        fn new(idx: usize, gear: f32, rx_limit: f32, lx_limit: f32, y_limit: f32) -> Self {
            Self {
                idx,
                angle: 0.0,
                other_angle: core::ptr::null(),
                my_cell: Cell::new(0.0),
                vel: 0.0,
                gear,
                rx_limit,
                lx_limit,
                y_limit,
            }
        }
    }

    impl MotorControl<StepClock> for SimGimbalMotor {
        fn shaft_angle(&self) -> f32 {
            self.angle
        }
        fn shaft_velocity(&mut self) -> f32 {
            self.vel
        }
        fn velocity_limit(&self) -> f32 {
            50.0
        }
        fn move_motor(&mut self, target: f32, _clock: &StepClock) {
            let other = unsafe { (*self.other_angle).get() };
            let (m1, m2) = if self.idx == 0 {
                (target, other)
            } else {
                (other, target)
            };
            let scale = 0.5 / self.gear;
            let alpha = scale * (m1 + m2);
            let beta = scale * (m1 - m2);

            let inside = alpha <= self.rx_limit
                && alpha >= -self.lx_limit
                && beta.abs() <= self.y_limit;

            if inside {
                self.vel = (target - self.angle) * 100.0;
                self.angle = target;
                self.my_cell.set(target);
            } else {
                self.vel = 0.0;
            }
        }
        fn loop_foc(&mut self, _clock: &StepClock) {}
    }

    #[test]
    fn star_scan_discovers_asymmetric_workspace_and_absolute_once() {
        let clock = StepClock::new();
        let tx = CoupledDifferential::symmetric(1.0);
        let mut m1 = SimGimbalMotor::new(0, 1.0, 0.8, 0.4, 0.5);
        let mut m2 = SimGimbalMotor::new(1, 1.0, 0.8, 0.4, 0.5);
        m1.other_angle = &m2.my_cell;
        m2.other_angle = &m1.my_cell;

        let mut cfg = Calib2DConfig::default();
        cfg.sweep_velocity = 2.0;
        cfg.stall_confirm_samples = 5;
        cfg.margin = 0.02;

        let mut calib = Autonomous2DCalibrator::<16>::new(cfg);
        let res = calib.run_star_scan(&mut m1, &mut m2, &tx, &clock, false).unwrap();

        assert_eq!(calib.state, CalibState::Done);
        assert_eq!(res.homing_mode, HomingMode::AbsoluteOnce);
        // Center alpha should be ~(0.8 - 0.4)/2 = 0.2
        assert!((res.boundary.center[0] - 0.2).abs() < 0.05);
        assert!(res.boundary.center[1].abs() < 0.05);
        // Ray 0 (+alpha) and Ray 8 (-alpha) should both be ~0.6 from center
        assert!((res.boundary.r_max[0] - 0.6).abs() < 0.08);
        assert!((res.boundary.r_max[8] - 0.6).abs() < 0.08);
    }

    #[test]
    fn high_gear_selects_corner_at_boot_and_recovers_absolute_once() {
        let clock = StepClock::new();
        let tx = CoupledDifferential::symmetric(10.0);
        let mut m1 = SimGimbalMotor::new(0, 10.0, 0.6, 0.6, 0.6);
        let mut m2 = SimGimbalMotor::new(1, 10.0, 0.6, 0.6, 0.6);
        m1.other_angle = &m2.my_cell;
        m2.other_angle = &m1.my_cell;

        let mut cfg = Calib2DConfig::default();
        cfg.sweep_velocity = 2.0;
        cfg.stall_confirm_samples = 5;
        let mut calib = Autonomous2DCalibrator::<8>::new(cfg);
        let res = calib.run_star_scan(&mut m1, &mut m2, &tx, &clock, false).unwrap();
        assert_eq!(res.homing_mode, HomingMode::CornerAtBoot);

        // Verify AbsoluteOnce unwrap helper: [0.2, -0.2] -> alpha = 0.0, beta = 0.2
        let tx_dd = CoupledDifferential::symmetric(1.0);
        let pose = recover_absolute_once([0.2 + _2PI, -0.2], [0.2, -0.2], &tx_dd);
        assert!(pose[0].abs() < 1e-5);
        assert!((pose[1] - 0.2).abs() < 1e-5);
    }

    #[test]
    fn freedrive_trace_bins_manual_perimeter() {
        let mut calib = Autonomous2DCalibrator::<8>::new(Calib2DConfig::default());
        calib.start_freedrive([0.0, 0.0]);
        calib.sample_freedrive([0.5, 0.0]); // k=0
        calib.sample_freedrive([0.7, 0.0]); // k=0 max
        calib.sample_freedrive([0.0, 0.4]); // k=2
        let res = calib.finish_freedrive([0.0, 0.0], true, [1.0, 1.0]);

        assert_eq!(res.homing_mode, HomingMode::AbsoluteOnce);
        assert!((res.boundary.r_max[0] - 0.7).abs() < 1e-5);
        assert!((res.boundary.r_max[2] - 0.4).abs() < 1e-5);
    }
}
