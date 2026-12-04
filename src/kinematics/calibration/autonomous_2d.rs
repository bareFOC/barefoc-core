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
    /// Probing current ceiling (A) when closed-loop current sensing is available.
    pub probe_current_a: f32,
    /// Probing voltage ceiling (V) when falling back to voltage-mode probing.
    pub probe_voltage_v: f32,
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
            probe_current_a: 0.35,
            probe_voltage_v: 4.2,
            stall_vel_threshold: 0.05,
            stall_confirm_samples: 40,
            max_radius: 2.5,
            margin: 0.02,
            timeout_us: 5_000_000,
            coupling_jog_rad: 0.2,
        }
    }
}

impl Calib2DConfig {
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
    /// Empirically measured $2 \times 2$ forward coupling matrix $\mathbf{T}$ (when available).
    pub diff_matrix: Option<[[f32; 2]; 2]>,
}

/// Continuous `±π` angle unwrapper for 2-DOF joint angle pairs `[alpha, beta]`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Unwrap2D {
    initialized: bool,
    prev: [f32; 2],
}

impl Unwrap2D {
    /// Create an uninitialized 2-DOF angle unwrapper.
    pub const fn new() -> Self {
        Self {
            initialized: false,
            prev: [0.0, 0.0],
        }
    }

    /// Reset unwrapping state so the next valid reading establishes the reference branch.
    pub fn reset(&mut self) {
        self.initialized = false;
        self.prev = [0.0, 0.0];
    }

    /// Unwrap a raw `[alpha, beta]` reading (e.g. from `atan2f`) continuously across `±π`.
    ///
    /// On the first call, returns `raw` verbatim and initializes `prev`. Subsequent calls
    /// return `prev[i] + wrap_pi(raw[i] - prev[i])`.
    #[inline]
    pub fn update(&mut self, raw: [f32; 2]) -> [f32; 2] {
        if !self.initialized {
            self.initialized = true;
            self.prev = raw;
            return raw;
        }
        let next = [
            self.prev[0] + wrap_pi(raw[0] - self.prev[0]),
            self.prev[1] + wrap_pi(raw[1] - self.prev[1]),
        ];
        self.prev = next;
        next
    }

    /// Resolve a raw `[alpha, beta]` reading onto the unique `2π` branch closest to `center`.
    ///
    /// Statelessly computes `center[i] + wrap_pi(raw[i] - center[i])` and updates `prev`,
    /// preventing single-tick glitches or boot poses across `±π` from latching a `±2π` offset.
    #[inline]
    pub fn update_anchored(&mut self, raw: [f32; 2], center: [f32; 2]) -> [f32; 2] {
        let anchored = [
            center[0] + wrap_pi(raw[0] - center[0]),
            center[1] + wrap_pi(raw[1] - center[1]),
        ];
        self.initialized = true;
        self.prev = anchored;
        anchored
    }

    /// Current unwrapped angles (or `[0.0, 0.0]` before first valid reading).
    #[inline]
    pub const fn current(&self) -> [f32; 2] {
        self.prev
    }

    /// Returns `true` once at least one valid reading has been processed.
    #[inline]
    pub const fn is_initialized(&self) -> bool {
        self.initialized
    }
}

/// Compute the 2D polygon centroid of a closed perimeter `pts` via the shoelace formula,
/// falling back to the bounding-box midpoint if the polygon area is degenerate.
#[inline(never)]
pub fn polygon_centroid(pts: &[[f32; 2]]) -> [f32; 2] {
    if pts.is_empty() {
        return [0.0, 0.0];
    }
    let mut min_x = pts[0][0];
    let mut max_x = pts[0][0];
    let mut min_y = pts[0][1];
    let mut max_y = pts[0][1];
    let mut area2 = 0.0f32;
    let mut cx6 = 0.0f32;
    let mut cy6 = 0.0f32;
    let n = pts.len();
    for i in 0..n {
        let p0 = pts[i];
        let p1 = pts[(i + 1) % n];
        if p0[0] < min_x {
            min_x = p0[0];
        }
        if p0[0] > max_x {
            max_x = p0[0];
        }
        if p0[1] < min_y {
            min_y = p0[1];
        }
        if p0[1] > max_y {
            max_y = p0[1];
        }
        let cross = p0[0] * p1[1] - p1[0] * p0[1];
        area2 += cross;
        cx6 += (p0[0] + p1[0]) * cross;
        cy6 += (p0[1] + p1[1]) * cross;
    }
    if libm::fabsf(area2) > 1e-6 {
        let inv = 1.0 / (3.0 * area2);
        [cx6 * inv, cy6 * inv]
    } else {
        [0.5 * (min_x + max_x), 0.5 * (min_y + max_y)]
    }
}

/// Conservatively bin perimeter points `pts` around `center` into `K` polar sectors.
///
/// Each visited sector stores the **minimum** valid radius (`r > 1e-4`) so jagged inward
/// teeth are never overwritten by deeper pockets. Returns `(r_max, visited)`.
#[inline(never)]
pub fn bin_perimeter_points_conservative<const K: usize>(
    center: [f32; 2],
    pts: &[[f32; 2]],
) -> ([f32; K], [bool; K]) {
    let mut r_max = [0.0f32; K];
    let mut visited = [false; K];
    if K == 0 {
        return (r_max, visited);
    }
    let step = _2PI / (K as f32);
    for p in pts {
        let dx = p[0] - center[0];
        let dy = p[1] - center[1];
        let r = libm::sqrtf(dx * dx + dy * dy);
        if r <= 1e-4 {
            continue;
        }
        let mut phi = libm::atan2f(dy, dx);
        if phi < 0.0 {
            phi += _2PI;
        }
        let bin = ((phi / step) as usize) % K;
        if !visited[bin] || r < r_max[bin] {
            r_max[bin] = r;
            visited[bin] = true;
        }
    }
    (r_max, visited)
}

/// Fill any unvisited sectors conservatively using the minimum of the nearest populated
/// clockwise and counter-clockwise neighbors.
#[inline(never)]
pub fn fill_unvisited_conservative<const K: usize>(r_max: &mut [f32; K], visited: &[bool; K]) {
    if K == 0 {
        return;
    }
    for k in 0..K {
        if visited[k] {
            continue;
        }
        let mut left_r = None;
        let mut right_r = None;
        for d in 1..K {
            let li = (k + K - d) % K;
            if left_r.is_none() && visited[li] {
                left_r = Some(r_max[li]);
            }
            let ri = (k + d) % K;
            if right_r.is_none() && visited[ri] {
                right_r = Some(r_max[ri]);
            }
            if left_r.is_some() && right_r.is_some() {
                break;
            }
        }
        r_max[k] = match (left_r, right_r) {
            (Some(a), Some(b)) => a.min(b),
            (Some(a), None) | (None, Some(a)) => a,
            (None, None) => 0.0,
        };
    }
}

#[inline(never)]
fn invert_2x2(m: [[f32; 2]; 2]) -> Option<[[f32; 2]; 2]> {
    let det = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    if libm::fabsf(det) < 1e-7 {
        return None;
    }
    let inv = 1.0 / det;
    Some([
        [m[1][1] * inv, -m[0][1] * inv],
        [-m[1][0] * inv, m[0][0] * inv],
    ])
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

/// Number of uniform azimuth samples captured during Phase A perimeter sweep.
pub const PERIM_SAMPLES: usize = 32;

/// Active phase of the 2-phase perimeter-sweep + empirical-Jacobian state machine.
#[derive(Clone, Copy, Debug, PartialEq)]
enum PerimeterPhase {
    Idle,
    Preload { start_us: u32 },
    Sweep { start_us: u32, sample_idx: usize },
    MoveToCenter { start_us: u32 },
    Nudge1 { start_us: u32, j0: [f32; 2], m0: [f32; 2] },
    ReturnFromNudge1 { start_us: u32 },
    Nudge2 { start_us: u32, j0: [f32; 2], m0: [f32; 2] },
    UnbindPullIn { sector: u8, start_us: u32 },
    UnbindProbe { sector: u8 },
}

/// Active phase of the non-blocking 2-DOF star-scan state machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum StarPhase {
    Idle,
    CentroidPosAlpha,
    CentroidNegAlpha,
    CentroidPosBeta,
    CentroidNegBeta,
    RetractToCenter { next_ray: u8 },
    ProbeRay { ray: u8 },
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
    star_phase: StarPhase,
    star_j_start: [f32; 2],
    star_p_pos_a: [f32; 2],
    star_p_pos_b: [f32; 2],
    star_center: [f32; 2],
    star_m_zero: [f32; 2],
    star_m_min: [f32; 2],
    star_m_max: [f32; 2],
    star_r_max: [f32; K],
    ray_start_us: u32,
    ray_last_us: u32,
    ray_r: f32,
    ray_stall_cnt: usize,
    ray_prev_j: [f32; 2],
    perim_phase: PerimeterPhase,
    perim_pts: [[f32; 2]; PERIM_SAMPLES],
    perim_visited: [bool; K],
    perim_inv_coarse: Option<[[f32; 2]; 2]>,
    perim_col0: [f32; 2],
    perim_diff_matrix: [[f32; 2]; 2],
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
            star_phase: StarPhase::Idle,
            star_j_start: [0.0, 0.0],
            star_p_pos_a: [0.0, 0.0],
            star_p_pos_b: [0.0, 0.0],
            star_center: [0.0, 0.0],
            star_m_zero: [0.0, 0.0],
            star_m_min: [0.0, 0.0],
            star_m_max: [0.0, 0.0],
            star_r_max: [0.0; K],
            ray_start_us: 0,
            ray_last_us: 0,
            ray_r: 0.0,
            ray_stall_cnt: 0,
            ray_prev_j: [0.0, 0.0],
            perim_phase: PerimeterPhase::Idle,
            perim_pts: [[0.0, 0.0]; PERIM_SAMPLES],
            perim_visited: [false; K],
            perim_inv_coarse: None,
            perim_col0: [0.0, 0.0],
            perim_diff_matrix: [[0.5, 0.5], [0.5, -0.5]],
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
                self.star_phase = StarPhase::Idle;
                self.perim_phase = PerimeterPhase::Idle;
                self.state = CalibState::Idle;
                self.progress = 0;
                Ok(self.state)
            }
            CalibCommand::Reset => {
                self.aborted = false;
                self.freedrive_active = false;
                self.star_phase = StarPhase::Idle;
                self.perim_phase = PerimeterPhase::Idle;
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
            diff_matrix: None,
        })
    }

    /// Returns `true` if a non-blocking star scan is currently in progress.
    #[inline]
    pub fn is_star_scan_active(&self) -> bool {
        self.star_phase != StarPhase::Idle
    }

    /// Returns `true` if Freedrive perimeter tracing is currently active.
    #[inline]
    pub fn is_freedrive_active(&self) -> bool {
        self.freedrive_active
    }

    /// Number of polar sectors populated so far during Freedrive tracing (`0..=K`).
    #[inline]
    pub fn freedrive_populated_count(&self) -> u8 {
        self.freedrive_r_max.iter().filter(|&&r| r > 0.0).count() as u8
    }

    /// Initialize a non-blocking 2-DOF centroid + $K$-ray star-domain boundary scan.
    ///
    /// Call [`Self::step_star_scan`] once per control-loop tick until it returns `Ok(Some(_))`.
    pub fn start_star_scan<T: Transmission<2, 2>>(
        &mut self,
        init_m: [f32; 2],
        tx: &T,
        now_us: u32,
    ) -> Result<(), CalibrationError> {
        if K < 4 {
            return Err(CalibrationError::InvalidLimits);
        }
        self.aborted = false;
        self.freedrive_active = false;
        self.state = CalibState::Running;
        self.progress = 5;
        self.current_ray = 0;
        self.star_m_min = init_m;
        self.star_m_max = init_m;
        self.star_j_start = tx.forward(&init_m);
        self.star_p_pos_a = self.star_j_start;
        self.star_p_pos_b = self.star_j_start;
        self.star_center = self.star_j_start;
        self.star_m_zero = init_m;
        self.star_r_max = [0.0; K];
        self.init_ray_probe(now_us, self.star_j_start);
        self.star_phase = StarPhase::CentroidPosAlpha;
        Ok(())
    }

    #[inline]
    fn init_ray_probe(&mut self, now_us: u32, cur_j: [f32; 2]) {
        self.ray_start_us = now_us;
        self.ray_last_us = now_us;
        self.ray_r = 0.0;
        self.ray_stall_cnt = 0;
        self.ray_prev_j = cur_j;
    }

    #[inline(never)]
    fn step_ray_tick<M1, M2, T, C>(
        &mut self,
        m1: &mut M1,
        m2: &mut M2,
        tx: &T,
        clock: &C,
        origin: [f32; 2],
        ux: f32,
        uy: f32,
    ) -> Result<Option<[f32; 2]>, CalibrationError>
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
        T: Transmission<2, 2>,
        C: Clock,
    {
        if self.aborted {
            self.star_phase = StarPhase::Idle;
            self.state = CalibState::Idle;
            return Err(CalibrationError::InvalidState);
        }
        let now = clock.now_us();
        if now.wrapping_sub(self.ray_start_us) > self.config.timeout_us {
            self.star_phase = StarPhase::Idle;
            self.state = CalibState::Error;
            return Err(CalibrationError::StallTimeout);
        }

        let dt = (now.wrapping_sub(self.ray_last_us) as f32 * 1e-6).max(1e-4);
        self.ray_last_us = now;
        self.ray_r = (self.ray_r + self.config.sweep_velocity * dt).min(self.config.max_radius);

        let target = [origin[0] + self.ray_r * ux, origin[1] + self.ray_r * uy];
        let mot_cmd = tx.inverse(&target);
        m1.move_motor(mot_cmd[0], clock);
        m2.move_motor(mot_cmd[1], clock);
        m1.loop_foc(clock);
        m2.loop_foc(clock);

        let ma = [m1.shaft_angle(), m2.shaft_angle()];
        for i in 0..2 {
            if ma[i] < self.star_m_min[i] {
                self.star_m_min[i] = ma[i];
            }
            if ma[i] > self.star_m_max[i] {
                self.star_m_max[i] = ma[i];
            }
        }

        let cur_j = tx.forward(&ma);
        let dx = cur_j[0] - self.ray_prev_j[0];
        let dy = cur_j[1] - self.ray_prev_j[1];
        let step_dist = libm::sqrtf(dx * dx + dy * dy);
        let vel = step_dist / dt;
        self.ray_prev_j = cur_j;

        if vel.abs() < self.config.stall_vel_threshold {
            self.ray_stall_cnt += 1;
            if self.ray_stall_cnt >= self.config.stall_confirm_samples {
                return Ok(Some(cur_j));
            }
        } else {
            self.ray_stall_cnt = 0;
        }

        if self.ray_r >= self.config.max_radius && self.ray_stall_cnt == 0 {
            return Ok(Some(cur_j));
        }

        Ok(None)
    }

    /// Advance the non-blocking star scan by one control-loop tick.
    ///
    /// Returns `Ok(None)` while probing/retracting, or `Ok(Some(Calib2DResult))` on completion.
    pub fn step_star_scan<M1, M2, T, C>(
        &mut self,
        m1: &mut M1,
        m2: &mut M2,
        tx: &T,
        clock: &C,
        has_sensor_2d: bool,
    ) -> Result<Option<Calib2DResult<K>>, CalibrationError>
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
        T: Transmission<2, 2>,
        C: Clock,
    {
        if self.aborted {
            self.star_phase = StarPhase::Idle;
            self.state = CalibState::Idle;
            return Err(CalibrationError::InvalidState);
        }

        match self.star_phase {
            StarPhase::Idle => Ok(None),
            StarPhase::CentroidPosAlpha => {
                if let Some(hit) = self.step_ray_tick(m1, m2, tx, clock, self.star_j_start, 1.0, 0.0)? {
                    self.star_p_pos_a = hit;
                    let cur_j = tx.forward(&[m1.shaft_angle(), m2.shaft_angle()]);
                    self.init_ray_probe(clock.now_us(), cur_j);
                    self.star_phase = StarPhase::CentroidNegAlpha;
                }
                Ok(None)
            }
            StarPhase::CentroidNegAlpha => {
                if let Some(hit) = self.step_ray_tick(m1, m2, tx, clock, self.star_j_start, -1.0, 0.0)? {
                    let alpha_mid = 0.5 * (self.star_p_pos_a[0] + hit[0]);
                    self.star_center = [alpha_mid, self.star_j_start[1]];
                    let cur_j = tx.forward(&[m1.shaft_angle(), m2.shaft_angle()]);
                    self.init_ray_probe(clock.now_us(), cur_j);
                    self.star_phase = StarPhase::CentroidPosBeta;
                }
                Ok(None)
            }
            StarPhase::CentroidPosBeta => {
                let mid_a = self.star_center;
                if let Some(hit) = self.step_ray_tick(m1, m2, tx, clock, mid_a, 0.0, 1.0)? {
                    self.star_p_pos_b = hit;
                    let cur_j = tx.forward(&[m1.shaft_angle(), m2.shaft_angle()]);
                    self.init_ray_probe(clock.now_us(), cur_j);
                    self.star_phase = StarPhase::CentroidNegBeta;
                }
                Ok(None)
            }
            StarPhase::CentroidNegBeta => {
                let mid_a = self.star_center;
                if let Some(hit) = self.step_ray_tick(m1, m2, tx, clock, mid_a, 0.0, -1.0)? {
                    let beta_mid = 0.5 * (self.star_p_pos_b[1] + hit[1]);
                    self.star_center = [mid_a[0], beta_mid];
                    self.star_m_zero = tx.inverse(&self.star_center);
                    self.progress = 20;
                    self.ray_start_us = clock.now_us();
                    self.star_phase = StarPhase::RetractToCenter { next_ray: 0 };
                }
                Ok(None)
            }
            StarPhase::RetractToCenter { next_ray } => {
                m1.move_motor(self.star_m_zero[0], clock);
                m2.move_motor(self.star_m_zero[1], clock);
                m1.loop_foc(clock);
                m2.loop_foc(clock);
                let err1 = libm::fabsf(m1.shaft_angle() - self.star_m_zero[0]);
                let err2 = libm::fabsf(m2.shaft_angle() - self.star_m_zero[1]);
                let elapsed = clock.now_us().wrapping_sub(self.ray_start_us);
                if (err1 < 0.05 && err2 < 0.05) || elapsed >= 400_000 {
                    if (next_ray as usize) < K {
                        let cur_j = tx.forward(&[m1.shaft_angle(), m2.shaft_angle()]);
                        self.init_ray_probe(clock.now_us(), cur_j);
                        self.star_phase = StarPhase::ProbeRay { ray: next_ray };
                    } else {
                        let boundary = BoundaryLut2D::new(
                            self.star_center,
                            self.star_r_max,
                            self.config.margin,
                        );
                        let (corner_phi, corner_stop) = boundary.sharpest_corner();
                        let travel = [
                            self.star_m_max[0] - self.star_m_min[0],
                            self.star_m_max[1] - self.star_m_min[1],
                        ];
                        let homing_mode = if has_sensor_2d
                            || (travel[0] < _2PI - 0.2 && travel[1] < _2PI - 0.2)
                        {
                            HomingMode::AbsoluteOnce
                        } else {
                            HomingMode::CornerAtBoot
                        };
                        self.progress = 100;
                        self.current_ray = K as u8;
                        self.state = CalibState::Done;
                        self.star_phase = StarPhase::Idle;
                        return Ok(Some(Calib2DResult {
                            boundary,
                            homing_mode,
                            m_zero: self.star_m_zero,
                            corner_phi,
                            corner_stop,
                            max_motor_travel: travel,
                            diff_matrix: None,
                        }));
                    }
                }
                Ok(None)
            }
            StarPhase::ProbeRay { ray } => {
                let k = ray as usize;
                let phi = _2PI * (k as f32) / (K as f32);
                let ux = crate::math::trig_lut::cos_lut(phi);
                let uy = crate::math::trig_lut::sin_lut(phi);
                let center = self.star_center;
                if let Some(hit) = self.step_ray_tick(m1, m2, tx, clock, center, ux, uy)? {
                    let dx = hit[0] - center[0];
                    let dy = hit[1] - center[1];
                    self.star_r_max[k] = libm::sqrtf(dx * dx + dy * dy);
                    self.current_ray = (k + 1) as u8;
                    self.progress = 20 + (((k + 1) * 75) / K) as u8;
                    self.ray_start_us = clock.now_us();
                    self.star_phase = StarPhase::RetractToCenter {
                        next_ray: (k + 1) as u8,
                    };
                }
                Ok(None)
            }
        }
    }

    /// Returns `true` if the 2-phase perimeter-sweep + empirical-Jacobian calibration is active.
    #[inline]
    pub fn is_perimeter_sweep_active(&self) -> bool {
        self.perim_phase != PerimeterPhase::Idle
    }

    /// Initialize the 2-phase 2-DOF calibration:
    /// - **Phase A**: $0^\circ \to 360^\circ$ rotating drive sweep to trace the true physical
    ///   boundary regardless of boot pose or `diff_matrix`, compute geometric centroid, and
    ///   conservatively min-bin into `BoundaryLut2D<K>`.
    /// - **Phase B**: Move toward `center`, run two orthogonal motor nudges to measure the
    ///   empirical $2 \times 2$ `diff_matrix`, and run a radial unbind pass for any skipped or
    ///   bound sectors.
    pub fn start_perimeter_sweep(
        &mut self,
        init_m: [f32; 2],
        now_us: u32,
    ) -> Result<(), CalibrationError> {
        if K < 4 {
            return Err(CalibrationError::InvalidLimits);
        }
        self.aborted = false;
        self.freedrive_active = false;
        self.star_phase = StarPhase::Idle;
        self.state = CalibState::Running;
        self.progress = 0;
        self.current_ray = 0;
        self.star_m_min = init_m;
        self.star_m_max = init_m;
        self.star_r_max = [0.0; K];
        self.perim_pts = [[0.0, 0.0]; PERIM_SAMPLES];
        self.perim_visited = [false; K];
        self.perim_inv_coarse = None;
        self.perim_col0 = [0.0, 0.0];
        self.perim_diff_matrix = [[0.5, 0.5], [0.5, -0.5]];
        self.perim_phase = PerimeterPhase::Preload { start_us: now_us };
        Ok(())
    }

    /// Drive motors toward `self.star_center` using `inv_m` (clamped to `probe_limit`).
    #[inline(never)]
    fn drive_toward_center<M1, M2, C>(
        &self,
        m1: &mut M1,
        m2: &mut M2,
        cur_j: [f32; 2],
        inv_m: Option<[[f32; 2]; 2]>,
        clock: &C,
    ) -> f32
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
        C: Clock,
    {
        let err = [self.star_center[0] - cur_j[0], self.star_center[1] - cur_j[1]];
        let dist = libm::sqrtf(err[0] * err[0] + err[1] * err[1]);
        let lim = self.config.probe_limit;
        let (u1, u2) = if let Some(inv) = inv_m {
            let ux = inv[0][0] * err[0] + inv[0][1] * err[1];
            let uy = inv[1][0] * err[0] + inv[1][1] * err[1];
            let max_u = libm::fabsf(ux).max(libm::fabsf(uy));
            if max_u > 1e-6 {
                let scale = (lim * (dist * 3.0).min(1.0)) / max_u;
                (ux * scale, uy * scale)
            } else {
                (0.0, 0.0)
            }
        } else {
            (0.0, 0.0)
        };
        m1.move_motor(u1.clamp(-lim, lim), clock);
        m2.move_motor(u2.clamp(-lim, lim), clock);
        m1.loop_foc(clock);
        m2.loop_foc(clock);
        dist
    }

    fn next_unvisited_sector(&self, after: Option<usize>) -> Option<usize> {
        let start = after.map(|s| s + 1).unwrap_or(0);
        (start..K).find(|&k| !self.perim_visited[k])
    }

    #[inline(never)]
    fn finalize_perimeter_sweep<M1, M2, C>(
        &mut self,
        m1: &mut M1,
        m2: &mut M2,
        clock: &C,
        has_sensor_2d: bool,
    ) -> Calib2DResult<K>
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
        C: Clock,
    {
        m1.move_motor(0.0, clock);
        m2.move_motor(0.0, clock);
        m1.loop_foc(clock);
        m2.loop_foc(clock);

        fill_unvisited_conservative(&mut self.star_r_max, &self.perim_visited);
        let boundary = BoundaryLut2D::new(self.star_center, self.star_r_max, self.config.margin);
        let (corner_phi, corner_stop) = boundary.sharpest_corner();
        let travel = [
            self.star_m_max[0] - self.star_m_min[0],
            self.star_m_max[1] - self.star_m_min[1],
        ];
        let m_zero = [m1.shaft_angle(), m2.shaft_angle()];
        let homing_mode = if has_sensor_2d || (travel[0] < _2PI - 0.2 && travel[1] < _2PI - 0.2) {
            HomingMode::AbsoluteOnce
        } else {
            HomingMode::CornerAtBoot
        };

        self.progress = 100;
        self.current_ray = K as u8;
        self.state = CalibState::Done;
        self.perim_phase = PerimeterPhase::Idle;

        Calib2DResult {
            boundary,
            homing_mode,
            m_zero,
            corner_phi,
            corner_stop,
            max_motor_travel: travel,
            diff_matrix: Some(self.perim_diff_matrix),
        }
    }

    /// Advance the 2-phase perimeter-sweep + empirical-Jacobian calibration by one tick.
    ///
    /// `m1` and `m2` must accept direct voltage/drive commands (`probe_limit` scale).
    /// `cur_j` is the current unwrapped 2-DOF joint pose `[alpha, beta]` (rad).
    #[inline(never)]
    pub fn step_perimeter_sweep<M1, M2, C>(
        &mut self,
        m1: &mut M1,
        m2: &mut M2,
        cur_j: [f32; 2],
        clock: &C,
        has_sensor_2d: bool,
    ) -> Result<Option<Calib2DResult<K>>, CalibrationError>
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
        C: Clock,
    {
        if self.aborted {
            self.perim_phase = PerimeterPhase::Idle;
            self.state = CalibState::Idle;
            return Err(CalibrationError::InvalidState);
        }

        let ma = [m1.shaft_angle(), m2.shaft_angle()];
        for i in 0..2 {
            if ma[i] < self.star_m_min[i] {
                self.star_m_min[i] = ma[i];
            }
            if ma[i] > self.star_m_max[i] {
                self.star_m_max[i] = ma[i];
            }
        }

        let now = clock.now_us();
        let lim = self.config.probe_limit;

        match self.perim_phase {
            PerimeterPhase::Idle => Ok(None),
            PerimeterPhase::Preload { start_us } => {
                m1.move_motor(lim, clock);
                m2.move_motor(0.0, clock);
                m1.loop_foc(clock);
                m2.loop_foc(clock);
                if now.wrapping_sub(start_us) >= 250_000 {
                    self.perim_phase = PerimeterPhase::Sweep {
                        start_us: now,
                        sample_idx: 0,
                    };
                }
                Ok(None)
            }
            PerimeterPhase::Sweep {
                start_us,
                mut sample_idx,
            } => {
                let sweep_dur_us = (_2PI / self.config.sweep_velocity.max(0.2) * 1_000_000.0)
                    .clamp(1_500_000.0, 8_000_000.0);
                let elapsed = now.wrapping_sub(start_us) as f32;
                let frac = (elapsed / sweep_dur_us).min(1.0);
                let theta = _2PI * frac;
                let u1 = lim * crate::math::trig_lut::cos_lut(theta);
                let u2 = lim * crate::math::trig_lut::sin_lut(theta);
                m1.move_motor(u1, clock);
                m2.move_motor(u2, clock);
                m1.loop_foc(clock);
                m2.loop_foc(clock);

                while sample_idx < PERIM_SAMPLES
                    && frac >= (sample_idx as f32) / (PERIM_SAMPLES as f32)
                {
                    self.perim_pts[sample_idx] = cur_j;
                    sample_idx += 1;
                }

                self.current_ray = ((sample_idx * K) / PERIM_SAMPLES).min(K) as u8;
                self.progress = 5 + ((sample_idx * 65) / PERIM_SAMPLES) as u8;

                if sample_idx >= PERIM_SAMPLES {
                    let center = polygon_centroid(&self.perim_pts);
                    self.star_center = center;
                    let (r_max, visited) =
                        bin_perimeter_points_conservative::<K>(center, &self.perim_pts);
                    self.star_r_max = r_max;
                    self.perim_visited = visited;

                    let p0 = self.perim_pts[0];
                    let p_q1 = self.perim_pts[PERIM_SAMPLES / 4];
                    let p_q2 = self.perim_pts[PERIM_SAMPLES / 2];
                    let p_q3 = self.perim_pts[(3 * PERIM_SAMPLES) / 4];
                    let coarse = [
                        [p0[0] - p_q2[0], p_q1[0] - p_q3[0]],
                        [p0[1] - p_q2[1], p_q1[1] - p_q3[1]],
                    ];
                    self.perim_inv_coarse = invert_2x2(coarse);
                    self.progress = 72;
                    self.perim_phase = PerimeterPhase::MoveToCenter { start_us: now };
                } else {
                    self.perim_phase = PerimeterPhase::Sweep {
                        start_us,
                        sample_idx,
                    };
                }
                Ok(None)
            }
            PerimeterPhase::MoveToCenter { start_us } => {
                let dist = self.drive_toward_center(m1, m2, cur_j, self.perim_inv_coarse, clock);
                if dist < 0.08 || now.wrapping_sub(start_us) >= 600_000 {
                    self.progress = 75;
                    self.perim_phase = PerimeterPhase::Nudge1 {
                        start_us: now,
                        j0: cur_j,
                        m0: ma,
                    };
                }
                Ok(None)
            }
            PerimeterPhase::Nudge1 { start_us, j0, m0 } => {
                let u_nudge = 0.6 * lim;
                m1.move_motor(u_nudge, clock);
                m2.move_motor(0.0, clock);
                m1.loop_foc(clock);
                m2.loop_foc(clock);
                if now.wrapping_sub(start_us) >= 200_000 {
                    let dj = [cur_j[0] - j0[0], cur_j[1] - j0[1]];
                    let dm = ma[0] - m0[0];
                    self.perim_col0 = if libm::fabsf(dm) > 0.05 {
                        [dj[0] / dm, dj[1] / dm]
                    } else {
                        [dj[0] / u_nudge, dj[1] / u_nudge]
                    };
                    self.progress = 80;
                    self.perim_phase = PerimeterPhase::ReturnFromNudge1 { start_us: now };
                }
                Ok(None)
            }
            PerimeterPhase::ReturnFromNudge1 { start_us } => {
                self.drive_toward_center(m1, m2, cur_j, self.perim_inv_coarse, clock);
                if now.wrapping_sub(start_us) >= 150_000 {
                    self.perim_phase = PerimeterPhase::Nudge2 {
                        start_us: now,
                        j0: cur_j,
                        m0: ma,
                    };
                }
                Ok(None)
            }
            PerimeterPhase::Nudge2 { start_us, j0, m0 } => {
                let u_nudge = 0.6 * lim;
                m1.move_motor(0.0, clock);
                m2.move_motor(u_nudge, clock);
                m1.loop_foc(clock);
                m2.loop_foc(clock);
                if now.wrapping_sub(start_us) >= 200_000 {
                    let dj = [cur_j[0] - j0[0], cur_j[1] - j0[1]];
                    let dm = ma[1] - m0[1];
                    let col1 = if libm::fabsf(dm) > 0.05 {
                        [dj[0] / dm, dj[1] / dm]
                    } else {
                        [dj[0] / u_nudge, dj[1] / u_nudge]
                    };
                    let cand = [[self.perim_col0[0], col1[0]], [self.perim_col0[1], col1[1]]];
                    self.perim_diff_matrix = if invert_2x2(cand).is_some() {
                        cand
                    } else {
                        [[0.5, 0.5], [0.5, -0.5]]
                    };
                    self.progress = 85;
                    if let Some(sec) = self.next_unvisited_sector(None) {
                        self.perim_phase = PerimeterPhase::UnbindPullIn {
                            sector: sec as u8,
                            start_us: now,
                        };
                    } else {
                        return Ok(Some(self.finalize_perimeter_sweep(
                            m1,
                            m2,
                            clock,
                            has_sensor_2d,
                        )));
                    }
                }
                Ok(None)
            }
            PerimeterPhase::UnbindPullIn { sector, start_us } => {
                let inv_diff = invert_2x2(self.perim_diff_matrix);
                let dist = self.drive_toward_center(m1, m2, cur_j, inv_diff, clock);
                if dist < 0.08 || now.wrapping_sub(start_us) >= 350_000 {
                    self.ray_start_us = now;
                    self.ray_last_us = now;
                    self.ray_stall_cnt = 0;
                    self.ray_prev_j = cur_j;
                    self.perim_phase = PerimeterPhase::UnbindProbe { sector };
                }
                Ok(None)
            }
            PerimeterPhase::UnbindProbe { sector } => {
                let k = sector as usize;
                let phi = _2PI * (k as f32) / (K as f32);
                let ux = crate::math::trig_lut::cos_lut(phi);
                let uy = crate::math::trig_lut::sin_lut(phi);

                let (u1, u2) = if let Some(inv) = invert_2x2(self.perim_diff_matrix) {
                    let rx = inv[0][0] * ux + inv[0][1] * uy;
                    let ry = inv[1][0] * ux + inv[1][1] * uy;
                    let max_r = libm::fabsf(rx).max(libm::fabsf(ry));
                    if max_r > 1e-6 {
                        (lim * rx / max_r, lim * ry / max_r)
                    } else {
                        (lim * ux, lim * uy)
                    }
                } else {
                    (lim * ux, lim * uy)
                };

                m1.move_motor(u1, clock);
                m2.move_motor(u2, clock);
                m1.loop_foc(clock);
                m2.loop_foc(clock);

                let dt = (now.wrapping_sub(self.ray_last_us) as f32 * 1e-6).max(1e-4);
                self.ray_last_us = now;
                let step_dx = cur_j[0] - self.ray_prev_j[0];
                let step_dy = cur_j[1] - self.ray_prev_j[1];
                let step_dist = libm::sqrtf(step_dx * step_dx + step_dy * step_dy);
                let vel = step_dist / dt;
                self.ray_prev_j = cur_j;

                if vel < self.config.stall_vel_threshold {
                    self.ray_stall_cnt += 1;
                } else {
                    self.ray_stall_cnt = 0;
                }

                let r_dx = cur_j[0] - self.star_center[0];
                let r_dy = cur_j[1] - self.star_center[1];
                let r_cur = libm::sqrtf(r_dx * r_dx + r_dy * r_dy);
                let timed_out = now.wrapping_sub(self.ray_start_us) >= 1_000_000;
                let stalled = self.ray_stall_cnt >= self.config.stall_confirm_samples;
                let hit_max_r = r_cur >= self.config.max_radius;

                if stalled || hit_max_r || timed_out {
                    if r_cur > 1e-4 {
                        self.star_r_max[k] = if self.perim_visited[k] {
                            self.star_r_max[k].min(r_cur)
                        } else {
                            r_cur
                        };
                        self.perim_visited[k] = true;
                    }
                    if let Some(next_k) = self.next_unvisited_sector(Some(k)) {
                        self.perim_phase = PerimeterPhase::UnbindPullIn {
                            sector: next_k as u8,
                            start_us: now,
                        };
                    } else {
                        return Ok(Some(self.finalize_perimeter_sweep(
                            m1,
                            m2,
                            clock,
                            has_sensor_2d,
                        )));
                    }
                }
                Ok(None)
            }
        }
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
        let r = libm::sqrtf(dx * dx + dy * dy);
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
            diff_matrix: None,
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
        assert_eq!(calib.freedrive_populated_count(), 2);
        let res = calib.finish_freedrive([0.0, 0.0], true, [1.0, 1.0]);

        assert_eq!(res.homing_mode, HomingMode::AbsoluteOnce);
        assert!((res.boundary.r_max[0] - 0.7).abs() < 1e-5);
        assert!((res.boundary.r_max[2] - 0.4).abs() < 1e-5);
    }

    #[test]
    fn nonblocking_step_star_scan_discovers_boundary_and_progress() {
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
        calib
            .start_star_scan([m1.shaft_angle(), m2.shaft_angle()], &tx, clock.now_us())
            .unwrap();
        assert!(calib.is_star_scan_active());

        let mut result = None;
        for _ in 0..5000 {
            if let Some(res) = calib
                .step_star_scan(&mut m1, &mut m2, &tx, &clock, false)
                .unwrap()
            {
                result = Some(res);
                break;
            }
        }

        let res = result.expect("non-blocking star scan should complete");
        assert!(!calib.is_star_scan_active());
        assert_eq!(calib.state, CalibState::Done);
        assert_eq!(calib.current_ray, 16);
        assert_eq!(calib.progress, 100);
        assert!((res.boundary.center[0] - 0.2).abs() < 0.05);
        assert!(res.boundary.center[1].abs() < 0.05);
        assert!((res.boundary.r_max[0] - 0.6).abs() < 0.08);
        assert!((res.boundary.r_max[8] - 0.6).abs() < 0.08);
    }

    #[test]
    fn nonblocking_star_scan_abort_stops_cleanly() {
        let clock = StepClock::new();
        let tx = CoupledDifferential::symmetric(1.0);
        let mut m1 = SimGimbalMotor::new(0, 1.0, 0.8, 0.4, 0.5);
        let mut m2 = SimGimbalMotor::new(1, 1.0, 0.8, 0.4, 0.5);
        m1.other_angle = &m2.my_cell;
        m2.other_angle = &m1.my_cell;

        let mut calib = Autonomous2DCalibrator::<16>::new(Calib2DConfig::default());
        calib
            .start_star_scan([0.0, 0.0], &tx, clock.now_us())
            .unwrap();
        assert!(calib.step_star_scan(&mut m1, &mut m2, &tx, &clock, false).unwrap().is_none());

        calib.handle_command(CalibCommand::Abort).unwrap();
        let err = calib
            .step_star_scan(&mut m1, &mut m2, &tx, &clock, false)
            .unwrap_err();
        assert_eq!(err, CalibrationError::InvalidState);
        assert!(!calib.is_star_scan_active());
        assert_eq!(calib.state, CalibState::Idle);
    }

    #[test]
    fn unwrap_2d_crosses_plus_minus_pi_without_jump() {
        let mut uw = Unwrap2D::new();
        assert!(!uw.is_initialized());

        let a0 = uw.update([1.5, -3.0]);
        assert!(uw.is_initialized());
        assert!((a0[0] - 1.5).abs() < 1e-6);
        assert!((a0[1] - (-3.0)).abs() < 1e-6);

        // Cross -pi -> +pi on beta (-3.0 -> +3.08, i.e. -0.203 rad step)
        let a1 = uw.update([1.6, 3.08]);
        assert!((a1[0] - 1.6).abs() < 1e-5);
        assert!((a1[1] - (3.08 - _2PI)).abs() < 1e-5);
        assert!(a1[1] < -3.1);

        // Continue deeper past -pi to -3.6 rad (raw = +2.683)
        let a2 = uw.update([1.7, 2.6831853]);
        assert!((a2[1] - (2.6831853 - _2PI)).abs() < 1e-5);

        // Cross back +pi -> -pi
        let a3 = uw.update([1.6, -3.05]);
        assert!((a3[1] - (-3.05)).abs() < 1e-5);

        uw.reset();
        assert!(!uw.is_initialized());
    }

    #[test]
    fn unwrap_2d_anchored_recovers_from_glitch_and_boot_across_pi() {
        let mut uw = Unwrap2D::new();
        let center = [2.536f32, -2.430f32]; // ~(+145.3 deg, -139.2 deg)

        // Boot at beta = -3.30 rad (-189.1 deg), which atan2f reports as +2.9831853 rad
        let b0 = uw.update_anchored([2.50, 2.9831853], center);
        assert!((b0[0] - 2.50).abs() < 1e-5);
        assert!((b0[1] - (-3.30)).abs() < 1e-4);

        // Single-tick corrupt glitch (|raw - center| > pi, wraps to +2pi branch for that tick)
        let glitch = uw.update_anchored([2.50 - 3.14, 2.9831853], center);
        assert!((glitch[0] - (2.50 - 3.14 + _2PI)).abs() < 1e-4);

        // Next valid sample immediately heals back to true branch without +2pi latch
        let healed = uw.update_anchored([2.51, 2.9831853], center);
        assert!((healed[0] - 2.51).abs() < 1e-5);
        assert!((healed[1] - (-3.30)).abs() < 1e-4);

        // Verify BoundaryLut2D::fits_within_pi
        let lut_ok = BoundaryLut2D::new(center, [1.2; 16], 0.02);
        assert!(lut_ok.fits_within_pi());
        let lut_wide = BoundaryLut2D::new(center, [3.2; 16], 0.02);
        assert!(!lut_wide.fits_within_pi());
        let lut_off = BoundaryLut2D::<16>::disabled();
        assert!(!lut_off.fits_within_pi());
    }

    #[test]
    fn conservative_min_binning_preserves_jagged_inward_teeth() {
        let center = [0.0, 0.0];
        // Sector 0 has both a deep pocket (0.9) and an inward tooth (0.35)
        let pts = [
            [0.9, 0.05],
            [0.35, 0.02],
            [0.0, 0.6],
            [-0.5, 0.0],
        ];
        let (mut r_max, visited) = bin_perimeter_points_conservative::<8>(center, &pts);
        assert!(visited[0]);
        assert!((r_max[0] - 0.35).abs() < 0.02, "expected min radius 0.35, got {}", r_max[0]);
        assert!(visited[2]);
        assert!((r_max[2] - 0.6).abs() < 1e-5);
        assert!(visited[4]);
        assert!((r_max[4] - 0.5).abs() < 1e-5);
        assert!(!visited[1]);

        fill_unvisited_conservative(&mut r_max, &visited);
        // Sector 1 lies between sector 0 (0.35) and sector 2 (0.6) -> min = 0.35
        assert!((r_max[1] - 0.35).abs() < 0.02);
        // All sectors must be strictly positive
        for &r in &r_max {
            assert!(r > 0.0);
        }
    }

    #[test]
    fn polygon_centroid_computes_true_offset_center() {
        // Counter-clockwise rectangle [1.0..2.0] x [-3.0..-1.0] -> centroid [1.5, -2.0]
        let rect = [
            [1.0, -3.0],
            [2.0, -3.0],
            [2.0, -1.0],
            [1.0, -1.0],
        ];
        let c = polygon_centroid(&rect);
        assert!((c[0] - 1.5).abs() < 1e-5);
        assert!((c[1] - (-2.0)).abs() < 1e-5);
    }

    struct SimVoltageMotor {
        idx: usize,
        voltage_cell: *const Cell<f32>,
        my_voltage: Cell<f32>,
    }

    impl SimVoltageMotor {
        fn new(idx: usize) -> Self {
            Self {
                idx,
                voltage_cell: core::ptr::null(),
                my_voltage: Cell::new(0.0),
            }
        }
    }

    impl MotorControl<StepClock> for SimVoltageMotor {
        fn shaft_angle(&self) -> f32 {
            0.0 // Simulates DummySensor (no motor encoder)
        }
        fn shaft_velocity(&mut self) -> f32 {
            0.0
        }
        fn velocity_limit(&self) -> f32 {
            50.0
        }
        fn move_motor(&mut self, target: f32, _clock: &StepClock) {
            self.my_voltage.set(target);
        }
        fn loop_foc(&mut self, _clock: &StepClock) {}
    }

    #[test]
    fn perimeter_sweep_discovers_rotated_coupling_and_unbinds_skipped_sector() {
        let clock = StepClock::new();
        let mut m1 = SimVoltageMotor::new(0);
        let mut m2 = SimVoltageMotor::new(1);
        m1.voltage_cell = &m2.my_voltage;
        m2.voltage_cell = &m1.my_voltage;

        // True plant: center = [1.8, -2.2], rotated/coupled response to [u1, u2]
        // j - center = R_true * [u1, u2], clamped to an asymmetric box
        let center_true = [1.8f32, -2.2f32];
        let r_true = [[0.30f32, -0.20f32], [0.25f32, 0.35f32]];
        let mut cur_j = [center_true[0] + 0.3, center_true[1] - 0.3];

        let mut cfg = Calib2DConfig::default();
        cfg.sweep_velocity = 2.5;
        cfg.probe_limit = 2.0;
        cfg.stall_confirm_samples = 4;
        cfg.margin = 0.02;

        let mut calib = Autonomous2DCalibrator::<16>::new(cfg);
        calib.start_perimeter_sweep([0.0, 0.0], clock.now_us()).unwrap();
        assert!(calib.is_perimeter_sweep_active());

        let mut result = None;
        for _ in 0..2000 {
            let u1 = m1.my_voltage.get();
            let u2 = m2.my_voltage.get();
            // Simulate first-order joint motion inside workspace bounds
            let target_j = [
                (center_true[0] + r_true[0][0] * u1 + r_true[0][1] * u2)
                    .clamp(center_true[0] - 0.55, center_true[0] + 0.65),
                (center_true[1] + r_true[1][0] * u1 + r_true[1][1] * u2)
                    .clamp(center_true[1] - 0.50, center_true[1] + 0.60),
            ];
            cur_j[0] += 0.4 * (target_j[0] - cur_j[0]);
            cur_j[1] += 0.4 * (target_j[1] - cur_j[1]);

            if let Some(res) = calib
                .step_perimeter_sweep(&mut m1, &mut m2, cur_j, &clock, true)
                .unwrap()
            {
                result = Some(res);
                break;
            }
        }

        let res = result.expect("perimeter sweep should complete");
        assert!(!calib.is_perimeter_sweep_active());
        assert_eq!(calib.state, CalibState::Done);
        assert_eq!(res.homing_mode, HomingMode::AbsoluteOnce);
        assert!((res.boundary.center[0] - center_true[0]).abs() < 0.15);
        assert!((res.boundary.center[1] - center_true[1]).abs() < 0.15);
        let dm = res.diff_matrix.expect("empirical diff_matrix should be populated");
        // Verify positive determinant & signs match true plant
        let det = dm[0][0] * dm[1][1] - dm[0][1] * dm[1][0];
        assert!(det > 0.05, "expected positive det, got {}", det);
        assert!(dm[0][0] > 0.0 && dm[0][1] < 0.0);
        assert!(dm[1][0] > 0.0 && dm[1][1] > 0.0);
        for &r in &res.boundary.r_max {
            assert!(r > 0.2, "every sector should have a positive radius, got {}", r);
        }
    }

    #[test]
    fn calib2d_config_resolve_probe_limit_current_and_voltage_fallback() {
        let mut cfg = Calib2DConfig::default();
        assert!((cfg.resolve_probe_limit(true, 1.0, 5.0) - 0.35).abs() < 1e-6);
        assert!((cfg.probe_limit - 0.35).abs() < 1e-6);
        assert!((cfg.resolve_probe_limit(true, 0.25, 5.0) - 0.25).abs() < 1e-6);

        // Voltage fallback: (5.0 * 0.8).min(4.2) = 4.0 V, (6.0 * 0.8).min(4.2) = 4.2 V
        assert!((cfg.resolve_probe_limit(false, 1.0, 5.0) - 4.0).abs() < 1e-6);
        assert!((cfg.resolve_probe_limit(false, 1.0, 6.0) - 4.2).abs() < 1e-6);
        assert!((cfg.probe_limit - 4.2).abs() < 1e-6);
    }

    #[test]
    fn perimeter_sweep_runs_closed_loop_dc_current_within_probe_limit() {
        use crate::math::PhaseCurrent;
        use crate::motor::dc::{DCMotor, DummySensor};
        use crate::motor::enums::{MotionControlType, TorqueControlType};
        use crate::traits::current_sense::{CurrentSense, CurrentSenseBase};
        use crate::traits::driver::{DCDriver, DCDriverParams};

        struct Driver2D {
            params: DCDriverParams,
            voltage: f32,
        }
        impl Driver2D {
            fn new() -> Self {
                Self {
                    params: DCDriverParams::default(),
                    voltage: 0.0,
                }
            }
        }
        impl DCDriver for Driver2D {
            fn init(&mut self) -> Result<(), ()> {
                self.params.initialized = true;
                Ok(())
            }
            fn enable(&mut self) {}
            fn disable(&mut self) {}
            fn set_pwm(&mut self, u: f32) {
                self.voltage = u;
            }
            fn params(&self) -> &DCDriverParams {
                &self.params
            }
            fn params_mut(&mut self) -> &mut DCDriverParams {
                &mut self.params
            }
        }

        struct CurrentSense2D {
            base: CurrentSenseBase,
            measured_a: f32,
        }
        impl CurrentSense2D {
            fn new() -> Self {
                Self {
                    base: CurrentSenseBase::default(),
                    measured_a: 0.0,
                }
            }
        }
        impl CurrentSense for CurrentSense2D {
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

        let clock = StepClock::new();
        let mut m1 = DCMotor::new(&clock);
        let mut m2 = DCMotor::new(&clock);
        m1.link_driver(Driver2D::new());
        m2.link_driver(Driver2D::new());
        m1.link_sensor(DummySensor::new());
        m2.link_sensor(DummySensor::new());
        m1.link_current_sense(CurrentSense2D::new());
        m2.link_current_sense(CurrentSense2D::new());

        let mut cfg = Calib2DConfig::default();
        cfg.sweep_velocity = 2.5;
        cfg.stall_confirm_samples = 4;
        cfg.margin = 0.02;
        let probe_i = cfg.resolve_probe_limit(true, 1.0, 5.0);
        assert!((probe_i - 0.35).abs() < 1e-6);

        for m in [&mut m1, &mut m2] {
            m.controller = MotionControlType::torque;
            m.torque_controller = TorqueControlType::dc_current;
            m.current_limit = probe_i;
            m.voltage_limit = 4.2;
            m.LPF_current_q.set_tf(0.0);
            m.PID_current_q.set_p(3.0);
            m.PID_current_q.set_i(0.0);
            m.enable();
        }

        let mut calib = Autonomous2DCalibrator::<16>::new(cfg);
        calib.start_perimeter_sweep([0.0, 0.0], clock.now_us()).unwrap();

        let mut cur_j = [0.0f32, 0.0f32];
        let mut result = None;
        for _ in 0..2000 {
            let v1 = m1.driver().map(|d| d.voltage).unwrap_or(0.0);
            let v2 = m2.driver().map(|d| d.voltage).unwrap_or(0.0);
            if let Some(cs1) = m1.current_sense_mut() {
                cs1.measured_a = v1 / 4.0;
            }
            if let Some(cs2) = m2.current_sense_mut() {
                cs2.measured_a = v2 / 4.0;
            }
            let target_j = [
                (0.25 * (v1 + v2)).clamp(-0.5, 0.5),
                (0.25 * (v1 - v2)).clamp(-0.5, 0.5),
            ];
            cur_j[0] += 0.4 * (target_j[0] - cur_j[0]);
            cur_j[1] += 0.4 * (target_j[1] - cur_j[1]);

            if let Some(res) = calib
                .step_perimeter_sweep(&mut m1, &mut m2, cur_j, &clock, true)
                .unwrap()
            {
                result = Some(res);
                break;
            }
            assert!(m1.current_sp.abs() <= probe_i + 1e-5);
            assert!(m2.current_sp.abs() <= probe_i + 1e-5);
        }

        let res = result.expect("dc_current perimeter sweep should complete");
        assert_eq!(calib.state, CalibState::Done);
        for &r in &res.boundary.r_max {
            assert!(r > 0.1, "expected positive radius, got {}", r);
        }
    }
}
