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
    /// Resting joint-angle RMS noise $\sigma_\theta$ (rad), used to derive the
    /// tap velocity threshold: `max(stall_vel_threshold, 4*sigma/0.032)` with
    /// the 32 ms decimation window (`reports/edge_walk_2dof_calibration_design.md`
    /// §5.1). Bench-measured placeholder for TMAG5273-class sensors.
    pub angle_noise_sigma: f32,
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
            angle_noise_sigma: 0.0005,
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
    /// `true` when the measured Jacobian passed the persistence gate only in
    /// the degraded conditioning band ($0.03 \le \rho(T) < 0.08$); the result
    /// still finalized and persisted, but is flagged for host visibility.
    pub degraded: bool,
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
/// falling back to the first point if the polygon area is degenerate.
#[inline(never)]
pub fn polygon_centroid(pts: &[[f32; 2]]) -> [f32; 2] {
    if pts.is_empty() {
        return [0.0, 0.0];
    }
    let mut area2 = 0.0f32;
    let mut cx6 = 0.0f32;
    let mut cy6 = 0.0f32;
    let n = pts.len();
    for i in 0..n {
        let p0 = pts[i];
        let p1 = pts[(i + 1) % n];
        let cross = p0[0] * p1[1] - p1[0] * p0[1];
        area2 += cross;
        cx6 += (p0[0] + p1[0]) * cross;
        cy6 += (p0[1] + p1[1]) * cross;
    }
    if libm::fabsf(area2) > 1e-6 {
        let inv = 1.0 / (3.0 * area2);
        [cx6 * inv, cy6 * inv]
    } else {
        pts[0]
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

/// Fill any unvisited sectors by linear circular interpolation between the
/// nearest populated clockwise and counter-clockwise neighbors.
#[inline(never)]
pub fn fill_unvisited_linear<const K: usize>(r_max: &mut [f32; K], visited: &[bool; K]) {
    if K == 0 {
        return;
    }
    let orig = *r_max;
    for k in 0..K {
        if visited[k] {
            continue;
        }
        let mut left: Option<(usize, f32)> = None;
        let mut right: Option<(usize, f32)> = None;
        for d in 1..K {
            let li = (k + K - d) % K;
            if left.is_none() && visited[li] {
                left = Some((d, orig[li]));
            }
            let ri = (k + d) % K;
            if right.is_none() && visited[ri] {
                right = Some((d, orig[ri]));
            }
            if left.is_some() && right.is_some() {
                break;
            }
        }
        r_max[k] = match (left, right) {
            (Some((ld, a)), Some((rd, b))) => {
                (a * (rd as f32) + b * (ld as f32)) / ((ld + rd) as f32)
            }
            (Some((_, a)), None) | (None, Some((_, a))) => a,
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

/// Conditioning ratio $\rho(T) = |\det T| / \|T\|_F^2$ for a $2 \times 2$
/// matrix (scale-free, no sqrt): 0.5 isotropic, $\approx0.123$ at 8:1 gain
/// asymmetry, $\to 0$ singular. Persistence gate: $\rho \ge 0.03$ required,
/// degraded band $0.03 \le \rho < 0.08$ (design report §6.2).
#[inline(never)]
fn conditioning_rho(t: &[[f32; 2]; 2]) -> f32 {
    let det = t[0][0] * t[1][1] - t[0][1] * t[1][0];
    let denom = t[0][0] * t[0][0] + t[0][1] * t[0][1] + t[1][0] * t[1][0] + t[1][1] * t[1][1];
    if denom <= 1e-12 {
        0.0
    } else {
        libm::fabsf(det) / denom
    }
}

/// Whether `p` lies strictly inside the closed polygon `pts` (ray-cast
/// point-in-polygon). Used to validate a recentre candidate before adopting
/// it as the star-probe centre; the chord seed is the fallback.
#[inline(never)]
fn centroid_is_interior(pts: &[[f32; 2]], p: [f32; 2]) -> bool {
    let n = pts.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x_int = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if p[0] < x_int {
                inside = !inside;
            }
        }
    }
    inside
}

/// Polar sector index of point `p` around `center` in a `K`-sector LUT.
#[inline(never)]
fn azimuth_sector<const K: usize>(center: [f32; 2], p: [f32; 2]) -> usize {
    if K == 0 {
        return 0;
    }
    let mut phi = libm::atan2f(p[1] - center[1], p[0] - center[0]);
    if phi < 0.0 {
        phi += _2PI;
    }
    ((phi / (_2PI / (K as f32))) as usize) % K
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

/// Number of boundary tap points retained during the perimeter sweep
/// (star-probe taps fed to `polygon_centroid` for recentring).
pub const PERIM_SAMPLES: usize = 32;

/// Tap-history ring depth: 32 samples spanning the ~32 ms decimation window
/// at the 1 kHz runner tick (design report §5.1).
const TAP_WINDOW: usize = 32;
/// Decimation window target (us): velocity is the pose difference against
/// the ring sample nearest 32 ms ago, divided by its actual age.
const TAP_TAU_US: u32 = 32_000;
/// Per-drive-step tap blanking window (us): ignores inrush/breakaway
/// transients at each leg start (design report §5.2).
const TAP_BLANK_US: u32 = 150_000;
/// Current-conjunct fraction of the active limit vector norm (§5.2).
const TAP_FRAC: f32 = 0.75;
/// Break-free excursion threshold squared (0.04 rad)^2: joint excursion
/// proving sustained motion during SeekEdge, sqrt-free comparison.
const EPS_MOVE_SQ: f32 = 0.0016;
/// Per-leg chord drive timeout (us).
const CHORD_LEG_TIMEOUT_US: u32 = 2_500_000;
/// SeekEdge full-revolution guard timeout (us).
const SEEK_TIMEOUT_US: u32 = 10_000_000;
/// Jacobian conditioning persistence floor $\rho_{\min}$ (§6.2).
const RHO_MIN: f32 = 0.03;
/// Upper edge of the degraded conditioning band $\rho < 0.08$ (§6.2).
const RHO_DEGRADED_MAX: f32 = 0.08;

/// Active phase of the break-free-chord perimeter-sweep state machine:
/// `SeekEdge` (rotating break-free search) -> `ChordDrive` x2 (wall-to-wall
/// centre seed) -> `Nudge` (balanced bidirectional differential pairs) ->
/// `StarPullIn`/`StarProbe` (radial taps, one recentre iteration).
/// Working state for each phase lives in dedicated calibrator fields so the
/// enum payloads stay small.
#[derive(Clone, Copy, Debug, PartialEq)]
enum PerimeterPhase {
    Idle,
    SeekEdge,
    ChordDrive,
    Nudge,
    StarPullIn { sector: u8, start_us: u32 },
    StarProbe { sector: u8 },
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
    #[cfg(feature = "freedrive")]
    freedrive_center: [f32; 2],
    #[cfg(feature = "freedrive")]
    freedrive_r_max: [f32; K],
    #[cfg(feature = "freedrive")]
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
    perim_pt_count: usize,
    perim_visited: [bool; K],
    star_targets: [bool; K],
    star_pass_visited: [bool; K],
    star_pass: u8,
    star_drive: [f32; 2],
    perim_inv: Option<[[f32; 2]; 2]>,
    perim_diff_matrix: [[f32; 2]; 2],
    perim_degraded: bool,
    // Tap detection (decimated velocity + vector-norm current, §5).
    tap_hist: [[f32; 2]; TAP_WINDOW],
    tap_hist_us: [u32; TAP_WINDOW],
    tap_hist_head: usize,
    tap_hist_count: usize,
    tap_step_start_us: u32,
    tap_confirm: usize,
    tap_v_low: f32,
    // SeekEdge + break-free.
    seek_theta: f32,
    seek_last_us: u32,
    seek_start_us: u32,
    seek_j0: [f32; 2],
    seek_max_exc2: f32,
    seek_primed: bool,
    // ChordDrive x2.
    chord_idx: u8,
    chord_leg: u8,
    chord_dir: [f32; 2],
    chord_leg_start_us: u32,
    chord_e_far: [f32; 2],
    chord_e_near: [f32; 2],
    chord_u: [[f32; 2]; 2],
    chord_dj: [[f32; 2]; 2],
    // Balanced differential nudges.
    nudge_t_us: u32,
    nudge_retried: bool,
    nudge_dir: u8,
    nudge_seg: u8,
    nudge_seg_start_us: u32,
    nudge_j0: [f32; 2],
    nudge_j1: [f32; 2],
    nudge_dj_minus: [f32; 2],
    nudge_pair: [[f32; 2]; 2],
    nudge_single: [[f32; 2]; 2],
    nudge_pair_valid: [bool; 2],
    nudge_single_valid: [bool; 2],
    nudge_clipped: bool,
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
            #[cfg(feature = "freedrive")]
            freedrive_center: [0.0, 0.0],
            #[cfg(feature = "freedrive")]
            freedrive_r_max: [0.0; K],
            #[cfg(feature = "freedrive")]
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
            perim_pt_count: 0,
            perim_visited: [false; K],
            star_targets: [false; K],
            star_pass_visited: [false; K],
            star_pass: 0,
            star_drive: [0.0, 0.0],
            perim_inv: None,
            perim_diff_matrix: [[0.0, 0.0], [0.0, 0.0]],
            perim_degraded: false,
            tap_hist: [[0.0, 0.0]; TAP_WINDOW],
            tap_hist_us: [0; TAP_WINDOW],
            tap_hist_head: 0,
            tap_hist_count: 0,
            tap_step_start_us: 0,
            tap_confirm: 0,
            tap_v_low: 0.05,
            seek_theta: 0.0,
            seek_last_us: 0,
            seek_start_us: 0,
            seek_j0: [0.0, 0.0],
            seek_max_exc2: 0.0,
            seek_primed: false,
            chord_idx: 0,
            chord_leg: 0,
            chord_dir: [1.0, 0.0],
            chord_leg_start_us: 0,
            chord_e_far: [0.0, 0.0],
            chord_e_near: [0.0, 0.0],
            chord_u: [[0.0, 0.0]; 2],
            chord_dj: [[0.0, 0.0]; 2],
            nudge_t_us: 100_000,
            nudge_retried: false,
            nudge_dir: 0,
            nudge_seg: 0,
            nudge_seg_start_us: 0,
            nudge_j0: [0.0, 0.0],
            nudge_j1: [0.0, 0.0],
            nudge_dj_minus: [0.0, 0.0],
            nudge_pair: [[0.0, 0.0]; 2],
            nudge_single: [[0.0, 0.0]; 2],
            nudge_pair_valid: [false; 2],
            nudge_single_valid: [false; 2],
            nudge_clipped: false,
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
                #[cfg(feature = "freedrive")]
                {
                    self.freedrive_active = false;
                }
                self.star_phase = StarPhase::Idle;
                self.perim_phase = PerimeterPhase::Idle;
                self.state = CalibState::Idle;
                self.progress = 0;
                Ok(self.state)
            }
            CalibCommand::Reset => {
                self.aborted = false;
                #[cfg(feature = "freedrive")]
                {
                    self.freedrive_active = false;
                }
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
            degraded: false,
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
        #[cfg(feature = "freedrive")]
        {
            self.freedrive_active
        }
        #[cfg(not(feature = "freedrive"))]
        {
            false
        }
    }

    /// Number of polar sectors populated so far during Freedrive tracing (`0..=K`).
    #[cfg(feature = "freedrive")]
    #[inline]
    pub fn freedrive_populated_count(&self) -> u8 {
        self.freedrive_r_max.iter().filter(|&&r| r > 0.0).count() as u8
    }

    /// Current polar workspace center `[alpha, beta]` (rad) during a perimeter sweep.
    #[inline]
    pub fn sweep_center(&self) -> [f32; 2] {
        self.star_center
    }

    /// Live per-sector boundary radii `[f32; K]` (rad) collected so far during a perimeter sweep.
    #[inline]
    pub fn sweep_r_max(&self) -> &[f32; K] {
        &self.star_r_max
    }

    /// Number of polar sectors populated so far during a perimeter sweep (`0..=K`).
    #[inline]
    pub fn sweep_populated_count(&self) -> u8 {
        self.perim_visited.iter().filter(|&&v| v).count() as u8
    }

    /// Current polar workspace center `[alpha, beta]` (rad) during Freedrive tracing.
    #[cfg(feature = "freedrive")]
    #[inline]
    pub fn freedrive_center(&self) -> [f32; 2] {
        self.freedrive_center
    }

    /// Live per-sector boundary radii `[f32; K]` (rad) collected so far during Freedrive tracing.
    #[cfg(feature = "freedrive")]
    #[inline]
    pub fn freedrive_r_max(&self) -> &[f32; K] {
        &self.freedrive_r_max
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
        #[cfg(feature = "freedrive")]
        {
            self.freedrive_active = false;
        }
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
                            degraded: false,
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

    /// Initialize the break-free-chord 2-DOF calibration (wire cmd 9):
    /// rotating `SeekEdge` break-free search, two wall-to-wall chords seeding
    /// an interior centre, always-on bidirectional differential centre nudges
    /// under the $\rho$ conditioning gate, then star radial probes with one
    /// recentre iteration. Works from any start pose (centre, interior,
    /// boundary, corner); a seized joint aborts without producing a result.
    /// Progress map: Seek 0-10, Chords 10-30, Nudges 30-45, Star 45-85,
    /// Recentre 85-100 (see `step_perimeter_sweep`).
    pub fn start_perimeter_sweep(
        &mut self,
        init_m: [f32; 2],
        now_us: u32,
    ) -> Result<(), CalibrationError> {
        if K < 4 {
            return Err(CalibrationError::InvalidLimits);
        }
        self.aborted = false;
        #[cfg(feature = "freedrive")]
        {
            self.freedrive_active = false;
        }
        self.star_phase = StarPhase::Idle;
        self.state = CalibState::Running;
        self.progress = 0;
        self.current_ray = 0;
        self.star_m_min = init_m;
        self.star_m_max = init_m;
        self.star_r_max = [0.0; K];
        // Tap-point contents are governed by perim_pt_count (reset by
        // begin_star_pass); chord/nudge working poses are written before
        // they are read, so only phase-selection state resets here.
        self.perim_pt_count = 0;
        self.perim_visited = [false; K];
        self.star_pass = 0;
        self.perim_inv = None;
        self.perim_degraded = false;
        self.tap_hist_head = 0;
        self.tap_hist_count = 0;
        self.tap_confirm = 0;
        self.tap_v_low = self
            .config
            .stall_vel_threshold
            .max(4.0 * self.config.angle_noise_sigma / (TAP_TAU_US as f32 * 1e-6));
        self.tap_step_start_us = now_us;
        self.seek_theta = 0.0;
        self.seek_last_us = now_us;
        self.seek_start_us = now_us;
        self.seek_max_exc2 = 0.0;
        self.seek_primed = false;
        self.nudge_t_us = 100_000;
        self.nudge_retried = false;
        self.nudge_pair_valid = [false; 2];
        self.nudge_single_valid = [false; 2];
        self.nudge_clipped = false;
        self.perim_phase = PerimeterPhase::SeekEdge;
        Ok(())
    }

    /// Command both motors with drive vector `u` and run one FOC tick each.
    #[inline]
    fn drive_pair<M1, M2, C>(m1: &mut M1, m2: &mut M2, u: [f32; 2], clock: &C)
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
        C: Clock,
    {
        m1.move_motor(u[0], clock);
        m2.move_motor(u[1], clock);
        m1.loop_foc(clock);
        m2.loop_foc(clock);
    }

    /// Record one joint pose in the 32-sample tap-history ring (once per step tick).
    #[inline(never)]
    fn push_tap_hist(&mut self, cur_j: [f32; 2], now_us: u32) {
        let idx = self.tap_hist_head;
        self.tap_hist[idx] = cur_j;
        self.tap_hist_us[idx] = now_us;
        self.tap_hist_head = (idx + 1) % TAP_WINDOW;
        if self.tap_hist_count < TAP_WINDOW {
            self.tap_hist_count += 1;
        }
    }

    /// Restart the per-drive-step tap blanking window and confirm counter.
    #[inline(never)]
    fn begin_drive_step(&mut self, now_us: u32) {
        self.tap_step_start_us = now_us;
        self.tap_confirm = 0;
    }

    /// Edge-tap evaluation (design report §5): decimated joint velocity
    /// (pose difference against the ring sample nearest 32 ms ago — the
    /// 32-tick difference at a 1 kHz tick, tick-rate robust in host tests)
    /// AND, when current sense is active, the per-axis-normalised
    /// vector-norm current conjunct
    /// $\sum (I_k/I_{lim,k})^2 > \text{tap\_frac}^2 \sum (u_k/u_{max,k})^2$.
    /// Blanks 50 ms per drive step; confirm counts cap at 50 ticks
    /// current-assisted / 120 angle-only (config `stall_confirm_samples`
    /// acts as an upper-bound override, e.g. smaller in host tests).
    /// `current_limits` all-zero selects angle-only mode.
    #[inline(never)]
    fn tap_fired(
        &mut self,
        cur_j: [f32; 2],
        currents: [f32; 2],
        drive: [f32; 2],
        current_limits: [f32; 2],
        now_us: u32,
    ) -> bool {
        if now_us.wrapping_sub(self.tap_step_start_us) < TAP_BLANK_US || self.tap_hist_count < 4 {
            self.tap_confirm = 0;
            return false;
        }
        // Decimated difference against the oldest ring sample (32 ticks ago
        // at a 1 kHz tick), divided by its actual age.
        let idx = if self.tap_hist_count >= TAP_WINDOW {
            self.tap_hist_head
        } else {
            0
        };
        let age_s = now_us.wrapping_sub(self.tap_hist_us[idx]) as f32 * 1e-6;
        if age_s < 0.008 {
            self.tap_confirm = 0;
            return false;
        }
        let old = self.tap_hist[idx];
        let dx = cur_j[0] - old[0];
        let dy = cur_j[1] - old[1];
        let vel = libm::sqrtf(dx * dx + dy * dy) / age_s;
        let assisted = current_limits[0] > 1e-6 && current_limits[1] > 1e-6;
        let conjunct = if assisted {
            let umax = self.config.probe_limit.max(1e-6);
            let i0 = currents[0] / current_limits[0];
            let i1 = currents[1] / current_limits[1];
            let u0 = drive[0] / umax;
            let u1 = drive[1] / umax;
            i0 * i0 + i1 * i1 > TAP_FRAC * TAP_FRAC * (u0 * u0 + u1 * u1)
        } else {
            true
        };
        if vel < self.tap_v_low && conjunct {
            self.tap_confirm += 1;
        } else {
            self.tap_confirm = 0;
        }
        let cap = if assisted { 50 } else { 120 };
        let required = self.config.stall_confirm_samples.min(cap).max(1);
        self.tap_confirm >= required
    }

    /// Abort the perimeter sweep with no result (runner retains the previous
    /// calibration; nothing is persisted on this path).
    fn abort_perimeter(&mut self, err: CalibrationError) -> CalibrationError {
        self.perim_phase = PerimeterPhase::Idle;
        self.state = CalibState::Idle;
        err
    }

    /// Next star-probe target sector strictly after `after` in this pass.
    fn next_star_target(&self, after: Option<usize>) -> Option<usize> {
        let start = after.map(|s| s + 1).unwrap_or(0);
        (start..K).find(|&k| self.star_targets[k])
    }

    /// Arithmetic mean of the retained tap points (recentre candidate;
    /// for full-azimuth tap sets this tracks the polygon centroid to
    /// within chord sagitta, at a fraction of the code size).
    #[inline(never)]
    fn tap_points_mean(&self) -> [f32; 2] {
        let n = self.perim_pt_count;
        if n == 0 {
            return self.star_center;
        }
        let mut x0 = self.perim_pts[0][0];
        let mut x1 = x0;
        let mut y0 = self.perim_pts[0][1];
        let mut y1 = y0;
        for pt in &self.perim_pts[1..n] {
            x0 = x0.min(pt[0]);
            x1 = x1.max(pt[0]);
            y0 = y0.min(pt[1]);
            y1 = y1.max(pt[1]);
        }
        [0.5 * (x0 + x1), 0.5 * (y0 + y1)]
    }

    /// Begin a star pass (pass 0 seed / pass 1 recentre-refine): clears the
    /// per-pass tap points and measured-bin visited flags. `star_targets`
    /// must be set by the caller first. Returns `false` if no target remains.
    /// Compute the outward drive vector for `sector` via `T_nudge^-1`
    /// azimuth (max-component normalised to `probe_limit`), store it in
    /// `star_drive`, and enter the timed-retreat pull-in phase. The retreat
    /// drives `-star_drive` for 350 ms (open-loop return toward the centre
    /// region from the previous tap), then `StarProbe` drives `star_drive`
    /// outward; radii are measured from `star_center` at the tap and binned
    /// by measured azimuth, so exact retreat depth is not critical.
    #[inline(never)]
    fn enter_star_pullin(&mut self, sector: u8, now_us: u32) {
        let lim = self.config.probe_limit;
        let phi = _2PI * (sector as f32) / (K as f32);
        let ux = crate::math::trig_lut::cos_lut(phi);
        let uy = crate::math::trig_lut::sin_lut(phi);
        self.star_drive = if let Some(inv) = self.perim_inv {
            let rx = inv[0][0] * ux + inv[0][1] * uy;
            let ry = inv[1][0] * ux + inv[1][1] * uy;
            let max_r = libm::fabsf(rx).max(libm::fabsf(ry));
            if max_r > 1e-6 {
                let scale = lim / max_r;
                [rx * scale, ry * scale]
            } else {
                [lim * ux, lim * uy]
            }
        } else {
            [lim * ux, lim * uy]
        };
        self.perim_phase = PerimeterPhase::StarPullIn {
            sector,
            start_us: now_us,
        };
    }

    fn begin_star_pass(&mut self, pass: u8, now_us: u32) -> bool {
        self.star_pass = pass;
        self.star_pass_visited = [false; K];
        self.perim_pt_count = 0;
        match self.next_star_target(None) {
            Some(sec) => {
                self.enter_star_pullin(sec as u8, now_us);
                true
            }
            None => false,
        }
    }

    /// Enter `ChordDrive` for chord `idx` (0 = `theta_freeze`, 1 = +90 deg).
    #[inline(never)]
    fn start_chord(&mut self, idx: u8, dir: [f32; 2], now_us: u32) {
        self.chord_idx = idx;
        self.chord_leg = 0;
        self.chord_dir = dir;
        self.chord_leg_start_us = now_us;
        self.perim_phase = PerimeterPhase::ChordDrive;
        self.begin_drive_step(now_us);
        self.progress = 10 + idx * 10;
    }

    /// Advance the chord leg, restarting its timeout and tap blanking.
    #[inline(never)]
    fn chord_goto_leg(&mut self, leg: u8, now_us: u32) {
        self.chord_leg = leg;
        self.chord_leg_start_us = now_us;
        self.begin_drive_step(now_us);
    }

    /// Advance the nudge segment, restarting its timer and tap blanking.
    #[inline(never)]
    fn nudge_goto(&mut self, seg: u8, now_us: u32) {
        self.nudge_seg = seg;
        self.nudge_seg_start_us = now_us;
        self.begin_drive_step(now_us);
    }

    /// (Re)enter the balanced nudge waveform at direction 0, segment 0.
    fn reset_nudge_attempt(&mut self, now_us: u32) {
        self.nudge_dir = 0;
        self.nudge_seg = 0;
        self.nudge_seg_start_us = now_us;
        self.nudge_pair_valid = [false; 2];
        self.nudge_single_valid = [false; 2];
        self.nudge_clipped = false;
        self.perim_phase = PerimeterPhase::Nudge;
        self.begin_drive_step(now_us);
    }

    /// Evaluate a completed nudge attempt: pair differences (single-ended
    /// fallback per clipped direction), locked-denominator recovery of T,
    /// and the rho + chord-handedness persistence gate. On success enters
    /// the star pass; on clip/gate failure schedules the single 0.5x retry
    /// or aborts without a result.
    #[inline(never)]
    fn finish_nudge_attempt(
        &mut self,
        now_us: u32,
        lim: f32,
    ) -> Result<(), CalibrationError> {
        let d = 0.8 * lim;
        // Attempt complete: pair differences, with single-ended fallback
        // per clipped direction (literal indices: no bounds-check code).
        let mut ok0 = true;
        let eff0 = if self.nudge_pair_valid[0] {
            self.nudge_pair[0]
        } else if self.nudge_single_valid[0] {
            [2.0 * self.nudge_single[0][0], 2.0 * self.nudge_single[0][1]]
        } else {
            ok0 = false;
            [0.0, 0.0]
        };
        let mut ok1 = true;
        let eff1 = if self.nudge_pair_valid[1] {
            self.nudge_pair[1]
        } else if self.nudge_single_valid[1] {
            [2.0 * self.nudge_single[1][0], 2.0 * self.nudge_single[1][1]]
        } else {
            ok1 = false;
            [0.0, 0.0]
        };
        if (self.nudge_clipped || !ok0 || !ok1) && !self.nudge_retried {
            self.nudge_retried = true;
            self.nudge_t_us /= 2;
            self.reset_nudge_attempt(now_us);
            return Ok(());
        }
        if !ok0 || !ok1 {
            return Err(self.abort_perimeter(CalibrationError::InvalidState));
        }
        // Locked convention: denom 4*t*d == 2*(2*t*d),
        // i.e. 0.2*u_nudge per single leg at t=100 ms.
        let t_s = self.nudge_t_us as f32 * 1e-6;
        let inv_denom = 1.0 / (4.0 * t_s * d);
        let cand = [
            [
                (eff0[0] + eff1[0]) * inv_denom,
                (eff0[0] - eff1[0]) * inv_denom,
            ],
            [
                (eff0[1] + eff1[1]) * inv_denom,
                (eff0[1] - eff1[1]) * inv_denom,
            ],
        ];
        let rho = conditioning_rho(&cand);
        let u0 = self.chord_u[0];
        let tu00 = cand[0][0] * u0[0] + cand[0][1] * u0[1];
        let tu01 = cand[1][0] * u0[0] + cand[1][1] * u0[1];
        let u1v = self.chord_u[1];
        let tu10 = cand[0][0] * u1v[0] + cand[0][1] * u1v[1];
        let tu11 = cand[1][0] * u1v[0] + cand[1][1] * u1v[1];
        let sign_ok = tu00 * self.chord_dj[0][0] + tu01 * self.chord_dj[0][1] > 0.0
            && tu10 * self.chord_dj[1][0] + tu11 * self.chord_dj[1][1] > 0.0;
        match invert_2x2(cand) {
            Some(inv) if rho >= RHO_MIN && sign_ok => {
                self.perim_diff_matrix = cand;
                self.perim_inv = Some(inv);
                self.perim_degraded = rho < RHO_DEGRADED_MAX;
                self.star_targets = [true; K];
                if self.begin_star_pass(0, now_us) {
                    return Ok(());
                }
                return Err(self.abort_perimeter(
                    CalibrationError::InvalidState,
                ));
            }
            _ => {
                if !self.nudge_retried {
                    self.nudge_retried = true;
                    self.nudge_t_us /= 2;
                    self.reset_nudge_attempt(now_us);
                    return Ok(());
                }
                return Err(self.abort_perimeter(
                    CalibrationError::InvalidState,
                ));
            }
        }
    }

    /// Enter the nudge waveform at full 100 ms leg duration (first attempt).
    #[inline(never)]
    fn start_nudges(&mut self, now_us: u32) {
        self.nudge_t_us = 100_000;
        self.nudge_retried = false;
        self.progress = 30;
        self.reset_nudge_attempt(now_us);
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

        fill_unvisited_linear(&mut self.star_r_max, &self.perim_visited);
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
            degraded: self.perim_degraded,
        }
    }

    /// Advance the break-free-chord calibration by one tick.
    ///
    /// `m1` and `m2` must accept direct voltage/drive commands (`probe_limit`
    /// scale). `cur_j` is the current unwrapped 2-DOF joint pose
    /// `[alpha, beta]` (rad). `currents` is the measured motor-current pair
    /// `[I1, I2]` (A) and `current_limits` the per-motor active current
    /// limits used to normalise the tap current conjunct; pass `[0.0, 0.0]`
    /// limits for angle-only tap detection. `has_sensor_2d` only selects the
    /// finalize homing mode — the centre nudges always run, including with a
    /// 2D sensor, because they are the Jacobian persistence gate.
    ///
    /// Phase sequence (progress %): `SeekEdge` break-free search (0-10) ->
    /// two wall-to-wall `ChordDrive`s seeding the centre (10-30) ->
    /// balanced differential `Nudge`s under the $\rho$ conditioning and
    /// chord-handedness gates (30-45) -> `StarPullIn`/`StarProbe` radial
    /// taps binned by measured azimuth (45-85) -> one recentre refine pass
    /// (85-100). Seized joints and ill-conditioned Jacobians abort with
    /// `Err` and no result, leaving any previously persisted calibration
    /// untouched in the runner.
    #[inline(never)]
    pub fn step_perimeter_sweep<M1, M2, C>(
        &mut self,
        m1: &mut M1,
        m2: &mut M2,
        cur_j: [f32; 2],
        currents: [f32; 2],
        current_limits: [f32; 2],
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
        self.push_tap_hist(cur_j, now);
        let lim = self.config.probe_limit;

        match self.perim_phase {
            PerimeterPhase::Idle => Ok(None),
            PerimeterPhase::SeekEdge => {
                if !self.seek_primed {
                    self.seek_j0 = cur_j;
                    self.seek_primed = true;
                    self.seek_last_us = now;
                    self.begin_drive_step(now);
                }
                let dt = now.wrapping_sub(self.seek_last_us) as f32 * 1e-6;
                self.seek_last_us = now;
                let rate = self.config.sweep_velocity.max(0.2);
                self.seek_theta += rate * dt;
                // Offset by 45 deg so SeekEdge/ChordDrive start along a balanced
                // diagonal where both coupled motors share drive above stiction.
                let seek_ang = self.seek_theta + core::f32::consts::FRAC_PI_4;
                let ct = crate::math::trig_lut::cos_lut(seek_ang);
                let st = crate::math::trig_lut::sin_lut(seek_ang);
                let drive = [lim * ct, lim * st];
                Self::drive_pair(m1, m2, drive, clock);

                let edx = cur_j[0] - self.seek_j0[0];
                let edy = cur_j[1] - self.seek_j0[1];
                let exc2 = edx * edx + edy * edy;
                if exc2 > self.seek_max_exc2 {
                    self.seek_max_exc2 = exc2;
                }
                if exc2 >= EPS_MOVE_SQ {
                    // First sustained motion: freeze this drive direction.
                    // Taps before this point are blocked-cone samples only:
                    // excursion gating (not tap state) drives the search.
                    self.start_chord(0, [ct, st], now);
                    return Ok(None);
                }
                if self.seek_theta >= _2PI {
                    if self.seek_max_exc2 < EPS_MOVE_SQ {
                        // Full revolution without break-free: seized joint.
                        return Err(self.abort_perimeter(CalibrationError::InvalidState));
                    }
                    self.start_chord(0, [ct, st], now);
                    return Ok(None);
                }
                if now.wrapping_sub(self.seek_start_us) >= SEEK_TIMEOUT_US {
                    return Err(self.abort_perimeter(CalibrationError::StallTimeout));
                }
                Ok(None)
            }

            PerimeterPhase::ChordDrive => {
                let idx = self.chord_idx as usize;
                let dir = self.chord_dir;
                let drive = if self.chord_leg == 1 {
                    [-lim * dir[0], -lim * dir[1]]
                } else {
                    [lim * dir[0], lim * dir[1]]
                };
                Self::drive_pair(m1, m2, drive, clock);
                self.progress =
                    10 + (((self.chord_idx as u16) * 3 + (self.chord_leg as u16)) * 3) as u8;
                let tapped = self.tap_fired(cur_j, currents, drive, current_limits, now);
                let elapsed = now.wrapping_sub(self.chord_leg_start_us);
                match self.chord_leg {
                    0 => {
                        if tapped {
                            self.chord_e_far = cur_j;
                            self.chord_goto_leg(1, now);
                        } else if elapsed >= CHORD_LEG_TIMEOUT_US {
                            return Err(self.abort_perimeter(CalibrationError::StallTimeout));
                        }
                    }
                    1 => {
                        if tapped {
                            self.chord_e_near = cur_j;
                            self.chord_u[idx] = [lim * dir[0], lim * dir[1]];
                            self.chord_dj[idx] = [
                                self.chord_e_far[0] - cur_j[0],
                                self.chord_e_far[1] - cur_j[1],
                            ];
                            self.chord_goto_leg(2, now);
                        } else if elapsed >= CHORD_LEG_TIMEOUT_US {
                            return Err(self.abort_perimeter(CalibrationError::StallTimeout));
                        }
                    }
                    _ => {
                        let ex = [
                            self.chord_e_far[0] - self.chord_e_near[0],
                            self.chord_e_far[1] - self.chord_e_near[1],
                        ];
                        let dx = [
                            cur_j[0] - self.chord_e_near[0],
                            cur_j[1] - self.chord_e_near[1],
                        ];
                        let proj = dx[0] * ex[0] + dx[1] * ex[1];
                        let half = 0.5 * (ex[0] * ex[0] + ex[1] * ex[1]);
                        if proj >= half || tapped || elapsed >= CHORD_LEG_TIMEOUT_US {
                            self.star_center = [
                                0.5 * (self.chord_e_far[0] + self.chord_e_near[0]),
                                0.5 * (self.chord_e_far[1] + self.chord_e_near[1]),
                            ];
                            if self.chord_idx == 0 {
                                self.start_chord(1, [-dir[1], dir[0]], now);
                            } else {
                                self.start_nudges(now);
                            }
                        }
                    }
                }
                Ok(None)
            }

            PerimeterPhase::Nudge => {
                let d = 0.8 * lim;
                let ua = if self.nudge_dir == 0 { [d, d] } else { [d, -d] };
                let seg = self.nudge_seg;
                let drive = if seg == 0 || seg == 2 {
                    ua
                } else {
                    [-ua[0], -ua[1]]
                };
                Self::drive_pair(m1, m2, drive, clock);
                self.progress = 30 + self.nudge_dir * 8 + seg * 2;
                let t = self.nudge_t_us;
                let dur = if seg == 1 || seg == 2 { t } else { t / 2 };
                let elapsed = now.wrapping_sub(self.nudge_seg_start_us);
                let di = self.nudge_dir as usize;
                let tapped = false;
                match seg {
                    0 => {
                        if elapsed >= dur {
                            self.nudge_j0 = cur_j;
                            self.nudge_goto(1, now);
                        }
                    }
                    1 => {
                        if tapped {
                            self.nudge_clipped = true;
                            self.nudge_goto(3, now);
                        } else if elapsed >= dur {
                            self.nudge_dj_minus = [
                                cur_j[0] - self.nudge_j0[0],
                                cur_j[1] - self.nudge_j0[1],
                            ];
                            self.nudge_single[di] = [
                                -self.nudge_dj_minus[0],
                                -self.nudge_dj_minus[1],
                            ];
                            self.nudge_single_valid[di] = true;
                            self.nudge_j1 = cur_j;
                            self.nudge_goto(2, now);
                        }
                    }
                    2 => {
                        if tapped {
                            self.nudge_clipped = true;
                            self.nudge_goto(3, now);
                        } else if elapsed >= dur {
                            let dj_plus = [
                                cur_j[0] - self.nudge_j1[0],
                                cur_j[1] - self.nudge_j1[1],
                            ];
                            self.nudge_pair[di] = [
                                dj_plus[0] - self.nudge_dj_minus[0],
                                dj_plus[1] - self.nudge_dj_minus[1],
                            ];
                            self.nudge_pair_valid[di] = true;
                            self.nudge_goto(3, now);
                        }
                    }
                    _ => {
                        if elapsed >= dur {
                            if self.nudge_dir == 0 {
                                self.nudge_dir = 1;
                                self.nudge_goto(0, now);
                            } else {
                                return match self.finish_nudge_attempt(now, lim) {
                                    Ok(()) => Ok(None),
                                    Err(e) => Err(e),
                                };
                            }
                        }
                    }
                }
                Ok(None)
            }

            PerimeterPhase::StarPullIn { sector, start_us } => {
                // Closed-loop pull-in toward `star_center` using `perim_inv`
                // so every radial probe starts near the center instead of
                // slamming into the previous sector's wall.
                let ex = self.star_center[0] - cur_j[0];
                let ey = self.star_center[1] - cur_j[1];
                if ex * ex + ey * ey <= 0.0144 || now.wrapping_sub(start_us) >= 1_500_000 {
                    self.ray_start_us = now;
                    self.ray_last_us = now;
                    self.ray_prev_j = cur_j;
                    self.begin_drive_step(now);
                    self.perim_phase = PerimeterPhase::StarProbe { sector };
                } else {
                    let pull = match self.perim_inv {
                        Some(inv) => {
                            let ux = inv[0][0] * ex + inv[0][1] * ey;
                            let uy = inv[1][0] * ex + inv[1][1] * ey;
                            let n = libm::sqrtf(ux * ux + uy * uy);
                            if n > 1e-6 {
                                let s = lim / n;
                                [ux * s, uy * s]
                            } else {
                                [-self.star_drive[0], -self.star_drive[1]]
                            }
                        }
                        None => [-self.star_drive[0], -self.star_drive[1]],
                    };
                    Self::drive_pair(m1, m2, pull, clock);
                }
                Ok(None)
            }

            PerimeterPhase::StarProbe { sector } => {
                let k = sector as usize;
                let drive = self.star_drive;
                Self::drive_pair(m1, m2, drive, clock);
                let tapped = self.tap_fired(cur_j, currents, drive, current_limits, now);
                let r_dx = cur_j[0] - self.star_center[0];
                let r_dy = cur_j[1] - self.star_center[1];
                let r_cur = libm::sqrtf(r_dx * r_dx + r_dy * r_dy);
                let timed_out = now.wrapping_sub(self.ray_start_us) >= 2_500_000;

                if tapped || timed_out {
                    self.progress = 45
                        + (((self.star_pass as u16) * (K as u16) + (sector as u16)) * 40
                            / (2 * (K as u16))) as u8;
                    if r_cur > self.config.margin.max(0.10) {
                        if self.perim_pt_count < PERIM_SAMPLES {
                            self.perim_pts[self.perim_pt_count] = cur_j;
                            self.perim_pt_count += 1;
                        }
                        // Bin by measured azimuth; keep the furthest verified
                        // stall radius in each sector so a premature stiction
                        // tap never overwrites a real wall hit.
                        let bin = azimuth_sector::<K>(self.star_center, cur_j);
                        self.star_r_max[bin] = if self.star_pass_visited[bin] {
                            self.star_r_max[bin].max(r_cur)
                        } else {
                            r_cur
                        };
                        self.star_pass_visited[bin] = true;
                        self.perim_visited[bin] = true;
                    }
                    if let Some(next_k) = self.next_star_target(Some(k)) {
                        self.enter_star_pullin(next_k as u8, now);
                    } else if self.star_pass == 0 {
                        // Recentre using the geometric bounding-box midpoint
                        // of this pass's taps (immune to uneven tap density
                        // around corners/stiction clusters).
                        let npts = self.perim_pt_count;
                        let centroid = self.tap_points_mean();
                        let valid = npts >= 3
                            && centroid_is_interior(&self.perim_pts[..npts], centroid);
                        let cdx = centroid[0] - self.star_center[0];
                        let cdy = centroid[1] - self.star_center[1];
                        let shift = libm::sqrtf(cdx * cdx + cdy * cdy);
                        let shifted = valid && shift > self.config.margin;
                        let any_unvisited = self.perim_visited.iter().any(|&v| !v);
                        if shifted || any_unvisited {
                            if shifted {
                                self.star_center = centroid;
                                self.star_targets = [true; K];
                            } else {
                                for kk in 0..K {
                                    self.star_targets[kk] = !self.perim_visited[kk];
                                }
                            }
                            if self.begin_star_pass(1, now) {
                                return Ok(None);
                            }
                        }
                        return Ok(Some(self.finalize_perimeter_sweep(
                            m1,
                            m2,
                            clock,
                            has_sensor_2d,
                        )));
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
    #[cfg(feature = "freedrive")]
    pub fn start_freedrive(&mut self, center: [f32; 2]) {
        self.freedrive_center = center;
        self.freedrive_r_max = [0.0; K];
        self.freedrive_active = true;
        self.state = CalibState::Running;
        self.progress = 0;
    }

    /// Record a manually backdriven joint sample `[alpha, beta]` into the polar sector table.
    #[cfg(feature = "freedrive")]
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
    #[cfg(feature = "freedrive")]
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
            degraded: false,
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

    #[cfg(feature = "freedrive")]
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
    fn fill_unvisited_linear_interpolates_between_neighbors() {
        let mut r = [0.0f32; 8];
        let mut v = [false; 8];
        r[0] = 0.4;
        v[0] = true;
        r[4] = 0.8;
        v[4] = true;
        fill_unvisited_linear(&mut r, &v);
        assert!((r[0] - 0.4).abs() < 1e-6);
        assert!((r[1] - 0.5).abs() < 1e-6);
        assert!((r[2] - 0.6).abs() < 1e-6);
        assert!((r[3] - 0.7).abs() < 1e-6);
        assert!((r[4] - 0.8).abs() < 1e-6);
        assert!((r[5] - 0.7).abs() < 1e-6);
        assert!((r[6] - 0.6).abs() < 1e-6);
        assert!((r[7] - 0.5).abs() < 1e-6);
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
        for _ in 0..20_000 {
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
                .step_perimeter_sweep(
                    &mut m1,
                    &mut m2,
                    cur_j,
                    [0.0, 0.0],
                    [0.0, 0.0],
                    &clock,
                    true,
                )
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
        assert!(!res.degraded, "healthy rotated plant must not be degraded");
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
        for _ in 0..20_000 {
            let v1 = m1.driver().map(|d| d.voltage).unwrap_or(0.0);
            let v2 = m2.driver().map(|d| d.voltage).unwrap_or(0.0);
            if let Some(cs1) = m1.current_sense_mut() {
                cs1.measured_a = v1 / 4.0;
            }
            if let Some(cs2) = m2.current_sense_mut() {
                cs2.measured_a = v2 / 4.0;
            }
            let raw_j = [0.25 * (v1 + v2), 0.25 * (v1 - v2)];
            let target_j = [raw_j[0].clamp(-0.5, 0.5), raw_j[1].clamp(-0.5, 0.5)];
            let saturated =
                (target_j[0] - raw_j[0]).abs() > 1e-6 || (target_j[1] - raw_j[1]).abs() > 1e-6;
            cur_j[0] += 0.4 * (target_j[0] - cur_j[0]);
            cur_j[1] += 0.4 * (target_j[1] - cur_j[1]);
            // Calib-step currents use the regulated model (commanded current
            // in free motion, saturated at the wall); the motor PID above
            // keeps its own v/4 feedback model.
            let ia = if saturated {
                probe_i * v1.signum()
            } else {
                m1.current_sp
            };
            let ib = if saturated {
                probe_i * v2.signum()
            } else {
                m2.current_sp
            };

            if let Some(res) = calib
                .step_perimeter_sweep(
                    &mut m1,
                    &mut m2,
                    cur_j,
                    [ia, ib],
                    [probe_i, probe_i],
                    &clock,
                    true,
                )
                .unwrap_or_else(|e| panic!("DC abort {:?} phase={:?} progress={} chord_leg={} chord_idx={} nudge_dir={} seg={} cur_j={:?} v=({},{})", e, calib.perim_phase, calib.progress, calib.chord_leg, calib.chord_idx, calib.nudge_dir, calib.nudge_seg, cur_j, v1, v2))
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

    // ---- Break-free chord test harness -------------------------------------
    // Joint-space plant: requested pose = center + T_true * u, clamped to a
    // box (or radial dent) workspace, first-order approach per 10 ms tick.
    // Harness currents saturate at the per-axis limits when the request is
    // clamped by the workspace, and track the commanded drive (current-mode
    // regulation) in free motion.
    struct ChordPlant {
        t_true: [[f32; 2]; 2],
        center: [f32; 2],
        half: [f32; 4], // xmin, xmax, ymin, ymax offsets from center
        radial_dent: bool,
        cur: [f32; 2],
        bias: [f32; 2], // per-tick drift (gravity), rad/tick
        slew: f32,      // max applied-drive change per tick; 0 = unlimited
        u_applied: [f32; 2],
        seized: bool,
        spike_hold: u32,
        spike_done: bool,
    }

    impl ChordPlant {
        fn new(t_true: [[f32; 2]; 2], half: [f32; 4], start: [f32; 2]) -> Self {
            Self {
                t_true,
                center: [0.0, 0.0],
                half,
                radial_dent: false,
                cur: start,
                bias: [0.0, 0.0],
                slew: 0.0,
                u_applied: [0.0, 0.0],
                seized: false,
                spike_hold: 0,
                spike_done: false,
            }
        }

        fn clamp_ws(&self, p: [f32; 2]) -> [f32; 2] {
            let dx = p[0] - self.center[0];
            let dy = p[1] - self.center[1];
            if self.radial_dent {
                let r = libm::sqrtf(dx * dx + dy * dy);
                if r < 1e-6 {
                    return p;
                }
                let phi = libm::atan2f(dy, dx);
                let mut dphi = phi - core::f32::consts::FRAC_PI_2;
                if dphi > core::f32::consts::PI {
                    dphi -= _2PI;
                }
                if dphi < -core::f32::consts::PI {
                    dphi += _2PI;
                }
                let rmax = if libm::fabsf(dphi) < 0.35 { 0.30 } else { 0.60 };
                if r > rmax {
                    let s = rmax / r;
                    [self.center[0] + dx * s, self.center[1] + dy * s]
                } else {
                    p
                }
            } else {
                [
                    (self.center[0] + dx.clamp(self.half[0], self.half[1])),
                    (self.center[1] + dy.clamp(self.half[2], self.half[3])),
                ]
            }
        }

        /// Advance one tick under drive `u`; returns (cur_j, currents, saturated).
        fn step(&mut self, u: [f32; 2]) -> ([f32; 2], [f32; 2], bool) {
            let sat_currents = [
                0.5 * if u[0] > 0.0 { 1.0 } else if u[0] < 0.0 { -1.0 } else { 0.0 },
                0.5 * if u[1] > 0.0 { 1.0 } else if u[1] < 0.0 { -1.0 } else { 0.0 },
            ];
            if self.seized {
                return (self.cur, sat_currents, true);
            }
            if self.spike_hold > 0 {
                self.spike_hold -= 1;
                return (self.cur, sat_currents, true);
            }
            let ua = if self.slew > 0.0 {
                for i in 0..2 {
                    let du = (u[i] - self.u_applied[i]).clamp(-self.slew, self.slew);
                    self.u_applied[i] += du;
                }
                self.u_applied
            } else {
                u
            };
            let req = [
                self.center[0] + self.t_true[0][0] * ua[0] + self.t_true[0][1] * ua[1],
                self.center[1] + self.t_true[1][0] * ua[0] + self.t_true[1][1] * ua[1],
            ];
            let tgt = self.clamp_ws(req);
            let saturated = (tgt[0] - req[0]).abs() > 1e-6 || (tgt[1] - req[1]).abs() > 1e-6;
            self.cur[0] += 0.4 * (tgt[0] - self.cur[0]) + self.bias[0];
            self.cur[1] += 0.4 * (tgt[1] - self.cur[1]) + self.bias[1];
            self.cur = self.clamp_ws(self.cur);
            // Current-mode regulation model: free-motion current tracks the
            // commanded drive at 90% (conjunct satisfied by regulation, tap
            // reduces to velocity collapse, design S5.2); at the wall the
            // current saturates at the per-axis limit.
            let currents = if saturated {
                sat_currents
            } else {
                [0.225 * ua[0], 0.225 * ua[1]]
            };
            (self.cur, currents, saturated)
        }
    }

    fn plant_setup(
        _plant: &mut ChordPlant,
        margin: f32,
    ) -> (
        Autonomous2DCalibrator<16>,
        StepClock,
        SimVoltageMotor,
        SimVoltageMotor,
    ) {
        let mut m1 = SimVoltageMotor::new(0);
        let mut m2 = SimVoltageMotor::new(1);
        m1.voltage_cell = &m2.my_voltage;
        m2.voltage_cell = &m1.my_voltage;
        let mut cfg = Calib2DConfig::default();
        cfg.sweep_velocity = 2.5;
        cfg.probe_limit = 2.0;
        cfg.stall_confirm_samples = 4;
        cfg.margin = margin;
        cfg.max_radius = 2.0;
        let clock = StepClock::new();
        let mut calib = Autonomous2DCalibrator::<16>::new(cfg);
        calib.start_perimeter_sweep([0.0, 0.0], clock.now_us()).unwrap();
        (calib, clock, m1, m2)
    }

    fn run_plant(
        plant: &mut ChordPlant,
        calib: &mut Autonomous2DCalibrator<16>,
        clock: &StepClock,
        m1: &mut SimVoltageMotor,
        m2: &mut SimVoltageMotor,
        max_ticks: u32,
    ) -> Result<Option<Calib2DResult<16>>, CalibrationError> {
        for _ in 0..max_ticks {
            let u = [m1.my_voltage.get(), m2.my_voltage.get()];
            let (cur_j, currents, _) = plant.step(u);
            if let Some(res) =
                calib.step_perimeter_sweep(m1, m2, cur_j, currents, [0.5, 0.5], clock, true)?
            {
                return Ok(Some(res));
            }
        }
        Ok(None)
    }

    #[test]
    fn tap_helper_fires_at_wall_both_modes_and_blanks_inrush() {
        // Assisted (current) and angle-only modes both fire on a stopped,
        // saturated pose; gravity-bias free motion never fires.
        for assisted in [true, false] {
            let limits = if assisted { [0.5, 0.5] } else { [0.0, 0.0] };
            let currents = if assisted { [0.5, 0.5] } else { [0.0, 0.0] };
            let mut calib = Autonomous2DCalibrator::<8>::new(Calib2DConfig::default());
            let mut now = 0u32;
            calib.begin_drive_step(0);
            // Free motion at 2 rad/s with saturated currents: no tap.
            let mut x = 0.0f32;
            for _ in 0..10 {
                calib.push_tap_hist([x, 0.0], now);
                assert!(!calib.tap_fired([x, 0.0], currents, [2.0, 0.0], limits, now));
                now += 10_000;
                x += 0.02;
            }
            // Stopped at the wall: tap must fire within 200 ticks.
            let mut fired = false;
            for _ in 0..200 {
                calib.push_tap_hist([x, 0.0], now);
                if calib.tap_fired([x, 0.0], currents, [2.0, 0.0], limits, now) {
                    fired = true;
                    break;
                }
                now += 10_000;
            }
            assert!(fired, "tap should fire at stopped wall (assisted={})", assisted);
        }

        // Inrush blanking: prefill a stopped+saturated history, restart the
        // drive step, and verify no tap inside the 50 ms blanking window.
        let mut calib = Autonomous2DCalibrator::<8>::new(Calib2DConfig::default());
        let mut now = 0u32;
        for _ in 0..40 {
            calib.push_tap_hist([0.5, 0.0], now);
            now += 10_000;
        }
        calib.begin_drive_step(now);
        for _ in 0..4 {
            calib.push_tap_hist([0.5, 0.0], now);
            assert!(!calib.tap_fired([0.5, 0.0], [0.5, 0.5], [2.0, 0.0], [0.5, 0.5], now));
            now += 10_000;
        }

        // Gravity-bias free motion: constant 0.3 rad/s drift under full
        // current must not false-tap (velocity conjunct blocks it).
        let mut calib = Autonomous2DCalibrator::<8>::new(Calib2DConfig::default());
        calib.begin_drive_step(0);
        let mut now = 0u32;
        let mut y = 0.0f32;
        for _ in 0..120 {
            calib.push_tap_hist([0.0, y], now);
            assert!(!calib.tap_fired([0.0, y], [0.5, 0.5], [0.0, 2.0], [0.5, 0.5], now));
            now += 10_000;
            y += 0.003; // 0.3 rad/s at 10 ms ticks
        }
    }

    #[test]
    fn seek_seized_aborts_and_corner_start_breaks_free() {
        let t_true = [[0.30f32, -0.20], [0.25, 0.35]];
        // Seized joint: full revolution, no excursion -> Err, idle, no result.
        let mut plant = ChordPlant::new(t_true, [-0.6, 0.6, -0.5, 0.5], [0.0, 0.0]);
        plant.seized = true;
        let (mut calib, clock, mut m1, mut m2) = plant_setup(&mut plant, 0.02);
        let res = run_plant(&mut plant, &mut calib, &clock, &mut m1, &mut m2, 5_000);
        assert!(res.is_err(), "seized joint must abort");
        assert!(!calib.is_perimeter_sweep_active());
        assert_eq!(calib.state, CalibState::Idle);
        assert!(calib.seek_theta >= _2PI || calib.seek_max_exc2 < EPS_MOVE_SQ);
        assert!(calib.seek_max_exc2 < EPS_MOVE_SQ);

        // Acute corner start at (+xmax, ymin): breaks free and completes.
        let mut plant = ChordPlant::new(t_true, [-0.6, 0.6, -0.5, 0.5], [0.6, -0.5]);
        let (mut calib, clock, mut m1, mut m2) = plant_setup(&mut plant, 0.02);
        let res = run_plant(&mut plant, &mut calib, &clock, &mut m1, &mut m2, 20_000)
            .expect("corner start should not error")
            .expect("corner start should complete");
        assert_eq!(calib.state, CalibState::Done);
        assert!(res.boundary.center[0].abs() < 0.12);
        assert!(res.boundary.center[1].abs() < 0.12);
    }

    #[test]
    fn interior_start_at_80pct_seeds_interior_centre_via_full_chords() {
        let t_true = [[0.30f32, -0.20], [0.25, 0.35]];
        // Start at 80% of the +x radius.
        let mut plant = ChordPlant::new(t_true, [-0.6, 0.6, -0.5, 0.5], [0.48, 0.0]);
        let (mut calib, clock, mut m1, mut m2) = plant_setup(&mut plant, 0.02);
        let res = run_plant(&mut plant, &mut calib, &clock, &mut m1, &mut m2, 20_000)
            .expect("interior start should not error")
            .expect("interior start should complete");
        // Full wall-to-wall chords: both recorded chord displacements span
        // most of the workspace (not the partial segment from the start).
        let d0 = libm::hypotf(calib.chord_dj[0][0], calib.chord_dj[0][1]);
        let d1 = libm::hypotf(calib.chord_dj[1][0], calib.chord_dj[1][1]);
        assert!(d0 > 0.85, "chord 1 must reverse wall-to-wall, got {}", d0);
        assert!(d1 > 0.75, "chord 2 must reverse wall-to-wall, got {}", d1);
        // Centre interior in both axes, accurate vs ground truth.
        assert!(res.boundary.center[0].abs() < 0.12);
        assert!(res.boundary.center[1].abs() < 0.12);
        assert!(res.diff_matrix.is_some());
    }

    #[test]
    fn nudges_recover_reflected_rotated_and_asymmetric_matrices() {
        // (T_true, expected sign pattern [m00, m01, m10, m11])
        let cases: [([[f32; 2]; 2], [bool; 4]); 3] = [
            // Reflected (det < 0)
            ([[0.30, 0.35], [0.25, -0.20]], [true, true, true, false]),
            // Rotated 135 degrees
            ([[-0.20, -0.28], [0.28, -0.20]], [false, false, true, false]),
            // 8:1-ish gain asymmetric positive
            ([[0.80, 0.10], [0.05, 0.12]], [true, true, true, true]),
        ];
        for (t_true, signs) in cases {
            let mut plant = ChordPlant::new(t_true, [-0.6, 0.6, -0.5, 0.5], [0.0, 0.0]);
            let (mut calib, clock, mut m1, mut m2) = plant_setup(&mut plant, 0.02);
            let res = run_plant(&mut plant, &mut calib, &clock, &mut m1, &mut m2, 20_000)
                .expect("should not error")
                .expect("should complete");
            let dm = res.diff_matrix.expect("nudge matrix must be present");
            assert_eq!(
                [dm[0][0] > 0.0, dm[0][1] > 0.0, dm[1][0] > 0.0, dm[1][1] > 0.0],
                signs,
                "sign pattern mismatch for T_true={:?}, dm={:?}",
                t_true,
                dm
            );
            assert!(!res.degraded, "healthy plant must not be degraded");
        }
    }

    #[test]
    fn nudges_reject_gravity_bias_and_tolerate_backlash_slew() {
        let t_true = [[0.30f32, -0.20], [0.25, 0.35]];
        // Constant gravity drift 0.3 rad/s in +y per tick-time.
        let mut plant = ChordPlant::new(t_true, [-0.6, 0.6, -0.5, 0.5], [0.0, 0.0]);
        plant.bias = [0.0, 0.003];
        let (mut calib, clock, mut m1, mut m2) = plant_setup(&mut plant, 0.02);
        let res = run_plant(&mut plant, &mut calib, &clock, &mut m1, &mut m2, 20_000)
            .expect("gravity bias must not abort")
            .expect("gravity bias run should complete");
        let dm = res.diff_matrix.expect("matrix present");
        assert!(dm[0][0] > 0.0 && dm[0][1] < 0.0 && dm[1][0] > 0.0 && dm[1][1] > 0.0,
            "gravity bias must cancel in pair differences, dm={:?}", dm);

        // Backlash-like drive slew limiting (reversal dead time).
        let mut plant = ChordPlant::new(t_true, [-0.6, 0.6, -0.5, 0.5], [0.0, 0.0]);
        plant.slew = 0.8;
        let (mut calib, clock, mut m1, mut m2) = plant_setup(&mut plant, 0.02);
        let res = run_plant(&mut plant, &mut calib, &clock, &mut m1, &mut m2, 20_000)
            .expect("backlash slew must not abort")
            .expect("backlash slew run should complete");
        let dm = res.diff_matrix.expect("matrix present");
        let det = dm[0][0] * dm[1][1] - dm[0][1] * dm[1][0];
        assert!(det > 0.0, "backlash-tolerant det sign, dm={:?}", dm);
        assert!(dm[0][0] > 0.0 && dm[1][1] > 0.0);
    }

    #[test]
    fn singular_nudge_pair_aborts_without_result() {
        // Rank-1 plant: rho(T) ~ 0 must fail the persistence gate on both
        // the full-duration and halved-duration attempts, aborting cleanly.
        let t_true = [[0.30f32, 0.60], [0.15, 0.30]];
        let mut plant = ChordPlant::new(t_true, [-1.6, 1.6, -1.6, 1.6], [0.0, 0.0]);
        let (mut calib, clock, mut m1, mut m2) = plant_setup(&mut plant, 0.02);
        let res = run_plant(&mut plant, &mut calib, &clock, &mut m1, &mut m2, 20_000);
        assert!(res.is_err(), "singular pair must abort, got {:?}", res.ok());
        assert!(!calib.is_perimeter_sweep_active());
        assert_eq!(calib.state, CalibState::Idle);
    }

    #[test]
    fn star_friction_spike_false_tap_recovered_by_overwrite() {
        let t_true = [[0.30f32, -0.20], [0.25, 0.35]];
        let mut plant = ChordPlant::new(t_true, [-0.6, 0.65, -0.5, 0.55], [0.0, 0.0]);
        // Small margin so the one-sector centroid shift triggers pass 2.
        let (mut calib, clock, mut m1, mut m2) = plant_setup(&mut plant, 0.01);
        let mut result = None;
        for _ in 0..30_000 {
            // Arm a one-time friction spike during the first sector-0 probe.
            if !plant.spike_done {
                if let PerimeterPhase::StarProbe { sector } = calib.perim_phase {
                    if sector == 0 {
                        let r = libm::hypotf(plant.cur[0], plant.cur[1]);
                        if r > 0.08 {
                            plant.spike_hold = 80;
                            plant.spike_done = true;
                        }
                    }
                }
            }
            let u = [m1.my_voltage.get(), m2.my_voltage.get()];
            let (cur_j, currents, _) = plant.step(u);
            if let Some(res) =
                calib.step_perimeter_sweep(&mut m1, &mut m2, cur_j, currents, [0.5, 0.5], &clock, true).unwrap()
            {
                result = Some(res);
                break;
            }
        }
        let res = result.expect("spike run should complete");
        assert!(plant.spike_done, "friction spike must have been injected");
        assert!(
            res.boundary.r_max[0] > 0.52,
            "refine pass must overwrite the false inward tap, got r0={}",
            res.boundary.r_max[0]
        );
    }

    #[test]
    fn star_concave_workspace_lut_matches_ground_truth() {
        let t_true = [[0.30f32, -0.20], [0.25, 0.35]];
        let mut plant = ChordPlant::new(t_true, [-0.6, 0.6, -0.5, 0.5], [0.0, 0.0]);
        plant.radial_dent = true;
        let (mut calib, clock, mut m1, mut m2) = plant_setup(&mut plant, 0.02);
        let res = run_plant(&mut plant, &mut calib, &clock, &mut m1, &mut m2, 30_000)
            .expect("concave run should not error")
            .expect("concave run should complete");
        let mut within = 0usize;
        for k in 0..16 {
            let phi = _2PI * (k as f32) / 16.0;
            let mut dphi = phi - core::f32::consts::FRAC_PI_2;
            if dphi > core::f32::consts::PI {
                dphi -= _2PI;
            }
            let true_r = if libm::fabsf(dphi) < 0.35 { 0.30 } else { 0.60 };
            if (res.boundary.r_max[k] - true_r).abs() <= 0.15 {
                within += 1;
            }
        }
        assert!(within >= 14, "sector misattribution must be bounded, within={}", within);
        // Dent sector (k=4, phi=pi/2) must read well inside the outer radius.
        assert!(res.boundary.r_max[4] < 0.48, "dent sector, got {}", res.boundary.r_max[4]);
        for &r in &res.boundary.r_max {
            assert!(r > 0.1, "every sector positive, got {}", r);
        }
    }
}
