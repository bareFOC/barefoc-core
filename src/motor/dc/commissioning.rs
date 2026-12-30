//! # motor::dc::commissioning — portable DC commissioning and supervision helpers
//!
//! Upstream reference:
//! `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.h` / `DCMotor.cpp` together
//! with the BareFOC DC runner calibration/safety flow. The helpers here keep
//! probe-mode setup/restore, 2-DOF calibration-result application, and the
//! per-axis supervisory limit policy host-testable and free of HAL types.

use crate::common::time::Clock;
use crate::motor::dc::DCMotor;
use crate::motor::enums::TorqueControlType;
use crate::safety::{SafetyInput, SafetySupervisor};
use crate::traits::current_sense::CurrentSense;
use crate::traits::driver::DCDriver;
use crate::traits::sensor::Sensor;

#[cfg(feature = "kinematics-2dof")]
use crate::kinematics::{
    calibration::{Autonomous2DCalibrator, CalibCommand, Unwrap2D},
    BoundaryLut2D, Calib2DResult, CoupledDifferential, DcRunnerState, KinematicsConfig,
    Transmission,
};
#[cfg(feature = "kinematics")]
use crate::kinematics::{calibration::AutonomousCalibrator, SharedServoState};
#[cfg(feature = "kinematics")]
use crate::motor::enums::MotionControlType;
#[cfg(feature = "kinematics-2dof")]
use crate::sensors::lut::SensorLut1D;

/// Current- and voltage-mode ceilings applied while a commissioning probe or
/// calibration sweep is active.
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.h`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcProbeLimits {
    /// Maximum probe magnitude in the active torque-control unit.
    pub probe_limit: f32,
    /// Absolute probe voltage ceiling (V).
    pub max_voltage_v: f32,
    /// Absolute probe current ceiling (A).
    pub max_current_a: f32,
}

impl Default for DcProbeLimits {
    fn default() -> Self {
        Self {
            probe_limit: 0.5,
            max_voltage_v: 4.8,
            max_current_a: 0.5,
        }
    }
}

impl DcProbeLimits {
    /// Build probe ceilings from the board safety envelope.
    pub const fn new(probe_limit: f32, max_voltage_v: f32, max_current_a: f32) -> Self {
        Self {
            probe_limit,
            max_voltage_v,
            max_current_a,
        }
    }
}

/// Motor mode captured before a calibration probe takes over the controller.
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.h`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcCalibSavedMode {
    /// Torque controller active before the probe started.
    pub torque_controller: TorqueControlType,
    /// Shared `controller_mode` reported before the probe started.
    pub controller_mode: u8,
}

/// Switch a DC motor into calibration probe mode.
///
/// Current-sense boards use the DC-current torque controller with a fast
/// current PID and the probe voltage ceiling; voltage-only boards drive the
/// probe limit directly as a voltage. Returns the mode to restore afterwards.
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp`.
pub fn enter_calibration_probe<'clk, S, D, CS, C>(
    motor: &mut DCMotor<'clk, S, D, CS, C>,
    controller_mode: u8,
    has_current_sense: bool,
    limits: DcProbeLimits,
) -> DcCalibSavedMode
where
    S: Sensor<C>,
    D: DCDriver,
    CS: CurrentSense,
    C: Clock,
{
    let saved = DcCalibSavedMode {
        torque_controller: motor.torque_controller,
        controller_mode,
    };
    let probe_limit = limits.probe_limit.max(0.0);
    if has_current_sense {
        motor.torque_controller = TorqueControlType::dc_current;
        motor.PID_current_q.set_p(12.0);
        motor.PID_current_q.set_i(150.0);
        motor.PID_current_q.reset();
        motor.PID_current_q.set_limit(limits.max_voltage_v.max(0.0));
        motor.current_limit = probe_limit;
    } else {
        motor.torque_controller = TorqueControlType::voltage;
        motor.voltage_limit = probe_limit;
    }
    saved
}

/// Restore the motor mode captured by [`enter_calibration_probe`].
///
/// Disables the bridge, reinstates the saved torque controller, and applies
/// the normal (non-probe) current limit. Returns the saved shared
/// `controller_mode` so the caller can republish it.
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp`.
pub fn restore_calibration_probe<'clk, S, D, CS, C>(
    motor: &mut DCMotor<'clk, S, D, CS, C>,
    saved: DcCalibSavedMode,
    normal_current_limit: f32,
) -> u8
where
    S: Sensor<C>,
    D: DCDriver,
    CS: CurrentSense,
    C: Clock,
{
    motor.disable();
    motor.torque_controller = saved.torque_controller;
    motor.current_limit = normal_current_limit;
    saved.controller_mode
}

/// Per-axis input to [`step_supervisor`].
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.h`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcSupervisorState {
    /// Configured continuous current limit (A).
    pub current_limit: f32,
    /// Calibration probe limit while a sweep is active, otherwise `None`.
    pub probe_limit: Option<f32>,
    /// Whether the axis has a current sensor (DC-current probe mode).
    pub has_current_sense: bool,
    /// Absolute calibration voltage ceiling (V).
    pub calib_max_voltage_v: f32,
    /// Absolute calibration current ceiling (A).
    pub calib_max_current_a: f32,
}

/// Per-axis supervisory decision returned by [`step_supervisor`].
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.h`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcSupervisorOutput {
    /// Target clamped to the soft position window.
    pub clamped_target: f32,
    /// Voltage limit to program into the motor.
    pub effective_voltage_limit: f32,
    /// Current limit to program into the motor.
    pub effective_current_limit: f32,
    /// Current-PID voltage limit to program when in DC-current mode.
    pub current_pid_limit: Option<f32>,
    /// Active latched fault bits.
    pub fault_flags: u16,
    /// Whether the bridge must coast because of a latched fault.
    pub disarm: bool,
    /// Whether a calibration probe was active for this tick.
    pub probe_active: bool,
}

/// Evaluate the safety supervisor and apply the per-axis probe/limit policy.
///
/// This is the portable version of the DC runner's per-tick block: evaluate
/// safety, derive the effective voltage limit, then clamp voltage/current to
/// the active calibration probe ceilings. The caller writes the returned
/// limits into the motor and handles disarm/telemetry.
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp`.
pub fn step_supervisor(
    supervisor: &mut SafetySupervisor,
    input: &SafetyInput,
    state: DcSupervisorState,
) -> DcSupervisorOutput {
    let safety = supervisor.evaluate(input);
    let mut effective_voltage_limit = safety.effective_voltage_limit;
    let mut effective_current_limit = state.current_limit;
    let mut current_pid_limit = None;
    let probe_active = state.probe_limit.is_some();

    if let Some(probe_limit) = state.probe_limit {
        effective_voltage_limit = effective_voltage_limit.min(state.calib_max_voltage_v.max(0.0));
        if state.has_current_sense {
            effective_current_limit = probe_limit.min(state.calib_max_current_a.max(0.0));
            current_pid_limit = Some(effective_voltage_limit);
        } else {
            effective_voltage_limit = effective_voltage_limit.min(probe_limit);
        }
    }

    DcSupervisorOutput {
        clamped_target: safety.clamped_target,
        effective_voltage_limit,
        effective_current_limit,
        current_pid_limit,
        fault_flags: safety.fault_flags,
        disarm: safety.disarm,
        probe_active,
    }
}

/// Probe ceilings derived for one calibration start (1-DOF limit discovery
/// or a 2-DOF coupled-pair sweep).
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp`
/// (calibration probe voltage/current ceilings) together with
/// `barefoc-core/src/kinematics/calibration/autonomous.rs`
/// (`CalibrationConfig::effective_probe_limit`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcCalibProbePlan {
    /// Probing current ceiling (A) to program into the calibrator config.
    pub probe_current_a: f32,
    /// Probing voltage ceiling (V) to program into the calibrator config.
    pub probe_voltage_v: f32,
    /// Effective probe magnitude in the active torque-control unit.
    pub probe_limit: f32,
}

/// Derive the probe ceilings for a calibration start.
///
/// `current_limit` / `voltage_limit` are the axis limits already clamped to
/// the board calibration envelope by the caller (for a coupled pair, the
/// per-axis minimum of both motors). The effective probe limit mirrors
/// `CalibrationConfig::effective_probe_limit`: with current sense it is the
/// probed current floored at 0.05 A; in voltage fallback it is 80 % of the
/// probed voltage floored at 0.5 V.
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp`.
pub fn plan_dc_calibration_probe(
    current_limit: f32,
    voltage_limit: f32,
    has_current_sense: bool,
    calib_max_current_a: f32,
    calib_max_voltage_v: f32,
) -> DcCalibProbePlan {
    let probe_current_a = current_limit.min(calib_max_current_a);
    let probe_voltage_v = voltage_limit.min(calib_max_voltage_v);
    let probe_limit = if has_current_sense {
        probe_current_a.max(0.05)
    } else {
        (probe_voltage_v * 0.8).min(probe_voltage_v).max(0.5)
    };
    DcCalibProbePlan {
        probe_current_a,
        probe_voltage_v,
        probe_limit,
    }
}

/// Runner action selected for a raw `calib_cmd` register value.
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp`
/// together with `barefoc-core/src/kinematics/calibration/mod.rs`
/// (`CalibCommand` trigger codes 1/2/7/8/9/10).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DcCalibCommandAction {
    /// No calibration transition for this command in the current state.
    None,
    /// Start the perimeter sweep (cmd 9 while no 2-DOF routine is active).
    StartPerimeterSweep,
    /// Start teach-and-trace freedrive recording (cmd 10).
    StartFreedrive,
    /// Abort the active 2-DOF routine (cmd 2).
    Abort,
    /// Reset the active 2-DOF routine (cmd 8).
    Reset,
    /// Finish freedrive recording and persist the traced travel (cmd 7).
    FinishFreedrive,
}

/// Classify a raw `calib_cmd` value against the 2-DOF calibrator activity.
///
/// Mirrors the unified supervisor's 2-DOF command match: starts are only
/// accepted while no star-scan / perimeter-sweep / freedrive routine is
/// active, abort/reset only while one is active, and finish only while
/// freedrive recording is active.
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp`.
pub fn classify_dc_calib_command(
    cmd: u8,
    star_scan_active: bool,
    perimeter_sweep_active: bool,
    freedrive_active: bool,
) -> DcCalibCommandAction {
    let any_active = star_scan_active || perimeter_sweep_active || freedrive_active;
    match cmd {
        9 if !any_active => DcCalibCommandAction::StartPerimeterSweep,
        10 if !any_active => DcCalibCommandAction::StartFreedrive,
        2 if any_active => DcCalibCommandAction::Abort,
        8 if any_active => DcCalibCommandAction::Reset,
        7 if freedrive_active => DcCalibCommandAction::FinishFreedrive,
        _ => DcCalibCommandAction::None,
    }
}

/// Per-axis min/max motor-angle envelope tracked during freedrive recording.
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp`
/// (freedrive teach-and-trace perimeter recording).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcFreedriveTravel {
    /// Smallest motor angle observed per axis since recording started.
    pub min: [f32; 2],
    /// Largest motor angle observed per axis since recording started.
    pub max: [f32; 2],
}

impl DcFreedriveTravel {
    /// Start tracking from the pair's initial motor angles.
    pub const fn new(initial: [f32; 2]) -> Self {
        Self {
            min: initial,
            max: initial,
        }
    }

    /// Fold one sampled motor-angle pair into the envelope.
    pub fn observe(&mut self, angles: [f32; 2]) {
        for idx in 0..2 {
            if angles[idx] < self.min[idx] {
                self.min[idx] = angles[idx];
            }
            if angles[idx] > self.max[idx] {
                self.max[idx] = angles[idx];
            }
        }
    }

    /// Total observed travel `[max - min]` per axis.
    pub fn travel(&self) -> [f32; 2] {
        [self.max[0] - self.min[0], self.max[1] - self.min[1]]
    }
}

/// Outcome of applying a 2-DOF calibration result to the shared state.
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp`.
#[cfg(feature = "kinematics-2dof")]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Calib2DApply {
    /// Joint targets to program into the actuator assembly.
    pub joint_targets: [f32; 2],
    /// Whether the caller should publish a flash-save request.
    pub request_flash_save: bool,
}

/// Apply a completed 2-DOF calibration result to `state` and `boundary_lut`.
///
/// Copies the discovered workspace boundary, homing mode, center mapping,
/// joint targets, and (when present) the differential matrix into the portable
/// configuration, clears the pending calibration commands, and returns the
/// changes the runner must publish.
///
/// Upstream reference: `source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp`.
#[cfg(feature = "kinematics-2dof")]
pub fn apply_calib2d_result<const N: usize, const S: usize, const LUT_N: usize>(
    state: &mut DcRunnerState<N, S, KinematicsConfig<LUT_N>>,
    boundary_lut: &mut BoundaryLut2D<LUT_N>,
    result: &Calib2DResult<LUT_N>,
) -> Calib2DApply {
    state.kin.boundary_enabled = true;
    state.kin.homing_mode = result.homing_mode as u8;
    state.kin.boundary_center = result.boundary.center;
    state.kin.boundary_margin = result.boundary.margin;
    state.kin.boundary_r_max = result.boundary.r_max;
    state.kin.m_zero = result.m_zero;
    state.kin.corner_phi = result.corner_phi;
    state.kin.corner_stop = result.corner_stop;
    if let Some(matrix) = result.diff_matrix {
        state.kin.diff_matrix = [matrix[0][0], matrix[0][1], matrix[1][0], matrix[1][1]];
    }

    let mut joint_targets = [0.0f32; 2];
    joint_targets[0] = result.boundary.center[0];
    joint_targets[1] = result.boundary.center[1];
    if !state.joint_targets.is_empty() {
        state.joint_targets[0] = joint_targets[0];
    }
    if state.joint_targets.len() > 1 {
        state.joint_targets[1] = joint_targets[1];
    }
    state.calib_2d_progress = LUT_N as u8;
    for motor in state.motors.iter_mut() {
        motor.calib_cmd = 0;
    }
    *boundary_lut = result.boundary;

    Calib2DApply {
        joint_targets,
        request_flash_save: true,
    }
}

/// Resolve the active node ID across the 3-tier boot hierarchy:
/// 1. Valid BareBoot mailbox dynamic address (persisted to NVM if changed).
/// 2. Valid NVM-persisted node ID.
/// 3. Hardware UID-derived fallback.
///
/// Returns `(active_node_id, should_persist_to_nvm)`.
pub fn resolve_boot_node_id(
    mailbox_valid: bool,
    dynamic_node_id: u8,
    nvm_node_id: u8,
    uid_node_id: u8,
) -> (u8, bool) {
    if mailbox_valid && crate::is_valid_node_id(dynamic_node_id) {
        (dynamic_node_id, nvm_node_id != dynamic_node_id)
    } else if crate::is_valid_node_id(nvm_node_id) {
        (nvm_node_id, false)
    } else {
        (uid_node_id, false)
    }
}

/// Board-level kinematics defaults applied when NVM sector 15 is blank (`0xFFFF_FFFF`).
#[derive(Clone, Copy, Debug)]
pub struct BootSeedDefaults<'a> {
    /// Raw coupling mask from the board `.cfg` (clamped before applying).
    pub raw_coupling_mask: u8,
    /// Per-motor sensor slot mapping from the board `.cfg`.
    pub sensor_map: [u8; 4],
    /// Joint display names (up to 4 entries seeded into the control table).
    pub joint_names: &'a [&'a str],
}

/// Pure decision record for cold-boot NVM validation and persistence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootConfigDecision {
    /// Active node ID selected across the 3-tier boot hierarchy.
    pub active_node_id: u8,
    /// `true` when NVM sector 15 reads erased (`0xFFFF_FFFF`).
    pub blank_nvm: bool,
    /// `true` when `FLASH_CORRUPT` was raised solely because NVM was erased.
    pub blank_corrupt_nvm: bool,
    /// `true` when the bootloader mailbox node ID differed from NVM and should be saved.
    pub persist_node_id: bool,
    /// `true` when `save_config_v2` should run during boot.
    pub should_persist: bool,
    /// Final clamped coupling mask to store into runtime state.
    pub effective_coupling_mask: u8,
}

/// Evaluate cold-boot NVM state, node-ID hierarchy, and whether to persist back
/// to flash without touching hardware or static globals.
pub fn evaluate_boot_config(
    sector_first_word: u32,
    flash_corrupt: bool,
    mailbox_valid: bool,
    dynamic_node_id: u8,
    nvm_node_id: u8,
    uid_node_id: u8,
    raw_kin_coupling_mask: u8,
    clamp_mask: impl FnOnce(u8) -> u8,
) -> BootConfigDecision {
    let blank_nvm = sector_first_word == 0xFFFF_FFFF;
    let (active_node_id, persist_node_id) =
        resolve_boot_node_id(mailbox_valid, dynamic_node_id, nvm_node_id, uid_node_id);
    let blank_corrupt_nvm = flash_corrupt && blank_nvm;
    let should_persist = blank_corrupt_nvm || persist_node_id;
    let effective_coupling_mask = if raw_kin_coupling_mask & !0x3F != 0 {
        0
    } else {
        clamp_mask(raw_kin_coupling_mask)
    };
    BootConfigDecision {
        active_node_id,
        blank_nvm,
        blank_corrupt_nvm,
        persist_node_id,
        should_persist,
        effective_coupling_mask,
    }
}

/// Seed blank-NVM kinematics defaults into a [`ControlTable`](crate::control_table::ControlTable)
/// and kinematics flash config. Returns the clamped coupling mask applied.
pub fn apply_blank_nvm_defaults(
    boot_table: &mut crate::control_table::ControlTable,
    kin_coupling_mask: &mut u8,
    kin_sensor_map: &mut [u8; 4],
    defaults: BootSeedDefaults<'_>,
    clamp_mask: impl FnOnce(u8) -> u8,
) -> u8 {
    let mask = clamp_mask(defaults.raw_coupling_mask);
    *kin_coupling_mask = mask;
    *kin_sensor_map = defaults.sensor_map;
    boot_table.set_coupling_mask(mask);
    for (idx, name) in defaults.joint_names.iter().take(4).enumerate() {
        boot_table.set_joint_name(idx, name);
    }
    mask
}

/// Populate per-axis [`SafetyConfig`](crate::safety::SafetyConfig) limits from
/// the axis's [`SharedServoState`](crate::kinematics::SharedServoState) and
/// disable guards that would false-trip during 1-DOF calibration, 2-DOF sweeps,
/// or coupled joint-space operation.
#[cfg(feature = "kinematics")]
pub fn apply_dc_safety_overrides(
    cfg: &mut crate::safety::SafetyConfig,
    s: &crate::kinematics::SharedServoState,
    is_1d_calib: bool,
    is_2d_calib: bool,
    is_coupled_pair: bool,
) {
    cfg.min_position = s.min_position_limit;
    cfg.max_position = s.max_position_limit;
    cfg.velocity_limit = s.velocity_limit;
    cfg.voltage_limit = s.voltage_limit;
    cfg.i_peak_max = s.current_limit;
    cfg.i_cont = s.current_limit * 0.6;
    cfg.stall_timeout_ms = if is_1d_calib { 0 } else { s.stall_timeout_ms };
    if is_2d_calib {
        cfg.stall_timeout_ms = 0;
        cfg.max_enable_step_rad = 0.0;
    }
    if is_coupled_pair {
        cfg.stall_timeout_ms = 0;
        cfg.runaway_timeout_ms = 0;
        cfg.max_enable_step_rad = 0.0;
        cfg.max_angle_jump_rad = 0.0;
    }
}

/// Portable sweep/stall parameters for 2-DOF perimeter calibration.
///
/// Centralizes the DC (TMAG5273 under PWM EMI) vs FOC presets previously
/// hardcoded inside the firmware runner loop.
#[cfg(feature = "kinematics-2dof")]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcCalib2DConfig {
    /// Target sweep angular velocity in rad/s.
    pub sweep_velocity: f32,
    /// Consecutive stall samples required to confirm a mechanical wall hit.
    pub stall_confirm_samples: usize,
    /// Optional stall velocity threshold override in rad/s (`None` keeps calibrator default).
    pub stall_vel_threshold: Option<f32>,
    /// Maximum workspace radius searched during the sweep (rad).
    pub max_radius: f32,
}

#[cfg(feature = "kinematics-2dof")]
impl DcCalib2DConfig {
    /// Preset tuned for brushed DC joints with TMAG5273 sensors under PWM EMI.
    ///
    /// Noise/EMI under PWM (~0.3–0.5 deg over 32 ms ≈ 0.16–0.27 rad/s), so a
    /// `0.35 rad/s` threshold and `120` sample confirm window avoid false stalls.
    pub const fn for_dc() -> Self {
        Self {
            sweep_velocity: 0.8,
            stall_confirm_samples: 120,
            stall_vel_threshold: Some(0.35),
            max_radius: 2.0,
        }
    }

    /// Preset for brushless FOC joints (keeps the calibrator's default stall threshold).
    pub const fn for_foc() -> Self {
        Self {
            sweep_velocity: 0.8,
            stall_confirm_samples: 150,
            stall_vel_threshold: None,
            max_radius: 2.0,
        }
    }

    /// Select the preset matching `is_dc`.
    pub const fn for_motor_kind(is_dc: bool) -> Self {
        if is_dc {
            Self::for_dc()
        } else {
            Self::for_foc()
        }
    }
}

/// Host-testable runtime bookkeeping for an active 2-DOF calibration session.
///
/// Tracks the active motor pair, sensor mode, saved controller modes, freedrive
/// travel envelope, and ray-count change detection without touching HAL locks.
#[cfg(feature = "kinematics-2dof")]
#[derive(Debug, Clone, Copy)]
pub struct DcCalib2DRuntime {
    /// Currently active coupled motor index pair, if any.
    pub pair: Option<(usize, usize)>,
    /// Whether the active sweep uses a shared joint-space sensor.
    pub use_joint_sensor: bool,
    /// Saved pre-calibration controller modes for `(ia, ib)`.
    pub saved_mode: [DcCalibSavedMode; 2],
    /// Last published populated ray count for dirty-flag gating.
    pub last_pop: usize,
    /// Per-axis motor travel envelope tracked during freedrive.
    #[cfg(feature = "freedrive")]
    pub travel: DcFreedriveTravel,
}

#[cfg(feature = "kinematics-2dof")]
impl Default for DcCalib2DRuntime {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(feature = "kinematics-2dof")]
impl DcCalib2DRuntime {
    /// Create an idle 2-DOF calibration runtime state.
    pub const fn new() -> Self {
        Self {
            pair: None,
            use_joint_sensor: false,
            saved_mode: [
                DcCalibSavedMode {
                    torque_controller: TorqueControlType::voltage,
                    controller_mode: 0,
                },
                DcCalibSavedMode {
                    torque_controller: TorqueControlType::voltage,
                    controller_mode: 0,
                },
            ],
            last_pop: 0,
            #[cfg(feature = "freedrive")]
            travel: DcFreedriveTravel::new([0.0, 0.0]),
        }
    }

    /// Record the start of a perimeter sweep.
    pub fn start_sweep(
        &mut self,
        ia: usize,
        ib: usize,
        use_joint_sensor: bool,
        saved_mode: [DcCalibSavedMode; 2],
    ) {
        self.pair = Some((ia, ib));
        self.use_joint_sensor = use_joint_sensor;
        self.saved_mode = saved_mode;
        self.last_pop = 0;
    }

    /// Record the start of freedrive teach-and-trace recording.
    #[cfg(feature = "freedrive")]
    pub fn start_freedrive(&mut self, ia: usize, ib: usize, init_m: [f32; 2]) {
        self.pair = Some((ia, ib));
        self.travel = DcFreedriveTravel::new(init_m);
        self.last_pop = 0;
    }

    /// Clear active session state and return the pair if one was active.
    pub fn finish(&mut self) -> Option<(usize, usize)> {
        self.use_joint_sensor = false;
        self.pair.take()
    }

    /// Returns `true` when disabling `motor_idx` must abort an active scan/sweep.
    #[inline]
    pub fn should_abort_on_disable(
        &self,
        motor_idx: usize,
        enabled: bool,
        scan_or_sweep_active: bool,
    ) -> bool {
        !enabled
            && scan_or_sweep_active
            && self
                .pair
                .map(|(ia, ib)| motor_idx == ia || motor_idx == ib)
                .unwrap_or(false)
    }

    /// Record the latest populated ray count; returns `true` when the ray map changed.
    #[inline]
    pub fn mark_rays_updated(&mut self, populated: usize) -> bool {
        if populated != self.last_pop {
            self.last_pop = populated;
            true
        } else {
            false
        }
    }

    /// Handle pending 2-DOF calibration commands across all motors.
    ///
    /// Covers [`DcCalibCommandAction::StartPerimeterSweep`],
    /// [`DcCalibCommandAction::StartFreedrive`], [`DcCalibCommandAction::Abort`],
    /// [`DcCalibCommandAction::Reset`], and [`DcCalibCommandAction::FinishFreedrive`].
    #[allow(clippy::too_many_arguments)]
    pub fn handle_commands<'clk, S, D, CS, C, H, const N: usize, const LUT_N: usize>(
        &mut self,
        calib2d: &mut Autonomous2DCalibrator<LUT_N>,
        unwrap_2dof: &mut Unwrap2D,
        diff_tx: &CoupledDifferential,
        motors: &mut [DCMotor<'clk, S, D, CS, C>; N],
        motor_states: &mut [SharedServoState; N],
        sensor_map: &[u8; N],
        env: DcCalib2DEnv,
        clock: &C,
        host: &mut H,
    ) where
        S: Sensor<C>,
        D: DCDriver,
        CS: CurrentSense,
        C: Clock,
        H: DcCalib2DHost<LUT_N>,
    {
        for i in 0..N {
            let cmd = motor_states[i].calib_cmd;
            match classify_dc_calib_command(
                cmd,
                calib2d.is_star_scan_active(),
                calib2d.is_perimeter_sweep_active(),
                calib2d.is_freedrive_active(),
            ) {
                DcCalibCommandAction::StartPerimeterSweep => {
                    if let Some((ia, ib)) =
                        crate::resolve_2dof_pair(env.coupling_mask, N, Some(i))
                    {
                        let use_joint_sensor = sensor_map[ia] == sensor_map[ib];
                        let has_cs = if env.is_dc {
                            // Unipolar DRV8411A IPROPI current mirrors cannot regulate
                            // negative currents and calib_max_current (0.5 A) is below
                            // tendon/gearbox stiction; use symmetric voltage-mode probing.
                            false
                        } else {
                            [ia, ib].iter().all(|&idx| host.has_current_sense(idx))
                        };
                        let pair_cur = motor_states[ia]
                            .current_limit
                            .min(motor_states[ib].current_limit);
                        let pair_volt = motor_states[ia]
                            .voltage_limit
                            .min(motor_states[ib].voltage_limit);
                        let plan = plan_dc_calibration_probe(
                            pair_cur,
                            pair_volt,
                            has_cs,
                            env.calib_max_current_a,
                            env.calib_max_voltage_v,
                        );
                        let max_volt_v = plan.probe_voltage_v;
                        calib2d.config.probe_current_a = plan.probe_current_a;
                        calib2d.config.probe_voltage_v = plan.probe_voltage_v;
                        let probe_lim = if env.is_dc {
                            plan.probe_voltage_v
                        } else {
                            plan.probe_limit
                        };
                        let preset = DcCalib2DConfig::for_motor_kind(env.is_dc);
                        calib2d.config.probe_limit = probe_lim;
                        calib2d.config.sweep_velocity = preset.sweep_velocity;
                        calib2d.config.stall_confirm_samples = preset.stall_confirm_samples;
                        calib2d.config.max_radius = preset.max_radius;
                        if let Some(vel_thr) = preset.stall_vel_threshold {
                            calib2d.config.stall_vel_threshold = vel_thr;
                        }
                        unwrap_2dof.reset();
                        let init_m = [motors[ia].shaft_angle(), motors[ib].shaft_angle()];
                        let _ = calib2d.handle_command(CalibCommand::StartAutonomous2D);
                        if calib2d
                            .start_perimeter_sweep(init_m, clock.now_us())
                            .is_ok()
                        {
                            let saved = [
                                DcCalibSavedMode {
                                    torque_controller: motors[ia].torque_controller,
                                    controller_mode: motor_states[ia].controller_mode,
                                },
                                DcCalibSavedMode {
                                    torque_controller: motors[ib].torque_controller,
                                    controller_mode: motor_states[ib].controller_mode,
                                },
                            ];
                            self.start_sweep(ia, ib, use_joint_sensor, saved);
                            for &idx in &[ia, ib] {
                                enter_calibration_probe(
                                    &mut motors[idx],
                                    motor_states[idx].controller_mode,
                                    has_cs,
                                    DcProbeLimits::new(
                                        probe_lim,
                                        max_volt_v,
                                        env.calib_max_current_a,
                                    ),
                                );
                            }
                            host.on_sweep_started(ia, ib);
                            host.request_rw_sync();
                            motor_states[ia].enabled = true;
                            motor_states[ib].enabled = true;
                            motor_states[ia].controller_mode = MotionControlType::torque as u8;
                            motor_states[ib].controller_mode = MotionControlType::torque as u8;
                            motor_states[ia].target = 0.0;
                            motor_states[ib].target = 0.0;
                            host.log(format_args!("2D sweep ({}, {})", ia, ib));
                        } else {
                            host.clear_all_calib_cmds();
                            motor_states[i].calib_cmd = 0;
                        }
                    } else {
                        host.clear_all_calib_cmds();
                        motor_states[i].calib_cmd = 0;
                    }
                }
                DcCalibCommandAction::StartFreedrive => {
                    #[cfg(feature = "freedrive")]
                    if let Some((ia, ib)) =
                        crate::resolve_2dof_pair(env.coupling_mask, N, Some(i))
                    {
                        let init_m = [motors[ia].shaft_angle(), motors[ib].shaft_angle()];
                        let j0 = diff_tx.forward(&init_m);
                        let _ = calib2d.handle_command(CalibCommand::StartFreedrive2D);
                        calib2d.start_freedrive(j0);
                        self.start_freedrive(ia, ib, init_m);
                        host.on_freedrive_started(ia, ib, j0);
                        motor_states[ia].enabled = false;
                        motor_states[ib].enabled = false;
                        host.log(format_args!("2D freedrive started on ({}, {})", ia, ib));
                    } else {
                        host.clear_all_calib_cmds();
                        motor_states[i].calib_cmd = 0;
                    }
                    #[cfg(not(feature = "freedrive"))]
                    {
                        host.clear_all_calib_cmds();
                        motor_states[i].calib_cmd = 0;
                    }
                }
                DcCalibCommandAction::Abort | DcCalibCommandAction::Reset => {
                    let _ = calib2d.handle_command(if cmd == 2 {
                        CalibCommand::Abort
                    } else {
                        CalibCommand::Reset
                    });
                    if let Some((ia, ib)) = self.finish() {
                        abort_2dof_pair(motors, motor_states, ia, ib, self.saved_mode, host);
                    }
                    host.clear_all_calib_cmds();
                    motor_states[i].calib_cmd = 0;
                    host.log(format_args!("2D calibration aborted"));
                }
                DcCalibCommandAction::FinishFreedrive => {
                    #[cfg(feature = "freedrive")]
                    if let Some((ia, ib)) = self.finish() {
                        let travel = self.travel.travel();
                        let m_zero = [motors[ia].shaft_angle(), motors[ib].shaft_angle()];
                        let res = calib2d.finish_freedrive(m_zero, false, travel);
                        let req_save = host.on_apply_result(&res);
                        host.request_rw_sync();
                        if req_save {
                            host.request_flash_save();
                        }
                        motor_states[i].calib_cmd = 0;
                        host.log(format_args!("2D freedrive saved"));
                    }
                    #[cfg(not(feature = "freedrive"))]
                    {
                        motor_states[i].calib_cmd = 0;
                    }
                }
                DcCalibCommandAction::None => {}
            }
        }
    }

    /// Abort an active 2-DOF scan or perimeter sweep if `motor_idx` was disabled.
    #[allow(clippy::too_many_arguments)]
    pub fn abort_on_disable_if_needed<'clk, S, D, CS, C, H, const N: usize, const LUT_N: usize>(
        &mut self,
        calib2d: &mut Autonomous2DCalibrator<LUT_N>,
        motors: &mut [DCMotor<'clk, S, D, CS, C>; N],
        motor_states: &mut [SharedServoState; N],
        motor_idx: usize,
        enabled: bool,
        host: &mut H,
    ) where
        S: Sensor<C>,
        D: DCDriver,
        CS: CurrentSense,
        C: Clock,
        H: DcCalib2DHost<LUT_N>,
    {
        if self.should_abort_on_disable(
            motor_idx,
            enabled,
            calib2d.is_star_scan_active() || calib2d.is_perimeter_sweep_active(),
        ) {
            let _ = calib2d.handle_command(CalibCommand::Abort);
            if let Some((ia, ib)) = self.finish() {
                abort_2dof_pair(motors, motor_states, ia, ib, self.saved_mode, host);
            }
            host.request_rw_sync();
            host.log(format_args!("2D calibration aborted by disable"));
        }
    }

    /// Execute one control tick of an active perimeter sweep or freedrive session.
    ///
    /// Returns `true` if a 2-DOF calibration routine handled this tick (caller
    /// should skip normal 1-DOF calibration / motor stepping).
    #[allow(clippy::too_many_arguments)]
    pub fn step_active<
        'clk,
        S,
        D,
        CS,
        C,
        H,
        const N: usize,
        const LUT_N: usize,
        const S_LUT_N: usize,
    >(
        &mut self,
        calib2d: &mut Autonomous2DCalibrator<LUT_N>,
        unwrap_2dof: &mut Unwrap2D,
        two_dof_angles: &mut [f32; 2],
        diff_tx: &CoupledDifferential,
        motors: &mut [DCMotor<'clk, S, D, CS, C>; N],
        motor_states: &[SharedServoState; N],
        sensor_luts: &[SensorLut1D<S_LUT_N>; 4],
        clamped_targets: &[f32; N],
        last_currents_a: &[f32; N],
        is_dc: bool,
        clock: &C,
        host: &mut H,
    ) -> bool
    where
        S: Sensor<C>,
        D: DCDriver,
        CS: CurrentSense,
        C: Clock,
        H: DcCalib2DHost<LUT_N>,
        DCMotor<'clk, S, D, CS, C>: crate::kinematics::actuator::motor::MotorControl<C>,
    {
        if calib2d.is_perimeter_sweep_active() {
            if let Some((ia, ib)) = self.pair {
                let cur_j = if self.use_joint_sensor {
                    *two_dof_angles
                } else {
                    diff_tx.forward(&[motors[ia].shaft_angle(), motors[ib].shaft_angle()])
                };
                // Tap detection inputs: measured pair currents plus the per-motor
                // active current limits (probe ceiling while a sweep is active).
                // No current sense on either axis selects angle-only tap mode.
                let has_cs_pair = if is_dc {
                    false
                } else {
                    host.has_current_sense(ia) && host.has_current_sense(ib)
                };
                let calib_currents = [last_currents_a[ia], last_currents_a[ib]];
                let calib_current_limits = if has_cs_pair {
                    [motors[ia].current_limit, motors[ib].current_limit]
                } else {
                    [0.0, 0.0]
                };
                let step_res = {
                    let (m1, m2) = crate::split_pair_mut(motors, ia, ib);
                    calib2d.step_perimeter_sweep(
                        m1,
                        m2,
                        cur_j,
                        calib_currents,
                        calib_current_limits,
                        clock,
                        self.use_joint_sensor,
                    )
                };
                match step_res {
                    Ok(None) => {
                        let progress = calib2d.progress;
                        let pop = calib2d.sweep_populated_count();
                        let rays_dirty = self.mark_rays_updated(pop as usize);
                        let rays = if rays_dirty {
                            Some((calib2d.sweep_center(), calib2d.sweep_r_max()))
                        } else {
                            None
                        };
                        host.on_rays_progress(progress, rays);
                        if rays_dirty {
                            host.request_rw_sync();
                        }
                    }
                    Ok(Some(res)) => {
                        let mode_a = restore_calibration_probe(
                            &mut motors[ia],
                            self.saved_mode[0],
                            motor_states[ia].current_limit,
                        );
                        host.on_restore_motor(ia, mode_a);
                        let mode_b = restore_calibration_probe(
                            &mut motors[ib],
                            self.saved_mode[1],
                            motor_states[ib].current_limit,
                        );
                        host.on_restore_motor(ib, mode_b);
                        host.on_pair_zero_targets(ia, ib);
                        let req_save = host.on_apply_result(&res);
                        host.request_rw_sync();
                        if req_save {
                            host.request_flash_save();
                        }
                        if res.boundary.fits_within_pi() {
                            *two_dof_angles =
                                unwrap_2dof.update_anchored(*two_dof_angles, res.boundary.center);
                        }
                        self.finish();
                        host.log(format_args!("2D perimeter-sweep done"));
                    }
                    Err(_) => {
                        let mode_a = restore_calibration_probe(
                            &mut motors[ia],
                            self.saved_mode[0],
                            motor_states[ia].current_limit,
                        );
                        host.on_restore_motor(ia, mode_a);
                        let mode_b = restore_calibration_probe(
                            &mut motors[ib],
                            self.saved_mode[1],
                            motor_states[ib].current_limit,
                        );
                        host.on_restore_motor(ib, mode_b);
                        host.clear_all_calib_cmds();
                        self.finish();
                        host.log(format_args!("2D perimeter-sweep error"));
                    }
                }
                for k in 0..N {
                    if k != ia && k != ib {
                        let motor_target = non_pair_motor_target(
                            motors[k].controller,
                            &sensor_luts[k.min(3)],
                            clamped_targets[k],
                            motor_states[k].zero_offset,
                        );
                        motors[k].move_motor(motor_target);
                    }
                }
            }
            true
        } else if calib2d.is_freedrive_active() {
            #[cfg(feature = "freedrive")]
            if let Some((ia, ib)) = self.pair {
                let ma = [motors[ia].shaft_angle(), motors[ib].shaft_angle()];
                self.travel.observe(ma);
                calib2d.sample_freedrive(diff_tx.forward(&ma));
                let cnt = calib2d.freedrive_populated_count();
                let rays_dirty = self.mark_rays_updated(cnt as usize);
                let rays = if rays_dirty {
                    Some((calib2d.freedrive_center(), calib2d.freedrive_r_max()))
                } else {
                    None
                };
                host.on_rays_progress(cnt, rays);
                if rays_dirty {
                    host.request_rw_sync();
                }
                for k in 0..N {
                    if k != ia && k != ib {
                        let motor_target = non_pair_motor_target(
                            motors[k].controller,
                            &sensor_luts[k.min(3)],
                            clamped_targets[k],
                            motor_states[k].zero_offset,
                        );
                        motors[k].move_motor(motor_target);
                    }
                }
            }
            #[cfg(feature = "freedrive")]
            {
                true
            }
            #[cfg(not(feature = "freedrive"))]
            {
                false
            }
        } else {
            false
        }
    }
}

/// Board/runtime environment passed to [`DcCalib2DRuntime::handle_commands`].
#[cfg(feature = "kinematics-2dof")]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcCalib2DEnv {
    /// True for brushed DC motors (voltage-mode probing and DC stall preset).
    pub is_dc: bool,
    /// Board-level maximum calibration current ceiling (A).
    pub calib_max_current_a: f32,
    /// Board-level maximum calibration voltage ceiling (V).
    pub calib_max_voltage_v: f32,
    /// Bitmask of motors coupled into the 2-DOF differential.
    pub coupling_mask: u8,
}

/// Side-effect abstraction required by [`DcCalib2DRuntime`] orchestration methods.
///
/// Mirrors the narrow I/O trait pattern used by
/// [`crate::motor::sensorless_bench::SensorlessBenchIo`] so firmware runners only
/// wire shared-state locks, RW sync/flash flags, and logging.
#[cfg(feature = "kinematics-2dof")]
pub trait DcCalib2DHost<const LUT_N: usize> {
    /// Return whether motor `idx` has an active current sense channel.
    fn has_current_sense(&self, idx: usize) -> bool;
    /// Publish that a perimeter sweep started on `(ia, ib)`.
    fn on_sweep_started(&mut self, ia: usize, ib: usize);
    /// Publish that freedrive recording started on `(ia, ib)` centered at `center`.
    fn on_freedrive_started(&mut self, _ia: usize, _ib: usize, _center: [f32; 2]) {}
    /// Publish progress and optional updated boundary rays for sweep/freedrive.
    fn on_rays_progress(&mut self, progress: u8, rays: Option<([f32; 2], &[f32; LUT_N])>);
    /// Publish that an aborted pair's progress/enables/commands were cleared.
    fn on_pair_aborted(&mut self, ia: usize, ib: usize);
    /// Zero the shared targets for `(ia, ib)` after a successful sweep.
    fn on_pair_zero_targets(&mut self, ia: usize, ib: usize);
    /// Apply a completed [`Calib2DResult`] to shared state, boundary LUT, and assembly.
    /// Returns `true` if a flash save should be requested.
    fn on_apply_result(&mut self, result: &Calib2DResult<LUT_N>) -> bool;
    /// Publish that motor `idx` was restored from probe mode (`enabled = false`).
    fn on_restore_motor(&mut self, idx: usize, controller_mode: u8);
    /// Clear `calib_cmd` on every motor in shared state and schedule an RW sync.
    fn clear_all_calib_cmds(&mut self);
    /// Request an asynchronous read/write control-table sync.
    fn request_rw_sync(&mut self);
    /// Request persisting the updated configuration to non-volatile storage.
    fn request_flash_save(&mut self);
    /// Emit a diagnostic log line.
    fn log(&mut self, args: core::fmt::Arguments<'_>);
}

/// Abort a coupled 2-DOF calibration pair, restoring both motors from probe mode
/// and clearing enable/command state both locally and via `host`.
#[cfg(feature = "kinematics-2dof")]
pub fn abort_2dof_pair<'clk, S, D, CS, C, H, const N: usize, const LUT_N: usize>(
    motors: &mut [DCMotor<'clk, S, D, CS, C>; N],
    motor_states: &mut [SharedServoState; N],
    ia: usize,
    ib: usize,
    saved: [DcCalibSavedMode; 2],
    host: &mut H,
) where
    S: Sensor<C>,
    D: DCDriver,
    CS: CurrentSense,
    C: Clock,
    H: DcCalib2DHost<LUT_N>,
{
    let mode_a = restore_calibration_probe(&mut motors[ia], saved[0], motor_states[ia].current_limit);
    host.on_restore_motor(ia, mode_a);
    let mode_b = restore_calibration_probe(&mut motors[ib], saved[1], motor_states[ib].current_limit);
    host.on_restore_motor(ib, mode_b);
    host.on_pair_aborted(ia, ib);
    motor_states[ia].enabled = false;
    motor_states[ib].enabled = false;
    motor_states[ia].controller_mode = saved[0].controller_mode;
    motor_states[ib].controller_mode = saved[1].controller_mode;
    motor_states[ia].calib_cmd = 0;
    motor_states[ib].calib_cmd = 0;
}

/// Compute the shaft-space target for a motor not participating in the active
/// 2-DOF calibration pair (applying inverse sensor LUT only in angle mode).
#[inline]
pub fn non_pair_motor_target<const N: usize>(
    controller: crate::motor::enums::MotionControlType,
    lut: &crate::sensors::lut::SensorLut1D<N>,
    clamped_target: f32,
    zero_offset: f32,
) -> f32 {
    if controller == crate::motor::enums::MotionControlType::angle {
        lut.inverse(clamped_target + zero_offset)
    } else {
        clamped_target
    }
}

/// Side-effect abstraction required by 1-DOF limit-discovery orchestration helpers.
#[cfg(feature = "kinematics")]
pub trait DcLimitCalibHost {
    /// Publish that 1-DOF limit discovery started on motor `idx`
    /// (`calib_cmd = 0`, `enabled = true`, `controller_mode = velocity`).
    fn on_started(&mut self, idx: usize);
    /// Publish that 1-DOF limit discovery was aborted on motor `idx`
    /// (`calib_cmd = 0`, `enabled = false`, restored `controller_mode`).
    fn on_aborted(&mut self, idx: usize, controller_mode: u8);
    /// Publish completed limits `(min_p, max_p)` on motor `idx`.
    /// `controller_mode` is `Some(mode)` when restored from saved probe state,
    /// or `None` when no saved mode was recorded and the motor was disabled directly.
    fn on_completed(&mut self, idx: usize, min_p: f32, max_p: f32, controller_mode: Option<u8>);
    /// Publish a failed 1-DOF limit discovery on motor `idx`.
    /// `controller_mode` is `Some(mode)` when restored from saved probe state,
    /// or `None` when no saved mode was recorded and the motor was disabled directly.
    fn on_error(&mut self, idx: usize, controller_mode: Option<u8>);
    /// Request an asynchronous read/write control-table sync.
    fn request_rw_sync(&mut self);
    /// Request persisting the updated limits to non-volatile storage.
    fn request_flash_save(&mut self);
}

/// Handle pending 1-DOF limit-discovery commands (`calib_cmd == 1` start,
/// `calib_cmd == 2 | 8` abort) for motor `idx`.
///
/// Uses [`plan_dc_calibration_probe`], [`enter_calibration_probe`], and
/// [`restore_calibration_probe`] to mirror the DC runner's exact probe setup
/// and teardown semantics. Returns `true` if a command transition occurred.
#[cfg(feature = "kinematics")]
#[allow(clippy::too_many_arguments)]
pub fn handle_1dof_calib_commands<'clk, S, D, CS, C, H>(
    idx: usize,
    calibrator: &mut AutonomousCalibrator,
    saved_mode: &mut Option<DcCalibSavedMode>,
    motor: &mut DCMotor<'clk, S, D, CS, C>,
    state: &mut SharedServoState,
    has_current_sense: bool,
    calib_max_current_a: f32,
    calib_max_voltage_v: f32,
    clock: &C,
    host: &mut H,
) -> bool
where
    S: Sensor<C>,
    D: DCDriver,
    CS: CurrentSense,
    C: Clock,
    H: DcLimitCalibHost,
{
    if state.calib_cmd == 1 && !calibrator.is_discovering_limits() {
        let plan = plan_dc_calibration_probe(
            state.current_limit,
            state.voltage_limit,
            has_current_sense,
            calib_max_current_a,
            calib_max_voltage_v,
        );
        calibrator.config.probe_current_a = plan.probe_current_a;
        calibrator.config.probe_voltage_v = plan.probe_voltage_v;
        calibrator.config.use_voltage_probe = !has_current_sense;
        calibrator.config.probe_limit = if !has_current_sense {
            plan.probe_voltage_v
        } else {
            plan.probe_limit
        };
        let saved = enter_calibration_probe(
            motor,
            state.controller_mode,
            has_current_sense,
            DcProbeLimits::new(
                calibrator.config.probe_limit,
                plan.probe_voltage_v,
                calib_max_current_a,
            ),
        );
        if !has_current_sense {
            motor.controller = MotionControlType::torque;
            state.controller_mode = MotionControlType::torque as u8;
            // Match the proven 2-DOF DC preset so TMAG5273 angle quantization
            // noise doesn't prevent stall confirmation at a hard stop.
            calibrator.config.stall_vel_threshold = 0.35;
            calibrator.config.stall_confirm_samples = 120;
        } else {
            state.controller_mode = MotionControlType::velocity as u8;
        }
        *saved_mode = Some(saved);
        calibrator.start_discover_limits(clock.now_us());
        host.on_started(idx);
        state.calib_cmd = 0;
        state.enabled = true;
        host.request_rw_sync();
        true
    } else if (state.calib_cmd == 2 || state.calib_cmd == 8) && calibrator.is_discovering_limits() {
        calibrator.abort();
        let mode = if let Some(saved) = saved_mode.take() {
            let restored = restore_calibration_probe(motor, saved, state.current_limit);
            state.controller_mode = restored;
            restored
        } else {
            motor.disable();
            state.controller_mode
        };
        host.on_aborted(idx, mode);
        state.calib_cmd = 0;
        state.enabled = false;
        host.request_rw_sync();
        true
    } else {
        false
    }
}

/// Advance one control tick of an active 1-DOF limit-discovery sweep on motor `idx`.
///
/// Handles `Ok(None)`, `Ok(Some((min_p, max_p)))`, and `Err(_)` from
/// [`AutonomousCalibrator::step_discover_limits`]. Returns `true` if the
/// calibrator was active and consumed this tick.
#[cfg(feature = "kinematics")]
pub fn step_1dof_limit_discovery<'clk, S, D, CS, C, H>(
    idx: usize,
    calibrator: &mut AutonomousCalibrator,
    saved_mode: &mut Option<DcCalibSavedMode>,
    motor: &mut DCMotor<'clk, S, D, CS, C>,
    normal_current_limit: f32,
    clock: &C,
    host: &mut H,
) -> bool
where
    S: Sensor<C>,
    D: DCDriver,
    CS: CurrentSense,
    C: Clock,
    DCMotor<'clk, S, D, CS, C>: crate::kinematics::actuator::motor::MotorControl<C>,
    H: DcLimitCalibHost,
{
    if !calibrator.is_discovering_limits() {
        return false;
    }
    match calibrator.step_discover_limits(motor, clock) {
        Ok(None) => {}
        Ok(Some((min_p, max_p))) => {
            let restored = if let Some(saved) = saved_mode.take() {
                Some(restore_calibration_probe(motor, saved, normal_current_limit))
            } else {
                motor.disable();
                None
            };
            host.on_completed(idx, min_p, max_p, restored);
            host.request_rw_sync();
            host.request_flash_save();
        }
        Err(_) => {
            let restored = if let Some(saved) = saved_mode.take() {
                Some(restore_calibration_probe(motor, saved, normal_current_limit))
            } else {
                motor.disable();
                None
            };
            host.on_error(idx, restored);
            host.request_rw_sync();
        }
    }
    true
}

/// Decision returned by [`evaluate_pwm_freq_change`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PwmFreqDecision {
    /// Desired frequency already matches the active frequency.
    Unchanged,
    /// At least one motor is armed; revert the control-table value to `active_hz`.
    RejectArmed(u32),
    /// All motors are disarmed; safe to apply the new PWM frequency (Hz).
    Apply(u32),
}

/// Guard runtime PWM frequency changes so timers are only reconfigured while
/// all motors are disarmed.
#[inline]
pub const fn evaluate_pwm_freq_change(
    desired_hz: u32,
    active_hz: u32,
    any_armed: bool,
) -> PwmFreqDecision {
    if desired_hz == active_hz {
        PwmFreqDecision::Unchanged
    } else if any_armed {
        PwmFreqDecision::RejectArmed(active_hz)
    } else {
        PwmFreqDecision::Apply(desired_hz)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control_table::error_flags;
    #[cfg(feature = "kinematics-2dof")]
    use crate::kinematics::{
        BoundaryLut2D, Calib2DResult, DcRunnerState, HomingMode, KinematicsConfig,
        SharedServoDefaults,
    };
    use crate::motor::dc::DummyCurrentSense;
    use crate::motor::dc::DummySensor;
    use crate::motor::enums::MotionControlType;
    use crate::safety::SafetyConfig;
    use crate::traits::driver::DCDriverParams;
    use core::cell::Cell;

    struct TestClock {
        us: Cell<u32>,
    }

    impl TestClock {
        const fn new() -> Self {
            Self { us: Cell::new(0) }
        }
    }

    impl Clock for TestClock {
        fn now_us(&self) -> u32 {
            self.us.get()
        }
    }

    struct MockDCDriver {
        params: DCDriverParams,
        enabled: bool,
    }

    impl MockDCDriver {
        fn new() -> Self {
            let mut params = DCDriverParams::new();
            params.initialized = true;
            params.voltage_power_supply = 12.0;
            params.voltage_limit = 12.0;
            Self {
                params,
                enabled: false,
            }
        }
    }

    impl DCDriver for MockDCDriver {
        fn init(&mut self) -> Result<(), ()> {
            self.params.initialized = true;
            Ok(())
        }

        fn enable(&mut self) {
            self.enabled = true;
        }

        fn disable(&mut self) {
            self.enabled = false;
        }

        fn set_pwm(&mut self, _voltage: f32) {}

        fn params(&self) -> &DCDriverParams {
            &self.params
        }

        fn params_mut(&mut self) -> &mut DCDriverParams {
            &mut self.params
        }
    }

    type TestMotor<'a> =
        DCMotor<'a, DummySensor<TestClock>, MockDCDriver, DummyCurrentSense, TestClock>;

    #[test]
    fn current_sense_probe_sets_fast_pid_and_captures_mode() {
        let clock = TestClock::new();
        let mut motor: TestMotor<'_> = DCMotor::new(&clock);
        motor.link_driver(MockDCDriver::new());
        motor.torque_controller = TorqueControlType::voltage;
        motor.current_limit = 1.5;

        let saved = enter_calibration_probe(&mut motor, 2, true, DcProbeLimits::new(0.4, 4.8, 0.5));

        assert_eq!(saved.torque_controller, TorqueControlType::voltage);
        assert_eq!(saved.controller_mode, 2);
        assert_eq!(motor.torque_controller, TorqueControlType::dc_current);
        assert_eq!(motor.current_limit, 0.4);
        assert_eq!(motor.PID_current_q.p(), 12.0);
        assert_eq!(motor.PID_current_q.i(), 150.0);
        assert_eq!(motor.PID_current_q.limit(), 4.8);
    }

    #[test]
    fn voltage_only_probe_uses_probe_limit_as_voltage() {
        let clock = TestClock::new();
        let mut motor: TestMotor<'_> = DCMotor::new(&clock);
        motor.link_driver(MockDCDriver::new());
        motor.torque_controller = TorqueControlType::dc_current;

        let saved =
            enter_calibration_probe(&mut motor, 3, false, DcProbeLimits::new(0.3, 4.8, 0.5));

        assert_eq!(saved.torque_controller, TorqueControlType::dc_current);
        assert_eq!(motor.torque_controller, TorqueControlType::voltage);
        assert_eq!(motor.voltage_limit, 0.3);
    }

    #[test]
    fn restore_probe_reinstates_saved_controller_and_limit() {
        let clock = TestClock::new();
        let mut motor: TestMotor<'_> = DCMotor::new(&clock);
        motor.link_driver(MockDCDriver::new());
        motor.torque_controller = TorqueControlType::dc_current;
        let saved = DcCalibSavedMode {
            torque_controller: TorqueControlType::dc_current,
            controller_mode: 1,
        };

        motor.enable();
        let mode = restore_calibration_probe(&mut motor, saved, 2.0);

        assert_eq!(mode, 1);
        assert_eq!(motor.torque_controller, TorqueControlType::dc_current);
        assert_eq!(motor.current_limit, 2.0);
        assert_eq!(motor.enabled, 0);
    }

    fn supervisor() -> SafetySupervisor {
        let mut cfg = SafetyConfig::default();
        cfg.i_peak_max = 1.0;
        cfg.voltage_limit = 12.0;
        SafetySupervisor::new(cfg)
    }

    fn input() -> SafetyInput {
        SafetyInput {
            enabled: true,
            control_mode: MotionControlType::torque,
            target: 0.0,
            bus_voltage: 12.0,
            ..SafetyInput::default()
        }
    }

    #[test]
    fn current_probe_clamps_voltage_current_and_pid_limit() {
        let mut sup = supervisor();
        let state = DcSupervisorState {
            current_limit: 1.5,
            probe_limit: Some(0.4),
            has_current_sense: true,
            calib_max_voltage_v: 4.8,
            calib_max_current_a: 0.5,
        };

        let out = step_supervisor(&mut sup, &input(), state);

        assert!(out.probe_active);
        assert!(!out.disarm);
        assert!(out.effective_voltage_limit <= 4.8);
        assert_eq!(out.effective_current_limit, 0.4);
        assert_eq!(out.current_pid_limit, Some(out.effective_voltage_limit));
    }

    #[test]
    fn voltage_probe_clamps_voltage_only() {
        let mut sup = supervisor();
        let state = DcSupervisorState {
            current_limit: 1.5,
            probe_limit: Some(0.3),
            has_current_sense: false,
            calib_max_voltage_v: 4.8,
            calib_max_current_a: 0.5,
        };

        let out = step_supervisor(&mut sup, &input(), state);

        assert!(out.probe_active);
        assert!(out.effective_voltage_limit <= 0.3);
        assert_eq!(out.effective_current_limit, 1.5);
        assert_eq!(out.current_pid_limit, None);
    }

    #[test]
    fn overcurrent_trips_disarm_and_fault_flags() {
        let mut sup = supervisor();
        let mut sample = input();
        sample.current_a = 5.0;
        let state = DcSupervisorState {
            current_limit: 1.5,
            probe_limit: None,
            has_current_sense: true,
            calib_max_voltage_v: 4.8,
            calib_max_current_a: 0.5,
        };

        let mut out = step_supervisor(&mut sup, &sample, state);
        for _ in 0..3 {
            out = step_supervisor(&mut sup, &sample, state);
        }

        assert!(out.disarm);
        assert_ne!(out.fault_flags & error_flags::OVERCURRENT, 0);
        assert!(!out.probe_active);
    }

    #[test]
    fn probe_plan_clamps_to_calibration_envelope_with_current_sense() {
        let plan = plan_dc_calibration_probe(2.0, 12.0, true, 0.5, 4.8);
        assert_eq!(plan.probe_current_a, 0.5);
        assert_eq!(plan.probe_voltage_v, 4.8);
        assert_eq!(plan.probe_limit, 0.5);

        let plan = plan_dc_calibration_probe(0.2, 3.0, true, 0.5, 4.8);
        assert_eq!(plan.probe_limit, 0.2);

        // Current-sense floor: a near-zero limit still probes at 0.05 A.
        let plan = plan_dc_calibration_probe(0.0, 3.0, true, 0.5, 4.8);
        assert_eq!(plan.probe_limit, 0.05);
    }

    #[test]
    fn probe_plan_voltage_fallback_uses_eighty_percent_with_floor() {
        let plan = plan_dc_calibration_probe(2.0, 12.0, false, 0.5, 4.8);
        assert_eq!(plan.probe_current_a, 0.5);
        assert_eq!(plan.probe_voltage_v, 4.8);
        // (4.8 * 0.8).min(4.8).max(0.5) == 3.84
        assert!((plan.probe_limit - 3.84).abs() < 1e-6);

        // Voltage floor: tiny rails still probe at 0.5 V.
        let plan = plan_dc_calibration_probe(2.0, 0.1, false, 0.5, 4.8);
        assert_eq!(plan.probe_limit, 0.5);
    }

    #[test]
    fn calib_command_classification_matches_supervisor_guards() {
        // Starts only while idle.
        assert_eq!(
            classify_dc_calib_command(9, false, false, false),
            DcCalibCommandAction::StartPerimeterSweep
        );
        assert_eq!(
            classify_dc_calib_command(10, false, false, false),
            DcCalibCommandAction::StartFreedrive
        );
        assert_eq!(
            classify_dc_calib_command(9, true, false, false),
            DcCalibCommandAction::None
        );
        assert_eq!(
            classify_dc_calib_command(10, false, true, false),
            DcCalibCommandAction::None
        );
        // Abort / reset only while a routine is active.
        assert_eq!(
            classify_dc_calib_command(2, false, true, false),
            DcCalibCommandAction::Abort
        );
        assert_eq!(
            classify_dc_calib_command(8, false, false, true),
            DcCalibCommandAction::Reset
        );
        assert_eq!(
            classify_dc_calib_command(2, false, false, false),
            DcCalibCommandAction::None
        );
        // Finish only from freedrive.
        assert_eq!(
            classify_dc_calib_command(7, false, false, true),
            DcCalibCommandAction::FinishFreedrive
        );
        assert_eq!(
            classify_dc_calib_command(7, false, true, false),
            DcCalibCommandAction::None
        );
        // 1-DOF and unknown codes are not 2-DOF actions.
        assert_eq!(
            classify_dc_calib_command(1, false, false, false),
            DcCalibCommandAction::None
        );
        assert_eq!(
            classify_dc_calib_command(0xFF, false, false, false),
            DcCalibCommandAction::None
        );
    }

    #[test]
    fn freedrive_travel_tracks_envelope_and_span() {
        let mut travel = DcFreedriveTravel::new([0.5, -1.0]);
        assert_eq!(travel.travel(), [0.0, 0.0]);
        travel.observe([1.5, -2.0]);
        travel.observe([-0.5, 0.25]);
        travel.observe([0.5, -1.0]);
        assert_eq!(travel.min, [-0.5, -2.0]);
        assert_eq!(travel.max, [1.5, 0.25]);
        assert_eq!(travel.travel(), [2.0, 2.25]);
    }

    #[cfg(feature = "kinematics-2dof")]
    fn calib2d_state() -> DcRunnerState<2, 2, KinematicsConfig<4>> {
        DcRunnerState::<2, 2, KinematicsConfig<4>>::new_with_config(
            SharedServoDefaults::default(),
            0x03,
            [0, 1],
            ["alpha", "beta"],
            KinematicsConfig::<4>::default(),
        )
    }

    #[cfg(feature = "kinematics-2dof")]
    #[test]
    fn calib2d_result_updates_config_progress_and_boundary() {
        let mut state = calib2d_state();
        state.motors[0].calib_cmd = 9;
        state.motors[1].calib_cmd = 9;
        let boundary = BoundaryLut2D::<4>::new([0.3, -0.2], [1.0, 1.1, 1.2, 1.3], 0.05);
        let result = Calib2DResult::<4> {
            boundary,
            homing_mode: HomingMode::CornerAtBoot,
            m_zero: [0.11, -0.22],
            corner_phi: 0.7,
            corner_stop: [0.8, 0.9],
            max_motor_travel: [5.0, 5.5],
            diff_matrix: Some([[1.0, -1.0], [0.5, 0.5]]),
            degraded: false,
        };
        let mut lut = BoundaryLut2D::<4>::disabled();

        let applied = apply_calib2d_result(&mut state, &mut lut, &result);

        assert!(applied.request_flash_save);
        assert_eq!(applied.joint_targets, [0.3, -0.2]);
        assert_eq!(state.joint_targets, [0.3, -0.2]);
        assert_eq!(state.calib_2d_progress, 4);
        assert!(state.kin.boundary_enabled);
        assert_eq!(state.kin.homing_mode, 1);
        assert_eq!(state.kin.boundary_center, [0.3, -0.2]);
        assert_eq!(state.kin.boundary_margin, 0.05);
        assert_eq!(state.kin.boundary_r_max, [1.0, 1.1, 1.2, 1.3]);
        assert_eq!(state.kin.m_zero, [0.11, -0.22]);
        assert_eq!(state.kin.corner_phi, 0.7);
        assert_eq!(state.kin.corner_stop, [0.8, 0.9]);
        assert_eq!(state.kin.diff_matrix, [1.0, -1.0, 0.5, 0.5]);
        assert_eq!(lut.center, [0.3, -0.2]);
        assert_eq!(lut.margin, 0.05);
        assert!(lut.enabled);
        assert!(state.motors.iter().all(|m| m.calib_cmd == 0));
    }

    #[cfg(feature = "kinematics-2dof")]
    #[test]
    fn calib2d_result_without_diff_matrix_keeps_configured_matrix() {
        let mut state = calib2d_state();
        state.kin.diff_matrix = [0.25, 0.5, -0.25, 1.5];
        let result = Calib2DResult::<4> {
            boundary: BoundaryLut2D::<4>::new([1.0, 2.0], [0.5; 4], 0.01),
            homing_mode: HomingMode::AbsoluteOnce,
            m_zero: [0.0, 0.0],
            corner_phi: 0.0,
            corner_stop: [0.0, 0.0],
            max_motor_travel: [0.0, 0.0],
            diff_matrix: None,
            degraded: false,
        };
        let mut lut = BoundaryLut2D::<4>::disabled();

        let applied = apply_calib2d_result(&mut state, &mut lut, &result);

        assert_eq!(applied.joint_targets, [1.0, 2.0]);
        assert_eq!(state.kin.diff_matrix, [0.25, 0.5, -0.25, 1.5]);
        assert_eq!(state.kin.homing_mode, 0);
        assert_eq!(state.kin.boundary_r_max, [0.5; 4]);
    }

    #[cfg(feature = "kinematics-2dof")]
    #[test]
    fn calib2d_config_and_runtime_lifecycle() {
        let dc = DcCalib2DConfig::for_motor_kind(true);
        assert_eq!(dc.stall_confirm_samples, 120);
        assert_eq!(dc.stall_vel_threshold, Some(0.35));
        let foc = DcCalib2DConfig::for_motor_kind(false);
        assert_eq!(foc.stall_confirm_samples, 150);
        assert_eq!(foc.stall_vel_threshold, None);

        let mut rt = DcCalib2DRuntime::new();
        assert_eq!(rt.pair, None);
        assert!(!rt.should_abort_on_disable(0, false, true));

        let saved = [
            DcCalibSavedMode {
                torque_controller: TorqueControlType::voltage,
                controller_mode: 2,
            },
            DcCalibSavedMode {
                torque_controller: TorqueControlType::foc_current,
                controller_mode: 1,
            },
        ];
        rt.start_sweep(0, 1, true, saved);
        assert!(rt.should_abort_on_disable(1, false, true));
        assert!(!rt.should_abort_on_disable(2, false, true));
        assert!(!rt.should_abort_on_disable(0, true, true));
        assert!(rt.mark_rays_updated(3));
        assert!(!rt.mark_rays_updated(3));
        assert_eq!(rt.finish(), Some((0, 1)));
        assert!(!rt.use_joint_sensor);

        #[cfg(feature = "freedrive")]
        {
            rt.start_freedrive(1, 2, [0.5, -0.5]);
            rt.travel.observe([1.5, 0.25]);
            assert_eq!(rt.travel.travel(), [1.0, 0.75]);
            assert_eq!(rt.finish(), Some((1, 2)));
        }
    }

    #[test]
    fn non_pair_motor_target_applies_inverse_lut_only_in_angle_mode() {
        use crate::motor::enums::MotionControlType;
        use crate::sensors::lut::SensorLut1D;
        let mut lut = SensorLut1D::<4>::disabled();
        assert!(lut.set_knot(0, 0.0, 0.0));
        assert!(lut.set_knot(1, 1.0, 2.0));
        lut.set_enabled(true);

        let ang_t = non_pair_motor_target(MotionControlType::angle, &lut, 0.8, 0.2);
        assert!((ang_t - 0.5).abs() < 1e-4, "expected 0.5, got {ang_t}");
        let vel_t = non_pair_motor_target(MotionControlType::velocity, &lut, 0.8, 0.2);
        assert_eq!(vel_t, 0.8);
    }

    #[cfg(feature = "kinematics-2dof")]
    struct FakeCalib2DHost {
        sweep_started: Option<(usize, usize)>,
        freedrive_started: Option<(usize, usize, [f32; 2])>,
        last_progress: u8,
        rays_updates: usize,
        aborted_pair: Option<(usize, usize)>,
        zeroed_pair: Option<(usize, usize)>,
        applied_count: usize,
        restored: [Option<u8>; 4],
        cleared_cmds: usize,
        rw_syncs: usize,
        flash_saves: usize,
        logs: usize,
        request_save: bool,
    }

    #[cfg(feature = "kinematics-2dof")]
    impl FakeCalib2DHost {
        fn new() -> Self {
            Self {
                sweep_started: None,
                freedrive_started: None,
                last_progress: 0,
                rays_updates: 0,
                aborted_pair: None,
                zeroed_pair: None,
                applied_count: 0,
                restored: [None; 4],
                cleared_cmds: 0,
                rw_syncs: 0,
                flash_saves: 0,
                logs: 0,
                request_save: true,
            }
        }
    }

    #[cfg(feature = "kinematics-2dof")]
    impl<const LUT_N: usize> DcCalib2DHost<LUT_N> for FakeCalib2DHost {
        fn has_current_sense(&self, _idx: usize) -> bool {
            false
        }
        fn on_sweep_started(&mut self, ia: usize, ib: usize) {
            self.sweep_started = Some((ia, ib));
        }
        fn on_freedrive_started(&mut self, ia: usize, ib: usize, center: [f32; 2]) {
            self.freedrive_started = Some((ia, ib, center));
        }
        fn on_rays_progress(&mut self, progress: u8, rays: Option<([f32; 2], &[f32; LUT_N])>) {
            self.last_progress = progress;
            if rays.is_some() {
                self.rays_updates += 1;
            }
        }
        fn on_pair_aborted(&mut self, ia: usize, ib: usize) {
            self.aborted_pair = Some((ia, ib));
        }
        fn on_pair_zero_targets(&mut self, ia: usize, ib: usize) {
            self.zeroed_pair = Some((ia, ib));
        }
        fn on_apply_result(&mut self, _result: &Calib2DResult<LUT_N>) -> bool {
            self.applied_count += 1;
            self.request_save
        }
        fn on_restore_motor(&mut self, idx: usize, controller_mode: u8) {
            self.restored[idx] = Some(controller_mode);
        }
        fn clear_all_calib_cmds(&mut self) {
            self.cleared_cmds += 1;
        }
        fn request_rw_sync(&mut self) {
            self.rw_syncs += 1;
        }
        fn request_flash_save(&mut self) {
            self.flash_saves += 1;
        }
        fn log(&mut self, _args: core::fmt::Arguments<'_>) {
            self.logs += 1;
        }
    }

    #[cfg(feature = "kinematics-2dof")]
    fn make_test_motors(clock: &TestClock) -> [TestMotor<'_>; 3] {
        let make = || {
            let mut m = DCMotor::new(clock);
            m.link_driver(MockDCDriver::new());
            m.torque_controller = TorqueControlType::voltage;
            m.controller = MotionControlType::angle;
            m.current_limit = 1.5;
            m.voltage_limit = 12.0;
            m
        };
        [make(), make(), make()]
    }

    #[cfg(feature = "kinematics-2dof")]
    fn make_test_states() -> [SharedServoState; 3] {
        let mut s = SharedServoState::new_with_defaults(SharedServoDefaults::default());
        s.current_limit = 1.5;
        s.voltage_limit = 12.0;
        s.controller_mode = MotionControlType::angle as u8;
        [s, s, s]
    }

    #[cfg(feature = "kinematics-2dof")]
    #[test]
    fn handle_commands_start_sweep_applies_dc_preset_and_enters_probe() {
        use crate::kinematics::calibration::Calib2DConfig;
        let clock = TestClock::new();
        let mut motors = make_test_motors(&clock);
        let mut states = make_test_states();
        states[0].calib_cmd = 9;
        let sensor_map = [0u8, 0u8, 1u8];
        let mut calib2d = Autonomous2DCalibrator::<4>::new(Calib2DConfig::default());
        let mut unwrap = Unwrap2D::new();
        let diff_tx = CoupledDifferential::from_matrix([[1.0, 0.0], [0.0, 1.0]]);
        let mut rt = DcCalib2DRuntime::new();
        let mut host = FakeCalib2DHost::new();
        let env = DcCalib2DEnv {
            is_dc: true,
            calib_max_current_a: 0.5,
            calib_max_voltage_v: 4.8,
            coupling_mask: 0x01, // (0, 1)
        };

        rt.handle_commands(
            &mut calib2d,
            &mut unwrap,
            &diff_tx,
            &mut motors,
            &mut states,
            &sensor_map,
            env,
            &clock,
            &mut host,
        );

        assert_eq!(rt.pair, Some((0, 1)));
        assert!(rt.use_joint_sensor);
        assert_eq!(host.sweep_started, Some((0, 1)));
        assert_eq!(host.rw_syncs, 1);
        assert_eq!(calib2d.config.stall_confirm_samples, 120);
        assert_eq!(calib2d.config.stall_vel_threshold, 0.35);
        assert_eq!(calib2d.config.probe_limit, 4.8);
        assert_eq!(states[0].controller_mode, MotionControlType::torque as u8);
        assert_eq!(states[1].controller_mode, MotionControlType::torque as u8);
        assert!(states[0].enabled && states[1].enabled);
    }

    #[cfg(feature = "kinematics-2dof")]
    #[test]
    fn handle_commands_start_sweep_foc_preset_and_no_pair_guard() {
        use crate::kinematics::calibration::Calib2DConfig;
        let clock = TestClock::new();
        let mut motors = make_test_motors(&clock);
        let mut states = make_test_states();
        states[0].calib_cmd = 9;
        let sensor_map = [0u8, 1u8, 2u8];
        let mut calib2d = Autonomous2DCalibrator::<4>::new(Calib2DConfig::default());
        let mut unwrap = Unwrap2D::new();
        let diff_tx = CoupledDifferential::from_matrix([[1.0, 0.0], [0.0, 1.0]]);
        let mut rt = DcCalib2DRuntime::new();
        let mut host = FakeCalib2DHost::new();

        // No coupling bit set -> clears commands without starting.
        let env_none = DcCalib2DEnv {
            is_dc: false,
            calib_max_current_a: 0.5,
            calib_max_voltage_v: 4.8,
            coupling_mask: 0x00,
        };
        rt.handle_commands(
            &mut calib2d,
            &mut unwrap,
            &diff_tx,
            &mut motors,
            &mut states,
            &sensor_map,
            env_none,
            &clock,
            &mut host,
        );
        assert_eq!(rt.pair, None);
        assert_eq!(host.cleared_cmds, 1);
        assert_eq!(states[0].calib_cmd, 0);

        // FOC preset with coupling (0, 1).
        states[0].calib_cmd = 9;
        let env_foc = DcCalib2DEnv {
            is_dc: false,
            calib_max_current_a: 0.5,
            calib_max_voltage_v: 4.8,
            coupling_mask: 0x01,
        };
        rt.handle_commands(
            &mut calib2d,
            &mut unwrap,
            &diff_tx,
            &mut motors,
            &mut states,
            &sensor_map,
            env_foc,
            &clock,
            &mut host,
        );
        assert_eq!(rt.pair, Some((0, 1)));
        assert!(!rt.use_joint_sensor);
        assert_eq!(calib2d.config.stall_confirm_samples, 150);
    }

    #[cfg(all(feature = "kinematics-2dof", feature = "freedrive"))]
    #[test]
    fn handle_commands_freedrive_lifecycle_and_non_pair_forwarding() {
        use crate::kinematics::calibration::Calib2DConfig;
        use crate::sensors::lut::SensorLut1D;
        let clock = TestClock::new();
        let mut motors = make_test_motors(&clock);
        motors[2].controller = MotionControlType::velocity;
        motors[2].enable();
        let mut states = make_test_states();
        states[0].calib_cmd = 10; // StartFreedrive
        let sensor_map = [0u8, 1u8, 2u8];
        let mut calib2d = Autonomous2DCalibrator::<4>::new(Calib2DConfig::default());
        let mut unwrap = Unwrap2D::new();
        let diff_tx = CoupledDifferential::from_matrix([[1.0, 0.0], [0.0, 1.0]]);
        let mut rt = DcCalib2DRuntime::new();
        let mut host = FakeCalib2DHost::new();
        let env = DcCalib2DEnv {
            is_dc: true,
            calib_max_current_a: 0.5,
            calib_max_voltage_v: 4.8,
            coupling_mask: 0x01,
        };

        rt.handle_commands(
            &mut calib2d,
            &mut unwrap,
            &diff_tx,
            &mut motors,
            &mut states,
            &sensor_map,
            env,
            &clock,
            &mut host,
        );
        assert_eq!(rt.pair, Some((0, 1)));
        assert!(host.freedrive_started.is_some());
        assert!(!states[0].enabled && !states[1].enabled);

        // Step active freedrive: motor 2 must receive clamped_targets[2].
        let luts = [SensorLut1D::<4>::disabled(); 4];
        let mut angles = [0.0f32; 2];
        let clamped = [0.0, 0.0, 1.25];
        let currents = [0.0; 3];
        let handled = rt.step_active(
            &mut calib2d,
            &mut unwrap,
            &mut angles,
            &diff_tx,
            &mut motors,
            &states,
            &luts,
            &clamped,
            &currents,
            true,
            &clock,
            &mut host,
        );
        assert!(handled);
        assert_eq!(motors[2].target, 1.25);

        // FinishFreedrive (cmd 7).
        states[0].calib_cmd = 7;
        rt.handle_commands(
            &mut calib2d,
            &mut unwrap,
            &diff_tx,
            &mut motors,
            &mut states,
            &sensor_map,
            env,
            &clock,
            &mut host,
        );
        assert_eq!(rt.pair, None);
        assert_eq!(host.applied_count, 1);
        assert_eq!(host.flash_saves, 1);
        assert_eq!(host.rw_syncs, 1);
        assert_eq!(states[0].calib_cmd, 0);
    }

    #[cfg(feature = "kinematics-2dof")]
    #[test]
    fn handle_commands_abort_and_disable_restore_saved_mode() {
        use crate::kinematics::calibration::Calib2DConfig;
        let clock = TestClock::new();
        let mut motors = make_test_motors(&clock);
        let mut states = make_test_states();
        states[0].calib_cmd = 9;
        let sensor_map = [0u8, 1u8, 2u8];
        let mut calib2d = Autonomous2DCalibrator::<4>::new(Calib2DConfig::default());
        let mut unwrap = Unwrap2D::new();
        let diff_tx = CoupledDifferential::from_matrix([[1.0, 0.0], [0.0, 1.0]]);
        let mut rt = DcCalib2DRuntime::new();
        let mut host = FakeCalib2DHost::new();
        let env = DcCalib2DEnv {
            is_dc: true,
            calib_max_current_a: 0.5,
            calib_max_voltage_v: 4.8,
            coupling_mask: 0x01,
        };

        // Start sweep, then Abort (cmd 2).
        rt.handle_commands(
            &mut calib2d,
            &mut unwrap,
            &diff_tx,
            &mut motors,
            &mut states,
            &sensor_map,
            env,
            &clock,
            &mut host,
        );
        states[0].calib_cmd = 2;
        rt.handle_commands(
            &mut calib2d,
            &mut unwrap,
            &diff_tx,
            &mut motors,
            &mut states,
            &sensor_map,
            env,
            &clock,
            &mut host,
        );
        assert_eq!(rt.pair, None);
        assert_eq!(host.aborted_pair, Some((0, 1)));
        assert_eq!(host.restored[0], Some(MotionControlType::angle as u8));
        assert_eq!(host.restored[1], Some(MotionControlType::angle as u8));
        assert_eq!(states[0].controller_mode, MotionControlType::angle as u8);
        assert_eq!(states[1].controller_mode, MotionControlType::angle as u8);
        assert!(!states[0].enabled && !states[1].enabled);
        assert_eq!(host.cleared_cmds, 1);

        // Start sweep again, then abort via disable on motor 1.
        states[0].calib_cmd = 9;
        rt.handle_commands(
            &mut calib2d,
            &mut unwrap,
            &diff_tx,
            &mut motors,
            &mut states,
            &sensor_map,
            env,
            &clock,
            &mut host,
        );
        host.aborted_pair = None;
        rt.abort_on_disable_if_needed(&mut calib2d, &mut motors, &mut states, 1, false, &mut host);
        assert_eq!(rt.pair, None);
        assert_eq!(host.aborted_pair, Some((0, 1)));
    }

    #[test]
    fn evaluate_boot_config_handles_blank_corrupt_and_mailbox() {
        // Erased sector + load failure => blank_corrupt_nvm + should_persist.
        let d = evaluate_boot_config(
            0xFFFF_FFFF,
            true,
            false,
            0,
            0x00,
            0x42,
            0xFF, // out of 0x3F range => 0
            |m| m & 0x01,
        );
        assert!(d.blank_nvm);
        assert!(d.blank_corrupt_nvm);
        assert!(!d.persist_node_id);
        assert!(d.should_persist);
        assert_eq!(d.active_node_id, 0x42);
        assert_eq!(d.effective_coupling_mask, 0);

        // Programmed sector + valid mailbox override => persist_node_id.
        let d2 = evaluate_boot_config(
            0xCAFE_BABE,
            false,
            true,
            0x15,
            0x10,
            0x42,
            0x03,
            |m| m & 0x01,
        );
        assert!(!d2.blank_nvm);
        assert!(!d2.blank_corrupt_nvm);
        assert!(d2.persist_node_id);
        assert!(d2.should_persist);
        assert_eq!(d2.active_node_id, 0x15);
        assert_eq!(d2.effective_coupling_mask, 0x01);

        // Programmed sector + corrupt flag => do NOT overwrite user NVM.
        let d3 = evaluate_boot_config(
            0xCAFE_BABE,
            true,
            false,
            0,
            0x10,
            0x42,
            0x01,
            |m| m,
        );
        assert!(!d3.blank_corrupt_nvm);
        assert!(!d3.should_persist);
        assert_eq!(d3.active_node_id, 0x10);
    }

    #[test]
    fn apply_blank_nvm_defaults_seeds_table_and_kinematics() {
        let mut table = crate::control_table::ControlTable::new();
        let mut mask = 0u8;
        let mut smap = [0u8; 4];
        let applied = apply_blank_nvm_defaults(
            &mut table,
            &mut mask,
            &mut smap,
            BootSeedDefaults {
                raw_coupling_mask: 0x03,
                sensor_map: [2, 1, 0, 3],
                joint_names: &["pan", "tilt"],
            },
            |m| m & 0x01,
        );
        assert_eq!(applied, 0x01);
        assert_eq!(mask, 0x01);
        assert_eq!(smap, [2, 1, 0, 3]);
        assert_eq!(table.coupling_mask(), 0x01);
        let _ = applied;
        assert_eq!(table.joint_name(0), "pan");
    }

    #[test]
    fn evaluate_pwm_freq_change_guards_armed_motors() {
        assert_eq!(
            evaluate_pwm_freq_change(25_000, 25_000, false),
            PwmFreqDecision::Unchanged
        );
        assert_eq!(
            evaluate_pwm_freq_change(25_000, 25_000, true),
            PwmFreqDecision::Unchanged
        );
        assert_eq!(
            evaluate_pwm_freq_change(40_000, 25_000, true),
            PwmFreqDecision::RejectArmed(25_000)
        );
        assert_eq!(
            evaluate_pwm_freq_change(40_000, 25_000, false),
            PwmFreqDecision::Apply(40_000)
        );
    }

    #[cfg(feature = "kinematics")]
    struct FakeLimitCalibHost {
        started: Option<usize>,
        aborted: Option<(usize, u8)>,
        completed: Option<(usize, f32, f32, Option<u8>)>,
        errored: Option<(usize, Option<u8>)>,
        rw_syncs: usize,
        flash_saves: usize,
    }

    #[cfg(feature = "kinematics")]
    impl FakeLimitCalibHost {
        fn new() -> Self {
            Self {
                started: None,
                aborted: None,
                completed: None,
                errored: None,
                rw_syncs: 0,
                flash_saves: 0,
            }
        }
    }

    #[cfg(feature = "kinematics")]
    impl DcLimitCalibHost for FakeLimitCalibHost {
        fn on_started(&mut self, idx: usize) {
            self.started = Some(idx);
        }
        fn on_aborted(&mut self, idx: usize, controller_mode: u8) {
            self.aborted = Some((idx, controller_mode));
        }
        fn on_completed(&mut self, idx: usize, min_p: f32, max_p: f32, controller_mode: Option<u8>) {
            self.completed = Some((idx, min_p, max_p, controller_mode));
        }
        fn on_error(&mut self, idx: usize, controller_mode: Option<u8>) {
            self.errored = Some((idx, controller_mode));
        }
        fn request_rw_sync(&mut self) {
            self.rw_syncs += 1;
        }
        fn request_flash_save(&mut self) {
            self.flash_saves += 1;
        }
    }

    #[cfg(feature = "kinematics")]
    #[test]
    fn handle_1dof_calib_commands_start_and_abort_lifecycle() {
        use crate::kinematics::calibration::autonomous::CalibrationConfig;
        use crate::kinematics::SharedServoDefaults;

        let clock = TestClock::new();
        clock.us.set(1_234);
        let mut motor: TestMotor<'_> = DCMotor::new(&clock);
        motor.link_driver(MockDCDriver::new());
        motor.torque_controller = TorqueControlType::voltage;

        let mut state = SharedServoState::new_with_defaults(SharedServoDefaults::default());
        state.current_limit = 1.2;
        state.voltage_limit = 10.0;
        state.controller_mode = MotionControlType::angle as u8;
        state.calib_cmd = 1;

        let mut cal = AutonomousCalibrator::new(CalibrationConfig::default());
        let mut saved = None;
        let mut host = FakeLimitCalibHost::new();

        // Start command enters probe mode and starts limit discovery.
        assert!(handle_1dof_calib_commands(
            1, &mut cal, &mut saved, &mut motor, &mut state, false, 0.5, 4.8, &clock, &mut host,
        ));
        assert!(cal.is_discovering_limits());
        assert!(saved.is_some());
        assert_eq!(host.started, Some(1));
        assert_eq!(host.rw_syncs, 1);
        assert_eq!(state.calib_cmd, 0);
        assert!(state.enabled);
        assert_eq!(state.controller_mode, MotionControlType::torque as u8);
        assert!(cal.config.use_voltage_probe);
        assert_eq!(cal.config.probe_voltage_v, 4.8);
        assert!((cal.config.probe_limit - 4.8).abs() < 1e-6);

        // No-op when idle cmd.
        assert!(!handle_1dof_calib_commands(
            1, &mut cal, &mut saved, &mut motor, &mut state, false, 0.5, 4.8, &clock, &mut host,
        ));

        // Reset command (8) aborts active discovery and restores saved mode.
        state.calib_cmd = 8;
        assert!(handle_1dof_calib_commands(
            1, &mut cal, &mut saved, &mut motor, &mut state, false, 0.5, 4.8, &clock, &mut host,
        ));
        assert!(!cal.is_discovering_limits());
        assert!(saved.is_none());
        assert_eq!(host.aborted, Some((1, MotionControlType::angle as u8)));
        assert_eq!(host.rw_syncs, 2);
        assert!(!state.enabled);
        assert_eq!(state.calib_cmd, 0);
        assert_eq!(state.controller_mode, MotionControlType::angle as u8);
        assert_eq!(motor.current_limit, 1.2);
    }

    #[cfg(feature = "kinematics")]
    #[test]
    fn step_1dof_limit_discovery_handles_idle_progress_and_error() {
        use crate::kinematics::calibration::autonomous::CalibrationConfig;

        let clock = TestClock::new();
        let mut motor: TestMotor<'_> = DCMotor::new(&clock);
        motor.link_driver(MockDCDriver::new());
        motor.enable();
        let mut cal = AutonomousCalibrator::new(CalibrationConfig {
            stall_confirm_samples: 1,
            timeout_us: 1000,
            ..CalibrationConfig::default()
        });
        let mut saved = None;
        let mut host = FakeLimitCalibHost::new();

        // Idle calibrator does not consume the tick.
        assert!(!step_1dof_limit_discovery(
            0, &mut cal, &mut saved, &mut motor, 1.5, &clock, &mut host,
        ));

        // Active calibrator with invalid limits (DummySensor always reads 0.0 -> max <= min).
        saved = Some(DcCalibSavedMode {
            torque_controller: TorqueControlType::voltage,
            controller_mode: MotionControlType::angle as u8,
        });
        cal.start_discover_limits(0);
        // First tick hits min stall -> transitions to SeekMax (Ok(None)).
        assert!(step_1dof_limit_discovery(
            0, &mut cal, &mut saved, &mut motor, 1.5, &clock, &mut host,
        ));
        assert!(host.completed.is_none());
        assert!(host.errored.is_none());

        // Second tick hits max stall at 0.0 <= 0.0 -> InvalidLimits error.
        assert!(step_1dof_limit_discovery(
            0, &mut cal, &mut saved, &mut motor, 1.5, &clock, &mut host,
        ));
        assert_eq!(host.errored, Some((0, Some(MotionControlType::angle as u8))));
        assert_eq!(host.rw_syncs, 1);
        assert_eq!(host.flash_saves, 0);
        assert_eq!(motor.enabled, 0);
        assert!(saved.is_none());
    }
}
