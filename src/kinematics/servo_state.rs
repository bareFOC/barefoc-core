//! Shared per-axis servo state, runner state, and dynamic transmission builder.
//!
//! Extracted from `bareFOC/src/runners/board.rs` so `#![no_std]` library users
//! and board runners share one host-tested control/kinematics state model.

use crate::kinematics::assembly::clamp_coupling_mask;
use crate::kinematics::transmission::{
    CoupledDifferential, DynamicTransmission, EccentricCam, FourBarBranch, FourBarLinkage,
    LinearGear, LutTransmission,
};
use crate::sensors::proxy::{SensorProxyRequest, SENSOR_PROXY_MAX_LEN, SENSOR_PROXY_STATUS_OK};

/// Board-level default tuning values used to initialize [`SharedServoState`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SharedServoDefaults {
    /// Default outer position P gain.
    pub pid_angle_p: f32,
    /// Default velocity PID P gain.
    pub pid_velocity_p: f32,
    /// Default velocity PID I gain.
    pub pid_velocity_i: f32,
    /// Default velocity PID D gain.
    pub pid_velocity_d: f32,
    /// Default voltage limit (Volts).
    pub voltage_limit: f32,
    /// Default current limit (Amps).
    pub current_limit: f32,
    /// Default velocity limit (rad/s).
    pub velocity_limit: f32,
}

impl Default for SharedServoDefaults {
    fn default() -> Self {
        Self {
            pid_angle_p: 20.0,
            pid_velocity_p: 0.5,
            pid_velocity_i: 10.0,
            pid_velocity_d: 0.0,
            voltage_limit: 12.0,
            current_limit: 2.0,
            velocity_limit: 20.0,
        }
    }
}

/// Shared per-motor servo state synchronized across control loops and bus protocols.
#[derive(Clone, Copy, Debug)]
pub struct SharedServoState {
    pub target: f32,
    pub current_angle: f32,
    pub current_velocity: f32,
    pub current_ma: f32,
    pub p_angle: f32,
    pub pid_vel_p: f32,
    pub pid_vel_i: f32,
    pub pid_vel_d: f32,
    pub voltage_limit: f32,
    pub current_limit: f32,
    pub velocity_limit: f32,
    pub min_position_limit: f32,
    pub max_position_limit: f32,
    /// User-space mechanical zero offset (rad), subtracted from raw shaft angle
    /// when reporting position and added to target in closed-loop angle mode.
    pub zero_offset: f32,
    pub stall_timeout_ms: u32,
    pub hardware_error_status: u16,
    pub bus_voltage: f32,
    pub temperature_c: f32,
    pub calib_cmd: u8,
    pub enabled: bool,
    pub status: u8,
    pub controller_mode: u8,
    pub sensor_bus_freq_hz: u32,
    pub sensor_range: u8,
    pub sensor_averaging: u8,
    pub sensor_crc_enable: u8,
    pub sensor_fault_status: u8,
    /// First `SENSOR_FAULT` sub-cause code reported by `SafetySupervisor`
    /// (`0=None, 1=Disconnected, 2=CrcError, 3=MagFieldFault, 4=NonFinite, 5=AngleJump, 6=FrozenSample`).
    pub sensor_fault_cause: u8,
    pub sensor_tempco: u8,
    pub sensor_read_mode: u8,
    pub sensor_gain_channel: u8,
    pub sensor_gain: u8,
    pub sensor_offset_1: i8,
    pub sensor_offset_2: i8,
    /// Sensor direction sign (`1` = `Direction::CW`, `-1` = `Direction::CCW`).
    pub sensor_direction: i8,
    /// Per-motor disable mode (`0` = Coast / Hi-Z, `1` = Brake / slow-decay short-brake).
    pub disable_mode: u8,
    pub mag_x: f32,
    pub mag_y: f32,
    pub mag_z: f32,
    pub mag_norm: f32,
}

impl SharedServoState {
    /// Creates a new [`SharedServoState`] initialized from `defaults`.
    pub const fn new_with_defaults(defaults: SharedServoDefaults) -> Self {
        Self {
            target: 0.0,
            current_angle: 0.0,
            current_velocity: 0.0,
            current_ma: 0.0,
            p_angle: defaults.pid_angle_p,
            pid_vel_p: defaults.pid_velocity_p,
            pid_vel_i: defaults.pid_velocity_i,
            pid_vel_d: defaults.pid_velocity_d,
            voltage_limit: defaults.voltage_limit,
            current_limit: defaults.current_limit,
            velocity_limit: defaults.velocity_limit,
            min_position_limit: 0.0,
            max_position_limit: 0.0,
            zero_offset: 0.0,
            stall_timeout_ms: 200,
            hardware_error_status: 0,
            bus_voltage: defaults.voltage_limit,
            temperature_c: 25.0,
            calib_cmd: 0,
            enabled: false,
            status: 1,
            controller_mode: 0,
            sensor_bus_freq_hz: 400_000,
            sensor_range: 1,
            sensor_averaging: 0,
            sensor_crc_enable: 0,
            sensor_fault_status: 0,
            sensor_fault_cause: 0,
            sensor_tempco: 0,
            sensor_read_mode: 0,
            sensor_gain_channel: 0,
            sensor_gain: 0,
            sensor_offset_1: 0,
            sensor_offset_2: 0,
            sensor_direction: -1,
            disable_mode: 0,
            mag_x: 0.0,
            mag_y: 0.0,
            mag_z: 0.0,
            mag_norm: 0.0,
        }
    }

    /// Copy host-writable fields from another state, leaving read-only telemetry
    /// (measured currents, bus voltage, temperature, status, and magnetic flux)
    /// owned by the runner.
    pub fn copy_rw_from(&mut self, other: &Self) {
        self.target = other.target;
        self.enabled = other.enabled;
        self.controller_mode = other.controller_mode;
        self.p_angle = other.p_angle;
        self.pid_vel_p = other.pid_vel_p;
        self.pid_vel_i = other.pid_vel_i;
        self.pid_vel_d = other.pid_vel_d;
        self.voltage_limit = other.voltage_limit;
        self.current_limit = other.current_limit;
        self.velocity_limit = other.velocity_limit;
        self.min_position_limit = other.min_position_limit;
        self.max_position_limit = other.max_position_limit;
        self.zero_offset = other.zero_offset;
        self.stall_timeout_ms = other.stall_timeout_ms;
        self.calib_cmd = other.calib_cmd;
        self.sensor_bus_freq_hz = other.sensor_bus_freq_hz;
        self.sensor_range = other.sensor_range;
        self.sensor_averaging = other.sensor_averaging;
        self.sensor_crc_enable = other.sensor_crc_enable;
        self.sensor_tempco = other.sensor_tempco;
        self.sensor_read_mode = other.sensor_read_mode;
        self.sensor_gain_channel = other.sensor_gain_channel;
        self.sensor_gain = other.sensor_gain;
        self.sensor_offset_1 = other.sensor_offset_1;
        self.sensor_offset_2 = other.sensor_offset_2;
        self.sensor_direction = other.sensor_direction;
        // `disable_mode` is intentionally NOT copied here: it is written via the
        // extended `REG_DISABLE_MODES` (`0x03F0`) hook directly into
        // `SHARED_CONTROL_TABLE` / `SHARED_DC` and has no `RegisterId` mirror,
        // so copying it from `MultiMotorState.motors[i]` would revert it to `0`
        // on the next write-phase latch.
    }

    /// Copy runner-owned read-only telemetry fields from another state, leaving
    /// host-writable fields (`target`, `enabled`, `calib_cmd`, limits, PID gains,
    /// sensor config) untouched so an async comms sync cannot revert an in-flight
    /// host write.
    pub fn copy_ro_from(&mut self, other: &Self) {
        self.current_angle = other.current_angle;
        self.current_velocity = other.current_velocity;
        self.current_ma = other.current_ma;
        self.hardware_error_status = other.hardware_error_status;
        self.bus_voltage = other.bus_voltage;
        self.temperature_c = other.temperature_c;
        self.status = other.status;
        self.sensor_fault_status = other.sensor_fault_status;
        self.sensor_fault_cause = other.sensor_fault_cause;
        self.mag_x = other.mag_x;
        self.mag_y = other.mag_y;
        self.mag_z = other.mag_z;
        self.mag_norm = other.mag_norm;
    }

    /// Hydrate an array of [`SharedServoState`] instances from persisted
    /// [`ControlTable`] registers (gains, limits, sensor config, per-motor
    /// direction and homing offset).
    pub fn hydrate_all_from_control_table(
        motors: &mut [Self],
        table: &crate::control_table::ControlTable,
    ) {
        use crate::control_table::{
            REG_POS_P_GAIN, REG_VELOCITY_LIMIT, REG_VEL_D_GAIN, REG_VEL_I_GAIN, REG_VEL_P_GAIN,
            REG_VOLTAGE_LIMIT,
        };
        let persisted_p_ang = table.read_f32(REG_POS_P_GAIN);
        let persisted_v_p = table.read_f32(REG_VEL_P_GAIN);
        let persisted_v_i = table.read_f32(REG_VEL_I_GAIN);
        let persisted_v_d = table.read_f32(REG_VEL_D_GAIN);
        let persisted_v_lim = table.read_f32(REG_VOLTAGE_LIMIT);
        let persisted_vel_lim = table.read_f32(REG_VELOCITY_LIMIT);
        let persisted_bus_hz = table.sensor_bus_freq_hz();
        let persisted_range = table.sensor_range();
        let persisted_avg = table.sensor_averaging();
        let persisted_crc = if table.sensor_crc_enable() {
            1u8
        } else {
            0u8
        };
        let persisted_tempco = table.sensor_tempco();
        let persisted_read_mode = table.sensor_read_mode();
        let persisted_gain_channel = table.sensor_gain_channel();
        let persisted_gain = table.sensor_gain();
        let persisted_offset_1 = table.sensor_offset_1();
        let persisted_offset_2 = table.sensor_offset_2();
        if persisted_p_ang.is_finite() && persisted_p_ang > 0.0 {
            for m in motors.iter_mut() {
                m.p_angle = persisted_p_ang;
                if persisted_v_p.is_finite() && persisted_v_p > 0.0 {
                    m.pid_vel_p = persisted_v_p;
                }
                if persisted_v_i.is_finite() && persisted_v_i >= 0.0 {
                    m.pid_vel_i = persisted_v_i;
                }
                if persisted_v_d.is_finite() && persisted_v_d >= 0.0 {
                    m.pid_vel_d = persisted_v_d;
                }
                if persisted_v_lim.is_finite() && persisted_v_lim > 0.0 {
                    m.voltage_limit = persisted_v_lim;
                }
                if persisted_vel_lim.is_finite() && persisted_vel_lim > 0.0 {
                    m.velocity_limit = persisted_vel_lim;
                }
                if persisted_bus_hz > 0 {
                    m.sensor_bus_freq_hz = persisted_bus_hz;
                }
                m.sensor_range = persisted_range;
                m.sensor_averaging = persisted_avg;
                m.sensor_crc_enable = persisted_crc;
                m.sensor_tempco = persisted_tempco;
                m.sensor_read_mode = persisted_read_mode;
                m.sensor_gain_channel = persisted_gain_channel;
                m.sensor_gain = persisted_gain;
                m.sensor_offset_1 = persisted_offset_1;
                m.sensor_offset_2 = persisted_offset_2;
            }
        }
        let persisted_min_pos = table.min_position_limit();
        let persisted_max_pos = table.max_position_limit();
        for (i, m) in motors.iter_mut().enumerate() {
            let d = table.motor_sensor_direction(i) as i8;
            if d == 1 || d == -1 {
                m.sensor_direction = d;
            }
            let zo = table.motor_homing_offset(i);
            if zo.is_finite() {
                m.zero_offset = zo;
            }
            m.disable_mode = table.disable_mode(i);
            if persisted_min_pos.is_finite()
                && persisted_max_pos.is_finite()
                && persisted_min_pos < persisted_max_pos
            {
                m.min_position_limit = persisted_min_pos;
                m.max_position_limit = persisted_max_pos;
            }
        }
    }

    /// Mirror live runner motor state (selected motor's tuning/limits, bus-0
    /// sensor configuration, and per-motor direction/homing offset) back into
    /// a [`ControlTable`].
    pub fn sync_to_control_table(
        motors: &[Self],
        sel: usize,
        table: &mut crate::control_table::ControlTable,
    ) {
        use crate::control_table::{
            REG_CURRENT_LIMIT, REG_MAX_POSITION_LIMIT, REG_MIN_POSITION_LIMIT, REG_POS_P_GAIN,
            REG_VELOCITY_LIMIT, REG_VEL_D_GAIN, REG_VEL_I_GAIN, REG_VEL_P_GAIN, REG_VOLTAGE_LIMIT,
        };
        if motors.is_empty() {
            return;
        }
        let s = &motors[sel.min(motors.len() - 1)];
        table.write_f32(REG_POS_P_GAIN, s.p_angle);
        table.write_f32(REG_VEL_P_GAIN, s.pid_vel_p);
        table.write_f32(REG_VEL_I_GAIN, s.pid_vel_i);
        table.write_f32(REG_VEL_D_GAIN, s.pid_vel_d);
        table.write_f32(REG_VOLTAGE_LIMIT, s.voltage_limit);
        table.write_f32(REG_VELOCITY_LIMIT, s.velocity_limit);
        table.write_f32(REG_CURRENT_LIMIT, s.current_limit);
        table.write_f32(REG_MIN_POSITION_LIMIT, s.min_position_limit);
        table.write_f32(REG_MAX_POSITION_LIMIT, s.max_position_limit);
        let m0 = &motors[0];
        table.set_sensor_bus_freq_hz(m0.sensor_bus_freq_hz);
        table.set_sensor_range(m0.sensor_range);
        table.set_sensor_averaging(m0.sensor_averaging);
        table.set_sensor_crc_enable(m0.sensor_crc_enable != 0);
        table.set_sensor_tempco(m0.sensor_tempco);
        table.set_sensor_read_mode(m0.sensor_read_mode);
        table.set_sensor_gain_channel(m0.sensor_gain_channel);
        table.set_sensor_gain(m0.sensor_gain);
        table.set_sensor_offset_1(m0.sensor_offset_1);
        table.set_sensor_offset_2(m0.sensor_offset_2);
        for (i, m) in motors.iter().take(4).enumerate() {
            table.set_motor_sensor_direction(i, m.sensor_direction as u8);
            table.set_motor_homing_offset(i, m.zero_offset);
            table.set_disable_mode(i, m.disable_mode);
        }
    }
}

/// Hardware-agnostic descriptor used by [`build_dynamic_transmission`].
#[derive(Clone, Copy, Debug)]
pub struct DynamicTransmissionSpec<const LUT_N: usize> {
    /// `0` = Linear, `1` = Differential, `2` = LUT, `3` = FourBar, `4` = Cam.
    pub transmission_type: u8,
    pub gear_ratio: f32,
    pub joint_offset_alpha: f32,
    pub backlash_delta: f32,
    pub omega_thresh: f32,
    pub diff_matrix: [f32; 4],
    pub linkage_lengths: [f32; 4],
    pub lut_mot_min: f32,
    pub lut_mot_max: f32,
    pub lut_table: [f32; LUT_N],
}

/// Constructs a [`DynamicTransmission`] from a persisted [`DynamicTransmissionSpec`].
pub fn build_dynamic_transmission<const LUT_N: usize>(
    spec: &DynamicTransmissionSpec<LUT_N>,
) -> DynamicTransmission<LUT_N> {
    match spec.transmission_type {
        1 => DynamicTransmission::Differential(CoupledDifferential::from_matrix([
            [spec.diff_matrix[0], spec.diff_matrix[1]],
            [spec.diff_matrix[2], spec.diff_matrix[3]],
        ])),
        2 => DynamicTransmission::Lut(LutTransmission::new(
            spec.lut_mot_min,
            spec.lut_mot_max,
            spec.lut_table,
        )),
        3 => DynamicTransmission::FourBar(FourBarLinkage::new(
            spec.linkage_lengths[0],
            spec.linkage_lengths[1],
            spec.linkage_lengths[2],
            spec.linkage_lengths[3],
            FourBarBranch::Open,
        )),
        4 => DynamicTransmission::Cam(EccentricCam::new(
            spec.linkage_lengths[0],
            spec.linkage_lengths[1],
        )),
        _ => DynamicTransmission::Linear(
            LinearGear::new(spec.gear_ratio)
                .with_zero_offset(spec.joint_offset_alpha)
                .with_backlash(spec.backlash_delta, spec.omega_thresh),
        ),
    }
}

/// Idle / no-op value for the MultiBus `REG_SET_ZERO_CMD` (`0x03E4`) register.
pub const CMD_SET_ZERO_NONE: u8 = 0;
/// Manual zero ("Set Zero Here"): captures the current linearized angle as `zero_offset`.
pub const CMD_SET_ZERO_MANUAL: u8 = 1;
/// Midpoint zero ("Center Between Limits"): sets `zero_offset` to the midpoint of valid soft limits.
pub const CMD_SET_ZERO_MIDPOINT: u8 = 2;

/// Zero-position command mode decoded from `REG_SET_ZERO_CMD` (`0x03E4`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SetZeroMode {
    /// No-op / idle.
    None = CMD_SET_ZERO_NONE,
    /// Capture current linearized shaft angle (after `SensorLut1D`, before `zero_offset`).
    Manual = CMD_SET_ZERO_MANUAL,
    /// Re-center `zero_offset` and soft travel limits symmetrically around their midpoint.
    Midpoint = CMD_SET_ZERO_MIDPOINT,
}

impl SetZeroMode {
    /// Decode a raw register command byte into a [`SetZeroMode`].
    pub const fn from_u8(val: u8) -> Option<Self> {
        match val {
            CMD_SET_ZERO_NONE => Some(Self::None),
            CMD_SET_ZERO_MANUAL => Some(Self::Manual),
            CMD_SET_ZERO_MIDPOINT => Some(Self::Midpoint),
            _ => None,
        }
    }
}

/// Updated zero offset and soft travel limits returned by zero-position helpers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ZeroPositionResult {
    /// Updated mechanical zero offset (rad).
    pub zero_offset: f32,
    /// Updated minimum soft travel limit (rad) in the new zero frame.
    pub min_position_limit: f32,
    /// Updated maximum soft travel limit (rad) in the new zero frame.
    pub max_position_limit: f32,
}

/// Validation failure returned by [`apply_manual_zero`] or [`apply_midpoint_zero`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZeroPositionError {
    /// Input `old_zero` or `current_linear_angle` is non-finite (`NaN`/inf).
    InvalidAngle,
    /// Soft travel limits are non-finite, equal, or inverted (`min >= max`).
    InvalidLimits,
}

/// Manual zero ("Set Zero Here") helper.
///
/// Captures `current_linear_angle` (the shaft angle after `SensorLut1D`, before
/// `zero_offset`) as the new `zero_offset`. If the existing soft limits are valid
/// (`min_limit < max_limit` and both finite), shifts both by `old_zero - new_zero`
/// so the physical hard stops remain fixed in world coordinates.
pub fn apply_manual_zero(
    old_zero: f32,
    current_linear_angle: f32,
    min_limit: f32,
    max_limit: f32,
) -> Result<ZeroPositionResult, ZeroPositionError> {
    if !old_zero.is_finite() || !current_linear_angle.is_finite() {
        return Err(ZeroPositionError::InvalidAngle);
    }
    let new_zero = current_linear_angle;
    let delta = old_zero - new_zero;
    let (new_min, new_max) =
        if min_limit.is_finite() && max_limit.is_finite() && min_limit < max_limit {
            (min_limit + delta, max_limit + delta)
        } else {
            (min_limit, max_limit)
        };
    Ok(ZeroPositionResult {
        zero_offset: new_zero,
        min_position_limit: new_min,
        max_position_limit: new_max,
    })
}

/// Midpoint zero ("Center Between Limits") helper.
///
/// Requires valid soft travel limits (`min_limit < max_limit`, both finite) and
/// a finite `old_zero`. Advances `zero_offset` by `(min_limit + max_limit) * 0.5`
/// and re-centers the soft limits symmetrically to `[-half_span, +half_span]`,
/// where `half_span = (max_limit - min_limit) * 0.5`.
pub fn apply_midpoint_zero(
    old_zero: f32,
    min_limit: f32,
    max_limit: f32,
) -> Result<ZeroPositionResult, ZeroPositionError> {
    if !old_zero.is_finite() {
        return Err(ZeroPositionError::InvalidAngle);
    }
    if !min_limit.is_finite() || !max_limit.is_finite() || min_limit >= max_limit {
        return Err(ZeroPositionError::InvalidLimits);
    }
    let midpoint = (min_limit + max_limit) * 0.5;
    let half_span = (max_limit - min_limit) * 0.5;
    Ok(ZeroPositionResult {
        zero_offset: old_zero + midpoint,
        min_position_limit: -half_span,
        max_position_limit: half_span,
    })
}

/// Hardware-agnostic multi-axis runner state shared across board runners.
#[derive(Clone, Copy)]
pub struct DcRunnerState<const N: usize, const S: usize, K: Copy> {
    pub motors: [SharedServoState; N],
    pub coupling_mask: u8,
    pub sensor_map: [u8; N],
    pub joint_names: [&'static str; N],
    pub kin: K,
    pub boundary_ray_index: u8,
    pub calib_2d_progress: u8,
    pub lut_point_index: u16,
    pub joint_targets: [f32; N],
    pub joint_angles: [f32; N],
    pub joint_velocities: [f32; N],
    pub selected_motor: u8,
    pub sensor_proxy: SensorProxyRequest,
    pub sensor_proxy_status: u8,
}

impl<const N: usize, const S: usize, K: Copy> DcRunnerState<N, S, K> {
    /// Creates a new [`DcRunnerState`] from board defaults, topology metadata, and kinematics block.
    pub const fn new_with_config(
        defaults: SharedServoDefaults,
        coupling_mask: u8,
        sensor_map: [u8; N],
        joint_names: [&'static str; N],
        kin: K,
    ) -> Self {
        Self {
            motors: [SharedServoState::new_with_defaults(defaults); N],
            coupling_mask: clamp_coupling_mask(coupling_mask),
            sensor_map,
            joint_names,
            kin,
            boundary_ray_index: 0,
            calib_2d_progress: 0,
            lut_point_index: 0,
            joint_targets: [0.0; N],
            joint_angles: [0.0; N],
            joint_velocities: [0.0; N],
            selected_motor: 0,
            sensor_proxy: SensorProxyRequest {
                bus: 0,
                target: 0,
                tx_len: 0,
                rx_len: 0,
                cmd: 0,
                data: [0; SENSOR_PROXY_MAX_LEN],
            },
            sensor_proxy_status: SENSOR_PROXY_STATUS_OK,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::transmission::Transmission;

    #[test]
    fn shared_servo_state_and_dynamic_transmission_work_on_host() {
        let defaults = SharedServoDefaults {
            voltage_limit: 6.0,
            ..SharedServoDefaults::default()
        };
        let state = SharedServoState::new_with_defaults(defaults);
        assert!((state.voltage_limit - 6.0).abs() < 1e-6);
        assert!(!state.enabled);

        let mut ct = crate::control_table::ControlTable::new();
        let mut motors = [state; 2];
        motors[0].p_angle = 12.5;
        motors[0].pid_vel_p = 0.75;
        motors[0].pid_vel_i = 4.5;
        motors[0].pid_vel_d = 0.01;
        motors[0].voltage_limit = 7.25;
        motors[0].velocity_limit = 15.0;
        motors[0].sensor_direction = -1;
        motors[1].zero_offset = 0.42;
        SharedServoState::sync_to_control_table(&motors, 0, &mut ct);

        let mut hydrated = [SharedServoState::new_with_defaults(SharedServoDefaults::default()); 2];
        SharedServoState::hydrate_all_from_control_table(&mut hydrated, &ct);
        assert!((hydrated[0].p_angle - 12.5).abs() < 1e-5);
        assert!((hydrated[0].pid_vel_p - 0.75).abs() < 1e-5);
        assert!((hydrated[0].voltage_limit - 7.25).abs() < 1e-5);
        assert_eq!(hydrated[0].sensor_direction, -1);
        assert!((hydrated[1].zero_offset - 0.42).abs() < 1e-5);

        let spec = DynamicTransmissionSpec::<8> {
            transmission_type: 0,
            gear_ratio: 10.0,
            joint_offset_alpha: 0.0,
            backlash_delta: 0.0,
            omega_thresh: 0.1,
            diff_matrix: [1.0, 0.0, 0.0, 1.0],
            linkage_lengths: [1.0; 4],
            lut_mot_min: 0.0,
            lut_mot_max: 1.0,
            lut_table: [0.0; 8],
        };
        let tx = build_dynamic_transmission(&spec);
        let j = tx.forward(&[10.0]);
        assert!((j[0] - 1.0).abs() < 1e-4);

        let runner =
            DcRunnerState::<2, 2, u32>::new_with_config(defaults, 0x01, [0, 1], ["j0", "j1"], 0);
        assert_eq!(runner.coupling_mask, 0x01);
        assert_eq!(runner.joint_names, ["j0", "j1"]);
    }

    #[test]
    fn copy_rw_from_preserves_read_only_telemetry() {
        let mut destination = SharedServoState::new_with_defaults(SharedServoDefaults::default());
        destination.current_angle = 1.25;
        destination.current_velocity = -2.5;
        destination.current_ma = 120.0;
        destination.hardware_error_status = 0x42;
        destination.bus_voltage = 24.0;
        destination.temperature_c = 47.0;
        destination.status = 3;
        destination.sensor_fault_status = 7;
        destination.mag_x = 1.0;
        destination.mag_y = 2.0;
        destination.mag_z = 3.0;
        destination.mag_norm = 4.0;

        let mut source = SharedServoState::new_with_defaults(SharedServoDefaults::default());
        source.target = 9.0;
        source.enabled = true;
        source.controller_mode = 2;
        source.p_angle = 11.0;
        source.pid_vel_p = 12.0;
        source.pid_vel_i = 13.0;
        source.pid_vel_d = 14.0;
        source.voltage_limit = 15.0;
        source.current_limit = 16.0;
        source.velocity_limit = 17.0;
        source.min_position_limit = -1.0;
        source.max_position_limit = 1.0;
        source.zero_offset = 0.75;
        source.stall_timeout_ms = 250;
        source.calib_cmd = 5;
        source.sensor_bus_freq_hz = 400_000;
        source.sensor_range = 2;
        source.sensor_averaging = 3;
        source.sensor_crc_enable = 1;
        source.sensor_tempco = 4;
        source.sensor_read_mode = 5;
        source.sensor_gain_channel = 6;
        source.sensor_gain = 7;
        source.sensor_offset_1 = -8;
        source.sensor_offset_2 = 9;

        destination.copy_rw_from(&source);

        assert_eq!(destination.target, 9.0);
        assert!(destination.enabled);
        assert_eq!(destination.controller_mode, 2);
        assert_eq!(destination.p_angle, 11.0);
        assert_eq!(destination.pid_vel_p, 12.0);
        assert_eq!(destination.pid_vel_i, 13.0);
        assert_eq!(destination.pid_vel_d, 14.0);
        assert_eq!(destination.voltage_limit, 15.0);
        assert_eq!(destination.current_limit, 16.0);
        assert_eq!(destination.velocity_limit, 17.0);
        assert_eq!(destination.min_position_limit, -1.0);
        assert_eq!(destination.max_position_limit, 1.0);
        assert_eq!(destination.zero_offset, 0.75);
        assert_eq!(destination.stall_timeout_ms, 250);
        assert_eq!(destination.calib_cmd, 5);
        assert_eq!(destination.sensor_bus_freq_hz, 400_000);
        assert_eq!(destination.sensor_range, 2);
        assert_eq!(destination.sensor_averaging, 3);
        assert_eq!(destination.sensor_crc_enable, 1);
        assert_eq!(destination.sensor_tempco, 4);
        assert_eq!(destination.sensor_read_mode, 5);
        assert_eq!(destination.sensor_gain_channel, 6);
        assert_eq!(destination.sensor_gain, 7);
        assert_eq!(destination.sensor_offset_1, -8);
        assert_eq!(destination.sensor_offset_2, 9);

        assert_eq!(destination.current_angle, 1.25);
        assert_eq!(destination.current_velocity, -2.5);
        assert_eq!(destination.current_ma, 120.0);
        assert_eq!(destination.hardware_error_status, 0x42);
        assert_eq!(destination.bus_voltage, 24.0);
        assert_eq!(destination.temperature_c, 47.0);
        assert_eq!(destination.status, 3);
        assert_eq!(destination.sensor_fault_status, 7);
        assert_eq!(destination.mag_x, 1.0);
        assert_eq!(destination.mag_y, 2.0);
        assert_eq!(destination.mag_z, 3.0);
        assert_eq!(destination.mag_norm, 4.0);
    }

    #[test]
    fn copy_ro_from_preserves_host_rw_fields() {
        let defaults = SharedServoDefaults::default();
        let mut destination = SharedServoState::new_with_defaults(defaults);
        destination.target = 5.0;
        destination.enabled = true;
        destination.controller_mode = 0;
        destination.calib_cmd = 1;
        destination.p_angle = 10.0;
        destination.zero_offset = 1.25;
        destination.min_position_limit = -0.5;
        destination.max_position_limit = 0.5;

        let mut source = SharedServoState::new_with_defaults(defaults);
        source.target = 0.0;
        source.enabled = false;
        source.controller_mode = 2;
        source.calib_cmd = 0;
        source.p_angle = 1.0;
        source.zero_offset = 9.9;
        source.min_position_limit = -9.0;
        source.max_position_limit = 9.0;
        source.current_angle = 3.14;
        source.current_velocity = -1.5;
        source.current_ma = 250.0;
        source.hardware_error_status = 0x10;
        source.bus_voltage = 12.0;
        source.temperature_c = 42.0;
        source.status = 4;
        source.sensor_fault_status = 2;
        source.mag_x = 10.0;
        source.mag_y = 20.0;
        source.mag_z = 30.0;
        source.mag_norm = 37.4;

        destination.copy_ro_from(&source);

        // Host RW fields must be preserved.
        assert_eq!(destination.target, 5.0);
        assert!(destination.enabled);
        assert_eq!(destination.controller_mode, 0);
        assert_eq!(destination.calib_cmd, 1);
        assert_eq!(destination.p_angle, 10.0);
        assert_eq!(destination.zero_offset, 1.25);
        assert_eq!(destination.min_position_limit, -0.5);
        assert_eq!(destination.max_position_limit, 0.5);

        // Runner RO telemetry must be updated.
        assert_eq!(destination.current_angle, 3.14);
        assert_eq!(destination.current_velocity, -1.5);
        assert_eq!(destination.current_ma, 250.0);
        assert_eq!(destination.hardware_error_status, 0x10);
        assert_eq!(destination.bus_voltage, 12.0);
        assert_eq!(destination.temperature_c, 42.0);
        assert_eq!(destination.status, 4);
        assert_eq!(destination.sensor_fault_status, 2);
        assert_eq!(destination.mag_x, 10.0);
        assert_eq!(destination.mag_y, 20.0);
        assert_eq!(destination.mag_z, 30.0);
        assert_eq!(destination.mag_norm, 37.4);
    }

    #[test]
    fn set_zero_mode_decoding() {
        assert_eq!(SetZeroMode::from_u8(CMD_SET_ZERO_NONE), Some(SetZeroMode::None));
        assert_eq!(
            SetZeroMode::from_u8(CMD_SET_ZERO_MANUAL),
            Some(SetZeroMode::Manual)
        );
        assert_eq!(
            SetZeroMode::from_u8(CMD_SET_ZERO_MIDPOINT),
            Some(SetZeroMode::Midpoint)
        );
        assert_eq!(SetZeroMode::from_u8(3), None);
        assert_eq!(SetZeroMode::from_u8(0xFF), None);
    }

    #[test]
    fn manual_zero_shifts_valid_limits_to_preserve_world_stops() {
        // World hard stops were at -1.0 + 0.5 = -0.5 and +2.0 + 0.5 = +2.5.
        let res = apply_manual_zero(0.5, 1.25, -1.0, 2.0).unwrap();
        assert!((res.zero_offset - 1.25).abs() < 1e-6);
        assert!((res.min_position_limit - (-1.75)).abs() < 1e-6);
        assert!((res.max_position_limit - 1.25).abs() < 1e-6);
        // Check physical hard stops stay fixed in world coordinates.
        assert!((res.min_position_limit + res.zero_offset - (-0.5)).abs() < 1e-6);
        assert!((res.max_position_limit + res.zero_offset - 2.5).abs() < 1e-6);
    }

    #[test]
    fn manual_zero_leaves_invalid_or_unset_limits_unchanged() {
        let res_unset = apply_manual_zero(0.2, 1.0, 0.0, 0.0).unwrap();
        assert!((res_unset.zero_offset - 1.0).abs() < 1e-6);
        assert_eq!(res_unset.min_position_limit, 0.0);
        assert_eq!(res_unset.max_position_limit, 0.0);

        let res_inv = apply_manual_zero(0.2, 1.0, 2.0, -1.0).unwrap();
        assert!((res_inv.zero_offset - 1.0).abs() < 1e-6);
        assert_eq!(res_inv.min_position_limit, 2.0);
        assert_eq!(res_inv.max_position_limit, -1.0);
    }

    #[test]
    fn manual_zero_rejects_non_finite_angles() {
        assert_eq!(
            apply_manual_zero(f32::NAN, 1.0, -1.0, 1.0),
            Err(ZeroPositionError::InvalidAngle)
        );
        assert_eq!(
            apply_manual_zero(0.0, f32::INFINITY, -1.0, 1.0),
            Err(ZeroPositionError::InvalidAngle)
        );
    }

    #[test]
    fn midpoint_zero_re_centers_limits_symmetrically() {
        // World hard stops: (-0.5 + 0.3) = -0.2 and (2.5 + 0.3) = 2.8; center = 1.3; span = 3.0.
        let res = apply_midpoint_zero(0.3, -0.5, 2.5).unwrap();
        assert!((res.zero_offset - 1.3).abs() < 1e-6);
        assert!((res.min_position_limit - (-1.5)).abs() < 1e-6);
        assert!((res.max_position_limit - 1.5).abs() < 1e-6);
        // Physical hard stops unchanged in world coordinates.
        assert!((res.min_position_limit + res.zero_offset - (-0.2)).abs() < 1e-6);
        assert!((res.max_position_limit + res.zero_offset - 2.8).abs() < 1e-6);
    }

    #[test]
    fn midpoint_zero_rejects_equal_inverted_and_non_finite_limits() {
        assert_eq!(
            apply_midpoint_zero(0.0, 0.0, 0.0),
            Err(ZeroPositionError::InvalidLimits)
        );
        assert_eq!(
            apply_midpoint_zero(0.0, 1.0, 1.0),
            Err(ZeroPositionError::InvalidLimits)
        );
        assert_eq!(
            apply_midpoint_zero(0.0, 2.0, -1.0),
            Err(ZeroPositionError::InvalidLimits)
        );
        assert_eq!(
            apply_midpoint_zero(0.0, f32::NAN, 1.0),
            Err(ZeroPositionError::InvalidLimits)
        );
        assert_eq!(
            apply_midpoint_zero(0.0, -1.0, f32::INFINITY),
            Err(ZeroPositionError::InvalidLimits)
        );
        assert_eq!(
            apply_midpoint_zero(f32::NAN, -1.0, 1.0),
            Err(ZeroPositionError::InvalidAngle)
        );
    }
}
