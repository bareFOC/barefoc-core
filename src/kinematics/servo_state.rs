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
    pub sensor_tempco: u8,
    pub sensor_read_mode: u8,
    pub sensor_gain_channel: u8,
    pub sensor_gain: u8,
    pub sensor_offset_1: i8,
    pub sensor_offset_2: i8,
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
            stall_timeout_ms: 200,
            hardware_error_status: 0,
            bus_voltage: defaults.voltage_limit,
            temperature_c: 25.0,
            calib_cmd: 0,
            enabled: false,
            status: 1,
            controller_mode: 0,
            sensor_bus_freq_hz: 1_000_000,
            sensor_range: 1,
            sensor_averaging: 0,
            sensor_crc_enable: 0,
            sensor_fault_status: 0,
            sensor_tempco: 0,
            sensor_read_mode: 0,
            sensor_gain_channel: 0,
            sensor_gain: 0,
            sensor_offset_1: 0,
            sensor_offset_2: 0,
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
}
