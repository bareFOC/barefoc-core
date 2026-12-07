//! # kinematics::config — portable in-memory kinematics configuration
//!
//! Upstream reference: `source/Arduino-FOC/src/common/base_classes/FOCMotor.h`
//! (joint limits, motion parameters) together with the BareFOC v4 kinematics
//! persistence record. This type owns only the in-memory configuration: flash
//! byte layout, CRC, sector management, and EEPROM packing stay in the
//! platform HAL (`barefoc-stm32::stm32h5::flash_storage`).
//!
//! Keeping the model here lets DC commissioning and runner state apply
//! calibration results without importing a HAL flash-storage type.

#[cfg(feature = "kinematics-2dof")]
use crate::kinematics::transmission::BoundaryLut2D;

/// Portable kinematics configuration shared by runners, commissioning, and
/// persistence adapters.
///
/// `LUT_N` is the number of transmission / workspace-boundary LUT points
/// compiled into the board (`16` on the STM32H5 flash-backed boards).
///
/// Upstream reference: `source/Arduino-FOC/src/common/base_classes/FOCMotor.h`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KinematicsConfig<const LUT_N: usize> {
    /// Non-overlapping 2-DOF coupling bitmask.
    pub coupling_mask: u8,
    /// Sensor slot mapped to each motor axis.
    pub sensor_map: [u8; 4],
    /// `0` = Linear, `1` = Differential, `2` = LUT, `3` = FourBar, `4` = Cam.
    pub transmission_type: u8,
    /// Outer (joint) loop decimation against the inner motor loop.
    pub outer_downsample: u8,
    /// Linear gear ratio.
    pub gear_ratio: f32,
    /// Backlash dead-band half-width (rad).
    pub backlash_delta: f32,
    /// Velocity threshold below which backlash is applied (rad/s).
    pub omega_thresh: f32,
    /// Torsional compliance (Nm/rad).
    pub torsional_stiffness: f32,
    /// Joint offset for the alpha axis (rad).
    pub joint_offset_alpha: f32,
    /// Joint offset for the beta axis (rad).
    pub joint_offset_beta: f32,
    /// 2x2 forward coupling matrix, row-major.
    pub diff_matrix: [f32; 4],
    /// Four-bar / eccentric-cam linkage lengths.
    pub linkage_lengths: [f32; 4],
    /// LUT transmission minimum motor angle (rad).
    pub lut_mot_min: f32,
    /// LUT transmission maximum motor angle (rad).
    pub lut_mot_max: f32,
    /// Number of valid LUT points.
    pub lut_points: u16,
    /// Joint-angle LUT samples.
    pub lut_table: [f32; LUT_N],
    /// Outer alpha-axis PID `[P, I, D, limit, ramp]`.
    pub outer_pid_alpha: [f32; 5],
    /// Outer beta-axis PID `[P, I, D, limit, ramp]`.
    pub outer_pid_beta: [f32; 5],
    /// Outer-controller selector for the alpha axis
    /// (`0` = PID, `1` = ADRC; see `OuterControllerMode`).
    pub outer_controller_alpha: u8,
    /// Outer-controller selector for the beta axis (`0` = PID, `1` = ADRC).
    pub outer_controller_beta: u8,
    /// Alpha-axis ADRC tuning `[ωc, ωo, b0, limit]` (rad/s, rad/s, gain,
    /// command units; `limit <= 0` = unlimited).
    pub adrc_alpha: [f32; 4],
    /// Beta-axis ADRC tuning `[ωc, ωo, b0, limit]`.
    pub adrc_beta: [f32; 4],
    /// Whether the polar workspace boundary clamp is active.
    pub boundary_enabled: bool,
    /// Boot homing strategy (`0` = none, `1` = corner-at-boot).
    pub homing_mode: u8,
    /// Polar workspace center `[alpha, beta]` (rad).
    pub boundary_center: [f32; 2],
    /// Inward radial safety margin (rad).
    pub boundary_margin: f32,
    /// Per-azimuth workspace radius (rad).
    pub boundary_r_max: [f32; LUT_N],
    /// Motor shaft angles `[m1, m2]` at the workspace center (rad).
    pub m_zero: [f32; 2],
    /// Approach ray azimuth for corner homing (rad).
    pub corner_phi: f32,
    /// Joint-space corner stop vertex `[alpha, beta]` (rad).
    pub corner_stop: [f32; 2],
}

impl<const LUT_N: usize> Default for KinematicsConfig<LUT_N> {
    fn default() -> Self {
        Self::default_const()
    }
}

impl<const LUT_N: usize> KinematicsConfig<LUT_N> {
    /// Const-evaluable factory default kinematics configuration.
    pub const fn default_const() -> Self {
        Self {
            coupling_mask: 0x00,
            sensor_map: [0, 1, 2, 3],
            transmission_type: 0,
            outer_downsample: 10,
            gear_ratio: 1.0,
            backlash_delta: 0.0,
            omega_thresh: 0.0,
            torsional_stiffness: 0.0,
            joint_offset_alpha: 0.0,
            joint_offset_beta: 0.0,
            diff_matrix: [0.5, 0.5, 0.5, -0.5],
            linkage_lengths: [1.0, 1.0, 1.0, 1.0],
            lut_mot_min: 0.0,
            lut_mot_max: 1.0,
            lut_points: 0,
            lut_table: [0.0; LUT_N],
            outer_pid_alpha: [20.0, 0.0, 0.0, 50.0, 0.0],
            outer_pid_beta: [20.0, 0.0, 0.0, 50.0, 0.0],
            // PID outer loop by default (behaviour-identical to pre-ADRC
            // firmware) with the conservative DEFAULT_ADRC_* tuning staged.
            outer_controller_alpha: 0,
            outer_controller_beta: 0,
            adrc_alpha: [15.0, 60.0, 1.0, 50.0],
            adrc_beta: [15.0, 60.0, 1.0, 50.0],
            boundary_enabled: false,
            homing_mode: 0,
            boundary_center: [0.0, 0.0],
            boundary_margin: 0.02,
            boundary_r_max: [0.0; LUT_N],
            m_zero: [0.0, 0.0],
            corner_phi: 0.0,
            corner_stop: [0.0, 0.0],
        }
    }

    /// 2-DOF forward coupling matrix as nested rows.
    pub const fn diff_matrix_2d(&self) -> [[f32; 2]; 2] {
        [
            [self.diff_matrix[0], self.diff_matrix[1]],
            [self.diff_matrix[2], self.diff_matrix[3]],
        ]
    }

    /// Build the workspace boundary LUT described by this configuration.
    #[cfg(feature = "kinematics-2dof")]
    pub const fn boundary_lut(&self) -> BoundaryLut2D<LUT_N> {
        if self.boundary_enabled {
            BoundaryLut2D::new(
                self.boundary_center,
                self.boundary_r_max,
                self.boundary_margin,
            )
        } else {
            BoundaryLut2D::disabled()
        }
    }

    /// Copy a discovered workspace boundary back into the configuration.
    #[cfg(feature = "kinematics-2dof")]
    pub fn set_boundary(&mut self, boundary: &BoundaryLut2D<LUT_N>) {
        self.boundary_enabled = boundary.enabled;
        self.boundary_center = boundary.center;
        self.boundary_r_max = boundary.r_max;
        self.boundary_margin = boundary.margin;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_config_matches_flash_defaults() {
        let cfg = KinematicsConfig::<16>::default();
        assert_eq!(cfg.coupling_mask, 0x00);
        assert_eq!(cfg.sensor_map, [0, 1, 2, 3]);
        assert_eq!(cfg.transmission_type, 0);
        assert_eq!(cfg.outer_downsample, 10);
        assert_eq!(cfg.gear_ratio, 1.0);
        assert_eq!(cfg.diff_matrix, [0.5, 0.5, 0.5, -0.5]);
        assert_eq!(cfg.outer_pid_alpha, [20.0, 0.0, 0.0, 50.0, 0.0]);
        assert_eq!(cfg.outer_controller_alpha, 0);
        assert_eq!(cfg.outer_controller_beta, 0);
        assert_eq!(cfg.adrc_alpha, [15.0, 60.0, 1.0, 50.0]);
        assert_eq!(cfg.adrc_beta, [15.0, 60.0, 1.0, 50.0]);
        assert!(!cfg.boundary_enabled);
        assert_eq!(cfg.boundary_margin, 0.02);
        assert_eq!(cfg.lut_table.len(), 16);
    }

    #[test]
    fn field_round_trip_preserves_every_member() {
        let mut cfg = KinematicsConfig::<8>::default();
        cfg.coupling_mask = 0x05;
        cfg.sensor_map = [3, 2, 1, 0];
        cfg.transmission_type = 2;
        cfg.outer_downsample = 4;
        cfg.gear_ratio = 2.5;
        cfg.backlash_delta = 0.01;
        cfg.omega_thresh = 0.2;
        cfg.torsional_stiffness = 3.0;
        cfg.joint_offset_alpha = -0.1;
        cfg.joint_offset_beta = 0.3;
        cfg.diff_matrix = [1.0, 0.0, 0.0, -1.0];
        cfg.linkage_lengths = [1.0, 2.0, 3.0, 4.0];
        cfg.lut_mot_min = -1.0;
        cfg.lut_mot_max = 1.5;
        cfg.lut_points = 6;
        cfg.lut_table[5] = 0.75;
        cfg.outer_pid_alpha = [1.0, 2.0, 3.0, 4.0, 5.0];
        cfg.outer_pid_beta = [6.0, 7.0, 8.0, 9.0, 10.0];
        cfg.outer_controller_alpha = 1;
        cfg.outer_controller_beta = 0;
        cfg.adrc_alpha = [11.0, 44.0, 2.5, 30.0];
        cfg.adrc_beta = [12.0, 48.0, 3.5, 40.0];
        cfg.boundary_enabled = true;
        cfg.homing_mode = 1;
        cfg.boundary_center = [0.25, -0.5];
        cfg.boundary_margin = 0.05;
        cfg.boundary_r_max[3] = 1.25;
        cfg.m_zero = [0.1, 0.2];
        cfg.corner_phi = 0.5;
        cfg.corner_stop = [0.6, 0.7];

        let copy: KinematicsConfig<8> = cfg;
        assert_eq!(copy, cfg);
        assert_eq!(copy.diff_matrix_2d(), [[1.0, 0.0], [0.0, -1.0]]);
    }

    #[cfg(feature = "kinematics-2dof")]
    #[test]
    fn boundary_lut_round_trips_through_config() {
        let mut cfg = KinematicsConfig::<16>::default();
        let mut r_max = [0.0f32; 16];
        r_max[0] = 1.0;
        r_max[15] = 0.5;
        let lut = BoundaryLut2D::new([0.2, 0.4], r_max, 0.03);

        cfg.set_boundary(&lut);
        assert!(cfg.boundary_enabled);
        assert_eq!(cfg.boundary_center, [0.2, 0.4]);
        assert_eq!(cfg.boundary_margin, 0.03);
        assert_eq!(cfg.boundary_lut(), lut);

        let disabled = KinematicsConfig::<16>::default();
        assert!(!disabled.boundary_lut().enabled);
    }
}
