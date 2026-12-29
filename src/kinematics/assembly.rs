//! # assembly — multi-axis actuator assembly and coupling-mask topology manager
//!
//! Provides [`ActuatorAssembly<M, S>`] managing $M$ motor channels and $S$ sensor channels
//! using a single coupling bitmask: every joint is either a 1-DOF joint or a 2-DOF
//! coupled differential pair. No coarse topology-preset layer is involved.

use crate::common::adrc::AdrcController;
use crate::common::time::Clock;
pub use crate::control_table::table::{
    clamp_coupling_mask, clamp_coupling_mask_for_motors, COUPLING_PAIRS,
};
use crate::kinematics::actuator::{MotorControl, OuterController};
use crate::traits::sensor::Sensor;

/// Flash-serializable configuration structure for joint coupling and sensor mapping.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TopologyConfig {
    /// Routing map assigning sensor channel indices to motor/joint indices.
    pub sensor_map: [u8; 4],
    /// Coupling bitmask indicating coupled 2-DOF motor pairs (`0x01..=0x20`).
    pub coupling_mask: u8,
}

impl Default for TopologyConfig {
    fn default() -> Self {
        Self {
            sensor_map: [0, 1, 2, 3],
            coupling_mask: 0x00,
        }
    }
}

impl TopologyConfig {
    /// Serialize configuration to a 5-byte raw array (`sensor_map` then `coupling_mask`).
    pub fn to_bytes(&self) -> [u8; 5] {
        let mut b = [0u8; 5];
        b[0..4].copy_from_slice(&self.sensor_map);
        b[4] = self.coupling_mask;
        b
    }

    /// Deserialize configuration from a 5-byte raw array.
    pub fn from_bytes(bytes: &[u8; 5]) -> Self {
        Self {
            sensor_map: [bytes[0], bytes[1], bytes[2], bytes[3]],
            coupling_mask: bytes[4],
        }
    }
}

/// Telemetry state for an individual motor axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorAxisTelemetry {
    /// Target velocity or torque commanded to inner motor controller.
    pub target: f32,
    /// Measured or estimated motor current (e.g. q-axis or DC mA).
    pub current: f32,
    /// Current mechanical shaft angle in radians.
    pub shaft_angle: f32,
    /// Current mechanical shaft velocity in rad/s.
    pub shaft_velocity: f32,
    /// Assigned sensor channel index in the assembly's sensor pool.
    pub sensor_channel: u8,
    /// Configured maximum velocity limit in rad/s.
    pub velocity_limit: f32,
}

impl Default for MotorAxisTelemetry {
    fn default() -> Self {
        Self {
            target: 0.0,
            current: 0.0,
            shaft_angle: 0.0,
            shaft_velocity: 0.0,
            sensor_channel: 0,
            velocity_limit: 50.0,
        }
    }
}

/// Telemetry state for an individual joint axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointTelemetry {
    /// Target joint position setpoint in radians.
    pub target_pos: f32,
    /// Measured joint position in radians from assigned sensor channel.
    pub present_pos: f32,
    /// Measured joint velocity in rad/s from assigned sensor channel.
    pub present_vel: f32,
    /// Transmission gear reduction ratio (R).
    pub gear_ratio: f32,
    /// Backlash deadband compensation threshold in radians.
    pub backlash: f32,
    /// Outer position loop proportional gain.
    pub pid_p: f32,
    /// Outer position loop integral gain.
    pub pid_i: f32,
    /// Outer position loop derivative gain.
    pub pid_d: f32,
    /// Maximum joint target slew rate in rad/s (`<= 0.0` disables slew limiting).
    pub max_vel: f32,
    /// Selected outer-loop controller for this joint (PID by default).
    pub outer_controller: OuterController,
    /// ADRC controller bandwidth `ωc` (rad/s) when ADRC is selected.
    pub adrc_omega_c: f32,
    /// ADRC observer bandwidth `ωo` (rad/s) when ADRC is selected.
    pub adrc_omega_o: f32,
    /// ADRC nominal control gain `b0` when ADRC is selected.
    pub adrc_b0: f32,
    /// ADRC symmetric output limit (`<= 0` = unlimited).
    pub adrc_limit: f32,
    /// Joint bus address (0-127).
    pub addr: u8,
    /// Joint name UTF-8 bytes null-padded (15 bytes).
    pub name: [u8; 15],
}

impl Default for JointTelemetry {
    fn default() -> Self {
        Self {
            target_pos: 0.0,
            present_pos: 0.0,
            present_vel: 0.0,
            gear_ratio: 1.0,
            backlash: 0.0,
            pid_p: 20.0,
            pid_i: 0.0,
            pid_d: 0.0,
            max_vel: 0.0,
            outer_controller: OuterController::Pid,
            adrc_omega_c: 15.0,
            adrc_omega_o: 60.0,
            adrc_b0: 1.0,
            adrc_limit: 50.0,
            addr: 0,
            name: [0u8; 15],
        }
    }
}

/// Telemetry and control state for calibration operations.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CalibTelemetry {
    /// Calibration command id (0=none, 1=start, 2=stop, 3=save).
    pub command: u8,
    /// Calibration state (0=idle, 1=running, 2=done, 3=error).
    pub state: u8,
    /// Progress indicator 0..100.
    pub progress: u8,
    /// Flash persistence status (0=clean, 1=dirty, 2=saved, 3=error).
    pub flash_status: u8,
}

/// Discrete-time PID state for an outer joint position loop.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointPidState {
    pub error_prev: f32,
    pub integral: f32,
    pub output_prev: f32,
    pub timestamp_prev: u32,
}

impl JointPidState {
    /// Reset internal integral and error history.
    pub fn reset(&mut self) {
        self.error_prev = 0.0;
        self.integral = 0.0;
        self.output_prev = 0.0;
        self.timestamp_prev = 0;
    }

    /// Update discrete PID and return velocity setpoint.
    pub fn update(&mut self, p: f32, i: f32, d: f32, error: f32, timestamp_us: u32) -> f32 {
        let dt = if self.timestamp_prev == 0 {
            1e-3
        } else {
            let diff = timestamp_us.wrapping_sub(self.timestamp_prev);
            let dt_s = diff as f32 * 1e-6;
            if dt_s <= 0.0 || dt_s > 0.5 {
                1e-3
            } else {
                dt_s
            }
        };
        self.timestamp_prev = timestamp_us;

        let u_p = p * error;
        // Tustin trapezoidal integration
        self.integral += (i * dt * 0.5) * (error + self.error_prev);
        let u_d = if dt > 1e-6 {
            d * (error - self.error_prev) / dt
        } else {
            0.0
        };
        self.error_prev = error;

        u_p + self.integral + u_d
    }
}

/// Multi-axis actuator assembly supervisor managing $M$ motor channels and $S$ sensor channels.
///
/// Coordinates inner high-speed motor commutation loops with outer cascaded joint position loops,
/// multiplexes sensor channels, and schedules 1-DOF and 2-DOF coupled differential
/// kinematics from the active coupling bitmask.
pub struct ActuatorAssembly<const M: usize = 4, const S: usize = 4> {
    /// Measured DC bus voltage in Volts.
    pub vbus_voltage: f32,
    /// Active topology configuration (sensor map and coupling bitmask).
    pub topology: TopologyConfig,
    /// Per-motor axis telemetry and control targets.
    pub motors: [MotorAxisTelemetry; M],
    /// Per-joint axis telemetry, targets, and controller parameters.
    pub joints: [JointTelemetry; M],
    /// Calibration supervisor state and progress.
    pub calib: CalibTelemetry,
    /// Sampled sensor pool angles in radians.
    pub sensor_angles: [f32; S],
    /// Sampled sensor pool velocities in rad/s.
    pub sensor_velocities: [f32; S],
    /// Internal discrete PID controller states for joints.
    pub pid_states: [JointPidState; M],
    /// Per-joint ADRC controllers (consulted only on ADRC-selected joints).
    pub adrc_states: [AdrcController; M],
    /// Mode last applied to each joint's ADRC state (mode-switch reset
    /// tracking; mirrors `joints[i].outer_controller` after stepping).
    adrc_active: [OuterController; M],
    /// Per-joint last ADRC-step timestamps (µs) for `dt` derivation.
    adrc_last_us: [u32; M],
    /// Per-joint ADRC timestamp validity flags.
    adrc_ts_valid: [bool; M],
    /// Decimation ratio of outer joint loops relative to inner FOC steps.
    pub outer_downsample: u32,
    /// Internal downsample counter.
    pub motion_cnt: u32,
    /// 2x2 forward coupling matrix $\mathbf{T}$ ($\Delta \theta_j = \mathbf{T} \Delta \theta_m$).
    pub diff_matrix: [[f32; 2]; 2],
    /// Per-joint flag indicating direct 2-DOF joint-sensor feedback is active.
    direct_joint_feedback: [bool; M],
    /// Joint position error deadband (rad) inside which 2-DOF outer drive coasts.
    pub joint_deadband: f32,
    /// Coulomb stiction feedforward added to non-zero 2-DOF motor commands outside deadband.
    pub stiction_ff: f32,
    /// Internal slew-limited joint targets (rad) and previous timestamp (us).
    slew_pos: [f32; M],
    slew_ts: [u32; M],
}

impl<const M: usize, const S: usize> Default for ActuatorAssembly<M, S> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const M: usize, const S: usize> ActuatorAssembly<M, S> {
    /// Construct a new actuator assembly with default settings.
    pub fn new() -> Self {
        let mut motors = [MotorAxisTelemetry::default(); M];
        for (i, m) in motors.iter_mut().enumerate() {
            m.sensor_channel = (i as u8).min((S.saturating_sub(1)) as u8);
        }

        Self {
            vbus_voltage: 0.0,
            topology: TopologyConfig::default(),
            motors,
            joints: [JointTelemetry::default(); M],
            calib: CalibTelemetry::default(),
            sensor_angles: [0.0; S],
            sensor_velocities: [0.0; S],
            pid_states: [JointPidState::default(); M],
            adrc_states: [AdrcController::default(); M],
            adrc_active: [OuterController::Pid; M],
            adrc_last_us: [0; M],
            adrc_ts_valid: [false; M],
            outer_downsample: 10,
            motion_cnt: 0,
            diff_matrix: [[0.5, 0.5], [0.5, -0.5]],
            direct_joint_feedback: [false; M],
            joint_deadband: 0.0,
            stiction_ff: 0.0,
            slew_pos: [0.0; M],
            slew_ts: [0; M],
        }
    }

    /// Set outer loop decimation factor.
    pub fn with_downsample(mut self, downsample: u32) -> Self {
        self.outer_downsample = if downsample == 0 { 1 } else { downsample };
        self
    }

    /// Set the active coupling bitmask, clamping to non-overlapping 2-DOF pair bits.
    ///
    /// Supports all 6 unordered motor pairs on a 4-channel assembly:
    /// `0x01` `(0,1)`, `0x02` `(2,3)`, `0x04` `(1,2)`, `0x08` `(0,2)`,
    /// `0x10` `(0,3)`, and `0x20` `(1,3)`. Overlapping bits are cleared in
    /// [`COUPLING_PAIRS`] priority order.
    pub fn set_coupling_mask(&mut self, mask: u8) {
        self.topology.coupling_mask = clamp_coupling_mask_for_motors(mask, M);
    }

    /// Get the active coupling bitmask.
    #[inline]
    pub fn coupling_mask(&self) -> u8 {
        self.topology.coupling_mask
    }

    /// Set full topology configuration including sensor map and coupling bitmask.
    pub fn set_topology_config(&mut self, config: TopologyConfig) {
        let mut config = config;
        config.coupling_mask = clamp_coupling_mask_for_motors(config.coupling_mask, M);
        self.topology = config;
        for (i, &s) in config.sensor_map.iter().enumerate().take(M) {
            self.motors[i].sensor_channel = s;
        }
    }

    /// Configure sensor channel multiplexing for a specific motor axis.
    pub fn set_sensor_mapping(&mut self, motor_idx: usize, sensor_channel: usize) {
        if motor_idx < 4 {
            self.topology.sensor_map[motor_idx] = sensor_channel as u8;
        }
        if motor_idx < M {
            self.motors[motor_idx].sensor_channel = sensor_channel as u8;
        }
    }

    /// Set target angle in radians for a joint axis.
    #[inline]
    pub fn set_joint_target(&mut self, joint_idx: usize, target_rad: f32) {
        if joint_idx < M {
            self.joints[joint_idx].target_pos = target_rad;
        }
    }

    /// Get measured angle in radians for a joint axis.
    #[inline]
    pub fn joint_angle(&self, joint_idx: usize) -> f32 {
        if joint_idx < M {
            self.joints[joint_idx].present_pos
        } else {
            0.0
        }
    }

    /// Get measured velocity in rad/s for a joint axis.
    #[inline]
    pub fn joint_velocity(&self, joint_idx: usize) -> f32 {
        if joint_idx < M {
            self.joints[joint_idx].present_vel
        } else {
            0.0
        }
    }

    /// Get joint name for a joint axis as a string slice.
    #[inline]
    pub fn joint_name(&self, joint_idx: usize) -> &str {
        if joint_idx < M {
            let bytes = &self.joints[joint_idx].name;
            let len = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
            core::str::from_utf8(&bytes[..len]).unwrap_or("")
        } else {
            ""
        }
    }

    /// Set joint name for a joint axis (stored as up to 15 bytes null-padded UTF-8).
    pub fn set_joint_name(&mut self, joint_idx: usize, name: &str) {
        if joint_idx < M {
            let bytes = name.as_bytes();
            let copy_len = bytes.len().min(15);
            self.joints[joint_idx].name[..copy_len].copy_from_slice(&bytes[..copy_len]);
            self.joints[joint_idx].name[copy_len..].fill(0);
        }
    }

    /// Get joint bus address (0-127).
    #[inline]
    pub fn joint_addr(&self, joint_idx: usize) -> u8 {
        if joint_idx < M {
            self.joints[joint_idx].addr
        } else {
            0
        }
    }

    /// Set joint bus address (clamped to 0-127).
    pub fn set_joint_addr(&mut self, joint_idx: usize, addr: u8) {
        if joint_idx < M {
            self.joints[joint_idx].addr = addr.min(127);
        }
    }

    /// Synchronize joint naming, addresses, target positions, and
    /// per-joint outer-controller selection + ADRC tuning from a
    /// [`ControlTable`](crate::control_table::ControlTable).
    pub fn sync_from_control_table(&mut self, table: &crate::control_table::ControlTable) {
        for i in 0..M.min(4) {
            self.set_joint_addr(i, table.joint_addr(i));
            self.set_joint_name(i, table.joint_name(i));
            self.joints[i].outer_controller = OuterController::from_mode(table.outer_controller_mode(i));
            let (oc, oo, b0, lim) = table.adrc_params(i);
            self.joints[i].adrc_omega_c = oc;
            self.joints[i].adrc_omega_o = oo;
            self.joints[i].adrc_b0 = b0;
            self.joints[i].adrc_limit = lim;
        }
    }

    /// Run one outer-loop step for a joint through its selected
    /// controller: the PID path is exactly the historical
    /// `JointPidState::update` call; the ADRC path syncs the staged
    /// tuning into the joint's `AdrcController` (resetting the ESO on
    /// mode entry) and steps it with a clock-derived `dt`.
    fn outer_joint_velocity(&mut self, joint_idx: usize, target: f32, meas: f32, now: u32) -> f32 {
        match self.joints[joint_idx].outer_controller {
            OuterController::Pid => {
                self.adrc_active[joint_idx] = OuterController::Pid;
                let j = self.joints[joint_idx];
                self.pid_states[joint_idx].update(j.pid_p, j.pid_i, j.pid_d, target - meas, now)
            }
            OuterController::Adrc => self.adrc_velocity(joint_idx, target, meas, now),
        }
    }

    /// ADRC branch of [`outer_joint_velocity`](Self::outer_joint_velocity): applies
    /// staged tuning changes (invalid staging keeps the previous tuning),
    /// resets the ESO on mode entry, then steps the observer/control law.
    fn adrc_velocity(&mut self, joint_idx: usize, target: f32, meas: f32, now: u32) -> f32 {
        let j = self.joints[joint_idx];
        let want_limit = if j.adrc_limit == crate::math::NOT_SET || j.adrc_limit < 0.0 {
            0.0
        } else {
            j.adrc_limit
        };
        let entered = self.adrc_active[joint_idx] != OuterController::Adrc;
        let st = &mut self.adrc_states[joint_idx];
        let params_differ = st.omega_c() != j.adrc_omega_c
            || st.omega_o() != j.adrc_omega_o
            || st.b0() != j.adrc_b0
            || st.limit() != want_limit;
        if entered || params_differ {
            let _ = st.set_parameters(j.adrc_omega_c, j.adrc_omega_o, j.adrc_b0);
            let _ = st.set_limit(want_limit);
            if entered {
                st.reset(meas);
            }
        }
        self.adrc_active[joint_idx] = OuterController::Adrc;
        if entered {
            self.adrc_ts_valid[joint_idx] = false;
        }
        let dt = if !self.adrc_ts_valid[joint_idx] {
            self.adrc_ts_valid[joint_idx] = true;
            self.adrc_last_us[joint_idx] = now;
            1e-3
        } else {
            let raw = now.wrapping_sub(self.adrc_last_us[joint_idx]) as f32 * 1e-6;
            self.adrc_last_us[joint_idx] = now;
            if raw <= 0.0 || raw > 0.5 {
                1e-3
            } else {
                raw
            }
        };
        self.adrc_states[joint_idx].update(target, meas, dt)
    }

    /// Directly update cached angle and velocity for a sensor channel.
    pub fn set_sensor_state(&mut self, sensor_channel: usize, angle: f32, velocity: f32) {
        if sensor_channel < S {
            self.sensor_angles[sensor_channel] = angle;
            self.sensor_velocities[sensor_channel] = velocity;
        }
    }

    /// Directly feed unwrapped 2-DOF joint angles and velocities into a coupled joint pair.
    ///
    /// Use this when a single 2-DOF output sensor (e.g. `TMAG5273`) measures `[alpha, beta]`
    /// directly and the second motor in the pair has no independent sensor.
    pub fn set_2dof_joint_angles(
        &mut self,
        j1_idx: usize,
        j2_idx: usize,
        angles: [f32; 2],
        velocities: [f32; 2],
    ) {
        if j1_idx < M && j2_idx < M {
            self.joints[j1_idx].present_pos = angles[0];
            self.joints[j1_idx].present_vel = velocities[0];
            self.joints[j2_idx].present_pos = angles[1];
            self.joints[j2_idx].present_vel = velocities[1];
            self.direct_joint_feedback[j1_idx] = true;
            self.direct_joint_feedback[j2_idx] = true;
        }
    }

    /// Clear direct 2-DOF joint feedback so `step_2dof_pair` reverts to `sensor_angles`.
    pub fn clear_2dof_joint_feedback(&mut self, j1_idx: usize, j2_idx: usize) {
        if j1_idx < M {
            self.direct_joint_feedback[j1_idx] = false;
        }
        if j2_idx < M {
            self.direct_joint_feedback[j2_idx] = false;
        }
    }

    /// Set the 2x2 forward coupling matrix $\mathbf{T}$ ($\Delta \theta_j = \mathbf{T} \Delta \theta_m$)
    /// used by `step_2dof_pair`.
    pub fn set_2dof_diff_matrix(&mut self, matrix: [[f32; 2]; 2]) {
        self.diff_matrix = matrix;
    }

    /// Restore topology configuration from flash calibration data block.
    pub fn load_from_flash(&mut self, data: &crate::kinematics::calibration::storage::FlashCalibrationData) {
        self.set_topology_config(data.topology);
    }

    /// Store active topology configuration into flash calibration data block.
    pub fn save_to_flash(&self, data: &mut crate::kinematics::calibration::storage::FlashCalibrationData) {
        data.topology = self.topology;
    }

    /// Step all sensors, outer cascaded joint loops, and inner motor loops.
    pub fn step_all<MOT, SEN, C>(
        &mut self,
        motors: &mut [MOT],
        sensors: &mut [SEN],
        clock: &C,
    )
    where
        MOT: MotorControl<C>,
        SEN: Sensor<C>,
        C: Clock,
    {
        // 1. Update all sensors in the sensor pool
        for (i, sensor) in sensors.iter_mut().enumerate().take(S) {
            sensor.update(clock);
            self.sensor_angles[i] = sensor.get_angle();
            self.sensor_velocities[i] = sensor.get_velocity();
        }

        // 2. Dispatch motors and outer joint loops
        self.step_motors(motors, clock);
    }

    /// Execute outer joint loops (when decimated) and inner motor loops using currently cached sensor states.
    pub fn step_motors<MOT, C>(
        &mut self,
        motors: &mut [MOT],
        clock: &C,
    )
    where
        MOT: MotorControl<C>,
        C: Clock,
    {
        self.motion_cnt += 1;
        if self.motion_cnt >= self.outer_downsample {
            self.motion_cnt = 0;
            self.step_outer(motors, clock);
        }

        // Always step high-speed inner FOC commutation loops
        for motor in motors.iter_mut().take(M) {
            motor.loop_foc(clock);
        }

        // Refresh telemetry
        for (i, motor) in motors.iter_mut().enumerate().take(M) {
            self.motors[i].shaft_angle = motor.shaft_angle();
            self.motors[i].shaft_velocity = motor.shaft_velocity();
        }
    }

    /// Execute medium-speed outer joint position loop based on the coupling bitmask.
    ///
    /// Dispatches all active non-overlapping 2-DOF pairs from [`COUPLING_PAIRS`]
    /// and runs every remaining unclaimed motor as an independent 1-DOF joint.
    pub fn step_outer<MOT, C>(
        &mut self,
        motors: &mut [MOT],
        clock: &C,
    )
    where
        MOT: MotorControl<C>,
        C: Clock,
    {
        let mask = self.topology.coupling_mask;
        let active_motors = M.min(motors.len());
        let mut handled = [false; M];

        for &(bit, a, b) in &COUPLING_PAIRS {
            let ia = a as usize;
            let ib = b as usize;
            if (mask & bit) != 0
                && ia < active_motors
                && ib < active_motors
                && !handled[ia]
                && !handled[ib]
            {
                self.step_2dof_pair(ia, ib, ia, ib, motors, clock);
                handled[ia] = true;
                handled[ib] = true;
            }
        }

        for i in 0..active_motors {
            if !handled[i] {
                self.step_1dof_joint(i, i, motors, clock);
            }
        }
    }

    fn step_1dof_joint<MOT, C>(
        &mut self,
        motor_idx: usize,
        joint_idx: usize,
        motors: &mut [MOT],
        clock: &C,
    )
    where
        MOT: MotorControl<C>,
        C: Clock,
    {
        if motor_idx >= motors.len() || joint_idx >= M {
            return;
        }

        let s = if motor_idx < 4 {
            self.topology.sensor_map[motor_idx] as usize
        } else {
            motor_idx
        };

        if s < S {
            self.joints[joint_idx].present_pos = self.sensor_angles[s];
            self.joints[joint_idx].present_vel = self.sensor_velocities[s];
        }

        let now = clock.now_us();
        let v_joint = self.outer_joint_velocity(
            joint_idx,
            self.joints[joint_idx].target_pos,
            self.joints[joint_idx].present_pos,
            now,
        );

        let r = self.joints[joint_idx].gear_ratio;
        let gear_ratio = if libm::fabsf(r) < 1e-4 { 1.0 } else { r };
        let v_mot = v_joint * gear_ratio;

        let v_lim = motors[motor_idx].velocity_limit();
        let limit = if v_lim > 0.0 {
            v_lim
        } else {
            self.motors[motor_idx].velocity_limit
        };

        let v_cmd = if v_mot > limit {
            limit
        } else if v_mot < -limit {
            -limit
        } else {
            v_mot
        };

        self.motors[motor_idx].target = v_cmd;
        motors[motor_idx].move_motor(v_cmd, clock);
    }

    #[inline(never)]
    fn step_2dof_pair<MOT, C>(
        &mut self,
        m1_idx: usize,
        m2_idx: usize,
        j1_idx: usize,
        j2_idx: usize,
        motors: &mut [MOT],
        clock: &C,
    )
    where
        MOT: MotorControl<C>,
        C: Clock,
    {
        if m1_idx >= motors.len() || m2_idx >= motors.len() || j1_idx >= M || j2_idx >= M {
            return;
        }

        let s1 = if m1_idx < 4 {
            self.topology.sensor_map[m1_idx] as usize
        } else {
            m1_idx
        };
        let s2 = if m2_idx < 4 {
            self.topology.sensor_map[m2_idx] as usize
        } else {
            m2_idx
        };

        if !(self.direct_joint_feedback[j1_idx] && self.direct_joint_feedback[j2_idx]) {
            if s1 < S {
                self.joints[j1_idx].present_pos = self.sensor_angles[s1];
                self.joints[j1_idx].present_vel = self.sensor_velocities[s1];
            }
            if s2 < S {
                self.joints[j2_idx].present_pos = self.sensor_angles[s2];
                self.joints[j2_idx].present_vel = self.sensor_velocities[s2];
            }
        }

        let now = clock.now_us();
        let slew_target = |slew_p: &mut f32, slew_t: &mut u32, tgt: f32, pres: f32, max_v: f32| -> f32 {
            if max_v <= 0.0 {
                *slew_p = tgt;
                *slew_t = now;
                return tgt;
            }
            if *slew_t == 0 {
                *slew_p = pres;
                *slew_t = now;
                return *slew_p;
            }
            let dt = (now.wrapping_sub(*slew_t) as f32 * 1e-6).clamp(1e-4, 0.1);
            *slew_t = now;
            let max_step = max_v * dt;
            let diff = tgt - *slew_p;
            if diff > max_step {
                *slew_p += max_step;
            } else if diff < -max_step {
                *slew_p -= max_step;
            } else {
                *slew_p = tgt;
            }
            *slew_p
        };
        let sp_alpha = slew_target(
            &mut self.slew_pos[j1_idx],
            &mut self.slew_ts[j1_idx],
            self.joints[j1_idx].target_pos,
            self.joints[j1_idx].present_pos,
            self.joints[j1_idx].max_vel,
        );
        let sp_beta = slew_target(
            &mut self.slew_pos[j2_idx],
            &mut self.slew_ts[j2_idx],
            self.joints[j2_idx].target_pos,
            self.joints[j2_idx].present_pos,
            self.joints[j2_idx].max_vel,
        );
        let err_alpha = sp_alpha - self.joints[j1_idx].present_pos;
        let err_beta = sp_beta - self.joints[j2_idx].present_pos;

        if self.joint_deadband > 0.0
            && libm::fabsf(err_alpha) < self.joint_deadband
            && libm::fabsf(err_beta) < self.joint_deadband
            && libm::fabsf(self.joints[j1_idx].target_pos - self.joints[j1_idx].present_pos)
                < self.joint_deadband
            && libm::fabsf(self.joints[j2_idx].target_pos - self.joints[j2_idx].present_pos)
                < self.joint_deadband
        {
            self.pid_states[j1_idx].reset();
            self.pid_states[j2_idx].reset();
            self.adrc_states[j1_idx].reset(self.joints[j1_idx].present_pos);
            self.adrc_states[j2_idx].reset(self.joints[j2_idx].present_pos);
            self.motors[m1_idx].target = 0.0;
            self.motors[m2_idx].target = 0.0;
            motors[m1_idx].move_motor(0.0, clock);
            motors[m2_idx].move_motor(0.0, clock);
            return;
        }

        let v_alpha = self.outer_joint_velocity(
            j1_idx,
            sp_alpha,
            self.joints[j1_idx].present_pos,
            now,
        );
        let v_beta = self.outer_joint_velocity(
            j2_idx,
            sp_beta,
            self.joints[j2_idx].present_pos,
            now,
        );

        let r1 = self.joints[j1_idx].gear_ratio;
        let r2 = self.joints[j2_idx].gear_ratio;
        let gear_r1 = if libm::fabsf(r1) < 1e-4 { 1.0 } else { r1 };
        let gear_r2 = if libm::fabsf(r2) < 1e-4 { 1.0 } else { r2 };

        let a = self.diff_matrix[0][0];
        let b = self.diff_matrix[0][1];
        let c = self.diff_matrix[1][0];
        let d = self.diff_matrix[1][1];
        let det = a * d - b * c;
        let (v_m1, v_m2) = if libm::fabsf(det) > 1e-9 {
            let inv_det = 1.0 / det;
            let va = gear_r1 * v_alpha;
            let vb = gear_r2 * v_beta;
            (inv_det * (d * va - b * vb), inv_det * (-c * va + a * vb))
        } else {
            (
                gear_r1 * v_alpha + gear_r2 * v_beta,
                gear_r1 * v_alpha - gear_r2 * v_beta,
            )
        };

        let ff = self.stiction_ff;
        let apply_ff = |v: f32| -> f32 {
            if ff > 0.0 && libm::fabsf(v) > 0.05 {
                if v > 0.0 {
                    v + ff
                } else {
                    v - ff
                }
            } else {
                v
            }
        };
        let v_m1 = apply_ff(v_m1);
        let v_m2 = apply_ff(v_m2);

        let lim1 = {
            let l = motors[m1_idx].velocity_limit();
            if l > 0.0 {
                l
            } else {
                self.motors[m1_idx].velocity_limit
            }
        };
        let lim2 = {
            let l = motors[m2_idx].velocity_limit();
            if l > 0.0 {
                l
            } else {
                self.motors[m2_idx].velocity_limit
            }
        };

        let cmd1 = if v_m1 > lim1 {
            lim1
        } else if v_m1 < -lim1 {
            -lim1
        } else {
            v_m1
        };

        let cmd2 = if v_m2 > lim2 {
            lim2
        } else if v_m2 < -lim2 {
            -lim2
        } else {
            v_m2
        };

        self.motors[m1_idx].target = cmd1;
        self.motors[m2_idx].target = cmd2;
        motors[m1_idx].move_motor(cmd1, clock);
        motors[m2_idx].move_motor(cmd2, clock);
    }

    /// Apply a [`KinematicsConfig`](crate::kinematics::KinematicsConfig) snapshot
    /// to this assembly's downsample ratio, differential matrix (when `kinematics-2dof`
    /// is enabled), and joint pair `(ja_idx, jb_idx)` PID/ADRC/transmission fields.
    pub fn apply_kinematics_config<const LUT_N: usize>(
        &mut self,
        kin: &crate::kinematics::KinematicsConfig<LUT_N>,
        ja_idx: usize,
        jb_idx: usize,
    ) {
        #[cfg(feature = "kinematics-2dof")]
        self.set_2dof_diff_matrix([
            [kin.diff_matrix[0], kin.diff_matrix[1]],
            [kin.diff_matrix[2], kin.diff_matrix[3]],
        ]);
        self.outer_downsample = (kin.outer_downsample as u32).max(1);
        if let Some(ja) = self.joints.get_mut(ja_idx) {
            ja.gear_ratio = kin.gear_ratio;
            ja.backlash = kin.backlash_delta;
            ja.pid_p = kin.outer_pid_alpha[0];
            ja.pid_i = kin.outer_pid_alpha[1];
            ja.pid_d = kin.outer_pid_alpha[2];
            ja.max_vel = kin.outer_pid_alpha[3];
            ja.outer_controller = OuterController::from_mode_byte(kin.outer_controller_alpha);
            ja.adrc_omega_c = kin.adrc_alpha[0];
            ja.adrc_omega_o = kin.adrc_alpha[1];
            ja.adrc_b0 = kin.adrc_alpha[2];
            ja.adrc_limit = kin.adrc_alpha[3];
        }
        if let Some(jb) = self.joints.get_mut(jb_idx) {
            jb.gear_ratio = kin.gear_ratio;
            jb.backlash = kin.backlash_delta;
            jb.pid_p = kin.outer_pid_beta[0];
            jb.pid_i = kin.outer_pid_beta[1];
            jb.pid_d = kin.outer_pid_beta[2];
            jb.max_vel = kin.outer_pid_beta[3];
            jb.outer_controller = OuterController::from_mode_byte(kin.outer_controller_beta);
            jb.adrc_omega_c = kin.adrc_beta[0];
            jb.adrc_omega_o = kin.adrc_beta[1];
            jb.adrc_b0 = kin.adrc_beta[2];
            jb.adrc_limit = kin.adrc_beta[3];
        }
    }
}
