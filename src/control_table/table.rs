use super::registers::*;

/// Canonical table of all 6 unordered 2-DOF motor pairs on a 4-channel controller.
///
/// Each entry is `(bit_mask, motor_a, motor_b)` in clamping priority order:
/// - `0x01`: `(0, 1)`
/// - `0x02`: `(2, 3)`
/// - `0x04`: `(1, 2)`
/// - `0x08`: `(0, 2)`
/// - `0x10`: `(0, 3)`
/// - `0x20`: `(1, 3)`
pub const COUPLING_PAIRS: [(u8, u8, u8); 6] = [
    (0x01, 0, 1),
    (0x02, 2, 3),
    (0x04, 1, 2),
    (0x08, 0, 2),
    (0x10, 0, 3),
    (0x20, 1, 3),
];

/// Resolve an active 2-DOF coupled motor pair `(ia, ib)` from `coupling_mask`,
/// preferring a pair that contains `preferred_motor` when specified.
pub const fn resolve_2dof_pair(
    coupling_mask: u8,
    n_motors: usize,
    preferred_motor: Option<usize>,
) -> Option<(usize, usize)> {
    if let Some(m) = preferred_motor {
        let mut i = 0;
        while i < COUPLING_PAIRS.len() {
            let (bit, a, b) = COUPLING_PAIRS[i];
            let ia = a as usize;
            let ib = b as usize;
            if (coupling_mask & bit) != 0 && ia < n_motors && ib < n_motors && (ia == m || ib == m)
            {
                return Some((ia, ib));
            }
            i += 1;
        }
    }
    let mut i = 0;
    while i < COUPLING_PAIRS.len() {
        let (bit, a, b) = COUPLING_PAIRS[i];
        let ia = a as usize;
        let ib = b as usize;
        if (coupling_mask & bit) != 0 && ia < n_motors && ib < n_motors {
            return Some((ia, ib));
        }
        i += 1;
    }
    None
}

/// Borrow two distinct elements `ia != ib` mutably from `slice` without `unsafe`.
#[inline]
pub fn split_pair_mut<T>(slice: &mut [T], ia: usize, ib: usize) -> (&mut T, &mut T) {
    if ia < ib {
        let (left, right) = slice.split_at_mut(ib);
        (&mut left[ia], &mut right[0])
    } else {
        let (left, right) = slice.split_at_mut(ia);
        (&mut right[0], &mut left[ib])
    }
}

/// Clamp a raw coupling mask for `n_motors` channels, enforcing non-overlapping 2-DOF pairs.
///
/// Bits outside `0x3F` (`COUPLING_PAIRS`) and pairs referencing motors `>= n_motors`
/// are ignored. When multiple requested bits share a motor, earlier entries in
/// [`COUPLING_PAIRS`] take precedence and overlapping bits are cleared.
pub const fn clamp_coupling_mask_for_motors(mask: u8, n_motors: usize) -> u8 {
    let mut out = 0u8;
    let mut used = 0u8;
    let mut i = 0;
    while i < COUPLING_PAIRS.len() {
        let (bit, a, b) = COUPLING_PAIRS[i];
        if (mask & bit) != 0 && (a as usize) < n_motors && (b as usize) < n_motors {
            let pair_motors = (1u8 << a) | (1u8 << b);
            if (used & pair_motors) == 0 {
                out |= bit;
                used |= pair_motors;
            }
        }
        i += 1;
    }
    out
}

/// Clamp a raw coupling mask to non-overlapping 2-DOF pair bits for a 4-motor assembly.
pub const fn clamp_coupling_mask(mask: u8) -> u8 {
    clamp_coupling_mask_for_motors(mask, 4)
}

/// Why a transactional config apply was rejected.
///
/// Returned by [`ControlTable::validate_config`],
/// [`ControlTable::apply_config`], and
/// [`ControlTable::apply_config_candidate`]. A rejection never partially
/// modifies the committed table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApplyConfigError {
    /// Sensor slot holds a byte that is not a known [`SensorType`].
    InvalidSensorType { slot: usize, value: u8 },
    /// Sensor type's bit is outside the slot's `supported_mask`.
    UnsupportedSensorType { slot: usize, value: u8 },
    /// Candidate would change a locked (`!runtime_configurable`) slot's sensor.
    LockedSensorSlot { slot: usize },
    /// PWM frequency outside `[MIN_PWM_FREQUENCY_HZ, MAX_PWM_FREQUENCY_HZ]` (and non-zero).
    InvalidPwmFrequency { value: u32 },
    /// A scalar safety limit (current/velocity/voltage/temperature) is negative or non-finite.
    InvalidLimit { register: usize },
    /// `MinPositionLimit > MaxPositionLimit`, or either is non-finite.
    InvalidPositionLimits,
    /// Bus-voltage window is negative, non-finite, or inverted.
    InvalidBusVoltageRange,
    /// Coupling mask sets bits outside the defined 2-DOF pair bits (`0x3F`).
    InvalidCouplingMask { value: u8 },
    /// Motor slot holds a byte that is not a known [`MotorType`].
    InvalidMotorType { slot: usize, value: u8 },
    /// Motor type's bit is outside the driver slot's capable-motor mask.
    UnsupportedMotorType { slot: usize, value: u8 },
    /// Candidate would change a locked (`!runtime_configurable`) driver
    /// slot's motor type.
    LockedMotorSlot { slot: usize },
    /// Motor type claims more half-bridges than its driver slot provides.
    MotorClaimExceedsDriver { slot: usize, claim: u8, count: u8 },
    /// Total claimed half-bridges exceed the total provided by the
    /// half-bridge-backed driver slots.
    HalfBridgeBudgetExceeded { claimed: u16, total: u16 },
    /// Joint slot holds a byte that is not a known [`OuterControllerMode`].
    InvalidOuterControllerMode { slot: usize, value: u8 },
    /// Joint slot selects ADRC with tuning outside
    /// [`adrc_params_valid`] (`ωc`/`ωo`/`b0` must be finite-positive
    /// within their windows, `limit` finite non-negative).
    InvalidAdrcParams { slot: usize },
}

/// Standardized 512-byte Control Table data structure.
#[derive(Clone, Copy)]
pub struct ControlTable {
    bytes: [u8; CONTROL_TABLE_SIZE],
    /// Per-slot read-only capability bitmasks (bits 0..14 = `1 << SensorType as u8`,
    /// bit 15 = [`SENSOR_MASK_LOCKED_BIT`] when `!runtime_configurable`).
    sensor_supported_masks: [u16; 4],
    /// Per-driver-slot read-only capable-motor masks (bits = `1 << MotorType
    /// as u8`, bit 15 = [`MOTOR_MASK_LOCKED_BIT`] when locked). Mirrors
    /// `sensor_supported_masks`; seeded from BSP driver presets.
    driver_capable_motor_masks: [u16; 4],
    /// Per-driver-slot half-bridge counts (`0` = indexed STEP/DIR silicon).
    driver_half_bridge_counts: [u8; 4],
    /// Per-joint outer-controller mode bytes (`OuterController{i}Mode`,
    /// extended MultiBus space `0x264..0x267` like the driver masks).
    outer_controller_modes: [u8; 4],
    /// Per-joint ADRC controller bandwidth `ωc` (extended `0x268 + 16·i`).
    adrc_omega_c: [f32; 4],
    /// Per-joint ADRC observer bandwidth `ωo`.
    adrc_omega_o: [f32; 4],
    /// Per-joint ADRC nominal control gain `b0`.
    adrc_b0: [f32; 4],
    /// Per-joint ADRC symmetric output limit (`0` = unlimited).
    adrc_limit: [f32; 4],
    /// Dedicated non-overlapping hardware silicon UID storage (12 bytes, RO).
    /// Kept out of `self.bytes[0x04..0x10]` so it never collides with
    /// `REG_NODE_ID` (`0x06`) or `REG_CMD_*` (`0x0B..=0x0D`).
    hardware_uid: [u8; 12],
    /// Dedicated non-overlapping per-motor phase B current offsets (4 × f32,
    /// extended `0x310..0x320`). Kept out of the full 32-byte motor slot so
    /// writing motor `i`'s offset B never overwrites motor `i+1`.
    motor_current_offset_b: [f32; 4],
    /// Velocity loop derivative gain (`REG_VEL_D_GAIN`, extended `0x320`).
    vel_d_gain: f32,
    /// Current loop proportional gain (`REG_CURRENT_P_GAIN`, extended `0x324`).
    current_p_gain: f32,
    /// Current loop integral gain (`REG_CURRENT_I_GAIN`, extended `0x328`).
    current_i_gain: f32,
    /// Current loop derivative gain (`REG_CURRENT_D_GAIN`, extended `0x32C`).
    current_d_gain: f32,
    /// Dedicated non-overlapping joint name storage (up to 15 bytes null-padded
    /// UTF-8 per joint `0..3`). Kept out of `self.bytes[REG_JOINTn_NAME..]` so
    /// 12..15-byte names never overwrite `REG_CALIBRATION_*`,
    /// `REG_SENSOR*_BUS_ADDR`, `REG_SENSOR*_ANGLE_PLANE`, `REG_KP_VELOCITY`,
    /// `REG_SENSOR_BUS_FREQ_HZ`, or `REG_SENSOR_RANGE..TEMPCO`.
    joint_names: [[u8; 15]; 4],
    /// Raw HIL telemetry (`SampleTimestampUs`, extended `0x2A8`): MCU µs
    /// timestamp of the latest control-loop sample.
    sample_timestamp_us: u32,
    /// Raw HIL telemetry (`SampleLoopTimeUs`, extended `0x2AC`): measured
    /// duration of that tick (µs); mirrored into the in-table
    /// `REG_LOOP_TIME_US` (`0x1D0`) by [`Self::set_raw_telemetry`].
    sample_loop_time_us: u16,
    /// Raw HIL telemetry (`RawSensorAngle`, extended `0x2B0`): raw sensor
    /// angle in `[0, 2π)` before offset/direction transforms.
    raw_sensor_angle: f32,
    /// Raw HIL telemetry (`PhaseCurrentA`, extended `0x2B4`).
    phase_current_a: f32,
    /// Raw HIL telemetry (`PhaseCurrentB`, extended `0x2B8`).
    phase_current_b: f32,
    /// Raw HIL telemetry (`PhaseCurrentC`, extended `0x2BC`).
    phase_current_c: f32,
    /// Auxiliary sensor capability bitmask (`AuxCapabilityMask`, extended `0x2C0`).
    aux_capability_mask: u32,
    /// IMU/Accel status flags (`ImuStatus`, extended `0x2C4`).
    imu_status: u16,
    /// IMU/Accel latched event flags (`ImuEvents`, extended `0x2C6`, R/W1C).
    imu_events: u16,
    /// IMU/Accel sample timestamp in µs (`ImuTimestampUs`, extended `0x2C8`).
    imu_timestamp_us: u32,
    /// IMU/Accel monotonic sequence counter (`ImuSeq`, extended `0x2CC`).
    imu_seq: u32,
    /// IMU/Accel linear acceleration `[x, y, z]` in m/s² (`ImuAccelX/Y/Z`, `0x2D0..0x2DC`).
    imu_accel: [f32; 3],
    /// IMU/Accel angular velocity `[x, y, z]` in rad/s (`ImuGyroX/Y/Z`, `0x2DC..0x2E8`).
    imu_gyro: [f32; 3],
    /// IMU/Accel die temperature in °C (`ImuTempC`, `0x2E8`).
    imu_temp_c: f32,
    /// Magnetometer status flags (`MagStatus`, extended `0x2EC`).
    mag_status: u16,
    /// Magnetometer sample timestamp in µs (`MagTimestampUs`, extended `0x2F0`).
    mag_timestamp_us: u32,
    /// Magnetometer monotonic sequence counter (`MagSeq`, extended `0x2F4`).
    mag_seq: u32,
    /// Magnetometer flux density `[x, y, z]` in µT (`MagX/Y/Z`, `0x2F8..0x304`).
    mag_ut: [f32; 3],
}

/// Default driver-slot state before BSP seeding: every motor type capable,
/// unlocked, on a permissive 3-half-bridge stage (mirrors the permissive
/// default sensor mask `0x7FFF`).
const DEFAULT_DRIVER_CAPABLE_MASKS: [u16; 4] = [0x000F; 4];
const DEFAULT_DRIVER_HALF_BRIDGE_COUNTS: [u8; 4] = [3; 4];

impl Default for ControlTable {
    fn default() -> Self {
        let mut table = Self {
            bytes: [0u8; CONTROL_TABLE_SIZE],
            sensor_supported_masks: [0x7FFF; 4],
            driver_capable_motor_masks: DEFAULT_DRIVER_CAPABLE_MASKS,
            driver_half_bridge_counts: DEFAULT_DRIVER_HALF_BRIDGE_COUNTS,
            outer_controller_modes: [0; 4],
            adrc_omega_c: [0.0; 4],
            adrc_omega_o: [0.0; 4],
            adrc_b0: [0.0; 4],
            adrc_limit: [0.0; 4],
            hardware_uid: [0u8; 12],
            motor_current_offset_b: [0.0; 4],
            vel_d_gain: 0.0,
            current_p_gain: 0.0,
            current_i_gain: 0.0,
            current_d_gain: 0.0,
            joint_names: [[0u8; 15]; 4],
            sample_timestamp_us: 0,
            sample_loop_time_us: 0,
            raw_sensor_angle: 0.0,
            phase_current_a: f32::NAN,
            phase_current_b: f32::NAN,
            phase_current_c: f32::NAN,
            aux_capability_mask: 0,
            imu_status: 0,
            imu_events: 0,
            imu_timestamp_us: 0,
            imu_seq: 0,
            imu_accel: [0.0; 3],
            imu_gyro: [0.0; 3],
            imu_temp_c: 0.0,
            mag_status: 0,
            mag_timestamp_us: 0,
            mag_seq: 0,
            mag_ut: [0.0; 3],
        };
        table.load_factory_defaults();
        table
    }
}

impl ControlTable {
    /// Register offset for device bus target address (`0x06`).
    pub const NODE_ID: usize = REG_NODE_ID;
    /// Register offset for warm bootloader reboot command (`0x0B`).
    pub const CMD_REBOOT_BOOTLOADER: usize = REG_CMD_REBOOT_BOOTLOADER;
    /// Register offset for interactive guided calibration trigger (`0x0C`).
    pub const CMD_RUN_CALIBRATION: usize = REG_CMD_RUN_CALIBRATION;
    /// Register offset for on-demand sensor discovery trigger (`0x0D`).
    pub const CMD_SCAN_SENSORS: usize = REG_CMD_SCAN_SENSORS;
    /// Register offset for calibration voltage safe clamp (`0x24`).
    pub const CALIBRATION_VOLTAGE: usize = REG_CALIBRATION_VOLTAGE;
    /// Register offset for calibration validity status flag (`0x28`).
    pub const CALIBRATION_VALID: usize = REG_CALIBRATION_VALID;
    /// Register offset for velocity loop proportional gain Kp (`0x48`).
    pub const KP_VELOCITY: usize = REG_KP_VELOCITY;

    /// Create a zero-initialized Control Table.
    pub const fn empty() -> Self {
        Self {
            bytes: [0u8; CONTROL_TABLE_SIZE],
            sensor_supported_masks: [0x7FFF; 4],
            driver_capable_motor_masks: DEFAULT_DRIVER_CAPABLE_MASKS,
            driver_half_bridge_counts: DEFAULT_DRIVER_HALF_BRIDGE_COUNTS,
            outer_controller_modes: [0; 4],
            adrc_omega_c: [0.0; 4],
            adrc_omega_o: [0.0; 4],
            adrc_b0: [0.0; 4],
            adrc_limit: [0.0; 4],
            hardware_uid: [0u8; 12],
            motor_current_offset_b: [0.0; 4],
            vel_d_gain: 0.0,
            current_p_gain: 0.0,
            current_i_gain: 0.0,
            current_d_gain: 0.0,
            joint_names: [[0u8; 15]; 4],
            sample_timestamp_us: 0,
            sample_loop_time_us: 0,
            raw_sensor_angle: 0.0,
            phase_current_a: f32::NAN,
            phase_current_b: f32::NAN,
            phase_current_c: f32::NAN,
            aux_capability_mask: 0,
            imu_status: 0,
            imu_events: 0,
            imu_timestamp_us: 0,
            imu_seq: 0,
            imu_accel: [0.0; 3],
            imu_gyro: [0.0; 3],
            imu_temp_c: 0.0,
            mag_status: 0,
            mag_timestamp_us: 0,
            mag_seq: 0,
            mag_ut: [0.0; 3],
        }
    }

    /// Create a new Control Table initialized with factory defaults.
    pub fn new() -> Self {
        Self::default()
    }

    /// Reset all EEPROM and RAM parameters to factory defaults.
    pub fn load_factory_defaults(&mut self) {
        self.bytes.fill(0);
        self.sensor_supported_masks = [0x7FFF; 4];
        self.driver_capable_motor_masks = DEFAULT_DRIVER_CAPABLE_MASKS;
        self.driver_half_bridge_counts = DEFAULT_DRIVER_HALF_BRIDGE_COUNTS;
        // ADRC factory defaults: every joint on the (behaviour-identical)
        // PID outer loop with a valid conservative ADRC tuning staged, so
        // switching a joint to Adrc is a one-register mode write.
        self.outer_controller_modes = [OuterControllerMode::Pid as u8; 4];
        self.adrc_omega_c = [DEFAULT_ADRC_OMEGA_C; 4];
        self.adrc_omega_o = [DEFAULT_ADRC_OMEGA_O; 4];
        self.adrc_b0 = [DEFAULT_ADRC_B0; 4];
        self.adrc_limit = [DEFAULT_ADRC_LIMIT; 4];
        self.hardware_uid = [0u8; 12];
        self.motor_current_offset_b = [0.0; 4];
        self.vel_d_gain = 0.0;
        self.current_p_gain = 0.0;
        self.current_i_gain = 0.0;
        self.current_d_gain = 0.0;
        self.joint_names = [[0u8; 15]; 4];
        // Raw HIL telemetry resets with the table: unequipped phase
        // currents report NAN, the raw angle starts at 0.0 (the
        // documented no-sensor value).
        self.sample_timestamp_us = 0;
        self.sample_loop_time_us = 0;
        self.raw_sensor_angle = 0.0;
        self.phase_current_a = f32::NAN;
        self.phase_current_b = f32::NAN;
        self.phase_current_c = f32::NAN;
        self.aux_capability_mask = 0;
        self.imu_status = 0;
        self.imu_events = 0;
        self.imu_timestamp_us = 0;
        self.imu_seq = 0;
        self.imu_accel = [0.0; 3];
        self.imu_gyro = [0.0; 3];
        self.imu_temp_c = 0.0;
        self.mag_status = 0;
        self.mag_timestamp_us = 0;
        self.mag_seq = 0;
        self.mag_ut = [0.0; 3];

        // EEPROM Identification
        self.write_u16(REG_MODEL_NUMBER, 0x0503);
        self.write_u8(REG_FIRMWARE_VERSION, 0x01);
        self.write_u8(REG_PROTOCOL_VERSION, 0x02);
        self.write_u8(REG_NODE_ID, 0x40); // Default address 0x40 (offset 0x06)
        self.write_u8(REG_BOARD_NODE_ID, 0x40); // Default address 0x40 (offset 0x10)
        self.write_u8(REG_CMD_REBOOT_BOOTLOADER, 0x00);
        self.write_u8(REG_CMD_RUN_CALIBRATION, 0x00);
        self.write_u8(REG_CMD_SCAN_SENSORS, 0x00);
        self.write_u8(REG_JOINT0_ADDR, 0);
        self.write_u8(REG_JOINT1_ADDR, 1);
        self.write_u8(REG_JOINT2_ADDR, 2);
        self.write_u8(REG_JOINT3_ADDR, 3);
        self.write_f32(REG_CALIBRATION_VOLTAGE, 1.5);
        self.write_u8(REG_CALIBRATION_VALID, 0x00);
        self.write_f32(REG_KP_VELOCITY, 0.5);

        // Runtime Sensor & Bus Defaults (persisted in EEPROM 0x54..0x5F)
        self.write_u32(REG_SENSOR_BUS_FREQ_HZ, 400_000);
        self.write_u8(REG_SENSOR_RANGE, 1); // Range::High
        for slot in 0..4 {
            self.set_sensor_mag_range(slot, 0x03); // XY=High, Z=High
            self.set_disable_mode(slot, barefoc_registers::DISABLE_MODE_COAST);
        }
        self.write_u8(REG_SENSOR_AVERAGING, 0); // Avg1x
        self.write_u8(REG_SENSOR_CRC_ENABLE, 0); // CRC disabled
        self.write_u32(REG_PWM_FREQUENCY_HZ, DEFAULT_PWM_FREQUENCY_HZ);

        // Linear 4-Axis Motor Bank Defaults (0x60..0xDF)
        for i in 0..4 {
            self.set_motor_zero_electric_angle(i, f32::NAN);
            self.set_motor_sensor_direction(i, 0); // UNKNOWN
        }

        self.write_u8(REG_OPERATING_MODE, OperatingMode::Position as u8);
        self.write_u8(REG_SECONDARY_ID, 0xFD);
        // 0xE2 is reserved; 0xE3 defaults to all axes independent 1-DOF.
        self.write_u8(REG_COUPLING_MASK, 0x00);

        // Soft Limits & Protection
        self.write_f32(REG_HOMING_OFFSET, 0.0);
        self.write_f32(REG_CURRENT_LIMIT, 1.5); // 1.5 A for DRV8411
        self.write_f32(REG_ACCELERATION_LIMIT, 50.0); // 50 rad/s^2
        self.write_f32(REG_VELOCITY_LIMIT, 25.0); // 25 rad/s
        self.write_f32(REG_MIN_POSITION_LIMIT, -3.14159265);
        self.write_f32(REG_MAX_POSITION_LIMIT, 3.14159265);
        self.write_f32(REG_VOLTAGE_LIMIT, 5.0); // 5.0 V
        self.write_f32(REG_TEMPERATURE_LIMIT, 75.0); // 75 deg C thermal trip (MOSFET alias)
        self.write_f32(REG_TEMP_LIMIT_MCU, 75.0); // MCU thermal trip
        self.write_f32(REG_TEMP_LIMIT_MOTOR, 75.0); // Motor winding thermal trip
        self.write_f32(REG_MIN_BUS_VOLTAGE, 3.0); // 3.0 V undervoltage
        self.write_f32(REG_MAX_BUS_VOLTAGE, 9.0); // 9.0 V overvoltage (2S LiPo: 8.4 V full + margin)

        // Default Control Gains
        self.write_f32(REG_POS_P_GAIN, 20.0);
        self.write_f32(REG_POS_I_GAIN, 0.0);
        self.write_f32(REG_POS_D_GAIN, 0.1);

        self.write_f32(REG_VEL_P_GAIN, 0.5);
        self.write_f32(REG_VEL_I_GAIN, 10.0);
        self.write_f32(REG_VEL_D_GAIN, 0.0);

        self.write_f32(REG_CURRENT_P_GAIN, 3.0);
        self.write_f32(REG_CURRENT_I_GAIN, 300.0);
        self.write_f32(REG_CURRENT_D_GAIN, 0.0);

        // Volatile defaults
        self.write_u8(REG_TORQUE_ENABLE, 0); // Disabled by default
        // New zones report NAN until a sensor is fitted; the legacy u16 MOSFET
        // channel stays zero-initialized at 0x142.
        self.write_f32(REG_PRESENT_TEMP_MCU, f32::NAN);
        self.write_f32(REG_PRESENT_TEMP_MOTOR, f32::NAN);

        // Extended telemetry: unequipped float channels report NAN, while
        // integer / status channels stay zero-initialized above.
        for offset in [
            REG_PRESENT_BUS_CURRENT,
            REG_PRESENT_BUS_POWER,
            REG_ACCUMULATED_ENERGY,
            REG_FOC_IQ_MEASURED,
            REG_FOC_ID_MEASURED,
            REG_MODULATION_INDEX,
            REG_PRESENT_TORQUE,
            REG_PRESENT_ACCELERATION,
            REG_TRACKING_ERROR,
            REG_GEAR_DEFLECTION,
            REG_GOAL_TORQUE_FF,
            REG_IMPEDANCE_KP,
            REG_IMPEDANCE_KD,
            REG_MAG_FIELD_MAGNITUDE,
            REG_IN_POSITION_BAND,
            REG_POSITION_DEADBAND,
            REG_TOTAL_OPERATING_HOURS,
        ] {
            self.write_f32(offset, f32::NAN);
        }
        self.write_f64(REG_TOTAL_REVOLUTIONS, f64::NAN);

        self.write_f32(REG_PROFILE_VELOCITY, 10.0);
        self.write_f32(REG_PROFILE_ACCELERATION, 25.0);
    }

    /// Read an immutable byte slice of the entire 512-byte table.
    pub fn as_bytes(&self) -> &[u8; CONTROL_TABLE_SIZE] {
        &self.bytes
    }

    /// Access the raw byte buffer mutably.
    pub fn as_bytes_mut(&mut self) -> &mut [u8; CONTROL_TABLE_SIZE] {
        &mut self.bytes
    }

    /// Read an immutable view of the 224-byte non-volatile EEPROM section.
    pub fn eeprom_bytes(&self) -> &[u8; EEPROM_AREA_SIZE] {
        let slice: &[u8] = &self.bytes[0..EEPROM_AREA_SIZE];
        slice.try_into().unwrap()
    }

    /// Read a mutable view of the 224-byte non-volatile EEPROM section.
    pub fn eeprom_bytes_mut(&mut self) -> &mut [u8; EEPROM_AREA_SIZE] {
        let slice: &mut [u8] = &mut self.bytes[0..EEPROM_AREA_SIZE];
        slice.try_into().unwrap()
    }

    /// Read an immutable view of the 288-byte volatile RAM section.
    pub fn ram_bytes(&self) -> &[u8; RAM_AREA_SIZE] {
        let slice: &[u8] = &self.bytes[EEPROM_AREA_SIZE..CONTROL_TABLE_SIZE];
        slice.try_into().unwrap()
    }

    /// Read a mutable view of the 288-byte volatile RAM section.
    pub fn ram_bytes_mut(&mut self) -> &mut [u8; RAM_AREA_SIZE] {
        let slice: &mut [u8] = &mut self.bytes[EEPROM_AREA_SIZE..CONTROL_TABLE_SIZE];
        slice.try_into().unwrap()
    }

    // Direct offset helpers
    pub fn read_u8(&self, offset: usize) -> u8 {
        if offset < CONTROL_TABLE_SIZE {
            self.bytes[offset]
        } else {
            0
        }
    }

    pub fn write_u8(&mut self, offset: usize, val: u8) {
        if offset < CONTROL_TABLE_SIZE {
            self.bytes[offset] = val;
        }
    }

    pub fn read_u16(&self, offset: usize) -> u16 {
        if offset + 2 <= CONTROL_TABLE_SIZE {
            u16::from_le_bytes([self.bytes[offset], self.bytes[offset + 1]])
        } else {
            0
        }
    }

    pub fn write_u16(&mut self, offset: usize, val: u16) {
        if offset + 2 <= CONTROL_TABLE_SIZE {
            let b = val.to_le_bytes();
            self.bytes[offset..offset + 2].copy_from_slice(&b);
        }
    }

    pub fn read_i32(&self, offset: usize) -> i32 {
        if offset + 4 <= CONTROL_TABLE_SIZE {
            i32::from_le_bytes([
                self.bytes[offset],
                self.bytes[offset + 1],
                self.bytes[offset + 2],
                self.bytes[offset + 3],
            ])
        } else {
            0
        }
    }

    pub fn write_i32(&mut self, offset: usize, val: i32) {
        if offset + 4 <= CONTROL_TABLE_SIZE {
            let b = val.to_le_bytes();
            self.bytes[offset..offset + 4].copy_from_slice(&b);
        }
    }

    pub fn read_f32(&self, offset: usize) -> f32 {
        match offset {
            REG_VEL_D_GAIN => return self.vel_d_gain,
            REG_CURRENT_P_GAIN => return self.current_p_gain,
            REG_CURRENT_I_GAIN => return self.current_i_gain,
            REG_CURRENT_D_GAIN => return self.current_d_gain,
            REG_MOTOR0_CURRENT_OFFSET_B => return self.motor_current_offset_b[0],
            REG_MOTOR1_CURRENT_OFFSET_B => return self.motor_current_offset_b[1],
            REG_MOTOR2_CURRENT_OFFSET_B => return self.motor_current_offset_b[2],
            REG_MOTOR3_CURRENT_OFFSET_B => return self.motor_current_offset_b[3],
            _ => {}
        }
        if offset + 4 <= CONTROL_TABLE_SIZE {
            f32::from_le_bytes([
                self.bytes[offset],
                self.bytes[offset + 1],
                self.bytes[offset + 2],
                self.bytes[offset + 3],
            ])
        } else {
            0.0
        }
    }

    pub fn write_f32(&mut self, offset: usize, val: f32) {
        match offset {
            REG_VEL_D_GAIN => {
                self.vel_d_gain = val;
                return;
            }
            REG_CURRENT_P_GAIN => {
                self.current_p_gain = val;
                return;
            }
            REG_CURRENT_I_GAIN => {
                self.current_i_gain = val;
                return;
            }
            REG_CURRENT_D_GAIN => {
                self.current_d_gain = val;
                return;
            }
            REG_MOTOR0_CURRENT_OFFSET_B => {
                self.motor_current_offset_b[0] = val;
                return;
            }
            REG_MOTOR1_CURRENT_OFFSET_B => {
                self.motor_current_offset_b[1] = val;
                return;
            }
            REG_MOTOR2_CURRENT_OFFSET_B => {
                self.motor_current_offset_b[2] = val;
                return;
            }
            REG_MOTOR3_CURRENT_OFFSET_B => {
                self.motor_current_offset_b[3] = val;
                return;
            }
            _ => {}
        }
        if offset + 4 <= CONTROL_TABLE_SIZE {
            let b = val.to_le_bytes();
            self.bytes[offset..offset + 4].copy_from_slice(&b);
        }
    }

    /// Read a little-endian 64-bit float (f64) from `offset`.
    ///
    /// Used by the 64-bit odometer channel at [`REG_TOTAL_REVOLUTIONS`].
    pub fn read_f64(&self, offset: usize) -> f64 {
        if offset + 8 <= CONTROL_TABLE_SIZE {
            f64::from_le_bytes([
                self.bytes[offset],
                self.bytes[offset + 1],
                self.bytes[offset + 2],
                self.bytes[offset + 3],
                self.bytes[offset + 4],
                self.bytes[offset + 5],
                self.bytes[offset + 6],
                self.bytes[offset + 7],
            ])
        } else {
            0.0
        }
    }

    /// Write a little-endian 64-bit float (f64) to `offset`.
    ///
    /// Used by the 64-bit odometer channel at [`REG_TOTAL_REVOLUTIONS`].
    pub fn write_f64(&mut self, offset: usize, val: f64) {
        if offset + 8 <= CONTROL_TABLE_SIZE {
            let b = val.to_le_bytes();
            self.bytes[offset..offset + 8].copy_from_slice(&b);
        }
    }

    /// Read a little-endian 32-bit unsigned integer from `offset`.
    pub fn read_u32(&self, offset: usize) -> u32 {
        if offset + 4 <= CONTROL_TABLE_SIZE {
            u32::from_le_bytes([
                self.bytes[offset],
                self.bytes[offset + 1],
                self.bytes[offset + 2],
                self.bytes[offset + 3],
            ])
        } else {
            0
        }
    }

    /// Write a little-endian 32-bit unsigned integer to `offset`.
    pub fn write_u32(&mut self, offset: usize, val: u32) {
        if offset + 4 <= CONTROL_TABLE_SIZE {
            let b = val.to_le_bytes();
            self.bytes[offset..offset + 4].copy_from_slice(&b);
        }
    }

    // Typed field getters and setters
    /// Read hardware silicon UID (12 bytes, RO).
    pub fn hardware_uid(&self) -> &[u8; 12] {
        &self.hardware_uid
    }

    /// Set hardware silicon UID (12 bytes).
    pub fn set_hardware_uid(&mut self, uid: &[u8; 12]) {
        self.hardware_uid.copy_from_slice(uid);
    }

    /// Read user-configurable board name (up to 15 bytes null-padded UTF-8).
    pub fn board_name(&self) -> &str {
        let slice = &self.bytes[REG_BOARD_NAME..REG_BOARD_NAME + 15];
        let len = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
        core::str::from_utf8(&slice[..len]).unwrap_or("")
    }

    /// Set user-configurable board name (up to 15 bytes null-padded UTF-8).
    pub fn set_board_name(&mut self, name: &str) {
        let bytes = name.as_bytes();
        let copy_len = bytes.len().min(15);
        self.bytes[REG_BOARD_NAME..REG_BOARD_NAME + copy_len].copy_from_slice(&bytes[..copy_len]);
        self.bytes[REG_BOARD_NAME + copy_len..REG_BOARD_NAME + 15].fill(0);
    }

    /// Read board node ID (device address, 0..127).
    pub fn board_node_id(&self) -> u8 {
        let b = self.read_u8(REG_BOARD_NODE_ID);
        if b != 0 {
            b
        } else {
            self.read_u8(REG_NODE_ID)
        }
    }

    /// Set board node ID (device address, 0..127).
    pub fn set_board_node_id(&mut self, id: u8) {
        self.write_u8(REG_BOARD_NODE_ID, id);
        self.write_u8(REG_NODE_ID, id);
    }

    /// Read joint servo address (0..127) for joint `index` (0..3).
    pub fn joint_addr(&self, index: usize) -> u8 {
        match index {
            0 => self.read_u8(REG_JOINT0_ADDR),
            1 => self.read_u8(REG_JOINT1_ADDR),
            2 => self.read_u8(REG_JOINT2_ADDR),
            3 => self.read_u8(REG_JOINT3_ADDR),
            _ => 0,
        }
    }

    /// Set joint servo address (0..127) for joint `index` (0..3).
    pub fn set_joint_addr(&mut self, index: usize, addr: u8) {
        let clamped = addr.min(127);
        let offset = match index {
            0 => REG_JOINT0_ADDR,
            1 => REG_JOINT1_ADDR,
            2 => REG_JOINT2_ADDR,
            3 => REG_JOINT3_ADDR,
            _ => return,
        };
        self.write_u8(offset, clamped);
    }

    /// Read joint name (up to 15 bytes null-padded UTF-8) for joint `index` (0..3).
    pub fn joint_name(&self, index: usize) -> &str {
        let Some(slice) = self.joint_names.get(index) else {
            return "";
        };
        let len = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
        core::str::from_utf8(&slice[..len]).unwrap_or("")
    }

    /// Set joint name (up to 15 bytes null-padded UTF-8) for joint `index` (0..3).
    pub fn set_joint_name(&mut self, index: usize, name: &str) {
        let Some(dst) = self.joint_names.get_mut(index) else {
            return;
        };
        let bytes = name.as_bytes();
        let copy_len = bytes.len().min(dst.len());
        dst[..copy_len].copy_from_slice(&bytes[..copy_len]);
        dst[copy_len..].fill(0);
    }

    // -----------------------------------------------------------------------
    // Motor Bank Parameter Accessors (Index 0..3)
    // -----------------------------------------------------------------------

    #[inline]
    fn motor_base(index: usize) -> Option<usize> {
        if index < 4 {
            Some(MOTOR_BANK_START + index * MOTOR_SLOT_SIZE)
        } else {
            None
        }
    }

    /// Read motor pole pairs (u16) for motor `index` (0..3).
    pub fn motor_pole_pairs(&self, index: usize) -> u16 {
        match Self::motor_base(index) {
            Some(base) => self.read_u16(base + REG_MOTORx_POLE_PAIRS),
            None => 0,
        }
    }

    /// Set motor pole pairs (u16) for motor `index` (0..3).
    pub fn set_motor_pole_pairs(&mut self, index: usize, val: u16) {
        if let Some(base) = Self::motor_base(index) {
            self.write_u16(base + REG_MOTORx_POLE_PAIRS, val);
        }
    }

    /// Read motor phase resistance in Ohms (f32) for motor `index` (0..3).
    pub fn motor_phase_resistance(&self, index: usize) -> f32 {
        match Self::motor_base(index) {
            Some(base) => self.read_f32(base + REG_MOTORx_PHASE_RESISTANCE),
            None => 0.0,
        }
    }

    /// Set motor phase resistance in Ohms (f32) for motor `index` (0..3).
    pub fn set_motor_phase_resistance(&mut self, index: usize, val: f32) {
        if let Some(base) = Self::motor_base(index) {
            self.write_f32(base + REG_MOTORx_PHASE_RESISTANCE, val);
        }
    }

    /// Read motor phase inductance in Henries (f32) for motor `index` (0..3).
    pub fn motor_phase_inductance(&self, index: usize) -> f32 {
        match Self::motor_base(index) {
            Some(base) => self.read_f32(base + REG_MOTORx_PHASE_INDUCTANCE),
            None => 0.0,
        }
    }

    /// Set motor phase inductance in Henries (f32) for motor `index` (0..3).
    pub fn set_motor_phase_inductance(&mut self, index: usize, val: f32) {
        if let Some(base) = Self::motor_base(index) {
            self.write_f32(base + REG_MOTORx_PHASE_INDUCTANCE, val);
        }
    }

    /// Read motor KV rating (rpm/V) (f32) for motor `index` (0..3).
    pub fn motor_kv_rating(&self, index: usize) -> f32 {
        match Self::motor_base(index) {
            Some(base) => self.read_f32(base + REG_MOTORx_KV_RATING),
            None => 0.0,
        }
    }

    /// Set motor KV rating (rpm/V) (f32) for motor `index` (0..3).
    pub fn set_motor_kv_rating(&mut self, index: usize, val: f32) {
        if let Some(base) = Self::motor_base(index) {
            self.write_f32(base + REG_MOTORx_KV_RATING, val);
        }
    }

    /// Read calibrated zero electrical angle (f32, rad) for motor `index` (0..3).
    /// Returns `f32::NAN` if uncalibrated or index is out of bounds.
    pub fn motor_zero_electric_angle(&self, index: usize) -> f32 {
        match Self::motor_base(index) {
            Some(base) => self.read_f32(base + REG_MOTORx_ZERO_ELECTRIC_ANGLE),
            None => f32::NAN,
        }
    }

    /// Set calibrated zero electrical angle (f32, rad) for motor `index` (0..3).
    pub fn set_motor_zero_electric_angle(&mut self, index: usize, val: f32) {
        if let Some(base) = Self::motor_base(index) {
            self.write_f32(base + REG_MOTORx_ZERO_ELECTRIC_ANGLE, val);
        }
    }

    /// Read calibrated sensor direction (u8: 0=Unknown, 1=CW, 255=CCW) for motor `index` (0..3).
    pub fn motor_sensor_direction(&self, index: usize) -> u8 {
        match Self::motor_base(index) {
            Some(base) => self.read_u8(base + REG_MOTORx_SENSOR_DIRECTION),
            None => 0,
        }
    }

    /// Set calibrated sensor direction (u8: 0=Unknown, 1=CW, 255=CCW) for motor `index` (0..3).
    pub fn set_motor_sensor_direction(&mut self, index: usize, val: u8) {
        if let Some(base) = Self::motor_base(index) {
            self.write_u8(base + REG_MOTORx_SENSOR_DIRECTION, val);
        }
    }

    /// Read sensor type (u8: 0=Default Onboard, 1=AS5600, 2=MT6701, 3=ABZ) for motor `index` (0..3).
    pub fn motor_sensor_type(&self, index: usize) -> u8 {
        match Self::motor_base(index) {
            Some(base) => self.read_u8(base + REG_MOTORx_SENSOR_TYPE),
            None => 0,
        }
    }

    /// Set sensor type (`SensorType as u8`) for motor `index` (`0..4`).
    /// Returns `false` if the slot is locked, `val` is not a valid `SensorType`,
    /// or `val` is outside the slot's `supported_mask`.
    pub fn set_motor_sensor_type(&mut self, index: usize, val: u8) -> bool {
        let Ok(ty) = SensorType::try_from(val) else {
            return false;
        };
        self.set_sensor_type(index, ty)
    }

    /// Read voltage alignment magnitude (f32, V) for motor `index` (0..3).
    pub fn motor_voltage_align(&self, index: usize) -> f32 {
        match Self::motor_base(index) {
            Some(base) => self.read_f32(base + REG_MOTORx_VOLTAGE_ALIGN),
            None => 0.0,
        }
    }

    /// Set voltage alignment magnitude (f32, V) for motor `index` (0..3).
    pub fn set_motor_voltage_align(&mut self, index: usize, val: f32) {
        if let Some(base) = Self::motor_base(index) {
            self.write_f32(base + REG_MOTORx_VOLTAGE_ALIGN, val);
        }
    }

    /// Read motor homing offset (f32, rad) for motor `index` (0..3).
    pub fn motor_homing_offset(&self, index: usize) -> f32 {
        match Self::motor_base(index) {
            Some(base) => self.read_f32(base + REG_MOTORx_HOMING_OFFSET),
            None => 0.0,
        }
    }

    /// Set motor homing offset (f32, rad) for motor `index` (0..3).
    pub fn set_motor_homing_offset(&mut self, index: usize, val: f32) {
        if let Some(base) = Self::motor_base(index) {
            self.write_f32(base + REG_MOTORx_HOMING_OFFSET, val);
        }
    }

    /// Read motor phase A current sense offset (f32, A) for motor `index` (0..3).
    pub fn motor_current_offset_a(&self, index: usize) -> f32 {
        match Self::motor_base(index) {
            Some(base) => self.read_f32(base + REG_MOTORx_CURRENT_OFFSET_A),
            None => 0.0,
        }
    }

    /// Set motor phase A current sense offset (f32, A) for motor `index` (0..3).
    pub fn set_motor_current_offset_a(&mut self, index: usize, val: f32) {
        if let Some(base) = Self::motor_base(index) {
            self.write_f32(base + REG_MOTORx_CURRENT_OFFSET_A, val);
        }
    }

    /// Read motor phase B current sense offset (f32, A) for motor `index` (0..3).
    pub fn motor_current_offset_b(&self, index: usize) -> f32 {
        self.motor_current_offset_b.get(index).copied().unwrap_or(0.0)
    }

    /// Set motor phase B current sense offset (f32, A) for motor `index` (0..3).
    pub fn set_motor_current_offset_b(&mut self, index: usize, val: f32) {
        if let Some(slot) = self.motor_current_offset_b.get_mut(index) {
            *slot = val;
        }
    }

    pub fn node_id(&self) -> u8 {
        let n = self.read_u8(REG_NODE_ID);
        if crate::is_valid_node_id(n) {
            n
        } else {
            let b = self.read_u8(REG_BOARD_NODE_ID);
            if crate::is_valid_node_id(b) {
                b
            } else {
                0x40
            }
        }
    }

    pub fn set_node_id(&mut self, id: u8) {
        self.write_u8(REG_NODE_ID, id);
        self.write_u8(REG_BOARD_NODE_ID, id);
    }

    /// Check if a bootloader reboot command was written (`0x01` to offset `0x0B` or `0xF0` to `0x122`).
    pub fn is_reboot_bootloader_requested(&self) -> bool {
        self.read_u8(REG_CMD_REBOOT_BOOTLOADER) == CMD_BOOTLOADER_REBOOT
            || self.read_u8(REG_REBOOT_CMD) == CMD_REBOOT_BOOTLOADER
    }

    /// Clear bootloader reboot command register.
    pub fn clear_reboot_bootloader_request(&mut self) {
        self.write_u8(REG_CMD_REBOOT_BOOTLOADER, 0);
        self.write_u8(REG_REBOOT_CMD, 0);
    }

    /// Check and clear bootloader reboot command request.
    pub fn check_and_clear_reboot_bootloader(&mut self) -> bool {
        if self.is_reboot_bootloader_requested() {
            self.clear_reboot_bootloader_request();
            true
        } else {
            false
        }
    }

    /// Issue a request to reboot into BareBoot bootloader via Register 0x0B.
    pub fn request_bootloader_reboot(&mut self) {
        self.write_u8(REG_CMD_REBOOT_BOOTLOADER, CMD_BOOTLOADER_REBOOT);
    }

    /// Check if guided calibration was requested (`0x01` to offset `0x0C` or `0x01` to `0xB0`).
    pub fn is_calibration_requested(&self) -> bool {
        self.read_u8(REG_CMD_RUN_CALIBRATION) == CMD_RUN_CALIBRATION
            || self.read_u8(REG_CALIB_CMD) == CMD_CALIB_ALIGN
    }

    /// Clear calibration command request.
    pub fn clear_calibration_request(&mut self) {
        self.write_u8(REG_CMD_RUN_CALIBRATION, 0);
        self.write_u8(REG_CALIB_CMD, 0);
    }

    /// Check and clear calibration command request.
    pub fn check_and_clear_calibration_request(&mut self) -> bool {
        if self.is_calibration_requested() {
            self.clear_calibration_request();
            true
        } else {
            false
        }
    }

    /// Request execution of guided motor calibration via Register 0x0C.
    pub fn request_calibration(&mut self) {
        self.write_u8(REG_CMD_RUN_CALIBRATION, CMD_RUN_CALIBRATION);
    }

    /// Check if on-demand sensor discovery was requested (`0x01` at `REG_CMD_SCAN_SENSORS`).
    pub fn is_scan_sensors_requested(&self) -> bool {
        self.read_u8(REG_CMD_SCAN_SENSORS) == CMD_SCAN_SENSORS
    }

    /// Clear on-demand sensor discovery command register.
    pub fn clear_scan_sensors_request(&mut self) {
        self.write_u8(REG_CMD_SCAN_SENSORS, 0);
    }

    /// Check and clear on-demand sensor discovery command request.
    pub fn check_and_clear_scan_sensors_request(&mut self) -> bool {
        if self.is_scan_sensors_requested() {
            self.clear_scan_sensors_request();
            true
        } else {
            false
        }
    }

    /// Issue an on-demand sensor discovery request via `REG_CMD_SCAN_SENSORS`.
    pub fn request_scan_sensors(&mut self) {
        self.write_u8(REG_CMD_SCAN_SENSORS, CMD_SCAN_SENSORS);
    }

    /// Read the number of sensors found by the last on-demand scan (`0..=4`).
    pub fn scan_sensor_count(&self) -> u8 {
        self.read_u8(REG_SCAN_SENSOR_COUNT).min(SCAN_SENSOR_SLOTS as u8)
    }

    /// Read discovered sensor record `slot` (`0..4`) from the read-only scan result registers.
    pub fn scan_sensor(&self, slot: usize) -> Option<crate::DiscoveredSensor> {
        let count = self.scan_sensor_count() as usize;
        if slot >= count {
            return None;
        }
        let off = reg_scan_sensor(slot)?;
        let bytes = [
            self.bytes[off],
            self.bytes[off + 1],
            self.bytes[off + 2],
        ];
        Some(crate::DiscoveredSensor::from_compact_bytes(bytes))
    }

    /// Write on-demand scan results into the read-only scan result registers without
    /// modifying any motor sensor slot assignments (`Sensor0..3Type` / `Sensor0..3BusAddr`).
    pub fn set_scan_results(&mut self, sensors: &[crate::DiscoveredSensor]) {
        self.clear_scan_results();
        let count = sensors.len().min(SCAN_SENSOR_SLOTS);
        self.write_u8(REG_SCAN_SENSOR_COUNT, count as u8);
        for (slot, sensor) in sensors.iter().take(count).enumerate() {
            if let Some(off) = reg_scan_sensor(slot) {
                let bytes = sensor.to_compact_bytes();
                self.bytes[off..off + SCAN_SENSOR_RECORD_SIZE].copy_from_slice(&bytes);
            }
        }
    }

    /// Clear all on-demand scan result registers.
    pub fn clear_scan_results(&mut self) {
        self.write_u8(REG_SCAN_SENSOR_COUNT, 0);
        for slot in 0..SCAN_SENSOR_SLOTS {
            if let Some(off) = reg_scan_sensor(slot) {
                self.bytes[off..off + SCAN_SENSOR_RECORD_SIZE].fill(0);
            }
        }
    }

    /// Read calibration safety voltage clamp (f32, V, default 1.5 V).
    pub fn calibration_voltage(&self) -> f32 {
        let v = self.read_f32(REG_CALIBRATION_VOLTAGE);
        if v <= 0.0 || v.is_nan() {
            1.5
        } else {
            v
        }
    }

    /// Set calibration safety voltage clamp (f32, V).
    pub fn set_calibration_voltage(&mut self, volts: f32) {
        self.write_f32(REG_CALIBRATION_VOLTAGE, volts);
    }

    /// Check if calibration validity flag is set.
    pub fn is_calibration_valid(&self) -> bool {
        self.read_u8(REG_CALIBRATION_VALID) == 1
    }

    /// Set or clear calibration validity flag.
    pub fn set_calibration_valid(&mut self, valid: bool) {
        self.write_u8(REG_CALIBRATION_VALID, if valid { 1 } else { 0 });
    }

    /// Read velocity loop proportional gain Kp (Register 0x48 or 0x118).
    pub fn vel_p_gain(&self) -> f32 {
        let v = self.read_f32(REG_KP_VELOCITY);
        if v != 0.0 {
            v
        } else {
            self.read_f32(REG_VEL_P_GAIN)
        }
    }

    /// Set velocity loop proportional gain Kp (updates both Register 0x48 and 0x118).
    pub fn set_vel_p_gain(&mut self, gain: f32) {
        self.write_f32(REG_KP_VELOCITY, gain);
        self.write_f32(REG_VEL_P_GAIN, gain);
    }

    pub fn operating_mode(&self) -> OperatingMode {
        OperatingMode::try_from(self.read_u8(REG_OPERATING_MODE)).unwrap_or(OperatingMode::Position)
    }

    pub fn set_operating_mode(&mut self, mode: OperatingMode) {
        self.write_u8(REG_OPERATING_MODE, mode as u8);
    }

    /// Read the kinematics coupling bitmask from `REG_COUPLING_MASK` (`0xE3`).
    pub fn coupling_mask(&self) -> u8 {
        self.read_u8(REG_COUPLING_MASK)
    }

    /// Write the kinematics coupling bitmask to `0xE3`, clamping to non-overlapping 2-DOF pair bits.
    ///
    /// Supports all 6 unordered motor pairs: `0x01` `(0,1)`, `0x02` `(2,3)`,
    /// `0x04` `(1,2)`, `0x08` `(0,2)`, `0x10` `(0,3)`, and `0x20` `(1,3)`.
    /// Overlapping pairs are cleared in priority order; bits above `0x3F` are ignored.
    pub fn set_coupling_mask(&mut self, mask: u8) {
        self.write_u8(REG_COUPLING_MASK, clamp_coupling_mask(mask));
    }

    pub fn torque_enable(&self) -> bool {
        self.read_u8(REG_TORQUE_ENABLE) != 0
    }

    pub fn set_torque_enable(&mut self, enable: bool) {
        self.write_u8(REG_TORQUE_ENABLE, if enable { 1 } else { 0 });
    }

    pub fn goal_position(&self) -> f32 {
        self.read_f32(REG_GOAL_POSITION)
    }

    pub fn set_goal_position(&mut self, pos: f32) {
        self.write_f32(REG_GOAL_POSITION, pos);
    }

    pub fn goal_velocity(&self) -> f32 {
        self.read_f32(REG_GOAL_VELOCITY)
    }

    pub fn set_goal_velocity(&mut self, vel: f32) {
        self.write_f32(REG_GOAL_VELOCITY, vel);
    }

    pub fn goal_current(&self) -> f32 {
        self.read_f32(REG_GOAL_CURRENT)
    }

    pub fn set_goal_current(&mut self, current: f32) {
        self.write_f32(REG_GOAL_CURRENT, current);
    }

    pub fn goal_voltage(&self) -> f32 {
        self.read_f32(REG_GOAL_VOLTAGE)
    }

    pub fn set_goal_voltage(&mut self, volt: f32) {
        self.write_f32(REG_GOAL_VOLTAGE, volt);
    }

    pub fn current_limit(&self) -> f32 {
        self.read_f32(REG_CURRENT_LIMIT)
    }

    pub fn velocity_limit(&self) -> f32 {
        self.read_f32(REG_VELOCITY_LIMIT)
    }

    pub fn acceleration_limit(&self) -> f32 {
        self.read_f32(REG_ACCELERATION_LIMIT)
    }

    pub fn min_position_limit(&self) -> f32 {
        self.read_f32(REG_MIN_POSITION_LIMIT)
    }

    pub fn max_position_limit(&self) -> f32 {
        self.read_f32(REG_MAX_POSITION_LIMIT)
    }

    pub fn voltage_limit(&self) -> f32 {
        self.read_f32(REG_VOLTAGE_LIMIT)
    }

    pub fn temperature_limit(&self) -> f32 {
        self.read_f32(REG_TEMPERATURE_LIMIT)
    }

    pub fn min_bus_voltage(&self) -> f32 {
        self.read_f32(REG_MIN_BUS_VOLTAGE)
    }

    pub fn max_bus_voltage(&self) -> f32 {
        self.read_f32(REG_MAX_BUS_VOLTAGE)
    }

    pub fn hardware_error_status(&self) -> u16 {
        self.read_u16(REG_HARDWARE_ERROR_STATUS)
    }

    pub fn set_hardware_error_status(&mut self, status: u16) {
        self.write_u16(REG_HARDWARE_ERROR_STATUS, status);
    }

    pub fn set_error_flag(&mut self, flag: u16) {
        let cur = self.hardware_error_status();
        self.set_hardware_error_status(cur | flag);
    }

    pub fn clear_error_flag(&mut self, flag: u16) {
        let cur = self.hardware_error_status();
        self.set_hardware_error_status(cur & !flag);
    }

    /// Enforce soft travel and rate limits on setpoints based on configured limits.
    pub fn enforce_limits(&mut self) {
        let min_pos = self.min_position_limit();
        let max_pos = self.max_position_limit();
        if min_pos < max_pos {
            let goal_p = self.goal_position();
            if goal_p < min_pos {
                self.set_goal_position(min_pos);
                self.set_error_flag(error_flags::POSITION_LIMIT);
            } else if goal_p > max_pos {
                self.set_goal_position(max_pos);
                self.set_error_flag(error_flags::POSITION_LIMIT);
            }
        }

        let vel_lim = self.velocity_limit();
        if vel_lim > 0.0 {
            let goal_v = self.goal_velocity();
            if libm::fabsf(goal_v) > vel_lim {
                let clamped = if goal_v > 0.0 { vel_lim } else { -vel_lim };
                self.set_goal_velocity(clamped);
                self.set_error_flag(error_flags::VELOCITY_LIMIT);
            }
        }

        let curr_lim = self.current_limit();
        if curr_lim > 0.0 {
            let goal_i = self.goal_current();
            if libm::fabsf(goal_i) > curr_lim {
                let clamped = if goal_i > 0.0 { curr_lim } else { -curr_lim };
                self.set_goal_current(clamped);
            }
        }

        let volt_lim = self.voltage_limit();
        if volt_lim > 0.0 {
            let goal_u = self.goal_voltage();
            if libm::fabsf(goal_u) > volt_lim {
                let clamped = if goal_u > 0.0 { volt_lim } else { -volt_lim };
                self.set_goal_voltage(clamped);
            }
        }
    }

    /// Evaluate hardware telemetry against safety cutoffs and update `HardwareErrorStatus`.
    ///
    /// Legacy single-temperature entry point, retained so existing callers keep
    /// compiling. The `temp` argument is treated as the MOSFET zone; the MCU and
    /// motor zones are reported unequipped. Use [`Self::evaluate_errors_zones`]
    /// to evaluate all three zones independently.
    ///
    /// If an overcurrent or thermal shutdown trip occurs, automatically disarms
    /// motor torque into Coast mode.
    pub fn evaluate_errors(&mut self, current: f32, bus_voltage: f32, temp: f32) {
        self.evaluate_errors_zones(
            current,
            bus_voltage,
            ThermalReadings {
                mosfet: temp,
                ..ThermalReadings::unequipped()
            },
        );
    }

    /// Evaluate current, bus voltage and all three thermal zones independently.
    ///
    /// Each zone is compared against its own limit register. A violation sets
    /// the zone's `OVERHEAT_*` flag (bits 8/9/10), the aggregate `OVERHEAT` flag
    /// (bit 1) and clears `REG_TORQUE_ENABLE`, disarming the bridge into Coast
    /// mode. `f32::NAN` samples mark unequipped zones and never trip a limit.
    /// Fault flags latch until firmware explicitly clears them.
    pub fn evaluate_errors_zones(
        &mut self,
        current: f32,
        bus_voltage: f32,
        temps: ThermalReadings,
    ) {
        // Overcurrent evaluation
        let curr_lim = self.current_limit();
        if curr_lim > 0.0 && libm::fabsf(current) > curr_lim {
            self.set_error_flag(error_flags::OVERCURRENT);
            self.set_torque_enable(false); // Disarm bridge into Coast mode
        }

        // Thermal shutdown: evaluate MOSFET, MCU and motor independently.
        for (zone, temp) in [
            (ThermalZone::MOSFET, temps.mosfet),
            (ThermalZone::MCU, temps.mcu),
            (ThermalZone::MOTOR, temps.motor),
        ] {
            let limit = self.read_f32(zone.limit_register());
            if limit > 0.0 && !temp.is_nan() && temp > limit {
                self.set_error_flag(error_flags::OVERHEAT | zone.error_flag());
                self.set_torque_enable(false); // Disarm bridge into Coast mode
            }
        }

        // Bus voltage checks
        let min_v = self.min_bus_voltage();
        let max_v = self.max_bus_voltage();
        if min_v > 0.0 && bus_voltage < min_v {
            self.set_error_flag(error_flags::UNDERVOLTAGE);
            self.set_torque_enable(false); // Disarm bridge into Coast mode
        } else {
            self.clear_error_flag(error_flags::UNDERVOLTAGE);
        }

        if max_v > 0.0 && bus_voltage > max_v {
            self.set_error_flag(error_flags::OVERVOLTAGE);
            self.set_torque_enable(false); // Disarm bridge into Coast mode
        } else {
            self.clear_error_flag(error_flags::OVERVOLTAGE);
        }
    }

    /// Read calibration command byte from `REG_CALIB_CMD` (`0x1D7`).
    pub fn calib_cmd(&self) -> u8 {
        self.read_u8(REG_CALIB_CMD)
    }

    /// Write calibration command byte to `REG_CALIB_CMD` (`0x1D7`).
    pub fn set_calib_cmd(&mut self, val: u8) {
        self.write_u8(REG_CALIB_CMD, val);
    }

    /// Read global / primary joint homing offset (rad) from `REG_HOMING_OFFSET` (0xE4).
    pub fn homing_offset(&self) -> f32 {
        self.read_f32(REG_HOMING_OFFSET)
    }

    /// Set global / primary joint homing offset (rad) in `REG_HOMING_OFFSET` (0xE4).
    pub fn set_homing_offset(&mut self, val: f32) {
        self.write_f32(REG_HOMING_OFFSET, val);
    }

    /// Read measured shaft / joint position (rad) from `REG_PRESENT_POSITION` (0x144).
    pub fn present_position(&self) -> f32 {
        self.read_f32(REG_PRESENT_POSITION)
    }

    /// Set measured shaft / joint position (rad) in `REG_PRESENT_POSITION` (0x144).
    pub fn set_present_position(&mut self, val: f32) {
        self.write_f32(REG_PRESENT_POSITION, val);
    }

    /// Read measured shaft velocity (rad/s) from `REG_PRESENT_VELOCITY` (0x148).
    pub fn present_velocity(&self) -> f32 {
        self.read_f32(REG_PRESENT_VELOCITY)
    }

    /// Set measured shaft velocity (rad/s) in `REG_PRESENT_VELOCITY` (0x148).
    pub fn set_present_velocity(&mut self, val: f32) {
        self.write_f32(REG_PRESENT_VELOCITY, val);
    }

    /// Read measured motor current (A) from `REG_PRESENT_CURRENT` (0x14C).
    pub fn present_current(&self) -> f32 {
        self.read_f32(REG_PRESENT_CURRENT)
    }

    /// Set measured motor current (A) in `REG_PRESENT_CURRENT` (0x14C).
    pub fn set_present_current(&mut self, val: f32) {
        self.write_f32(REG_PRESENT_CURRENT, val);
    }

    /// Read applied phase voltage (V) from `REG_PRESENT_VOLTAGE` (0x150).
    pub fn present_voltage(&self) -> f32 {
        self.read_f32(REG_PRESENT_VOLTAGE)
    }

    /// Set applied phase voltage (V) in `REG_PRESENT_VOLTAGE` (0x150).
    pub fn set_present_voltage(&mut self, val: f32) {
        self.write_f32(REG_PRESENT_VOLTAGE, val);
    }

    /// Read measured bus voltage (V) from `REG_PRESENT_BUS_VOLTAGE` (0x154).
    pub fn present_bus_voltage(&self) -> f32 {
        self.read_f32(REG_PRESENT_BUS_VOLTAGE)
    }

    /// Set measured bus voltage (V) in `REG_PRESENT_BUS_VOLTAGE` (0x154).
    pub fn set_present_bus_voltage(&mut self, val: f32) {
        self.write_f32(REG_PRESENT_BUS_VOLTAGE, val);
    }

    /// Read measured stage/MCU temperature (deg C) from `REG_PRESENT_TEMPERATURE` (0x142).
    pub fn present_temperature(&self) -> f32 {
        self.read_u16(REG_PRESENT_TEMPERATURE) as f32
    }

    /// Set measured stage/MCU temperature (deg C) in `REG_PRESENT_TEMPERATURE` (0x142).
    pub fn set_present_temperature(&mut self, val: f32) {
        self.write_u16(REG_PRESENT_TEMPERATURE, val as u16);
    }

    // -----------------------------------------------------------------------
    // Multi-zone thermal accessors
    // -----------------------------------------------------------------------

    /// Read the MOSFET zone temperature (whole deg C) from alias `0x142`.
    pub fn present_temp_mosfet(&self) -> f32 {
        self.read_u16(REG_PRESENT_TEMP_MOSFET) as f32
    }

    /// Write the MOSFET zone temperature to alias `0x142` (whole deg C).
    pub fn set_present_temp_mosfet(&mut self, val: f32) {
        self.write_u16(REG_PRESENT_TEMP_MOSFET, val as u16);
    }

    /// Read MCU silicon temperature (deg C) from `REG_PRESENT_TEMP_MCU` (`0x16A`).
    ///
    /// Returns `f32::NAN` on a freshly initialized table until a sensor is fitted.
    pub fn present_temp_mcu(&self) -> f32 {
        self.read_f32(REG_PRESENT_TEMP_MCU)
    }

    /// Write MCU silicon temperature (deg C) to `REG_PRESENT_TEMP_MCU` (`0x16A`).
    pub fn set_present_temp_mcu(&mut self, val: f32) {
        self.write_f32(REG_PRESENT_TEMP_MCU, val);
    }

    /// Read motor winding temperature (deg C) from `REG_PRESENT_TEMP_MOTOR` (`0x16E`).
    ///
    /// Returns `f32::NAN` on a freshly initialized table until a sensor is fitted.
    pub fn present_temp_motor(&self) -> f32 {
        self.read_f32(REG_PRESENT_TEMP_MOTOR)
    }

    /// Write motor winding temperature (deg C) to `REG_PRESENT_TEMP_MOTOR` (`0x16E`).
    pub fn set_present_temp_motor(&mut self, val: f32) {
        self.write_f32(REG_PRESENT_TEMP_MOTOR, val);
    }

    /// Read the MOSFET thermal limit (deg C) from alias `REG_TEMPERATURE_LIMIT` (`0x100`).
    pub fn temp_limit_mosfet(&self) -> f32 {
        self.read_f32(REG_TEMP_LIMIT_MOSFET)
    }

    /// Write the MOSFET thermal limit (deg C) to alias `REG_TEMPERATURE_LIMIT` (`0x100`).
    pub fn set_temp_limit_mosfet(&mut self, val: f32) {
        self.write_f32(REG_TEMP_LIMIT_MOSFET, val);
    }

    /// Read the MCU thermal limit (deg C) from `REG_TEMP_LIMIT_MCU` (`0x172`).
    pub fn temp_limit_mcu(&self) -> f32 {
        self.read_f32(REG_TEMP_LIMIT_MCU)
    }

    /// Write the MCU thermal limit (deg C) to `REG_TEMP_LIMIT_MCU` (`0x172`).
    pub fn set_temp_limit_mcu(&mut self, val: f32) {
        self.write_f32(REG_TEMP_LIMIT_MCU, val);
    }

    /// Read the motor winding thermal limit (deg C) from `REG_TEMP_LIMIT_MOTOR` (`0x176`).
    pub fn temp_limit_motor(&self) -> f32 {
        self.read_f32(REG_TEMP_LIMIT_MOTOR)
    }

    /// Write the motor winding thermal limit (deg C) to `REG_TEMP_LIMIT_MOTOR` (`0x176`).
    pub fn set_temp_limit_motor(&mut self, val: f32) {
        self.write_f32(REG_TEMP_LIMIT_MOTOR, val);
    }

    // -----------------------------------------------------------------------
    // Hardware capability bitmask (read-only to the bus, published by firmware)
    // -----------------------------------------------------------------------

    /// Read the equipped-peripheral bitmask from `REG_HARDWARE_CAPABILITIES` (`0x1F8`).
    pub fn hardware_capabilities(&self) -> u32 {
        self.read_u32(REG_HARDWARE_CAPABILITIES)
    }

    /// Publish the equipped-peripheral bitmask to `REG_HARDWARE_CAPABILITIES` (`0x1F8`).
    ///
    /// Bus writes are rejected because the register is read-only in every
    /// protocol profile; only firmware calls this method.
    pub fn set_hardware_capabilities(&mut self, mask: u32) {
        self.write_u32(REG_HARDWARE_CAPABILITIES, mask);
    }

    /// Test one capability bit without allocating.
    pub fn has_capability(&self, bit: u32) -> bool {
        self.hardware_capabilities() & bit != 0
    }

    // -----------------------------------------------------------------------
    // Runtime Sensor & Bus Configuration (EEPROM Area 0x54..0x5A)
    // -----------------------------------------------------------------------

    /// Read the configured sensor bus frequency in Hz (`REG_SENSOR_BUS_FREQ_HZ`).
    pub fn sensor_bus_freq_hz(&self) -> u32 {
        self.read_u32(REG_SENSOR_BUS_FREQ_HZ)
    }

    /// Set the configured sensor bus frequency in Hz (`REG_SENSOR_BUS_FREQ_HZ`).
    pub fn set_sensor_bus_freq_hz(&mut self, hz: u32) {
        self.write_u32(REG_SENSOR_BUS_FREQ_HZ, hz);
    }

    /// Read the configured PWM switching frequency in Hz (`REG_PWM_FREQUENCY_HZ`).
    ///
    /// Returns [`DEFAULT_PWM_FREQUENCY_HZ`] if uninitialized (`0`), clamped to
    /// [`MIN_PWM_FREQUENCY_HZ`]..=[`MAX_PWM_FREQUENCY_HZ`].
    pub fn pwm_frequency_hz(&self) -> u32 {
        let raw = self.read_u32(REG_PWM_FREQUENCY_HZ);
        if raw == 0 {
            DEFAULT_PWM_FREQUENCY_HZ
        } else {
            raw.clamp(MIN_PWM_FREQUENCY_HZ, MAX_PWM_FREQUENCY_HZ)
        }
    }

    /// Set the configured PWM switching frequency in Hz (`REG_PWM_FREQUENCY_HZ`).
    ///
    /// Only permitted while disarmed (`REG_TORQUE_ENABLE == 0`). Returns `true`
    /// if updated, or `false` if rejected because torque is enabled.
    pub fn set_pwm_frequency_hz(&mut self, hz: u32) -> bool {
        if self.read_u8(REG_TORQUE_ENABLE) != 0 {
            return false;
        }
        let clamped = hz.clamp(MIN_PWM_FREQUENCY_HZ, MAX_PWM_FREQUENCY_HZ);
        self.write_u32(REG_PWM_FREQUENCY_HZ, clamped);
        true
    }

    /// Read the configured sensor range selector (`0` = Low, `1` = High).
    pub fn sensor_range(&self) -> u8 {
        self.read_u8(REG_SENSOR_RANGE)
    }

    /// Set the configured sensor range selector (`0` = Low, `1` = High).
    pub fn set_sensor_range(&mut self, range: u8) {
        self.write_u8(REG_SENSOR_RANGE, range);
    }

    /// Read the configured sensor averaging index (`0..=5`).
    pub fn sensor_averaging(&self) -> u8 {
        self.read_u8(REG_SENSOR_AVERAGING)
    }

    /// Set the configured sensor averaging index (`0..=5`).
    pub fn set_sensor_averaging(&mut self, avg: u8) {
        self.write_u8(REG_SENSOR_AVERAGING, avg);
    }

    /// Return whether sensor frame CRC verification is enabled.
    pub fn sensor_crc_enable(&self) -> bool {
        self.read_u8(REG_SENSOR_CRC_ENABLE) != 0
    }

    /// Enable or disable sensor frame CRC verification.
    pub fn set_sensor_crc_enable(&mut self, enable: bool) {
        self.write_u8(REG_SENSOR_CRC_ENABLE, if enable { 1 } else { 0 });
    }

    /// Read the configured sensor magnetic temperature compensation (`0` = None, `1` = NdBFe, `2` = Ceramic).
    pub fn sensor_tempco(&self) -> u8 {
        self.read_u8(REG_SENSOR_TEMPCO)
    }

    /// Set the configured sensor magnetic temperature compensation.
    pub fn set_sensor_tempco(&mut self, tempco: u8) {
        self.write_u8(REG_SENSOR_TEMPCO, tempco);
    }

    /// Read the configured sensor I2C read mode (`0` = Standard, `1` = OneByte16Bit, `2` = OneByte8Bit).
    pub fn sensor_read_mode(&self) -> u8 {
        self.read_u8(REG_SENSOR_READ_MODE)
    }

    /// Set the configured sensor I2C read mode.
    pub fn set_sensor_read_mode(&mut self, mode: u8) {
        self.write_u8(REG_SENSOR_READ_MODE, mode);
    }

    /// Read the configured sensor volatile gain channel (`0` = None, `1` = Ch1, `2` = Ch2).
    pub fn sensor_gain_channel(&self) -> u8 {
        self.read_u8(REG_SENSOR_GAIN_CHANNEL)
    }

    /// Set the configured sensor volatile gain channel.
    pub fn set_sensor_gain_channel(&mut self, ch: u8) {
        self.write_u8(REG_SENSOR_GAIN_CHANNEL, ch);
    }

    /// Read the configured sensor volatile gain register (`0..=255`).
    pub fn sensor_gain(&self) -> u8 {
        self.read_u8(REG_SENSOR_GAIN)
    }

    /// Set the configured sensor volatile gain register.
    pub fn set_sensor_gain(&mut self, gain: u8) {
        self.write_u8(REG_SENSOR_GAIN, gain);
    }

    /// Read the configured sensor volatile offset 1 (`i8`).
    pub fn sensor_offset_1(&self) -> i8 {
        self.read_u8(REG_SENSOR_OFFSET_1) as i8
    }

    /// Set the configured sensor volatile offset 1 (`i8`).
    pub fn set_sensor_offset_1(&mut self, offset: i8) {
        self.write_u8(REG_SENSOR_OFFSET_1, offset as u8);
    }

    /// Read the configured sensor volatile offset 2 (`i8`).
    pub fn sensor_offset_2(&self) -> i8 {
        self.read_u8(REG_SENSOR_OFFSET_2) as i8
    }

    /// Set the configured sensor volatile offset 2 (`i8`).
    pub fn set_sensor_offset_2(&mut self, offset: i8) {
        self.write_u8(REG_SENSOR_OFFSET_2, offset as u8);
    }

    /// Read the raw `Sensor{slot}SupportedMask` (`u16` including [`SENSOR_MASK_LOCKED_BIT`]).
    pub fn sensor_supported_mask(&self, slot: usize) -> u16 {
        self.sensor_supported_masks.get(slot).copied().unwrap_or(0)
    }

    /// Set the raw `Sensor{slot}SupportedMask` (`u16` including [`SENSOR_MASK_LOCKED_BIT`]).
    pub fn set_sensor_supported_mask(&mut self, slot: usize, mask: u16) {
        if let Some(entry) = self.sensor_supported_masks.get_mut(slot) {
            *entry = mask;
        }
    }

    /// Returns `true` when `slot` (`0..4`) is locked (`!runtime_configurable`).
    pub fn is_sensor_slot_locked(&self, slot: usize) -> bool {
        let raw = self.sensor_supported_mask(slot);
        !decode_slot_supported_mask(raw).1
    }

    /// Seed a sensor slot's capability mask, lock state, and default [`SensorType`]
    /// from BSP metadata (`SENSOR_SLOTS[slot]`).
    ///
    /// When `runtime_configurable == false`, the slot's active `SensorType` is forced
    /// to `default_type` even if stale EEPROM contained another value.
    /// When `runtime_configurable == true`, if the current EEPROM `SensorType` is
    /// `None` or outside `supported_mask`, it is seeded to `default_type`.
    pub fn configure_sensor_slot(
        &mut self,
        slot: usize,
        default_type: SensorType,
        supported_mask: u16,
        runtime_configurable: bool,
    ) {
        if slot >= 4 {
            return;
        }
        let encoded = encode_slot_supported_mask(supported_mask, runtime_configurable);
        self.sensor_supported_masks[slot] = encoded;
        if let Some(off) = reg_sensor_type(slot) {
            if !runtime_configurable {
                self.write_u8(off, default_type as u8);
            } else {
                let current = self.sensor_type(slot);
                if current == SensorType::None || (supported_mask & current.bit()) == 0 {
                    self.write_u8(off, default_type as u8);
                }
            }
        }
    }

    /// Read the runtime [`SensorType`] for sensor slot `slot` (`0..4`).
    pub fn sensor_type(&self, slot: usize) -> SensorType {
        reg_sensor_type(slot)
            .and_then(|off| SensorType::try_from(self.read_u8(off)).ok())
            .unwrap_or(SensorType::None)
    }

    /// Set the runtime [`SensorType`] for sensor slot `slot` (`0..4`) in EEPROM.
    ///
    /// Rejects writes (returns `false`) when the slot is out of range, locked
    /// (`!runtime_configurable`), or when `sensor_type != SensorType::None` and
    /// its bit is not set in `supported_mask`.
    pub fn set_sensor_type(&mut self, slot: usize, sensor_type: SensorType) -> bool {
        let Some(off) = reg_sensor_type(slot) else {
            return false;
        };
        let (supported_mask, runtime_configurable) =
            decode_slot_supported_mask(self.sensor_supported_mask(slot));
        if !runtime_configurable {
            return self.sensor_type(slot) == sensor_type;
        }
        if sensor_type != SensorType::None && (supported_mask & sensor_type.bit()) == 0 {
            return false;
        }
        self.write_u8(off, sensor_type as u8);
        true
    }

    // -----------------------------------------------------------------------
    // Runtime motor type & driver capability (Driver{i}CapableMotorMask)
    // -----------------------------------------------------------------------
    // Driver masks/counts live out-of-band like `sensor_supported_masks`
    // (extended MultiBus space `0x250..`/`0x260..`, seeded from BSP driver
    // presets); `Motor{i}Type` bytes live in the table at the reserved
    // `0x12E/0x12F/0x1D5/0x1D6` bytes so transactional apply carries them.

    /// Read the raw `Driver{slot}CapableMotorMask` (`u16` including
    /// [`MOTOR_MASK_LOCKED_BIT`]).
    pub fn driver_capable_motor_mask_raw(&self, slot: usize) -> u16 {
        self.driver_capable_motor_masks.get(slot).copied().unwrap_or(0)
    }

    /// Set the raw `Driver{slot}CapableMotorMask` (firmware/BSP seeding).
    pub fn set_driver_capable_motor_mask(&mut self, slot: usize, mask: u16) {
        if let Some(entry) = self.driver_capable_motor_masks.get_mut(slot) {
            *entry = mask;
        }
    }

    /// Decode `Driver{slot}CapableMotorMask` into
    /// `(capable_motor_mask, runtime_configurable)`.
    pub fn driver_capable_motor_mask(&self, slot: usize) -> (u16, bool) {
        decode_driver_capable_motor_mask(self.driver_capable_motor_mask_raw(slot))
    }

    /// Read the half-bridge count of driver slot `slot` (`0` = indexed
    /// STEP/DIR silicon with no half-bridge stage).
    pub fn driver_half_bridge_count(&self, slot: usize) -> u8 {
        self.driver_half_bridge_counts.get(slot).copied().unwrap_or(0)
    }

    /// Set the half-bridge count of driver slot `slot` (firmware/BSP seeding).
    pub fn set_driver_half_bridge_count(&mut self, slot: usize, count: u8) {
        if let Some(entry) = self.driver_half_bridge_counts.get_mut(slot) {
            *entry = count;
        }
    }

    /// Returns `true` when driver slot `slot` (`0..4`) is locked
    /// (`!runtime_configurable`, e.g. `tmc2209` STEP/DIR silicon).
    pub fn is_driver_slot_locked(&self, slot: usize) -> bool {
        !self.driver_capable_motor_mask(slot).1
    }

    /// Seed a driver slot's capable-motor mask, lock state, half-bridge
    /// count, and default [`MotorType`] from BSP preset metadata
    /// (`DriverSlotMeta` in generated `bsp` code).
    ///
    /// When `runtime_configurable == false`, the slot's active `MotorType`
    /// is forced to `default_type` even if stale EEPROM contained another
    /// value. When `true`, a current `None`/out-of-mask type is seeded to
    /// `default_type`.
    pub fn configure_driver_slot(
        &mut self,
        slot: usize,
        default_type: MotorType,
        capable_motor_mask: u16,
        runtime_configurable: bool,
        half_bridge_count: u8,
    ) {
        if slot >= 4 {
            return;
        }
        self.driver_capable_motor_masks[slot] =
            encode_driver_capable_motor_mask(capable_motor_mask, runtime_configurable);
        self.driver_half_bridge_counts[slot] = half_bridge_count;
        if let Some(off) = reg_motor_type(slot) {
            if !runtime_configurable {
                self.write_u8(off, default_type as u8);
            } else {
                let current = self.motor_type(slot);
                if current == MotorType::None || (capable_motor_mask & current.bit()) == 0 {
                    self.write_u8(off, default_type as u8);
                }
            }
        }
    }

    /// Read the raw `Motor{slot}Type` byte (may be an unknown discriminant
    /// staged by a host; see [`Self::validate_config`]).
    pub fn motor_type_raw(&self, slot: usize) -> u8 {
        reg_motor_type(slot).map(|off| self.read_u8(off)).unwrap_or(0)
    }

    /// Read the runtime [`MotorType`] for motor slot `slot` (`0..4`);
    /// unknown bytes decode to [`MotorType::None`].
    pub fn motor_type(&self, slot: usize) -> MotorType {
        MotorType::try_from(self.motor_type_raw(slot)).unwrap_or(MotorType::None)
    }

    /// Total half-bridges provided by half-bridge-backed driver slots
    /// (indexed slots with count `0` contribute nothing).
    pub fn total_half_bridge_count(&self) -> u16 {
        self.driver_half_bridge_counts
            .iter()
            .map(|c| *c as u16)
            .sum()
    }

    /// Total half-bridges claimed by the active motor types on
    /// half-bridge-backed slots (indexed STEP/DIR slots excluded).
    pub fn claimed_half_bridges(&self) -> u16 {
        let mut claimed = 0u16;
        for slot in 0..4 {
            if self.driver_half_bridge_count(slot) > 0 {
                claimed += self.motor_type(slot).half_bridge_claim() as u16;
            }
        }
        claimed
    }

    /// Set the runtime [`MotorType`] for motor slot `slot` (`0..4`).
    ///
    /// Rejects writes (returns `false`, leaving the active type untouched)
    /// when the slot is out of range, locked (`!runtime_configurable`),
    /// the type's bit is absent from the slot's capable-motor mask, the
    /// type claims more half-bridges than the driver slot provides
    /// (half-bridge-backed slots only), or the resulting total claim
    /// exceeds the total half-bridge budget. `None` is always accepted on
    /// unlocked slots. Transactional staging uses the same rules via
    /// [`Self::validate_config`] / [`Self::apply_config_candidate`].
    pub fn set_motor_type(&mut self, slot: usize, motor_type: MotorType) -> bool {
        let Some(off) = reg_motor_type(slot) else {
            return false;
        };
        let (capable_mask, runtime_configurable) = self.driver_capable_motor_mask(slot);
        if !runtime_configurable {
            return self.motor_type(slot) == motor_type;
        }
        if motor_type != MotorType::None && (capable_mask & motor_type.bit()) == 0 {
            return false;
        }
        let count = self.driver_half_bridge_count(slot);
        if count > 0 && motor_type.half_bridge_claim() > count {
            return false;
        }
        if count > 0 {
            let mut claimed = self.claimed_half_bridges();
            claimed = claimed - self.motor_type(slot).half_bridge_claim() as u16
                + motor_type.half_bridge_claim() as u16;
            if claimed > self.total_half_bridge_count() {
                return false;
            }
        }
        self.write_u8(off, motor_type as u8);
        true
    }

    // -----------------------------------------------------------------------
    // Per-joint outer controller & ADRC tuning (OuterController{i}Mode)
    // -----------------------------------------------------------------------
    // Mode bytes and gains live out-of-band like `driver_capable_motor_masks`
    // (extended MultiBus space `0x264..`, see `barefoc-registers`): the
    // 512-byte table has no contiguous free span for 4 joints × (mode +
    // ωc + ωo + b0 + limit). Transactional apply carries them because
    // `apply_config_candidate` copies the whole struct, and
    // `validate_config` checks them below. Persistence across reboot is
    // via the runtime INI profile re-applied by bareConfig (the same
    // mechanism as the RAM-area `Motor{i}Type` bytes).

    /// Read the raw `OuterController{slot}Mode` byte (may be an unknown
    /// discriminant staged by a host; see [`Self::validate_config`]).
    pub fn outer_controller_mode_raw(&self, slot: usize) -> u8 {
        self.outer_controller_modes.get(slot).copied().unwrap_or(0)
    }

    /// Stage a raw `OuterController{slot}Mode` byte (host/bus staging;
    /// unknown discriminants are rejected by [`Self::validate_config`]).
    /// Returns `false` for out-of-range slots.
    pub fn set_outer_controller_mode_raw(&mut self, slot: usize, raw: u8) -> bool {
        match self.outer_controller_modes.get_mut(slot) {
            Some(entry) => {
                *entry = raw;
                true
            }
            None => false,
        }
    }

    /// Read the per-joint outer controller mode (`0..4`); unknown bytes
    /// decode to [`OuterControllerMode::Pid`] (the safe default).
    pub fn outer_controller_mode(&self, slot: usize) -> OuterControllerMode {
        OuterControllerMode::try_from(self.outer_controller_mode_raw(slot))
            .unwrap_or(OuterControllerMode::Pid)
    }

    /// Set the per-joint outer controller mode. Returns `false` for
    /// out-of-range slots. Switching modes does not reset the firmware
    /// ADRC observer here — runners call `AdrcController::reset(meas)`
    /// when they apply the mode (see `Actuator1DOF::set_outer_controller`).
    pub fn set_outer_controller_mode(&mut self, slot: usize, mode: OuterControllerMode) -> bool {
        self.set_outer_controller_mode_raw(slot, mode as u8)
    }

    /// Read the ADRC controller bandwidth `ωc` (rad/s) for joint `slot`.
    pub fn adrc_omega_c(&self, slot: usize) -> f32 {
        self.adrc_omega_c.get(slot).copied().unwrap_or(0.0)
    }

    /// Read the ADRC observer bandwidth `ωo` (rad/s) for joint `slot`.
    pub fn adrc_omega_o(&self, slot: usize) -> f32 {
        self.adrc_omega_o.get(slot).copied().unwrap_or(0.0)
    }

    /// Read the ADRC nominal control gain `b0` for joint `slot`.
    pub fn adrc_b0(&self, slot: usize) -> f32 {
        self.adrc_b0.get(slot).copied().unwrap_or(0.0)
    }

    /// Read the ADRC symmetric output limit for joint `slot`
    /// (`0` = unlimited).
    pub fn adrc_limit(&self, slot: usize) -> f32 {
        self.adrc_limit.get(slot).copied().unwrap_or(0.0)
    }

    /// Read joint `slot`'s full ADRC tuning `(ωc, ωo, b0, limit)`.
    pub fn adrc_params(&self, slot: usize) -> (f32, f32, f32, f32) {
        (
            self.adrc_omega_c(slot),
            self.adrc_omega_o(slot),
            self.adrc_b0(slot),
            self.adrc_limit(slot),
        )
    }

    /// Stage joint `slot`'s ADRC tuning `(ωc, ωo, b0, limit)` verbatim
    /// (no clamping — [`Self::validate_config`] rejects out-of-window
    /// values for ADRC-selected joints at apply time). Returns `false`
    /// for out-of-range slots.
    pub fn set_adrc_params(&mut self, slot: usize, omega_c: f32, omega_o: f32, b0: f32, limit: f32) -> bool {
        if slot >= 4 {
            return false;
        }
        self.adrc_omega_c[slot] = omega_c;
        self.adrc_omega_o[slot] = omega_o;
        self.adrc_b0[slot] = b0;
        self.adrc_limit[slot] = limit;
        true
    }

    /// Set only `ωc` for joint `slot` (see [`Self::set_adrc_params`]).
    pub fn set_adrc_omega_c(&mut self, slot: usize, v: f32) {
        if let Some(e) = self.adrc_omega_c.get_mut(slot) {
            *e = v;
        }
    }

    /// Set only `ωo` for joint `slot` (see [`Self::set_adrc_params`]).
    pub fn set_adrc_omega_o(&mut self, slot: usize, v: f32) {
        if let Some(e) = self.adrc_omega_o.get_mut(slot) {
            *e = v;
        }
    }

    /// Set only `b0` for joint `slot` (see [`Self::set_adrc_params`]).
    pub fn set_adrc_b0(&mut self, slot: usize, v: f32) {
        if let Some(e) = self.adrc_b0.get_mut(slot) {
            *e = v;
        }
    }

    /// Set only the output limit for joint `slot`
    /// (see [`Self::set_adrc_params`]).
    pub fn set_adrc_limit(&mut self, slot: usize, v: f32) {
        if let Some(e) = self.adrc_limit.get_mut(slot) {
            *e = v;
        }
    }

    // -----------------------------------------------------------------------
    // Raw diagnostic telemetry (extended MultiBus space `0x2A8..0x2C0`,
    // see `barefoc-registers`): read-only HIL diagnostics published by
    // the firmware runner each control tick. Like the driver masks and
    // ADRC gains these live out-of-band in dedicated fields (the 512-byte
    // table has no contiguous free span), served read-only by the
    // MultiBus profile. They are diagnostic only: never staged through
    // the transactional `CMD_APPLY_CONFIG` path, never persisted.
    // -----------------------------------------------------------------------

    /// MCU microsecond timestamp of the latest control-loop sample
    /// (`SampleTimestampUs`, `0x2A8`).
    pub fn sample_timestamp_us(&self) -> u32 {
        self.sample_timestamp_us
    }

    /// Set `SampleTimestampUs` (firmware-only; RO on the bus).
    pub fn set_sample_timestamp_us(&mut self, val: u32) {
        self.sample_timestamp_us = val;
    }

    /// Measured duration of the latest tick in µs (`SampleLoopTimeUs`,
    /// `0x2AC`); mirrors the in-table `REG_LOOP_TIME_US` (`0x1D0`).
    pub fn sample_loop_time_us(&self) -> u16 {
        self.sample_loop_time_us
    }

    /// Set `SampleLoopTimeUs` and mirror it into `REG_LOOP_TIME_US`
    /// (firmware-only; RO on the bus).
    pub fn set_sample_loop_time_us(&mut self, val: u16) {
        self.sample_loop_time_us = val;
        self.write_u16(REG_LOOP_TIME_US, val);
    }

    /// Uncalibrated raw sensor angle in `[0, 2π)` (`RawSensorAngle`,
    /// `0x2B0`): the `Sensor::get_sensor_angle` read-path value before
    /// `zero_angle` / `sensor_dir` transforms. `0.0` when no sensor is
    /// fitted or readable.
    pub fn raw_sensor_angle(&self) -> f32 {
        self.raw_sensor_angle
    }

    /// Set `RawSensorAngle` (firmware-only; RO on the bus).
    pub fn set_raw_sensor_angle(&mut self, val: f32) {
        self.raw_sensor_angle = val;
    }

    /// Measured phase-A current in amperes (`PhaseCurrentA`, `0x2B4`);
    /// `f32::NAN` when no current sensing is equipped.
    pub fn phase_current_a(&self) -> f32 {
        self.phase_current_a
    }

    /// Set `PhaseCurrentA` (firmware-only; RO on the bus).
    pub fn set_phase_current_a(&mut self, val: f32) {
        self.phase_current_a = val;
    }

    /// Measured phase-B current in amperes (`PhaseCurrentB`, `0x2B8`);
    /// `f32::NAN` when no current sensing is equipped.
    pub fn phase_current_b(&self) -> f32 {
        self.phase_current_b
    }

    /// Set `PhaseCurrentB` (firmware-only; RO on the bus).
    pub fn set_phase_current_b(&mut self, val: f32) {
        self.phase_current_b = val;
    }

    /// Measured phase-C current in amperes (`PhaseCurrentC`, `0x2BC`);
    /// `f32::NAN` when no current sensing is equipped.
    pub fn phase_current_c(&self) -> f32 {
        self.phase_current_c
    }

    /// Set `PhaseCurrentC` (firmware-only; RO on the bus).
    pub fn set_phase_current_c(&mut self, val: f32) {
        self.phase_current_c = val;
    }

    /// Publish one tick of raw HIL telemetry atomically (timestamp +
    /// loop time + raw angle + phase currents) without altering any
    /// other register — in particular `PresentPosition` is untouched.
    ///
    /// Upstream reference: there is no upstream SimpleFOC equivalent; the
    /// frame mirrors the synchronized sampling contract of the HIL
    /// harness (`SampleTimestampUs`/`LoopTimeUs`/`RawSensorAngle`/
    /// `PhaseCurrentA/B/C` in `barefoc-registers`).
    pub fn set_raw_telemetry(
        &mut self,
        timestamp_us: u32,
        loop_time_us: u16,
        raw_sensor_angle: f32,
        phase_current_a: f32,
        phase_current_b: f32,
        phase_current_c: f32,
    ) {
        self.set_sample_timestamp_us(timestamp_us);
        self.set_sample_loop_time_us(loop_time_us);
        self.set_raw_sensor_angle(raw_sensor_angle);
        self.set_phase_current_a(phase_current_a);
        self.set_phase_current_b(phase_current_b);
        self.set_phase_current_c(phase_current_c);
    }

    /// Encode the raw HIL telemetry block (`0x2A8..0x2C0`, 24 bytes LE,
    /// `0x2AE..0x2B0` reserved padding zeroed) for one burst read.
    pub fn hil_telemetry_bytes(&self) -> [u8; HIL_TELEMETRY_LEN] {
        let mut out = [0u8; HIL_TELEMETRY_LEN];
        out[0..4].copy_from_slice(&self.sample_timestamp_us.to_le_bytes());
        out[4..6].copy_from_slice(&self.sample_loop_time_us.to_le_bytes());
        out[8..12].copy_from_slice(&self.raw_sensor_angle.to_le_bytes());
        out[12..16].copy_from_slice(&self.phase_current_a.to_le_bytes());
        out[16..20].copy_from_slice(&self.phase_current_b.to_le_bytes());
        out[20..24].copy_from_slice(&self.phase_current_c.to_le_bytes());
        out
    }

    // -----------------------------------------------------------------------
    // Auxiliary sensor telemetry (extended space `0x2C0..0x304`):
    // - `0x2C0`: `AuxCapabilityMask` (`u32`, RO)
    // - `0x2C4..0x2EC`: 40-byte unified IMU/Accel burst
    // - `0x2EC..0x304`: 24-byte Mag burst
    // -----------------------------------------------------------------------

    /// Equipped auxiliary sensor capability bitmask (`AuxCapabilityMask`, `0x2C0`).
    pub fn aux_capability_mask(&self) -> u32 {
        self.aux_capability_mask
    }

    /// Set `AuxCapabilityMask` (firmware-only; RO on the bus).
    pub fn set_aux_capability_mask(&mut self, mask: u32) {
        self.aux_capability_mask = mask;
    }

    /// IMU/Accel status bitmask (`ImuStatus`, `0x2C4`).
    pub fn imu_status(&self) -> u16 {
        self.imu_status
    }

    /// Set `ImuStatus` (firmware-only; RO on the bus).
    pub fn set_imu_status(&mut self, status: u16) {
        self.imu_status = status;
    }

    /// IMU/Accel latched event bitmask (`ImuEvents`, `0x2C6`, R/W1C).
    pub fn imu_events(&self) -> u16 {
        self.imu_events
    }

    /// Latch additional event bits into `ImuEvents` (`0x2C6`).
    pub fn set_imu_events(&mut self, events: u16) {
        self.imu_events = events;
    }

    /// Write-1-to-clear (`R/W1C`) bits in `ImuEvents` (`0x2C6`).
    pub fn clear_imu_events(&mut self, clear_mask: u16) {
        self.imu_events &= !clear_mask;
    }

    /// IMU/Accel sample timestamp in microseconds (`ImuTimestampUs`, `0x2C8`).
    pub fn imu_timestamp_us(&self) -> u32 {
        self.imu_timestamp_us
    }

    /// Set `ImuTimestampUs` (firmware-only; RO on the bus).
    pub fn set_imu_timestamp_us(&mut self, timestamp_us: u32) {
        self.imu_timestamp_us = timestamp_us;
    }

    /// IMU/Accel monotonic sequence counter (`ImuSeq`, `0x2CC`).
    pub fn imu_seq(&self) -> u32 {
        self.imu_seq
    }

    /// Set `ImuSeq` (firmware-only; RO on the bus).
    pub fn set_imu_seq(&mut self, seq: u32) {
        self.imu_seq = seq;
    }

    /// IMU/Accel linear acceleration `[x, y, z]` in m/s² (`ImuAccelX/Y/Z`, `0x2D0..0x2DC`).
    pub fn imu_accel(&self) -> [f32; 3] {
        self.imu_accel
    }

    /// Set `ImuAccelX/Y/Z` in m/s².
    pub fn set_imu_accel(&mut self, accel_mps2: [f32; 3]) {
        self.imu_accel = accel_mps2;
    }

    /// IMU/Accel angular velocity `[x, y, z]` in rad/s (`ImuGyroX/Y/Z`, `0x2DC..0x2E8`).
    pub fn imu_gyro(&self) -> [f32; 3] {
        self.imu_gyro
    }

    /// Set `ImuGyroX/Y/Z` in rad/s.
    pub fn set_imu_gyro(&mut self, gyro_rads: [f32; 3]) {
        self.imu_gyro = gyro_rads;
    }

    /// IMU/Accel die temperature in °C (`ImuTempC`, `0x2E8`).
    pub fn imu_temp_c(&self) -> f32 {
        self.imu_temp_c
    }

    /// Set `ImuTempC` in °C.
    pub fn set_imu_temp_c(&mut self, temp_c: f32) {
        self.imu_temp_c = temp_c;
    }

    /// Publish an [`crate::sensors::aux::ImuSample`] into the `0x2C4..0x2EC` block.
    ///
    /// Event bits are ORed into `ImuEvents` so latched tap/impact flags remain visible
    /// until cleared via [`Self::clear_imu_events`]. When `aux_capability_mask` is non-zero,
    /// `GYRO3` and `TEMP` fields are forced to `0.0` if their respective capability bit is clear.
    pub fn set_imu_sample(&mut self, sample: &crate::sensors::aux::ImuSample) {
        use crate::sensors::aux::AuxCapability;
        self.imu_status = sample.status.bits();
        self.imu_events |= sample.events;
        self.imu_timestamp_us = sample.timestamp_us;
        self.imu_seq = sample.seq;
        self.imu_accel = sample.accel_mps2;

        let cap = AuxCapability(self.aux_capability_mask);
        if cap.is_empty() || cap.contains(AuxCapability::GYRO3) {
            self.imu_gyro = sample.gyro_rads;
        } else {
            self.imu_gyro = [0.0; 3];
        }
        if cap.is_empty() || cap.contains(AuxCapability::TEMP) {
            self.imu_temp_c = sample.temp_c;
        } else {
            self.imu_temp_c = 0.0;
        }
    }

    /// Encode the 40-byte unified IMU/Accel telemetry burst (`0x2C4..0x2EC`, little-endian).
    pub fn aux_imu_telemetry_bytes(&self) -> [u8; AUX_IMU_TELEMETRY_LEN] {
        let mut out = [0u8; AUX_IMU_TELEMETRY_LEN];
        out[0..2].copy_from_slice(&self.imu_status.to_le_bytes());
        out[2..4].copy_from_slice(&self.imu_events.to_le_bytes());
        out[4..8].copy_from_slice(&self.imu_timestamp_us.to_le_bytes());
        out[8..12].copy_from_slice(&self.imu_seq.to_le_bytes());
        out[12..16].copy_from_slice(&self.imu_accel[0].to_le_bytes());
        out[16..20].copy_from_slice(&self.imu_accel[1].to_le_bytes());
        out[20..24].copy_from_slice(&self.imu_accel[2].to_le_bytes());
        out[24..28].copy_from_slice(&self.imu_gyro[0].to_le_bytes());
        out[28..32].copy_from_slice(&self.imu_gyro[1].to_le_bytes());
        out[32..36].copy_from_slice(&self.imu_gyro[2].to_le_bytes());
        out[36..40].copy_from_slice(&self.imu_temp_c.to_le_bytes());
        out
    }

    /// Magnetometer status bitmask (`MagStatus`, `0x2EC`).
    pub fn mag_status(&self) -> u16 {
        self.mag_status
    }

    /// Set `MagStatus` (firmware-only; RO on the bus).
    pub fn set_mag_status(&mut self, status: u16) {
        self.mag_status = status;
    }

    /// Magnetometer sample timestamp in microseconds (`MagTimestampUs`, `0x2F0`).
    pub fn mag_timestamp_us(&self) -> u32 {
        self.mag_timestamp_us
    }

    /// Set `MagTimestampUs` (firmware-only; RO on the bus).
    pub fn set_mag_timestamp_us(&mut self, timestamp_us: u32) {
        self.mag_timestamp_us = timestamp_us;
    }

    /// Magnetometer monotonic sequence counter (`MagSeq`, `0x2F4`).
    pub fn mag_seq(&self) -> u32 {
        self.mag_seq
    }

    /// Set `MagSeq` (firmware-only; RO on the bus).
    pub fn set_mag_seq(&mut self, seq: u32) {
        self.mag_seq = seq;
    }

    /// Magnetometer flux density `[x, y, z]` in µT (`MagX/Y/Z`, `0x2F8..0x304`).
    pub fn mag_ut(&self) -> [f32; 3] {
        self.mag_ut
    }

    /// Set `MagX/Y/Z` in µT.
    pub fn set_mag_ut(&mut self, mag_ut: [f32; 3]) {
        self.mag_ut = mag_ut;
    }

    /// Publish a [`crate::sensors::aux::MagSample`] into the `0x2EC..0x304` block.
    pub fn set_mag_sample(&mut self, sample: &crate::sensors::aux::MagSample) {
        self.mag_status = sample.status.bits();
        self.mag_timestamp_us = sample.timestamp_us;
        self.mag_seq = sample.seq;
        self.mag_ut = sample.mag_ut;
    }

    /// Encode the 24-byte magnetometer telemetry burst (`0x2EC..0x304`, little-endian,
    /// `0x2EE..0x2F0` reserved padding zeroed).
    pub fn aux_mag_telemetry_bytes(&self) -> [u8; AUX_MAG_TELEMETRY_LEN] {
        let mut out = [0u8; AUX_MAG_TELEMETRY_LEN];
        out[0..2].copy_from_slice(&self.mag_status.to_le_bytes());
        // bytes [2..4] reserved padding stay zero
        out[4..8].copy_from_slice(&self.mag_timestamp_us.to_le_bytes());
        out[8..12].copy_from_slice(&self.mag_seq.to_le_bytes());
        out[12..16].copy_from_slice(&self.mag_ut[0].to_le_bytes());
        out[16..20].copy_from_slice(&self.mag_ut[1].to_le_bytes());
        out[20..24].copy_from_slice(&self.mag_ut[2].to_le_bytes());
        out
    }

    /// Read the runtime sensor bus address (7-bit I2C address or SPI CS index) for `slot` (`0..4`).
    pub fn sensor_bus_addr(&self, slot: usize) -> u8 {
        reg_sensor_bus_addr(slot)
            .map(|off| self.read_u8(off))
            .unwrap_or(0)
    }

    /// Set the runtime sensor bus address (7-bit I2C address or SPI CS index) for `slot` (`0..4`) in EEPROM.
    pub fn set_sensor_bus_addr(&mut self, slot: usize, addr: u8) {
        if let Some(off) = reg_sensor_bus_addr(slot) {
            self.write_u8(off, addr);
        }
    }

    /// Read the TMAG5273 CORDIC angle plane for `slot` (`0..4`): `0=XY`, `1=YZ`, `2=XZ`.
    /// Values outside `0..=2` (including erased flash `0xFF`) safely default to `0` (`XY`).
    pub fn sensor_angle_plane(&self, slot: usize) -> u8 {
        barefoc_registers::reg_sensor_angle_plane(slot)
            .map(|off| {
                let v = self.read_u8(off);
                if v <= 2 { v } else { 0 }
            })
            .unwrap_or(0)
    }

    /// Set the TMAG5273 CORDIC angle plane for `slot` (`0..4`) in EEPROM (`0=XY`, `1=YZ`, `2=XZ`).
    pub fn set_sensor_angle_plane(&mut self, slot: usize, plane: u8) {
        if let Some(off) = barefoc_registers::reg_sensor_angle_plane(slot) {
            self.write_u8(off, if plane <= 2 { plane } else { 0 });
        }
    }

    /// Read the per-slot TMAG5273 magnetic range bitmask for `slot` (`0..4`):
    /// bit 0 = `Z_RANGE`, bit 1 = `X_Y_RANGE` (`0` = Low, `1` = High).
    /// Masks reserved bits (`& 0x03`); erased flash `0xFF` safely defaults to `0x03` (High/High).
    pub fn sensor_mag_range(&self, slot: usize) -> u8 {
        barefoc_registers::reg_sensor_mag_range(slot)
            .map(|off| self.read_u8(off) & 0x03)
            .unwrap_or(0x03)
    }

    /// Set the per-slot TMAG5273 magnetic range bitmask for `slot` (`0..4`) in EEPROM.
    /// Stores `packed & 0x03` (bit 0 = `Z_RANGE`, bit 1 = `X_Y_RANGE`).
    pub fn set_sensor_mag_range(&mut self, slot: usize, packed: u8) {
        if let Some(off) = barefoc_registers::reg_sensor_mag_range(slot) {
            self.write_u8(off, packed & 0x03);
        }
    }

    /// Read the per-slot motor disable mode for `slot` (`0..4`) from EEPROM:
    /// `0` = Coast (Hi-Z), `1` = Brake (slow-decay short-brake).
    /// Any other value (including erased flash `0xFF`) safely defaults to `0` (`Coast`).
    pub fn disable_mode(&self, slot: usize) -> u8 {
        barefoc_registers::reg_motor_disable_mode(slot)
            .map(|off| {
                let v = self.read_u8(off);
                if v == barefoc_registers::DISABLE_MODE_BRAKE {
                    barefoc_registers::DISABLE_MODE_BRAKE
                } else {
                    barefoc_registers::DISABLE_MODE_COAST
                }
            })
            .unwrap_or(barefoc_registers::DISABLE_MODE_COAST)
    }

    /// Set the per-slot motor disable mode for `slot` (`0..4`) in EEPROM.
    /// Values other than `1` (`Brake`) are clamped to `0` (`Coast`).
    pub fn set_disable_mode(&mut self, slot: usize, mode: u8) {
        if let Some(off) = barefoc_registers::reg_motor_disable_mode(slot) {
            let clamped = if mode == barefoc_registers::DISABLE_MODE_BRAKE {
                barefoc_registers::DISABLE_MODE_BRAKE
            } else {
                barefoc_registers::DISABLE_MODE_COAST
            };
            self.write_u8(off, clamped);
        }
    }

    /// Build a portable [`crate::traits::sensor::SensorConfig`] from the EEPROM sensor registers.
    pub fn sensor_config(&self) -> crate::traits::sensor::SensorConfig {
        crate::traits::sensor::SensorConfig {
            range: self.sensor_range(),
            averaging: self.sensor_averaging(),
            crc_enabled: self.sensor_crc_enable(),
            tempco: self.sensor_tempco(),
            read_mode: self.sensor_read_mode(),
            gain_channel: self.sensor_gain_channel(),
            gain: self.sensor_gain(),
            offset_1: self.sensor_offset_1(),
            offset_2: self.sensor_offset_2(),
            ..crate::traits::sensor::SensorConfig::default()
        }
    }

    // -----------------------------------------------------------------------
    // Transactional apply (`CMD_APPLY_CONFIG` / `REG_CONFIG_GENERATION`)
    // -----------------------------------------------------------------------
    // Host tooling stages a runtime profile with contiguous burst writes
    // (`RUNTIME_PROFILE_BURST_BLOCKS`), then writes `CMD_APPLY_CONFIG` to
    // `REG_CMD_APPLY_CONFIG`. Firmware polls at a safe tick boundary via
    // `poll_apply_config`: the staged table is validated as a whole and
    // only then committed — `REG_CONFIG_GENERATION` increments exactly
    // once per successful commit, and runners keying derived-config
    // rebuilds (filter alphas, transmission inverses, PID hydration) off
    // `config_generation()` see a single atomic transition. A rejected
    // candidate leaves the committed table untouched.

    /// Applied-config generation counter (`REG_CONFIG_GENERATION`, `0x1FC`).
    pub fn config_generation(&self) -> u32 {
        self.read_u32(REG_CONFIG_GENERATION)
    }

    /// Stage an apply request (write `CMD_APPLY_CONFIG` to
    /// `REG_CMD_APPLY_CONFIG`). Host/simulator side; firmware consumes it
    /// via [`Self::poll_apply_config`].
    pub fn request_apply_config(&mut self) {
        self.write_u8(REG_CMD_APPLY_CONFIG, CMD_APPLY_CONFIG);
    }

    /// Validate this table as an apply candidate without mutating it.
    ///
    /// Checks, in order: per-slot sensor types are known discriminants and
    /// inside each slot's `supported_mask` (`None` always allowed); per-slot
    /// motor types are known discriminants, inside each driver slot's
    /// capable-motor mask, claim no more half-bridges than their driver
    /// provides, and stay within the total half-bridge budget; per-joint
    /// outer-controller modes are known discriminants and ADRC-selected
    /// joints carry tuning inside [`adrc_params_valid`] (PID joints do not
    /// gate on staged ADRC gains, which are inert until selected); PWM
    /// frequency is unset (`0`) or inside `[MIN_PWM_FREQUENCY_HZ,
    /// MAX_PWM_FREQUENCY_HZ]`; position/voltage/current limits are finite
    /// and ordered; coupling mask uses only defined pair bits.
    pub fn validate_config(&self) -> Result<(), ApplyConfigError> {
        for slot in 0..4 {
            let raw = reg_sensor_type(slot).map(|off| self.read_u8(off)).unwrap_or(0);
            let ty = SensorType::try_from(raw)
                .map_err(|_| ApplyConfigError::InvalidSensorType { slot, value: raw })?;
            let (supported_mask, _) =
                decode_slot_supported_mask(self.sensor_supported_mask(slot));
            if ty != SensorType::None && (supported_mask & ty.bit()) == 0 {
                return Err(ApplyConfigError::UnsupportedSensorType { slot, value: raw });
            }
        }

        for slot in 0..4 {
            let raw = self.motor_type_raw(slot);
            let ty = MotorType::try_from(raw)
                .map_err(|_| ApplyConfigError::InvalidMotorType { slot, value: raw })?;
            let (capable_mask, _) = self.driver_capable_motor_mask(slot);
            if ty != MotorType::None && (capable_mask & ty.bit()) == 0 {
                return Err(ApplyConfigError::UnsupportedMotorType { slot, value: raw });
            }
            let count = self.driver_half_bridge_count(slot);
            if count > 0 && ty.half_bridge_claim() > count {
                return Err(ApplyConfigError::MotorClaimExceedsDriver {
                    slot,
                    claim: ty.half_bridge_claim(),
                    count,
                });
            }
        }
        let claimed = self.claimed_half_bridges();
        let total = self.total_half_bridge_count();
        if claimed > total {
            return Err(ApplyConfigError::HalfBridgeBudgetExceeded { claimed, total });
        }

        for slot in 0..4 {
            let raw = self.outer_controller_mode_raw(slot);
            let mode = OuterControllerMode::try_from(raw).map_err(|_| {
                ApplyConfigError::InvalidOuterControllerMode { slot, value: raw }
            })?;
            if mode == OuterControllerMode::Adrc {
                let (oc, oo, b0, limit) = self.adrc_params(slot);
                if !adrc_params_valid(oc, oo, b0, limit) {
                    return Err(ApplyConfigError::InvalidAdrcParams { slot });
                }
            }
        }

        let pwm = self.read_u32(REG_PWM_FREQUENCY_HZ);
        if pwm != 0 && !(MIN_PWM_FREQUENCY_HZ..=MAX_PWM_FREQUENCY_HZ).contains(&pwm) {
            return Err(ApplyConfigError::InvalidPwmFrequency { value: pwm });
        }

        let finite_non_negative = |v: f32| v.is_finite() && v >= 0.0;
        if !finite_non_negative(self.current_limit()) {
            return Err(ApplyConfigError::InvalidLimit { register: REG_CURRENT_LIMIT });
        }
        if !finite_non_negative(self.read_f32(REG_VELOCITY_LIMIT)) {
            return Err(ApplyConfigError::InvalidLimit { register: REG_VELOCITY_LIMIT });
        }
        if !finite_non_negative(self.voltage_limit()) {
            return Err(ApplyConfigError::InvalidLimit { register: REG_VOLTAGE_LIMIT });
        }
        if !self.read_f32(REG_TEMPERATURE_LIMIT).is_finite() {
            return Err(ApplyConfigError::InvalidLimit { register: REG_TEMPERATURE_LIMIT });
        }

        let (pos_min, pos_max) = (self.min_position_limit(), self.max_position_limit());
        if !pos_min.is_finite() || !pos_max.is_finite() || pos_min > pos_max {
            return Err(ApplyConfigError::InvalidPositionLimits);
        }

        let (bus_min, bus_max) = (
            self.read_f32(REG_MIN_BUS_VOLTAGE),
            self.read_f32(REG_MAX_BUS_VOLTAGE),
        );
        if !finite_non_negative(bus_min) || !bus_max.is_finite() || bus_min > bus_max {
            return Err(ApplyConfigError::InvalidBusVoltageRange);
        }

        if self.read_u8(REG_COUPLING_MASK) & !0x3F != 0 {
            return Err(ApplyConfigError::InvalidCouplingMask {
                value: self.read_u8(REG_COUPLING_MASK),
            });
        }
        Ok(())
    }

    /// Transactionally apply this table in place: validate, then commit.
    ///
    /// On success the generation counter increments (wrapping) and the
    /// `REG_CMD_APPLY_CONFIG` trigger byte is cleared; the new generation
    /// is returned. On failure the table is left completely untouched
    /// (including the trigger byte) and the error is returned —
    /// [`Self::poll_apply_config`] clears the trigger after consuming a
    /// rejected request so it is not retried every tick.
    pub fn apply_config(&mut self) -> Result<u32, ApplyConfigError> {
        self.validate_config()?;
        let generation = self.config_generation().wrapping_add(1);
        self.write_u32(REG_CONFIG_GENERATION, generation);
        self.write_u8(REG_CMD_APPLY_CONFIG, 0);
        Ok(generation)
    }

    /// Transactionally apply a staged `candidate` table (validate → commit).
    ///
    /// The candidate is validated as a whole — including locked-slot
    /// sensor types, which must equal the currently committed types —
    /// before anything is copied. On success this table becomes the
    /// candidate with its generation incremented and trigger cleared. On
    /// any failure `self` (bytes, masks, generation) is left completely
    /// untouched.
    pub fn apply_config_candidate(
        &mut self,
        candidate: &ControlTable,
    ) -> Result<u32, ApplyConfigError> {
        candidate.validate_config()?;
        for slot in 0..4 {
            let (_, runtime_configurable) =
                decode_slot_supported_mask(candidate.sensor_supported_mask(slot));
            if !runtime_configurable && candidate.sensor_type(slot) != self.sensor_type(slot) {
                return Err(ApplyConfigError::LockedSensorSlot { slot });
            }
        }
        // Locked driver slots are authoritative from the committed table:
        // a candidate may not relabel a locked slot unlocked to sneak a
        // motor-type change past the mask check.
        for slot in 0..4 {
            let locked = self.is_driver_slot_locked(slot)
                || candidate.is_driver_slot_locked(slot);
            if locked && candidate.motor_type(slot) != self.motor_type(slot) {
                return Err(ApplyConfigError::LockedMotorSlot { slot });
            }
        }
        let generation = candidate.config_generation().wrapping_add(1);
        *self = *candidate;
        self.write_u32(REG_CONFIG_GENERATION, generation);
        self.write_u8(REG_CMD_APPLY_CONFIG, 0);
        Ok(generation)
    }

    /// Poll the apply trigger at a safe tick boundary.
    ///
    /// Returns `None` when no apply was requested, `Some(Ok(generation))`
    /// after a successful commit, or `Some(Err(_))` when the staged table
    /// was rejected (committed configuration unchanged).
    pub fn poll_apply_config(&mut self) -> Option<Result<u32, ApplyConfigError>> {
        if self.read_u8(REG_CMD_APPLY_CONFIG) == CMD_APPLY_CONFIG {
            let result = self.apply_config();
            if result.is_err() {
                // Consume the rejected request so the tick loop does not
                // retry it forever; committed config stays untouched.
                self.write_u8(REG_CMD_APPLY_CONFIG, 0);
            }
            Some(result)
        } else {
            None
        }
    }

    // -----------------------------------------------------------------------
    // Extended 32-bit error flags (shadow register at 0x1D8)
    // -----------------------------------------------------------------------

    /// Read the extended 32-bit error word at `REG_HARDWARE_ERROR_STATUS_EXT` (`0x1D8`).
    pub fn hardware_error_status_ext(&self) -> u32 {
        self.read_u32(REG_HARDWARE_ERROR_STATUS_EXT)
    }

    /// Write the extended error word. Firmware-only; the register is RO on the bus.
    pub fn set_hardware_error_status_ext(&mut self, status: u32) {
        self.write_u32(REG_HARDWARE_ERROR_STATUS_EXT, status);
    }

    /// Latch one extended error bit (bits 16..20; see [`error_flags_ext`]).
    pub fn set_error_flag_ext(&mut self, flag: u32) {
        let cur = self.hardware_error_status_ext();
        self.set_hardware_error_status_ext(cur | flag);
    }

    /// Clear one extended error bit.
    pub fn clear_error_flag_ext(&mut self, flag: u32) {
        let cur = self.hardware_error_status_ext();
        self.set_hardware_error_status_ext(cur & !flag);
    }

    // -----------------------------------------------------------------------
    // Electrical power & energy telemetry
    // -----------------------------------------------------------------------

    /// Read measured DC bus current (A) from `0x180`; `NAN` when unequipped.
    pub fn present_bus_current(&self) -> f32 {
        self.read_f32(REG_PRESENT_BUS_CURRENT)
    }
    /// Write measured DC bus current (A) to `0x180`.
    pub fn set_present_bus_current(&mut self, val: f32) {
        self.write_f32(REG_PRESENT_BUS_CURRENT, val);
    }

    /// Read measured DC bus power (W) from `0x184`; `NAN` when unequipped.
    pub fn present_bus_power(&self) -> f32 {
        self.read_f32(REG_PRESENT_BUS_POWER)
    }
    /// Write measured DC bus power (W) to `0x184`.
    pub fn set_present_bus_power(&mut self, val: f32) {
        self.write_f32(REG_PRESENT_BUS_POWER, val);
    }

    /// Read accumulated energy (W·h) from `0x188`; `NAN` when unequipped.
    pub fn accumulated_energy(&self) -> f32 {
        self.read_f32(REG_ACCUMULATED_ENERGY)
    }
    /// Write accumulated energy (W·h) to `0x188`.
    pub fn set_accumulated_energy(&mut self, val: f32) {
        self.write_f32(REG_ACCUMULATED_ENERGY, val);
    }

    /// Integrate one power sample into [`REG_ACCUMULATED_ENERGY`].
    ///
    /// `power_w` may be negative (regeneration); the stored watt-hours value
    /// is clamped to be non-negative. A previously-unequipped (`NAN`) channel
    /// starts from zero on the first call. Regenerative samples reduce the
    /// stored total but never below zero.
    pub fn accumulate_energy(&mut self, power_w: f32, dt_s: f32) {
        if dt_s <= 0.0 || power_w.is_nan() || dt_s.is_nan() {
            return;
        }
        let prev = self.accumulated_energy();
        let base = if prev.is_nan() { 0.0 } else { prev };
        let delta_wh = power_w * dt_s / 3600.0;
        let next = base + delta_wh;
        self.set_accumulated_energy(if next < 0.0 { 0.0 } else { next });
    }

    /// Read measured FOC quadrature current Iq (A) from `0x18C`.
    pub fn foc_iq_measured(&self) -> f32 {
        self.read_f32(REG_FOC_IQ_MEASURED)
    }
    /// Write measured FOC quadrature current Iq (A) to `0x18C`.
    pub fn set_foc_iq_measured(&mut self, val: f32) {
        self.write_f32(REG_FOC_IQ_MEASURED, val);
    }

    /// Read measured FOC direct current Id (A) from `0x190`.
    pub fn foc_id_measured(&self) -> f32 {
        self.read_f32(REG_FOC_ID_MEASURED)
    }
    /// Write measured FOC direct current Id (A) to `0x190`.
    pub fn set_foc_id_measured(&mut self, val: f32) {
        self.write_f32(REG_FOC_ID_MEASURED, val);
    }

    /// Read SVPWM modulation index from `0x194`.
    pub fn modulation_index(&self) -> f32 {
        self.read_f32(REG_MODULATION_INDEX)
    }
    /// Write SVPWM modulation index to `0x194`.
    pub fn set_modulation_index(&mut self, val: f32) {
        self.write_f32(REG_MODULATION_INDEX, val);
    }

    /// Read brake chopper duty cycle from `0x198` (0..255).
    pub fn brake_chopper_duty(&self) -> u8 {
        self.read_u8(REG_BRAKE_CHOPPER_DUTY)
    }
    /// Write brake chopper duty cycle to `0x198` (0..255).
    pub fn set_brake_chopper_duty(&mut self, val: u8) {
        self.write_u8(REG_BRAKE_CHOPPER_DUTY, val);
    }

    // -----------------------------------------------------------------------
    // Robotics dynamics & virtual impedance
    // -----------------------------------------------------------------------

    /// Read estimated shaft torque (N·m) from `0x19C`; `NAN` when unequipped.
    pub fn present_torque(&self) -> f32 {
        self.read_f32(REG_PRESENT_TORQUE)
    }
    /// Write estimated shaft torque (N·m) to `0x19C`.
    pub fn set_present_torque(&mut self, val: f32) {
        self.write_f32(REG_PRESENT_TORQUE, val);
    }

    /// Read estimated shaft acceleration (rad/s²) from `0x1A0`.
    pub fn present_acceleration(&self) -> f32 {
        self.read_f32(REG_PRESENT_ACCELERATION)
    }
    /// Write estimated shaft acceleration (rad/s²) to `0x1A0`.
    pub fn set_present_acceleration(&mut self, val: f32) {
        self.write_f32(REG_PRESENT_ACCELERATION, val);
    }

    /// Read goal-minus-present tracking error (rad) from `0x1A4`.
    pub fn tracking_error(&self) -> f32 {
        self.read_f32(REG_TRACKING_ERROR)
    }
    /// Write tracking error (rad) to `0x1A4`.
    pub fn set_tracking_error(&mut self, val: f32) {
        self.write_f32(REG_TRACKING_ERROR, val);
    }

    /// Read dual-encoder gear deflection (rad) from `0x1A8`.
    ///
    /// Defined as $\theta_{\text{rotor}}/R - \theta_{\text{horn}}$ where $R$
    /// is the gear ratio. `NAN` when no second encoder is fitted.
    pub fn gear_deflection(&self) -> f32 {
        self.read_f32(REG_GEAR_DEFLECTION)
    }
    /// Write dual-encoder gear deflection (rad) to `0x1A8`.
    pub fn set_gear_deflection(&mut self, val: f32) {
        self.write_f32(REG_GEAR_DEFLECTION, val);
    }

    /// Read inverse-dynamics torque feedforward (N·m) from `0x1AC`.
    pub fn goal_torque_ff(&self) -> f32 {
        self.read_f32(REG_GOAL_TORQUE_FF)
    }
    /// Write inverse-dynamics torque feedforward (N·m) to `0x1AC`.
    ///
    /// Firmware adds this value to the current-loop setpoint. `NAN` disables
    /// feedforward injection.
    pub fn set_goal_torque_ff(&mut self, val: f32) {
        self.write_f32(REG_GOAL_TORQUE_FF, val);
    }

    /// Read virtual joint stiffness (N·m/rad) from `0x1B0`.
    pub fn impedance_kp(&self) -> f32 {
        self.read_f32(REG_IMPEDANCE_KP)
    }
    /// Write virtual joint stiffness (N·m/rad) to `0x1B0`.
    pub fn set_impedance_kp(&mut self, val: f32) {
        self.write_f32(REG_IMPEDANCE_KP, val);
    }

    /// Read virtual joint damping (N·m·s/rad) from `0x1B4`.
    pub fn impedance_kd(&self) -> f32 {
        self.read_f32(REG_IMPEDANCE_KD)
    }
    /// Write virtual joint damping (N·m·s/rad) to `0x1B4`.
    pub fn set_impedance_kd(&mut self, val: f32) {
        self.write_f32(REG_IMPEDANCE_KD, val);
    }

    // -----------------------------------------------------------------------
    // Sensor integrity diagnostics
    // -----------------------------------------------------------------------

    /// Read magnetic field magnitude (mT) from `0x1B8`; `NAN` when unequipped.
    pub fn mag_field_magnitude(&self) -> f32 {
        self.read_f32(REG_MAG_FIELD_MAGNITUDE)
    }
    /// Write magnetic field magnitude (mT) to `0x1B8`.
    pub fn set_mag_field_magnitude(&mut self, val: f32) {
        self.write_f32(REG_MAG_FIELD_MAGNITUDE, val);
    }

    /// Read magnetic sensor status flags from `0x1BC`.
    pub fn mag_status_flags(&self) -> u8 {
        self.read_u8(REG_MAG_STATUS_FLAGS)
    }
    /// Write magnetic sensor status flags to `0x1BC`.
    pub fn set_mag_status_flags(&mut self, val: u8) {
        self.write_u8(REG_MAG_STATUS_FLAGS, val);
    }

    /// Read cumulative sensor CRC error count from `0x1BE`.
    pub fn sensor_crc_errors(&self) -> u16 {
        self.read_u16(REG_SENSOR_CRC_ERRORS)
    }
    /// Write cumulative sensor CRC error count to `0x1BE`.
    pub fn set_sensor_crc_errors(&mut self, val: u16) {
        self.write_u16(REG_SENSOR_CRC_ERRORS, val);
    }

    /// Increment the sensor CRC error counter, saturating at `u16::MAX`.
    pub fn record_crc_error(&mut self) {
        let n = self.sensor_crc_errors();
        self.set_sensor_crc_errors(n.saturating_add(1));
    }

    /// Publish a magnetic-field fault: set the status bit and the extended flag.
    pub fn set_magnet_fault(&mut self, status_bit: u8) {
        self.set_mag_status_flags(self.mag_status_flags() | status_bit);
        self.set_error_flag_ext(error_flags_ext::MAGNET_FAULT);
    }

    // -----------------------------------------------------------------------
    // Safety communication watchdog (Control Table policy, not a transport feature)
    // -----------------------------------------------------------------------

    /// Read watchdog timeout in milliseconds from `0x1C0` (`0` disables).
    pub fn watchdog_timeout_ms(&self) -> u16 {
        self.read_u16(REG_WATCHDOG_TIMEOUT_MS)
    }
    /// Configure watchdog timeout in milliseconds at `0x1C0` (`0` disables).
    pub fn set_watchdog_timeout_ms(&mut self, val: u16) {
        self.write_u16(REG_WATCHDOG_TIMEOUT_MS, val);
    }

    /// Read watchdog remaining time in milliseconds from `0x1C2`.
    pub fn watchdog_time_left_ms(&self) -> u16 {
        self.read_u16(REG_WATCHDOG_TIME_LEFT_MS)
    }
    /// Write watchdog remaining time in milliseconds to `0x1C2` (firmware-side).
    pub fn set_watchdog_time_left_ms(&mut self, val: u16) {
        self.write_u16(REG_WATCHDOG_TIME_LEFT_MS, val);
    }

    /// Re-arm the watchdog with the full configured timeout (bus keepalive).
    pub fn feed_watchdog(&mut self) {
        self.set_watchdog_time_left_ms(self.watchdog_timeout_ms());
    }

    /// Advance the watchdog by `dt_ms` and disarm on expiry.
    ///
    /// Returns `true` when the countdown reached zero during this tick and
    /// [`REG_TORQUE_ENABLE`] was cleared and [`error_flags_ext::BUS_WATCHDOG`]
    /// was latched. A configured timeout of `0` disables the watchdog.
    pub fn tick_watchdog(&mut self, dt_ms: u16) -> bool {
        let timeout = self.watchdog_timeout_ms();
        if timeout == 0 {
            return false;
        }
        let remaining = self.watchdog_time_left_ms().saturating_sub(dt_ms);
        self.set_watchdog_time_left_ms(remaining);
        if remaining == 0 {
            self.set_torque_enable(false);
            self.set_error_flag_ext(error_flags_ext::BUS_WATCHDOG);
            true
        } else {
            false
        }
    }

    // -----------------------------------------------------------------------
    // Trajectory state & position deadband
    // -----------------------------------------------------------------------

    /// Read trajectory generator status from `0x1C4`.
    pub fn trajectory_status(&self) -> u8 {
        self.read_u8(REG_TRAJECTORY_STATUS)
    }
    /// Write trajectory generator status to `0x1C4`.
    pub fn set_trajectory_status(&mut self, val: u8) {
        self.write_u8(REG_TRAJECTORY_STATUS, val);
    }

    /// Read in-position indicator from `0x1C8`; `NAN` when unequipped.
    pub fn in_position_band(&self) -> f32 {
        self.read_f32(REG_IN_POSITION_BAND)
    }
    /// Write in-position indicator to `0x1C8`.
    pub fn set_in_position_band(&mut self, val: f32) {
        self.write_f32(REG_IN_POSITION_BAND, val);
    }

    /// Read position deadband half-width (rad) from `0x1CC`.
    pub fn position_deadband(&self) -> f32 {
        self.read_f32(REG_POSITION_DEADBAND)
    }
    /// Write position deadband half-width (rad) to `0x1CC`.
    pub fn set_position_deadband(&mut self, val: f32) {
        self.write_f32(REG_POSITION_DEADBAND, val);
    }

    /// Recompute [`REG_TRACKING_ERROR`] and [`REG_IN_POSITION_BAND`].
    ///
    /// `deadband` overrides the stored [`REG_POSITION_DEADBAND`] when it is
    /// non-negative; pass a negative value to use the stored register.
    pub fn update_tracking(&mut self, goal: f32, present: f32, deadband: f32) {
        let error = goal - present;
        self.set_tracking_error(error);
        let band = if deadband < 0.0 {
            self.position_deadband()
        } else {
            deadband
        };
        if band.is_nan() {
            self.set_in_position_band(f32::NAN);
        } else {
            let inside = libm::fabsf(error) <= band;
            self.set_in_position_band(if inside { 1.0 } else { 0.0 });
        }
    }

    // -----------------------------------------------------------------------
    // RTOS / execution profiling
    // -----------------------------------------------------------------------

    /// Read latest control-loop execution time (µs) from `0x1D0`.
    pub fn loop_time_us(&self) -> u16 {
        self.read_u16(REG_LOOP_TIME_US)
    }
    /// Write latest control-loop execution time (µs) to `0x1D0`
    /// (mirrored into the extended `SampleLoopTimeUs` at `0x2AC`).
    pub fn set_loop_time_us(&mut self, val: u16) {
        self.write_u16(REG_LOOP_TIME_US, val);
        self.sample_loop_time_us = val;
    }

    /// Read maximum observed loop jitter (µs) from `0x1D2`.
    pub fn max_loop_jitter_us(&self) -> u16 {
        self.read_u16(REG_MAX_LOOP_JITTER_US)
    }
    /// Write maximum observed loop jitter (µs) to `0x1D2`.
    pub fn set_max_loop_jitter_us(&mut self, val: u16) {
        self.write_u16(REG_MAX_LOOP_JITTER_US, val);
    }

    /// Read RTOS CPU load percentage from `0x1D4`.
    pub fn cpu_load_pct(&self) -> u8 {
        self.read_u8(REG_CPU_LOAD_PCT)
    }
    /// Write RTOS CPU load percentage to `0x1D4` (clamped to 0..100).
    pub fn set_cpu_load_pct(&mut self, val: u8) {
        self.write_u8(REG_CPU_LOAD_PCT, val.min(100));
    }

    // -----------------------------------------------------------------------
    // Lifecycle odometer & bounded fault-history FIFO
    // -----------------------------------------------------------------------

    /// Read lifetime operating hours from `0x1DC`; `NAN` when unequipped.
    pub fn total_operating_hours(&self) -> f32 {
        self.read_f32(REG_TOTAL_OPERATING_HOURS)
    }
    /// Write lifetime operating hours to `0x1DC`.
    pub fn set_total_operating_hours(&mut self, val: f32) {
        self.write_f32(REG_TOTAL_OPERATING_HOURS, val);
    }

    /// Read lifetime shaft revolutions from `0x1E0` (f64); `NAN` when unequipped.
    pub fn total_revolutions(&self) -> f64 {
        self.read_f64(REG_TOTAL_REVOLUTIONS)
    }
    /// Write lifetime shaft revolutions to `0x1E0` (f64).
    pub fn set_total_revolutions(&mut self, val: f64) {
        self.write_f64(REG_TOTAL_REVOLUTIONS, val);
    }

    /// Increment the operating-hours odometer by `dt_s` seconds.
    pub fn accumulate_operating_hours(&mut self, dt_s: f32) {
        if dt_s <= 0.0 || dt_s.is_nan() {
            return;
        }
        let prev = self.total_operating_hours();
        let base = if prev.is_nan() { 0.0 } else { prev };
        self.set_total_operating_hours(base + dt_s / 3600.0);
    }

    /// Add `revolutions` (signed) to the 64-bit revolutions odometer.
    pub fn accumulate_revolutions(&mut self, revolutions: f64) {
        let prev = self.total_revolutions();
        let base = if prev.is_nan() { 0.0 } else { prev };
        self.set_total_revolutions(base + revolutions);
    }

    /// Decode fault-history slot `index` (0..4) from `0x1E8..0x1F8`.
    pub fn fault_record(&self, index: usize) -> Option<FaultRecord> {
        if index >= FAULT_HISTORY_SLOTS {
            return None;
        }
        let start = REG_FAULT_HISTORY + index * FAULT_RECORD_SIZE;
        let mut bytes = [0u8; FAULT_RECORD_SIZE];
        bytes.copy_from_slice(&self.bytes[start..start + FAULT_RECORD_SIZE]);
        Some(FaultRecord::from_bytes(bytes))
    }

    /// Index of the FIFO slot that would be overwritten by the next fault.
    ///
    /// Empty slots (code `0`) are used first in ascending order; when all four
    /// slots are occupied, the record with the smallest timestamp is oldest.
    pub fn fault_history_head(&self) -> usize {
        let mut head = 0;
        let mut best_time = u16::MAX;
        for i in 0..FAULT_HISTORY_SLOTS {
            let rec = match self.fault_record(i) {
                Some(r) => r,
                None => break,
            };
            if rec.code == 0 {
                return i;
            }
            if rec.timestamp_ms < best_time {
                best_time = rec.timestamp_ms;
                head = i;
            }
        }
        head
    }

    /// Push a fault record into the bounded FIFO.
    ///
    /// The oldest record is overwritten once all four slots are full. No byte
    /// outside `0x1E8..0x1F8` is modified.
    pub fn push_fault_record(&mut self, record: FaultRecord) {
        let index = self.fault_history_head();
        let start = REG_FAULT_HISTORY + index * FAULT_RECORD_SIZE;
        let bytes = record.to_bytes();
        self.bytes[start..start + FAULT_RECORD_SIZE].copy_from_slice(&bytes);
    }
}
