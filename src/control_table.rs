//! Universal Dynamixel-grade Smart Servo Control Table.
//!
//! Standardized, hardware-agnostic 512-byte Control Table partitioned into:
//! - EEPROM Area (`0x00..0xE0`, 224 bytes): non-volatile configuration committed to Flash.
//! - RAM Area (`0xE0..0x200`, 288 bytes): volatile operational targets, setpoints, and telemetry.
//!
//! The expansion from 384 to 512 bytes is purely additive: every legacy offset
//! `0x00..0x179` (including the multi-zone thermal registers added by the
//! preceding `temperature-sensing` change) keeps its exact address and meaning.
//! The new telemetry, control, and odometer registers occupy the `0x180..0x1FF`
//! tail, including [`REG_HARDWARE_CAPABILITIES`] at `0x1F8`.
//!
//! # Memory Map
//!
//! | Address | Name | Type | Access | Description |
//! |---|---|---|---|---|
//! | 0x00 | ModelNumber | u16 | RO | Device model identifier |
//! | 0x02 | FirmwareVersion | u8 | RO | Firmware revision |
//! | 0x03 | ProtocolVersion | u8 | RO | Control Table protocol version |
//! | 0x04 | HardwareUid | [u8; 12] | RO | Factory silicon 96-bit unique identifier |
//! | 0x10 | BoardNodeId | u8 | RW | Device bus target address (default 0x40) |
//! | 0x11 | BoardName | str (15B) | RW | User-configurable board node name (null-padded) |
//! | 0x20 | Joint0Addr | u8 | RW | Joint 0 servo address (0..127) |
//! | 0x21 | Joint0Name | str (15B) | RW | Joint 0 name (null-padded UTF-8) |
//! | 0x30 | Joint1Addr | u8 | RW | Joint 1 servo address (0..127) |
//! | 0x31 | Joint1Name | str (15B) | RW | Joint 1 name (null-padded UTF-8) |
//! | 0x40 | Joint2Addr | u8 | RW | Joint 2 servo address (0..127) |
//! | 0x41 | Joint2Name | str (15B) | RW | Joint 2 name (null-padded UTF-8) |
//! | 0x50 | Joint3Addr | u8 | RW | Joint 3 servo address (0..127) |
//! | 0x51 | Joint3Name | str (15B) | RW | Joint 3 name (null-padded UTF-8) |
//! | 0x60..0x7F | Motor0Bank | 32B | RW | Motor 0 electrical & calibration parameters |
//! | 0x80..0x9F | Motor1Bank | 32B | RW | Motor 1 electrical & calibration parameters |
//! | 0xA0..0xBF | Motor2Bank | 32B | RW | Motor 2 electrical & calibration parameters |
//! | 0xC0..0xDF | Motor3Bank | 32B | RW | Motor 3 electrical & calibration parameters |
//! | 0xE0 | *(reserved)* | u8 | – | Reserved (legacy OperatingMode moved to 0x12D) |
//! | 0xE1 | SecondaryId | u8 | RW | Secondary / group ID |
//! | 0xE2 | TopologyPreset | u8 | RW | Multi-motor kinematics preset (0..3, 0xFF) |
//! | 0xE3 | CouplingMask | u8 | RW | Kinematics coupling bitmask |
//! | 0xE4 | HomingOffset | f32 | RW | Homing position zero offset (rad) |
//! | 0xE8 | CurrentLimit | f32 | RW | Maximum allowable motor current (A) |
//! | 0xEC | AccelerationLimit | f32 | RW | Maximum acceleration limit (rad/s^2) |
//! | 0xF0 | VelocityLimit | f32 | RW | Maximum velocity limit (rad/s) |
//! | 0xF4 | MinPositionLimit | f32 | RW | Minimum software travel limit (rad) |
//! | 0xF8 | MaxPositionLimit | f32 | RW | Maximum software travel limit (rad) |
//! | 0xFC | VoltageLimit | f32 | RW | Maximum motor phase/drive voltage (V) |
//! | 0x100 | TemperatureLimit | f32 | RW | Thermal shutdown temperature threshold (deg C) |
//! | 0x104 | MinBusVoltage | f32 | RW | Minimum bus voltage cutoff (V) |
//! | 0x108 | MaxBusVoltage | f32 | RW | Maximum bus voltage cutoff (V) |
//! | 0x10C | PosPGain | f32 | RW | Position PID proportional gain Kp |
//! | 0x110 | PosIGain | f32 | RW | Position PID integral gain Ki |
//! | 0x114 | PosDGain | f32 | RW | Position PID derivative gain Kd |
//! | 0x118 | VelPGain | f32 | RW | Velocity PID proportional gain Kp |
//! | 0x11C | VelIGain | f32 | RW | Velocity PID integral gain Ki |
//! | 0x120 | Led | u8 | RW | Status LED output |
//! | 0x121 | StatusReturnLevel | u8 | RW | Comms response verbosity |
//! | 0x122 | RebootCommand | u8 | RW | Software reboot trigger (0xF0 = Katapult bootloader) |
//! | 0x123 | SaveConfigCommand | u8 | RW | Flash persistence trigger (0x55 = Save, 0xAA = Factory) |
//! | 0x124 | ProfileVelocity | f32 | RW | Trapezoidal trajectory maximum velocity (rad/s) |
//! | 0x128 | ProfileAcceleration | f32 | RW | Trapezoidal trajectory acceleration (rad/s^2) |
//! | 0x12C | TorqueEnable | u8 | RW | Motor bridge drive enable (0=Coast, 1=Enable) |
//! | 0x12D | OperatingMode | u8 | RW | Motion control mode (0..7) |
//! | 0x12E..0x12F | *(reserved)* | 2B | – | Command header alignment padding |
//! | 0x130 | GoalPosition | f32 | RW | Target position setpoint (rad) |
//! | 0x134 | GoalVelocity | f32 | RW | Target velocity setpoint (rad/s) |
//! | 0x138 | GoalCurrent | f32 | RW | Target current / torque setpoint (A) |
//! | 0x13C | GoalVoltage | f32 | RW | Target drive voltage setpoint (V) |
//! | 0x140 | HardwareErrorStatus | u16 | RO | Active hardware fault bitfield |
//! | 0x142 | PresentTemperature / PresentTempMosfet | u16 | RO | Legacy stage temperature (whole deg C); alias of the MOSFET zone |
//! | 0x144 | PresentPosition | f32 | RO | Measured shaft / joint position (rad) |
//! | 0x148 | PresentVelocity | f32 | RO | Measured shaft velocity (rad/s) |
//! | 0x14C | PresentCurrent | f32 | RO | Measured motor current (A) |
//! | 0x150 | PresentVoltage | f32 | RO | Commanded / applied phase voltage (V) |
//! | 0x154 | PresentBusVoltage | f32 | RO | Measured DC supply / bus voltage (V) |
//! | 0x158 | FilteredCurrent | f32 | RO | Low-pass filtered current telemetry (A) |
//! | 0x15C | TrajectoryPosition | f32 | RO | Instantaneous trajectory generator position setpoint (rad) |
//! | 0x160 | Moving | u8 | RO | Motion profile active flag (1=in motion, 0=stopped) |
//! | 0x162 | MultiTurnRevolutions | i32 | RO | Cumulative completed shaft revolutions |
//! | 0x166 | MultiTurnAngle | f32 | RO | Cumulative unwrapped multi-turn angle (rad) |
//! | 0x16A | PresentTempMcu | f32 | RO | MCU silicon temperature (deg C, `NAN` when unequipped) |
//! | 0x16E | PresentTempMotor | f32 | RO | Motor winding temperature (deg C, `NAN` when unequipped) |
//! | 0x172 | TempLimitMcu | f32 | RW | MCU thermal shutdown threshold (deg C) |
//! | 0x176 | TempLimitMotor | f32 | RW | Motor winding thermal shutdown threshold (deg C) |
//!
//! | 0x180 | PresentBusCurrent | f32 | RO | Measured DC bus current (A, `NAN` when unequipped) |
//! | 0x184 | PresentBusPower | f32 | RO | Measured DC bus power (W, `NAN` when unequipped) |
//! | 0x188 | AccumulatedEnergy | f32 | RO | Integrated energy (W·h, `NAN` when unequipped) |
//! | 0x18C | FocIqMeasured | f32 | RO | Measured FOC quadrature current (A) |
//! | 0x190 | FocIdMeasured | f32 | RO | Measured FOC direct current (A) |
//! | 0x194 | ModulationIndex | f32 | RO | SVPWM modulation index (0..1) |
//! | 0x198 | BrakeChopperDuty | u8 | RO | Brake chopper duty cycle (0..255) |
//! | 0x19C | PresentTorque | f32 | RO | Estimated shaft torque (N·m) |
//! | 0x1A0 | PresentAcceleration | f32 | RO | Estimated shaft acceleration (rad/s²) |
//! | 0x1A4 | TrackingError | f32 | RO | Goal minus present position (rad) |
//! | 0x1A8 | GearDeflection | f32 | RO | Rotor/ratio minus horn angle (rad) |
//! | 0x1AC | GoalTorqueFF | f32 | RW | Inverse-dynamics torque feedforward (N·m) |
//! | 0x1B0 | ImpedanceKp | f32 | RW | Virtual joint stiffness (N·m/rad) |
//! | 0x1B4 | ImpedanceKd | f32 | RW | Virtual joint damping (N·m·s/rad) |
//! | 0x1B8 | MagFieldMagnitude | f32 | RO | Magnetic field magnitude (mT) |
//! | 0x1BC | MagStatusFlags | u8 | RO | Magnetic sensor integrity flags |
//! | 0x1BE | SensorCrcErrors | u16 | RO | Cumulative sensor CRC error count |
//! | 0x1C0 | WatchdogTimeoutMs | u16 | RW | Bus-silence watchdog timeout (ms, 0=off) |
//! | 0x1C2 | WatchdogTimeLeftMs | u16 | RO | Watchdog countdown (ms) |
//! | 0x1C4 | TrajectoryStatus | u8 | RO | Trajectory generator state |
//! | 0x1C8 | InPositionBand | f32 | RO | In-position flag (1.0/0.0, `NAN` unequipped) |
//! | 0x1CC | PositionDeadband | f32 | RW | Position deadband half-width (rad) |
//! | 0x1D0 | LoopTimeUs | u16 | RO | Latest control-loop execution time (µs) |
//! | 0x1D2 | MaxLoopJitterUs | u16 | RO | Maximum observed loop jitter (µs) |
//! | 0x1D4 | CpuLoadPct | u8 | RO | RTOS CPU load percentage (0..100) |
//! | 0x1D8 | HardwareErrorStatusExt | u32 | RO | Extended 32-bit fault flags (bits 16..20) |
//! | 0x1DC | TotalOperatingHours | f32 | RO | Lifetime operating hours |
//! | 0x1E0 | TotalRevolutions | f64 | RO | Lifetime shaft revolutions |
//! | 0x1E8..0x1F8 | FaultHistory | 16B | RO | Four 4-byte fault records (ring buffer) |
//! | 0x1F8 | HardwareCapabilities | u32 | RO | Equipped-peripheral bitmask (see [`capabilities`]) |
//!
//! `REG_PRESENT_TEMP_MOSFET` aliases `REG_PRESENT_TEMPERATURE` (`0x142`) and
//! `REG_TEMP_LIMIT_MOSFET` aliases `REG_TEMPERATURE_LIMIT` (`0x100`); no
//! existing register offset is moved. `REG_HARDWARE_CAPABILITIES` sits in the
//! RAM tail rather than the `REG_BOARD_NAME` field (`0x11..0x1F`), so a
//! full-length board-name write cannot corrupt it. `0x17A..0x17F`,
//! `0x1D5..0x1D7` and `0x1FC..0x1FF` remain reserved for future use.

/// Total byte capacity of the standardized Control Table.
pub const CONTROL_TABLE_SIZE: usize = 512;

/// Byte offset marking the boundary between EEPROM and RAM areas.
pub const EEPROM_AREA_SIZE: usize = 224;

/// Byte size of the volatile RAM register area.
pub const RAM_AREA_SIZE: usize = 288;

// Register byte offsets
pub const REG_MODEL_NUMBER: usize = 0x00;
pub const REG_FIRMWARE_VERSION: usize = 0x02;
pub const REG_PROTOCOL_VERSION: usize = 0x03;

// Board Identity & Bootloader Control
pub const REG_HARDWARE_UID: usize = 0x04;
pub const REG_NODE_ID: usize = 0x06;
pub const NODE_ID: usize = REG_NODE_ID;
pub const REG_BOARD_NODE_ID: usize = 0x10;
pub const REG_CMD_REBOOT_BOOTLOADER: usize = 0x0B;
pub const CMD_REBOOT_BOOTLOADER_REG: usize = REG_CMD_REBOOT_BOOTLOADER;
pub const REG_CMD_RUN_CALIBRATION: usize = 0x0C;
pub const CMD_RUN_CALIBRATION_REG: usize = REG_CMD_RUN_CALIBRATION;
pub const REG_BOARD_NAME: usize = 0x11;

// Joint Identity Slots (4x)
pub const REG_JOINT0_ADDR: usize = 0x20;
pub const REG_JOINT0_NAME: usize = 0x21;
pub const REG_CALIBRATION_VOLTAGE: usize = 0x24;
pub const CALIBRATION_VOLTAGE: usize = REG_CALIBRATION_VOLTAGE;
pub const REG_CALIBRATION_VALID: usize = 0x25;
pub const CALIBRATION_VALID: usize = REG_CALIBRATION_VALID;
pub const REG_JOINT1_ADDR: usize = 0x30;
pub const REG_JOINT1_NAME: usize = 0x31;
pub const REG_JOINT2_ADDR: usize = 0x40;
pub const REG_JOINT2_NAME: usize = 0x41;
pub const REG_KP_VELOCITY: usize = 0x48;
pub const KP_VELOCITY: usize = REG_KP_VELOCITY;
pub const REG_JOINT3_ADDR: usize = 0x50;
pub const REG_JOINT3_NAME: usize = 0x51;

// Runtime Sensor & Bus Configuration (EEPROM Area, persisted via ConfigStorage)
/// Sensor communication bus clock frequency in Hz (`u32`, 4 bytes, EEPROM `0x54..0x57`).
pub const REG_SENSOR_BUS_FREQ_HZ: usize = 0x54;
/// Sensor measurement range selector (`u8`: `0` = Low, `1` = High, EEPROM `0x58`).
pub const REG_SENSOR_RANGE: usize = 0x58;
/// Sensor oversampling / averaging index (`u8`: `0..=5` -> 1x..32x, EEPROM `0x59`).
pub const REG_SENSOR_AVERAGING: usize = 0x59;
/// Sensor frame CRC enable flag (`u8`: `0` = disabled, `1` = enabled, EEPROM `0x5A`).
pub const REG_SENSOR_CRC_ENABLE: usize = 0x5A;
/// PWM switching frequency in Hz (`u32`, 4 bytes, EEPROM `0x5C..0x5F`, default `24000`).
pub const REG_PWM_FREQUENCY_HZ: usize = 0x5C;

/// Default PWM switching frequency in Hz (`24000`).
pub const DEFAULT_PWM_FREQUENCY_HZ: u32 = 24_000;
/// Minimum allowed runtime PWM switching frequency in Hz (`10000`).
pub const MIN_PWM_FREQUENCY_HZ: u32 = 10_000;
/// Maximum allowed runtime PWM switching frequency in Hz (`100000`).
pub const MAX_PWM_FREQUENCY_HZ: u32 = 100_000;

// Linear 4-Axis Motor Bank (0x60..0xDF, 32 bytes per slot)
pub const MOTOR_BANK_START: usize = 0x60;
pub const MOTOR_SLOT_SIZE: usize = 32;

pub const REG_MOTOR0_BASE: usize = 0x60;
pub const REG_MOTOR1_BASE: usize = 0x80;
pub const REG_MOTOR2_BASE: usize = 0xA0;
pub const REG_MOTOR3_BASE: usize = 0xC0;

// Per-motor register offset constants (relative to motor slot base)
#[allow(non_upper_case_globals)]
pub const REG_MOTORx_POLE_PAIRS: usize = 0x00;
#[allow(non_upper_case_globals)]
pub const REG_MOTORx_PHASE_RESISTANCE: usize = 0x02;
#[allow(non_upper_case_globals)]
pub const REG_MOTORx_PHASE_INDUCTANCE: usize = 0x06;
#[allow(non_upper_case_globals)]
pub const REG_MOTORx_KV_RATING: usize = 0x0A;
#[allow(non_upper_case_globals)]
pub const REG_MOTORx_ZERO_ELECTRIC_ANGLE: usize = 0x0E;
#[allow(non_upper_case_globals)]
pub const REG_MOTORx_SENSOR_DIRECTION: usize = 0x12;
#[allow(non_upper_case_globals)]
pub const REG_MOTORx_SENSOR_TYPE: usize = 0x13;
#[allow(non_upper_case_globals)]
pub const REG_MOTORx_VOLTAGE_ALIGN: usize = 0x14;

// Numerical values for REG_MOTORx_SENSOR_TYPE
pub const SENSOR_TYPE_DEFAULT: u8 = 0;
pub const SENSOR_TYPE_AS5600: u8 = 1;
pub const SENSOR_TYPE_AS5048B: u8 = 2;
pub const SENSOR_TYPE_MT6701: u8 = 3;
pub const SENSOR_TYPE_AS5047P: u8 = 4;
pub const SENSOR_TYPE_ENCODER_QEI: u8 = 5;
pub const SENSOR_TYPE_HALL: u8 = 6;
pub const SENSOR_TYPE_VIRTUAL: u8 = 7;
#[allow(non_upper_case_globals)]
pub const REG_MOTORx_HOMING_OFFSET: usize = 0x18;
#[allow(non_upper_case_globals)]
pub const REG_MOTORx_CURRENT_OFFSET_A: usize = 0x1C;
#[allow(non_upper_case_globals)]
pub const REG_MOTORx_CURRENT_OFFSET_B: usize = 0x20;

// Volatile RAM area (0xE0..0x180)
// 0xE0: reserved (OperatingMode moved to 0x12D for contiguous command block)
pub const REG_SECONDARY_ID: usize = 0xE1;
pub const REG_TOPOLOGY_PRESET: usize = 0xE2;
pub const REG_COUPLING_MASK: usize = 0xE3;
pub const REG_HOMING_OFFSET: usize = 0xE4;
pub const REG_CURRENT_LIMIT: usize = 0xE8;
pub const REG_ACCELERATION_LIMIT: usize = 0xEC;
pub const REG_VELOCITY_LIMIT: usize = 0xF0;
pub const REG_MIN_POSITION_LIMIT: usize = 0xF4;
pub const REG_MAX_POSITION_LIMIT: usize = 0xF8;
pub const REG_VOLTAGE_LIMIT: usize = 0xFC;
pub const REG_TEMPERATURE_LIMIT: usize = 0x100;
pub const REG_MIN_BUS_VOLTAGE: usize = 0x104;
pub const REG_MAX_BUS_VOLTAGE: usize = 0x108;
pub const REG_POS_P_GAIN: usize = 0x10C;
pub const REG_POS_I_GAIN: usize = 0x110;
pub const REG_POS_D_GAIN: usize = 0x114;
pub const REG_VEL_P_GAIN: usize = 0x118;
pub const REG_VEL_I_GAIN: usize = 0x11C;
pub const REG_VEL_D_GAIN: usize = 0x11C;
pub const REG_CURRENT_P_GAIN: usize = 0x11C;
pub const REG_CURRENT_I_GAIN: usize = 0x11C;
pub const REG_CURRENT_D_GAIN: usize = 0x11C;

pub const REG_LED: usize = 0x120;
pub const REG_STATUS_RETURN_LEVEL: usize = 0x121;
pub const REG_REBOOT_CMD: usize = 0x122;
pub const REG_SAVE_CONFIG_CMD: usize = 0x123;
pub const REG_PROFILE_VELOCITY: usize = 0x124;
pub const REG_PROFILE_ACCELERATION: usize = 0x128;
pub const REG_TORQUE_ENABLE: usize = 0x12C;
pub const REG_OPERATING_MODE: usize = 0x12D;
// 0x12E..0x12F: reserved 2-byte command header padding
pub const REG_GOAL_POSITION: usize = 0x130;
pub const REG_GOAL_VELOCITY: usize = 0x134;
pub const REG_GOAL_CURRENT: usize = 0x138;
pub const REG_GOAL_VOLTAGE: usize = 0x13C;
pub const REG_HARDWARE_ERROR_STATUS: usize = 0x140;
pub const REG_PRESENT_TEMPERATURE: usize = 0x142;
pub const REG_PRESENT_POSITION: usize = 0x144;
pub const REG_PRESENT_VELOCITY: usize = 0x148;
pub const REG_PRESENT_CURRENT: usize = 0x14C;
pub const REG_PRESENT_VOLTAGE: usize = 0x150;
pub const REG_PRESENT_BUS_VOLTAGE: usize = 0x154;
pub const REG_FILTERED_CURRENT: usize = 0x158;
pub const REG_TRAJECTORY_POSITION: usize = 0x15C;
pub const REG_MOVING: usize = 0x160;
pub const REG_MULTI_TURN_REVOLUTIONS: usize = 0x162;
pub const REG_MULTI_TURN_ANGLE: usize = 0x166;

// Multi-zone thermal telemetry & limits (BareFOC extension).
//
// The MOSFET zone reuses the legacy whole-degree channel at 0x142 and its
// legacy limit at 0x100 so that no deployed register offset changes. A 4-byte
// f32 at 0x142 would overlap REG_PRESENT_POSITION (0x144), so the legacy u16
// encoding wins for that zone. New zones occupy the unallocated RAM tail.
/// MOSFET telemetry register; alias of [`REG_PRESENT_TEMPERATURE`] (`0x142`, u16).
pub const REG_PRESENT_TEMP_MOSFET: usize = REG_PRESENT_TEMPERATURE;
/// MCU silicon telemetry register (`0x16A`, f32, `NAN` when unequipped).
pub const REG_PRESENT_TEMP_MCU: usize = 0x16A;
/// Motor winding telemetry register (`0x16E`, f32, `NAN` when unequipped).
pub const REG_PRESENT_TEMP_MOTOR: usize = 0x16E;
/// MOSFET thermal limit register; alias of [`REG_TEMPERATURE_LIMIT`] (`0x100`, f32).
pub const REG_TEMP_LIMIT_MOSFET: usize = REG_TEMPERATURE_LIMIT;
/// MCU silicon thermal limit register (`0x172`, f32).
pub const REG_TEMP_LIMIT_MCU: usize = 0x172;
/// Motor winding thermal limit register (`0x176`, f32).
pub const REG_TEMP_LIMIT_MOTOR: usize = 0x176;
/// First byte of the reserved RAM tail (`0x17A..0x17F`) for future telemetry.
pub const REG_THERMAL_RESERVED_START: usize = 0x17A;
/// Last byte of the reserved RAM tail (`0x17A..0x17F`) for future telemetry.
pub const REG_THERMAL_RESERVED_END: usize = 0x17F;

// ---------------------------------------------------------------------------
// Extended telemetry & control registers (512-byte table expansion).
//
// Final (collision-free) allocation from the `extended-telemetry-controls`
// design Decision 2. The proposal's drafted offsets were rejected because
// they collided with live telemetry (e.g. 0x154 bus voltage, 0x162 multi-turn
// revolutions) and with the thermal registers added by the preceding change.
// ---------------------------------------------------------------------------

/// Equipped-peripheral capability bitmask (`0x1F8`, u32, read-only).
///
/// Placed in the 4-byte-aligned RAM tail immediately after
/// [`REG_FAULT_HISTORY`] (`0x1E8..0x1F8`). It does not overlap the 15-byte RW
/// [`REG_BOARD_NAME`] field (`0x11..0x1F`), so a full-length board-name write
/// cannot corrupt the published mask. `0x1FC..0x1FF` remains reserved.
pub const REG_HARDWARE_CAPABILITIES: usize = 0x1F8;
/// Measured DC bus current (`0x180`, f32, amperes).
pub const REG_PRESENT_BUS_CURRENT: usize = 0x180;
/// Measured DC bus power (`0x184`, f32, watts).
pub const REG_PRESENT_BUS_POWER: usize = 0x184;
/// Integrated energy (`0x188`, f32, watt-hours).
pub const REG_ACCUMULATED_ENERGY: usize = 0x188;
/// Measured FOC quadrature current Iq (`0x18C`, f32, amperes).
pub const REG_FOC_IQ_MEASURED: usize = 0x18C;
/// Measured FOC direct current Id (`0x190`, f32, amperes).
pub const REG_FOC_ID_MEASURED: usize = 0x190;
/// SVPWM modulation index (`0x194`, f32, 0..1).
pub const REG_MODULATION_INDEX: usize = 0x194;
/// Brake chopper duty cycle (`0x198`, u8, 0..255).
pub const REG_BRAKE_CHOPPER_DUTY: usize = 0x198;
/// Estimated shaft torque (`0x19C`, f32, newton-metres).
pub const REG_PRESENT_TORQUE: usize = 0x19C;
/// Estimated shaft acceleration (`0x1A0`, f32, rad/s²).
pub const REG_PRESENT_ACCELERATION: usize = 0x1A0;
/// Goal-minus-present tracking error (`0x1A4`, f32, radians).
pub const REG_TRACKING_ERROR: usize = 0x1A4;
/// Dual-encoder gear deflection (`0x1A8`, f32, radians).
pub const REG_GEAR_DEFLECTION: usize = 0x1A8;
/// Inverse-dynamics torque feedforward (`0x1AC`, f32, newton-metres).
pub const REG_GOAL_TORQUE_FF: usize = 0x1AC;
/// Virtual joint stiffness (`0x1B0`, f32, N·m/rad).
pub const REG_IMPEDANCE_KP: usize = 0x1B0;
/// Virtual joint damping (`0x1B4`, f32, N·m·s/rad).
pub const REG_IMPEDANCE_KD: usize = 0x1B4;
/// Magnetic field magnitude (`0x1B8`, f32, millitesla).
pub const REG_MAG_FIELD_MAGNITUDE: usize = 0x1B8;
/// Magnetic sensor status flags (`0x1BC`, u8).
pub const REG_MAG_STATUS_FLAGS: usize = 0x1BC;
/// Cumulative sensor CRC error count (`0x1BE`, u16).
pub const REG_SENSOR_CRC_ERRORS: usize = 0x1BE;
/// Bus-silence watchdog timeout (`0x1C0`, u16, milliseconds; 0 disables).
pub const REG_WATCHDOG_TIMEOUT_MS: usize = 0x1C0;
/// Bus-silence watchdog remaining time (`0x1C2`, u16, milliseconds, read-only).
pub const REG_WATCHDOG_TIME_LEFT_MS: usize = 0x1C2;
/// Trajectory generator status (`0x1C4`, u8).
pub const REG_TRAJECTORY_STATUS: usize = 0x1C4;
/// In-position band indicator (`0x1C8`, f32).
pub const REG_IN_POSITION_BAND: usize = 0x1C8;
/// Position deadband half-width (`0x1CC`, f32, radians).
pub const REG_POSITION_DEADBAND: usize = 0x1CC;
/// Latest control-loop execution time (`0x1D0`, u16, microseconds).
pub const REG_LOOP_TIME_US: usize = 0x1D0;
/// Maximum observed loop jitter (`0x1D2`, u16, microseconds).
pub const REG_MAX_LOOP_JITTER_US: usize = 0x1D2;
/// RTOS CPU load (`0x1D4`, u8, percent 0..100).
pub const REG_CPU_LOAD_PCT: usize = 0x1D4;
/// Extended 32-bit hardware error flags (`0x1D8`, u32, read-only).
///
/// A separate shadow register; the legacy 16-bit `HardwareErrorStatus` at
/// `0x140` is deliberately left untouched.
pub const REG_HARDWARE_ERROR_STATUS_EXT: usize = 0x1D8;
/// Lifetime operating hours (`0x1DC`, f32).
pub const REG_TOTAL_OPERATING_HOURS: usize = 0x1DC;
/// Lifetime shaft revolutions (`0x1E0`, f64).
pub const REG_TOTAL_REVOLUTIONS: usize = 0x1E0;
/// First byte of the bounded fault-history FIFO (`0x1E8..0x1F8`, 16 bytes).
pub const REG_FAULT_HISTORY: usize = 0x1E8;
/// Last byte (exclusive end) of the fault-history FIFO (`0x1F8`).
pub const REG_FAULT_HISTORY_END: usize = 0x1F8;
/// Number of 4-byte records held in [`REG_FAULT_HISTORY`].
pub const FAULT_HISTORY_SLOTS: usize = 4;
/// Byte width of one [`REG_FAULT_HISTORY`] record.
pub const FAULT_RECORD_SIZE: usize = 4;

/// Cross-reset RAM mailbox token (Katapult / BareBoot).
pub const CROSS_RESET_MAILBOX_TOKEN: u64 = 0x5984_E3FA_6CA1_589B;

/// Alias for [`CROSS_RESET_MAILBOX_TOKEN`].
pub const BAREBOOT_MAILBOX_TOKEN: u64 = CROSS_RESET_MAILBOX_TOKEN;

/// Value written to `REG_CMD_REBOOT_BOOTLOADER` (0x0B) to request warm reset into BareBoot.
pub const CMD_BOOTLOADER_REBOOT: u8 = 0x01;

/// Value written to `REG_CMD_RUN_CALIBRATION` (0x0C) to initiate guided runtime calibration.
pub const CMD_RUN_CALIBRATION: u8 = 0x01;

/// Trigger value written to `RebootCommand` (0x122) to request BareBoot Katapult bootloader.
pub const CMD_REBOOT_BOOTLOADER: u8 = 0xF0;

/// Trigger value written to `SaveConfigCommand` (0x123) to commit EEPROM area to Flash.
pub const CMD_SAVE_CONFIG: u8 = 0x55;

/// Trigger value written to `SaveConfigCommand` (0x123) to restore hardcoded factory defaults.
pub const CMD_FACTORY_RESET: u8 = 0xAA;

/// Write the cross-reset SRAM mailbox cookie (`0x5984E3FA6CA1589B`) to the specified address.
///
/// # Safety
///
/// `mailbox_addr` must be an 8-byte aligned valid SRAM location preserved across system reset.
pub unsafe fn set_ram_mailbox_token(mailbox_addr: usize) {
    let ptr = mailbox_addr as *mut u64;
    core::ptr::write_volatile(ptr, CROSS_RESET_MAILBOX_TOKEN);
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

/// Alias for [`set_ram_mailbox_token`].
///
/// # Safety
///
/// See [`set_ram_mailbox_token`].
pub unsafe fn set_cross_reset_mailbox_token(mailbox_addr: usize) {
    set_ram_mailbox_token(mailbox_addr);
}

/// Perform a warm system reset into BareBoot after writing the cross-reset mailbox token.
///
/// Orders memory accesses with a compiler fence and executes architecture system reset
/// (e.g. `SYSRESETREQ` on Cortex-M).
///
/// # Safety
///
/// `mailbox_addr` must be an 8-byte aligned valid SRAM address.
pub unsafe fn warm_system_reset(mailbox_addr: usize) -> ! {
    set_ram_mailbox_token(mailbox_addr);
    #[cfg(target_arch = "arm")]
    {
        const SCB_AIRCR: *mut u32 = 0xE000_ED0C as *mut u32;
        core::ptr::write_volatile(SCB_AIRCR, (0x05FA << 16) | (1 << 2));
    }
    loop {
        core::hint::spin_loop();
    }
}

/// MultiBus calibration register offset.
pub const REG_CALIB_CMD: usize = 0xB0;

/// Trigger electrical alignment (ALIGN) and auto-commit to Flash.
pub const CMD_CALIB_ALIGN: u8 = 0x01;

/// Trigger step sweep calibration.
pub const CMD_CALIB_SWEEP: u8 = 0x02;

/// Trigger manual Flash commit.
pub const CMD_CALIB_SAVE: u8 = 0x03;

/// Record current position as mechanical homing offset.
pub const CMD_CALIB_SET_ORIGIN: u8 = 0x04;

/// Standardized smart servo operating modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum OperatingMode {
    /// Closed-loop torque / current control.
    Torque = 0,
    /// Closed-loop velocity control.
    Velocity = 1,
    /// Closed-loop single-turn position control [-pi, +pi].
    Position = 2,
    /// Closed-loop continuous multi-turn extended position control.
    MultiTurnPosition = 3,
    /// Closed-loop position control with active current limiting.
    CurrentBasedPosition = 4,
    /// Open-loop direct phase voltage control.
    OpenLoopVoltage = 5,
    /// Open-loop velocity control without sensor feedback.
    OpenLoopVelocity = 6,
    /// Open-loop angle control without sensor feedback.
    OpenLoopAngle = 7,
}

impl TryFrom<u8> for OperatingMode {
    type Error = ();

    fn try_from(val: u8) -> Result<Self, Self::Error> {
        match val {
            0 => Ok(Self::Torque),
            1 => Ok(Self::Velocity),
            2 => Ok(Self::Position),
            3 => Ok(Self::MultiTurnPosition),
            4 => Ok(Self::CurrentBasedPosition),
            5 => Ok(Self::OpenLoopVoltage),
            6 => Ok(Self::OpenLoopVelocity),
            7 => Ok(Self::OpenLoopAngle),
            _ => Err(()),
        }
    }
}

/// Runtime kinematics topology presets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum TopologyPreset {
    /// 4 independent 1-DOF actuators.
    Independent4x1Dof = 0,
    /// 2 independent 2-DOF differential gimbals.
    Differential2x2Dof = 1,
    /// 1x 1-DOF joint + 1x 2-DOF differential gimbal.
    Hybrid1Dof2Dof = 2,
    /// 2x 1-DOF joints + 1x 2-DOF differential gimbal.
    Hybrid2x1Dof2Dof = 3,
    /// Custom kinematics matrix specified via coupling bitmask.
    Custom = 0xFF,
}

impl TryFrom<u8> for TopologyPreset {
    type Error = ();

    fn try_from(val: u8) -> Result<Self, Self::Error> {
        match val {
            0 => Ok(Self::Independent4x1Dof),
            1 => Ok(Self::Differential2x2Dof),
            2 => Ok(Self::Hybrid1Dof2Dof),
            3 => Ok(Self::Hybrid2x1Dof2Dof),
            0xFF => Ok(Self::Custom),
            _ => Err(()),
        }
    }
}

/// Bitfield flags for the 16-bit `HardwareErrorStatus` register (0x80).
pub mod error_flags {
    /// Motor current exceeded CurrentLimit; outputs disarmed.
    pub const OVERCURRENT: u16 = 1 << 0;
    /// Temperature exceeded TemperatureLimit; thermal shutdown tripped.
    pub const OVERHEAT: u16 = 1 << 1;
    /// DC supply voltage exceeded MaxBusVoltage.
    pub const OVERVOLTAGE: u16 = 1 << 2;
    /// DC supply voltage dropped below MinBusVoltage.
    pub const UNDERVOLTAGE: u16 = 1 << 3;
    /// Target position requested beyond soft Min/MaxPositionLimit.
    pub const POSITION_LIMIT: u16 = 1 << 4;
    /// Velocity exceeded VelocityLimit.
    pub const VELOCITY_LIMIT: u16 = 1 << 5;
    /// Hardware driver bridge fault.
    pub const DRIVER_FAULT: u16 = 1 << 6;
    /// Flash configuration header CRC32 check failed; factory defaults loaded.
    pub const FLASH_CORRUPT: u16 = 1 << 7;
    /// Power inverter MOSFET stage exceeded its thermal limit.
    pub const OVERHEAT_MOSFET: u16 = 1 << 8;
    /// Motor stator windings exceeded their thermal limit.
    pub const OVERHEAT_MOTOR: u16 = 1 << 9;
    /// Microcontroller silicon exceeded its thermal limit.
    pub const OVERHEAT_MCU: u16 = 1 << 10;
    /// Motor stalled (position unchanged while drive effort sustained).
    pub const STALL: u16 = 1 << 11;
    /// Position sensor disconnected, CRC-failing, or magnetic field faulted.
    pub const SENSOR_FAULT: u16 = 1 << 12;
    /// Host communication watchdog expired.
    pub const COMM_TIMEOUT: u16 = 1 << 13;
    /// Stepper following-error desync exceeded threshold.
    pub const DESYNC: u16 = 1 << 14;
}

/// Read-only capability bitmask published at [`REG_HARDWARE_CAPABILITIES`] (`0x1F8`).
///
/// Each bit reports one equipped peripheral so a master can skip queries for
/// channels a node does not implement. Unequipped capability bits are clear.
/// Acronyms (I2C, CAN, UID, NVM, CPU, RTOS, CRC) are preserved verbatim.
pub mod capabilities {
    /// On-board current sensing (shunt / inline / low-side) is fitted.
    pub const CURRENT_SENSE: u32 = 1 << 0;
    /// A second encoder is fitted, enabling gear-deflection measurement.
    pub const DUAL_ENCODER: u32 = 1 << 1;
    /// At least one temperature channel is fitted (MOSFET, MCU or motor).
    pub const TEMPERATURE: u32 = 1 << 2;
    /// A brake chopper / regenerative dump switch is fitted.
    pub const BRAKE_CHOPPER: u32 = 1 << 3;
    /// Magnetic diagnostics (field magnitude / status flags) are available.
    pub const MAGNETIC_DIAGNOSTICS: u32 = 1 << 4;
    /// Electrical bus power / energy telemetry is available.
    pub const POWER_TELEMETRY: u32 = 1 << 5;
    /// A communication watchdog is implemented.
    pub const WATCHDOG: u32 = 1 << 6;
    /// RTOS execution-time profiling (loop time / jitter / CPU load) is available.
    pub const RTOS_PROFILING: u32 = 1 << 7;
}

/// Bitfield flags for the separate 32-bit `HardwareErrorStatusExt` register
/// ([`REG_HARDWARE_ERROR_STATUS_EXT`], `0x1D8`).
///
/// Bits 0..15 are reserved so the extended word can be merged with the legacy
/// 16-bit [`error_flags`] word without shifting any existing bit. Bits 16..20
/// are defined here. Setting an extended flag never modifies `0x140`.
pub mod error_flags_ext {
    /// Motor stalled (position unchanged while torque commanded).
    pub const STALL_DETECTED: u32 = 1 << 16;
    /// Communication watchdog expired; bridge disarmed into Coast mode.
    pub const BUS_WATCHDOG: u32 = 1 << 17;
    /// Position sensor signal lost.
    pub const SENSOR_LOSS: u32 = 1 << 18;
    /// Magnetic field left its valid magnitude range or status flagged a fault.
    pub const MAGNET_FAULT: u32 = 1 << 19;
    /// One motor phase is open-circuit.
    pub const PHASE_OPEN: u32 = 1 << 20;
}

/// Physical zones monitored by the multi-zone thermal shutdown path.
///
/// Acronyms are preserved verbatim per the BareFOC naming rules. The aggregate
/// [`error_flags::OVERHEAT`] bit is set in addition to the per-zone bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalZone {
    /// Power inverter MOSFET stage (legacy `REG_PRESENT_TEMPERATURE` channel).
    MOSFET,
    /// Microcontroller silicon (factory-calibrated internal channel).
    MCU,
    /// Motor stator windings (NTC thermistor embedded in the coils).
    MOTOR,
}

impl ThermalZone {
    /// Telemetry register offset for this zone.
    pub const fn present_register(self) -> usize {
        match self {
            Self::MOSFET => REG_PRESENT_TEMP_MOSFET,
            Self::MCU => REG_PRESENT_TEMP_MCU,
            Self::MOTOR => REG_PRESENT_TEMP_MOTOR,
        }
    }

    /// Thermal limit register offset for this zone.
    pub const fn limit_register(self) -> usize {
        match self {
            Self::MOSFET => REG_TEMP_LIMIT_MOSFET,
            Self::MCU => REG_TEMP_LIMIT_MCU,
            Self::MOTOR => REG_TEMP_LIMIT_MOTOR,
        }
    }

    /// `HardwareErrorStatus` bit assigned to this zone.
    pub const fn error_flag(self) -> u16 {
        match self {
            Self::MOSFET => error_flags::OVERHEAT_MOSFET,
            Self::MCU => error_flags::OVERHEAT_MCU,
            Self::MOTOR => error_flags::OVERHEAT_MOTOR,
        }
    }
}

/// Per-zone temperature snapshot consumed by [`ControlTable::evaluate_errors_zones`].
///
/// `f32::NAN` marks an unequipped zone; NaN comparisons never trip a limit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalReadings {
    /// MOSFET stage temperature in degrees Celsius.
    pub mosfet: f32,
    /// MCU silicon temperature in degrees Celsius.
    pub mcu: f32,
    /// Motor winding temperature in degrees Celsius.
    pub motor: f32,
}

impl ThermalReadings {
    /// Snapshot in which every zone is unequipped (`f32::NAN`).
    pub const fn unequipped() -> Self {
        Self {
            mosfet: f32::NAN,
            mcu: f32::NAN,
            motor: f32::NAN,
        }
    }
}

/// One 4-byte record in the bounded [`REG_FAULT_HISTORY`] FIFO.
///
/// Byte order inside the 16-byte FIFO window at `0x1E8..0x1F8` is fixed:
///
/// | Byte | Field | Type | Meaning |
/// |---|---|---|---|
/// | `+0` | `code` | u8 | Firmware fault code (0 = empty slot) |
/// | `+1` | `zone` | u8 | Fault zone / subsystem identifier |
/// | `+2..+4` | `timestamp_ms` | u16 LE | Monotonic timestamp in milliseconds |
///
/// The FIFO head is the slot with the smallest timestamp among occupied
/// records; when all four slots are occupied the oldest record is overwritten
/// in place, so no byte outside `0x1E8..0x1F8` is ever modified.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaultRecord {
    /// Firmware fault code (`0` denotes an empty slot).
    pub code: u8,
    /// Fault zone / subsystem identifier.
    pub zone: u8,
    /// Monotonic timestamp in milliseconds (little-endian on the wire).
    pub timestamp_ms: u16,
}

impl FaultRecord {
    /// Decode a record from its four FIFO bytes.
    pub const fn from_bytes(bytes: [u8; FAULT_RECORD_SIZE]) -> Self {
        Self {
            code: bytes[0],
            zone: bytes[1],
            timestamp_ms: u16::from_le_bytes([bytes[2], bytes[3]]),
        }
    }

    /// Encode this record into its four FIFO bytes.
    pub const fn to_bytes(self) -> [u8; FAULT_RECORD_SIZE] {
        let ts = self.timestamp_ms.to_le_bytes();
        [self.code, self.zone, ts[0], ts[1]]
    }
}

/// Standardized 512-byte Control Table data structure.
#[derive(Clone, Copy)]
pub struct ControlTable {
    bytes: [u8; CONTROL_TABLE_SIZE],
}

impl Default for ControlTable {
    fn default() -> Self {
        let mut table = Self {
            bytes: [0u8; CONTROL_TABLE_SIZE],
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
    /// Register offset for calibration voltage safe clamp (`0x24`).
    pub const CALIBRATION_VOLTAGE: usize = REG_CALIBRATION_VOLTAGE;
    /// Register offset for calibration validity status flag (`0x25`).
    pub const CALIBRATION_VALID: usize = REG_CALIBRATION_VALID;
    /// Register offset for velocity loop proportional gain Kp (`0x48`).
    pub const KP_VELOCITY: usize = REG_KP_VELOCITY;

    /// Create a zero-initialized Control Table.
    pub const fn empty() -> Self {
        Self {
            bytes: [0u8; CONTROL_TABLE_SIZE],
        }
    }

    /// Create a new Control Table initialized with factory defaults.
    pub fn new() -> Self {
        Self::default()
    }

    /// Reset all EEPROM and RAM parameters to factory defaults.
    pub fn load_factory_defaults(&mut self) {
        self.bytes.fill(0);

        // EEPROM Identification
        self.write_u16(REG_MODEL_NUMBER, 0x0503);
        self.write_u8(REG_FIRMWARE_VERSION, 0x01);
        self.write_u8(REG_PROTOCOL_VERSION, 0x02);
        self.write_u8(REG_NODE_ID, 0x40); // Default address 0x40 (offset 0x06)
        self.write_u8(REG_BOARD_NODE_ID, 0x40); // Default address 0x40 (offset 0x10)
        self.write_u8(REG_CMD_REBOOT_BOOTLOADER, 0x00);
        self.write_u8(REG_CMD_RUN_CALIBRATION, 0x00);
        self.write_u8(REG_JOINT0_ADDR, 0);
        self.write_u8(REG_JOINT1_ADDR, 1);
        self.write_u8(REG_JOINT2_ADDR, 2);
        self.write_u8(REG_JOINT3_ADDR, 3);
        self.write_f32(REG_CALIBRATION_VOLTAGE, 1.5);
        self.write_u8(REG_CALIBRATION_VALID, 0x00);
        self.write_f32(REG_KP_VELOCITY, 0.5);

        // Runtime Sensor & Bus Defaults (persisted in EEPROM 0x54..0x5F)
        self.write_u32(REG_SENSOR_BUS_FREQ_HZ, 1_000_000);
        self.write_u8(REG_SENSOR_RANGE, 1); // Range::High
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
        self.write_u8(REG_TOPOLOGY_PRESET, TopologyPreset::Independent4x1Dof as u8);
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
        self.write_f32(REG_MAX_BUS_VOLTAGE, 7.0); // 7.0 V overvoltage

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
        let slice = &self.bytes[REG_HARDWARE_UID..REG_HARDWARE_UID + 12];
        slice.try_into().unwrap()
    }

    /// Set hardware silicon UID (12 bytes).
    pub fn set_hardware_uid(&mut self, uid: &[u8; 12]) {
        self.bytes[REG_HARDWARE_UID..REG_HARDWARE_UID + 12].copy_from_slice(uid);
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
        let offset = match index {
            0 => REG_JOINT0_NAME,
            1 => REG_JOINT1_NAME,
            2 => REG_JOINT2_NAME,
            3 => REG_JOINT3_NAME,
            _ => return "",
        };
        let slice = &self.bytes[offset..offset + 15];
        let len = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
        core::str::from_utf8(&slice[..len]).unwrap_or("")
    }

    /// Set joint name (up to 15 bytes null-padded UTF-8) for joint `index` (0..3).
    pub fn set_joint_name(&mut self, index: usize, name: &str) {
        let offset = match index {
            0 => REG_JOINT0_NAME,
            1 => REG_JOINT1_NAME,
            2 => REG_JOINT2_NAME,
            3 => REG_JOINT3_NAME,
            _ => return,
        };
        let bytes = name.as_bytes();
        let copy_len = bytes.len().min(15);
        self.bytes[offset..offset + copy_len].copy_from_slice(&bytes[..copy_len]);
        self.bytes[offset + copy_len..offset + 15].fill(0);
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

    /// Set sensor type (u8: 0=Default Onboard, 1=AS5600, 2=MT6701, 3=ABZ) for motor `index` (0..3).
    pub fn set_motor_sensor_type(&mut self, index: usize, val: u8) {
        if let Some(base) = Self::motor_base(index) {
            self.write_u8(base + REG_MOTORx_SENSOR_TYPE, val);
        }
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
        match Self::motor_base(index) {
            Some(base) => self.read_f32(base + REG_MOTORx_CURRENT_OFFSET_B),
            None => 0.0,
        }
    }

    /// Set motor phase B current sense offset (f32, A) for motor `index` (0..3).
    pub fn set_motor_current_offset_b(&mut self, index: usize, val: f32) {
        if let Some(base) = Self::motor_base(index) {
            self.write_f32(base + REG_MOTORx_CURRENT_OFFSET_B, val);
        }
    }

    pub fn node_id(&self) -> u8 {
        let n = self.read_u8(REG_NODE_ID);
        if (0x08..=0x77).contains(&n) {
            n
        } else {
            let b = self.read_u8(REG_BOARD_NODE_ID);
            if (0x08..=0x77).contains(&b) {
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

    pub fn topology_preset(&self) -> TopologyPreset {
        TopologyPreset::try_from(self.read_u8(REG_TOPOLOGY_PRESET))
            .unwrap_or(TopologyPreset::Independent4x1Dof)
    }

    pub fn set_topology_preset(&mut self, preset: TopologyPreset) {
        self.write_u8(REG_TOPOLOGY_PRESET, preset as u8);
    }

    pub fn coupling_mask(&self) -> u8 {
        self.read_u8(REG_COUPLING_MASK)
    }

    pub fn set_coupling_mask(&mut self, mask: u8) {
        self.write_u8(REG_COUPLING_MASK, mask);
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

    /// Read calibration command byte from `REG_CALIB_CMD` (0xB0).
    pub fn calib_cmd(&self) -> u8 {
        self.read_u8(REG_CALIB_CMD)
    }

    /// Write calibration command byte to `REG_CALIB_CMD` (0xB0).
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
    /// Write latest control-loop execution time (µs) to `0x1D0`.
    pub fn set_loop_time_us(&mut self, val: u16) {
        self.write_u16(REG_LOOP_TIME_US, val);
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_control_table_size_and_partitions() {
        let table = ControlTable::new();
        assert_eq!(table.as_bytes().len(), 512);
        assert_eq!(table.eeprom_bytes().len(), 224);
        assert_eq!(table.ram_bytes().len(), 288);
        assert_eq!(CONTROL_TABLE_SIZE, 0x200);
        assert_eq!(EEPROM_AREA_SIZE + RAM_AREA_SIZE, CONTROL_TABLE_SIZE);
    }

    #[test]
    fn test_board_identity_accessors() {
        let mut table = ControlTable::new();
        // Hardware UID
        let uid = [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C];
        table.set_hardware_uid(&uid);
        assert_eq!(table.hardware_uid(), &uid);

        // Board node id
        assert_eq!(table.board_node_id(), 0x40);
        table.set_board_node_id(0x42);
        assert_eq!(table.board_node_id(), 0x42);
        assert_eq!(table.node_id(), 0x42);

        // Board name
        table.set_board_name("wrist_node");
        assert_eq!(table.board_name(), "wrist_node");
        // Test null padding and truncation beyond 15 bytes
        table.set_board_name("a_very_long_board_name_exceeding_15");
        assert_eq!(table.board_name().len(), 15);
        assert_eq!(table.board_name(), &"a_very_long_board_name_exceeding_15"[..15]);
    }

    #[test]
    fn test_joint_identity_accessors_and_bounds() {
        let mut table = ControlTable::new();
        // Defaults
        assert_eq!(table.joint_addr(0), 0);
        assert_eq!(table.joint_addr(1), 1);
        assert_eq!(table.joint_addr(2), 2);
        assert_eq!(table.joint_addr(3), 3);
        assert_eq!(table.joint_name(0), "");

        // Set joint addr and bounds clamping to 0-127
        table.set_joint_addr(0, 5);
        assert_eq!(table.joint_addr(0), 5);
        table.set_joint_addr(1, 200); // Exceeds 127
        assert_eq!(table.joint_addr(1), 127);

        // Joint naming and null padding
        table.set_joint_name(0, "wrist_pitch");
        assert_eq!(table.joint_name(0), "wrist_pitch");
        table.set_joint_name(1, "wrist_yaw");
        assert_eq!(table.joint_name(1), "wrist_yaw");

        // Out of bounds joint index
        assert_eq!(table.joint_addr(4), 0);
        assert_eq!(table.joint_name(4), "");
        table.set_joint_addr(4, 10); // No-op
        table.set_joint_name(4, "invalid"); // No-op
    }

    #[test]
    fn test_control_table_factory_defaults_identity() {
        let mut table = ControlTable::empty();
        table.set_board_name("custom");
        table.set_joint_addr(0, 50);
        table.set_joint_name(0, "test_joint");
        table.load_factory_defaults();
        assert_eq!(table.board_node_id(), 0x40);
        assert_eq!(table.board_name(), "");
        assert_eq!(table.joint_addr(0), 0);
        assert_eq!(table.joint_addr(1), 1);
        assert_eq!(table.joint_addr(2), 2);
        assert_eq!(table.joint_addr(3), 3);
        assert_eq!(table.joint_name(0), "");
    }

    #[test]
    fn test_flash_persistence_eeprom_roundtrip() {
        let mut table = ControlTable::new();
        let uid = [0xAA, 0xBB, 0xCC, 0xDD, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
        table.set_hardware_uid(&uid);
        table.set_board_name("wrist_node");
        table.set_joint_addr(0, 5);
        table.set_joint_name(0, "wrist_pitch");
        table.set_joint_addr(1, 6);
        table.set_joint_name(1, "wrist_yaw");

        let saved_eeprom = *table.eeprom_bytes();

        let mut restored = ControlTable::empty();
        restored.eeprom_bytes_mut().copy_from_slice(&saved_eeprom);

        assert_eq!(restored.hardware_uid(), &uid);
        assert_eq!(restored.board_name(), "wrist_node");
        assert_eq!(restored.joint_addr(0), 5);
        assert_eq!(restored.joint_name(0), "wrist_pitch");
        assert_eq!(restored.joint_addr(1), 6);
        assert_eq!(restored.joint_name(1), "wrist_yaw");
    }

    #[test]
    fn test_default_values_and_mode_switching() {
        let mut table = ControlTable::new();
        assert_eq!(table.node_id(), 0x40);
        assert_eq!(table.operating_mode(), OperatingMode::Position);

        // Switch mode at runtime
        table.set_operating_mode(OperatingMode::MultiTurnPosition);
        assert_eq!(table.operating_mode(), OperatingMode::MultiTurnPosition);
        assert_eq!(table.read_u8(REG_OPERATING_MODE), 3);

        // Topology preset
        assert_eq!(table.topology_preset(), TopologyPreset::Independent4x1Dof);
        table.set_topology_preset(TopologyPreset::Differential2x2Dof);
        assert_eq!(table.topology_preset(), TopologyPreset::Differential2x2Dof);
    }

    #[test]
    fn test_serialization_roundtrip() {
        let mut table = ControlTable::new();
        table.write_f32(REG_GOAL_POSITION, 1.2345);
        table.write_f32(REG_GOAL_VELOCITY, -10.5);
        table.write_u16(REG_HARDWARE_ERROR_STATUS, 0x1234);

        assert_eq!(table.read_f32(REG_GOAL_POSITION), 1.2345);
        assert_eq!(table.read_f32(REG_GOAL_VELOCITY), -10.5);
        assert_eq!(table.hardware_error_status(), 0x1234);
    }

    #[test]
    fn test_limits_clamping() {
        let mut table = ControlTable::new();
        table.write_f32(REG_MIN_POSITION_LIMIT, -1.0);
        table.write_f32(REG_MAX_POSITION_LIMIT, 2.0);
        table.write_f32(REG_VELOCITY_LIMIT, 10.0);

        // Within limits
        table.set_goal_position(0.5);
        table.enforce_limits();
        assert_eq!(table.goal_position(), 0.5);

        // Exceed max pos
        table.set_goal_position(3.0);
        table.enforce_limits();
        assert_eq!(table.goal_position(), 2.0);
        assert_ne!(table.hardware_error_status() & error_flags::POSITION_LIMIT, 0);

        // Exceed min pos
        table.set_goal_position(-2.5);
        table.enforce_limits();
        assert_eq!(table.goal_position(), -1.0);

        // Velocity clamping
        table.set_goal_velocity(25.0);
        table.enforce_limits();
        assert_eq!(table.goal_velocity(), 10.0);
        assert_ne!(table.hardware_error_status() & error_flags::VELOCITY_LIMIT, 0);
    }

    #[test]
    fn test_error_evaluation_trips() {
        let mut table = ControlTable::new();
        table.set_torque_enable(true);
        assert!(table.torque_enable());

        // Nominal operating condition
        table.evaluate_errors(0.5, 5.0, 45.0);
        assert_eq!(table.hardware_error_status(), 0);
        assert!(table.torque_enable());

        // Overcurrent trip
        table.evaluate_errors(2.0, 5.0, 45.0); // Limit is 1.5A
        assert_ne!(table.hardware_error_status() & error_flags::OVERCURRENT, 0);
        assert!(!table.torque_enable()); // Must disarm into Coast mode

        // Overheating trip
        table.set_torque_enable(true);
        table.evaluate_errors(0.5, 5.0, 80.0); // Limit is 75C
        assert_ne!(table.hardware_error_status() & error_flags::OVERHEAT, 0);
        assert!(!table.torque_enable());

        // Undervoltage flag
        table.evaluate_errors(0.5, 2.5, 45.0); // Min bus is 3.0V
        assert_ne!(table.hardware_error_status() & error_flags::UNDERVOLTAGE, 0);
    }

    #[test]
    fn test_motor_bank_factory_defaults() {
        let table = ControlTable::new();
        for i in 0..4 {
            assert!(table.motor_zero_electric_angle(i).is_nan());
            assert_eq!(table.motor_sensor_direction(i), 0);
            assert_eq!(table.motor_pole_pairs(i), 0);
            assert_eq!(table.motor_phase_resistance(i), 0.0);
            assert_eq!(table.motor_phase_inductance(i), 0.0);
            assert_eq!(table.motor_kv_rating(i), 0.0);
            assert_eq!(table.motor_sensor_type(i), 0);
            assert_eq!(table.motor_voltage_align(i), 0.0);
            assert_eq!(table.motor_homing_offset(i), 0.0);
            assert_eq!(table.motor_current_offset_a(i), 0.0);
        }
    }

    #[test]
    fn test_motor_bank_accessors_and_bounds() {
        let mut table = ControlTable::new();

        // Write unique values to Motor 0..3 within 32-byte slot
        for i in 0..4 {
            let pp = (7 + i) as u16;
            let r = 0.5 + (i as f32) * 0.2;
            let l = 0.0001 * ((i + 1) as f32);
            let kv = 1000.0 + (i as f32) * 200.0;
            let zero = 1.0 + (i as f32) * 0.5;
            let dir = if i % 2 == 0 { 1 } else { 255 };
            let st = (i + 1) as u8;
            let va = 3.0 + (i as f32) * 0.5;
            let ho = -0.5 + (i as f32) * 0.1;
            let ca = 0.01 * ((i + 1) as f32);

            table.set_motor_pole_pairs(i, pp);
            table.set_motor_phase_resistance(i, r);
            table.set_motor_phase_inductance(i, l);
            table.set_motor_kv_rating(i, kv);
            table.set_motor_zero_electric_angle(i, zero);
            table.set_motor_sensor_direction(i, dir);
            table.set_motor_sensor_type(i, st);
            table.set_motor_voltage_align(i, va);
            table.set_motor_homing_offset(i, ho);
            table.set_motor_current_offset_a(i, ca);
        }

        // Verify values and check slot isolation
        for i in 0..4 {
            let pp = (7 + i) as u16;
            let r = 0.5 + (i as f32) * 0.2;
            let l = 0.0001 * ((i + 1) as f32);
            let kv = 1000.0 + (i as f32) * 200.0;
            let zero = 1.0 + (i as f32) * 0.5;
            let dir = if i % 2 == 0 { 1 } else { 255 };
            let st = (i + 1) as u8;
            let va = 3.0 + (i as f32) * 0.5;
            let ho = -0.5 + (i as f32) * 0.1;
            let ca = 0.01 * ((i + 1) as f32);

            assert_eq!(table.motor_pole_pairs(i), pp);
            assert!((table.motor_phase_resistance(i) - r).abs() < 1e-6);
            assert!((table.motor_phase_inductance(i) - l).abs() < 1e-7);
            assert!((table.motor_kv_rating(i) - kv).abs() < 1e-4);
            assert!((table.motor_zero_electric_angle(i) - zero).abs() < 1e-6);
            assert_eq!(table.motor_sensor_direction(i), dir);
            assert_eq!(table.motor_sensor_type(i), st);
            assert!((table.motor_voltage_align(i) - va).abs() < 1e-6);
            assert!((table.motor_homing_offset(i) - ho).abs() < 1e-6);
            assert!((table.motor_current_offset_a(i) - ca).abs() < 1e-6);
        }

        // Out of bounds checking (index 4 and 5)
        assert_eq!(table.motor_pole_pairs(4), 0);
        assert_eq!(table.motor_phase_resistance(4), 0.0);
        assert_eq!(table.motor_phase_inductance(4), 0.0);
        assert_eq!(table.motor_kv_rating(4), 0.0);
        assert!(table.motor_zero_electric_angle(4).is_nan());
        assert_eq!(table.motor_sensor_direction(4), 0);
        assert_eq!(table.motor_sensor_type(4), 0);
        assert_eq!(table.motor_voltage_align(4), 0.0);
        assert_eq!(table.motor_homing_offset(4), 0.0);
        assert_eq!(table.motor_current_offset_a(4), 0.0);
        assert_eq!(table.motor_current_offset_b(4), 0.0);

        // Out of bounds set is a safe no-op
        table.set_motor_pole_pairs(4, 99);
        table.set_motor_phase_resistance(4, 99.0);
        table.set_motor_zero_electric_angle(4, 99.0);
        table.set_motor_sensor_direction(4, 99);
        assert_eq!(table.motor_pole_pairs(4), 0);
    }

    #[test]
    fn test_motor_bank_nan_serialization() {
        let mut table = ControlTable::new();

        // Starts as NaN
        assert!(table.motor_zero_electric_angle(0).is_nan());

        // Set concrete value
        table.set_motor_zero_electric_angle(0, 2.5);
        assert_eq!(table.motor_zero_electric_angle(0), 2.5);

        // Reset back to NaN
        table.set_motor_zero_electric_angle(0, f32::NAN);
        assert!(table.motor_zero_electric_angle(0).is_nan());
    }

    #[test]
    fn test_motor_bank_eeprom_persistence_roundtrip() {
        let mut table = ControlTable::new();
        table.set_motor_pole_pairs(0, 14);
        table.set_motor_phase_resistance(0, 0.35);
        table.set_motor_zero_electric_angle(0, 1.57079);
        table.set_motor_sensor_direction(0, 1);
        table.set_motor_sensor_type(0, 2);

        table.set_motor_pole_pairs(3, 7);
        table.set_motor_phase_resistance(3, 1.2);
        table.set_motor_zero_electric_angle(3, -2.1);
        table.set_motor_sensor_direction(3, 255);

        let saved = *table.eeprom_bytes();

        let mut restored = ControlTable::empty();
        restored.eeprom_bytes_mut().copy_from_slice(&saved);

        assert_eq!(restored.motor_pole_pairs(0), 14);
        assert!((restored.motor_phase_resistance(0) - 0.35).abs() < 1e-6);
        assert!((restored.motor_zero_electric_angle(0) - 1.57079).abs() < 1e-5);
        assert_eq!(restored.motor_sensor_direction(0), 1);
        assert_eq!(restored.motor_sensor_type(0), 2);

        assert_eq!(restored.motor_pole_pairs(3), 7);
        assert!((restored.motor_phase_resistance(3) - 1.2).abs() < 1e-6);
        assert!((restored.motor_zero_electric_angle(3) - -2.1).abs() < 1e-5);
        assert_eq!(restored.motor_sensor_direction(3), 255);
    }

    #[test]
    fn test_universal_control_table_extensions_and_bootloader_tokens() {
        // 1. Verify register offset assignments
        assert_eq!(REG_NODE_ID, 0x06);
        assert_eq!(NODE_ID, 0x06);
        assert_eq!(ControlTable::NODE_ID, 0x06);

        assert_eq!(REG_CMD_REBOOT_BOOTLOADER, 0x0B);
        assert_eq!(ControlTable::CMD_REBOOT_BOOTLOADER, 0x0B);

        assert_eq!(REG_CMD_RUN_CALIBRATION, 0x0C);
        assert_eq!(ControlTable::CMD_RUN_CALIBRATION, 0x0C);

        assert_eq!(REG_CALIBRATION_VOLTAGE, 0x24);
        assert_eq!(ControlTable::CALIBRATION_VOLTAGE, 0x24);

        assert_eq!(REG_CALIBRATION_VALID, 0x25);
        assert_eq!(ControlTable::CALIBRATION_VALID, 0x25);

        assert_eq!(REG_KP_VELOCITY, 0x48);
        assert_eq!(ControlTable::KP_VELOCITY, 0x48);

        // 2. Default values
        let mut table = ControlTable::new();
        assert_eq!(table.node_id(), 0x40);
        assert_eq!(table.read_u8(REG_NODE_ID), 0x40);
        assert_eq!(table.calibration_voltage(), 1.5);
        assert!(!table.is_calibration_valid());
        assert!(!table.is_reboot_bootloader_requested());
        assert!(!table.is_calibration_requested());

        // 3. Node ID modification
        table.set_node_id(0x28);
        assert_eq!(table.node_id(), 0x28);
        assert_eq!(table.read_u8(REG_NODE_ID), 0x28);

        // 4. Remote bootloader invocation via Register 0x0B
        table.write_u8(REG_CMD_REBOOT_BOOTLOADER, CMD_BOOTLOADER_REBOOT);
        assert!(table.is_reboot_bootloader_requested());
        assert!(table.check_and_clear_reboot_bootloader());
        assert!(!table.is_reboot_bootloader_requested());
        assert_eq!(table.read_u8(REG_CMD_REBOOT_BOOTLOADER), 0);

        // 5. Cross-reset RAM mailbox token
        assert_eq!(CROSS_RESET_MAILBOX_TOKEN, 0x5984_E3FA_6CA1_589B);
        assert_eq!(BAREBOOT_MAILBOX_TOKEN, 0x5984_E3FA_6CA1_589B);
        let mut mailbox_buf = [0u64; 2];
        let mailbox_ptr = mailbox_buf.as_mut_ptr() as usize;
        unsafe {
            set_ram_mailbox_token(mailbox_ptr);
        }
        assert_eq!(mailbox_buf[0], 0x5984_E3FA_6CA1_589B);

        // 6. Calibration commands and voltage clamps
        table.request_calibration();
        assert!(table.is_calibration_requested());
        assert!(table.check_and_clear_calibration_request());
        assert!(!table.is_calibration_requested());

        table.set_calibration_voltage(2.2);
        assert!((table.calibration_voltage() - 2.2).abs() < 1e-6);
        assert!((table.read_f32(REG_CALIBRATION_VOLTAGE) - 2.2).abs() < 1e-6);

        table.set_calibration_valid(true);
        assert!(table.is_calibration_valid());
        assert_eq!(table.read_u8(REG_CALIBRATION_VALID), 1);

        // 7. Velocity gain direct update at 0x48
        table.set_vel_p_gain(4.25);
        assert!((table.vel_p_gain() - 4.25).abs() < 1e-6);
        assert!((table.read_f32(REG_KP_VELOCITY) - 4.25).abs() < 1e-6);
        assert!((table.read_f32(REG_VEL_P_GAIN) - 4.25).abs() < 1e-6);

        // 8. Offset bounds clamping
        assert_eq!(table.read_u8(CONTROL_TABLE_SIZE + 10), 0);
        table.write_u8(CONTROL_TABLE_SIZE + 10, 0xFF); // Safe out of bounds write
    }

    #[test]
    fn test_thermal_register_offsets_and_aliases() {
        // Legacy aliases preserve the canonical offsets.
        assert_eq!(REG_PRESENT_TEMP_MOSFET, 0x142);
        assert_eq!(REG_PRESENT_TEMP_MOSFET, REG_PRESENT_TEMPERATURE);
        assert_eq!(REG_TEMP_LIMIT_MOSFET, 0x100);
        assert_eq!(REG_TEMP_LIMIT_MOSFET, REG_TEMPERATURE_LIMIT);

        // New zones occupy the previously unallocated RAM tail.
        assert_eq!(REG_PRESENT_TEMP_MCU, 0x16A);
        assert_eq!(REG_PRESENT_TEMP_MOTOR, 0x16E);
        assert_eq!(REG_TEMP_LIMIT_MCU, 0x172);
        assert_eq!(REG_TEMP_LIMIT_MOTOR, 0x176);
        assert_eq!(REG_THERMAL_RESERVED_START, 0x17A);
        assert_eq!(REG_THERMAL_RESERVED_END, 0x17F);
        assert!(REG_TEMP_LIMIT_MOTOR + 4 <= CONTROL_TABLE_SIZE);
        assert_eq!(REG_TEMP_LIMIT_MOTOR + 4, REG_THERMAL_RESERVED_START);

        // Zone metadata maps to the same offsets and error bits.
        assert_eq!(ThermalZone::MOSFET.present_register(), 0x142);
        assert_eq!(ThermalZone::MCU.present_register(), 0x16A);
        assert_eq!(ThermalZone::MOTOR.present_register(), 0x16E);
        assert_eq!(ThermalZone::MOSFET.limit_register(), 0x100);
        assert_eq!(ThermalZone::MCU.limit_register(), 0x172);
        assert_eq!(ThermalZone::MOTOR.limit_register(), 0x176);
        assert_eq!(error_flags::OVERHEAT_MOSFET, 1 << 8);
        assert_eq!(error_flags::OVERHEAT_MOTOR, 1 << 9);
        assert_eq!(error_flags::OVERHEAT_MCU, 1 << 10);
        assert_eq!(ThermalZone::MOSFET.error_flag(), error_flags::OVERHEAT_MOSFET);
        assert_eq!(ThermalZone::MCU.error_flag(), error_flags::OVERHEAT_MCU);
        assert_eq!(ThermalZone::MOTOR.error_flag(), error_flags::OVERHEAT_MOTOR);
    }

    #[test]
    fn test_thermal_nan_defaults_aliases_and_independent_limits() {
        let mut table = ControlTable::new();

        // Unequipped zones report NAN; the legacy u16 channel defaults to 0.
        assert!(table.present_temp_mcu().is_nan());
        assert!(table.present_temp_motor().is_nan());
        assert_eq!(table.present_temp_mosfet(), 0.0);
        assert_eq!(table.present_temp_mosfet(), table.present_temperature());
        assert_eq!(table.temp_limit_mosfet(), table.temperature_limit());

        // Legacy write is visible through the MOSFET alias.
        table.write_u16(REG_PRESENT_TEMPERATURE, 42);
        assert_eq!(table.present_temp_mosfet(), 42.0);
        table.set_present_temp_mosfet(55.9);
        assert_eq!(table.read_u16(REG_PRESENT_TEMPERATURE), 55);

        // New zones are independent f32 registers.
        table.set_present_temp_mcu(61.25);
        table.set_present_temp_motor(48.75);
        assert_eq!(table.present_temp_mcu(), 61.25);
        assert_eq!(table.present_temp_motor(), 48.75);
        assert_eq!(table.present_temp_mosfet(), 55.0);

        // MCU limit writes do not disturb the legacy or motor limit.
        table.set_temp_limit_mcu(85.0);
        assert_eq!(table.temp_limit_mcu(), 85.0);
        assert_eq!(table.temp_limit_mosfet(), 75.0);
        assert_eq!(table.temp_limit_motor(), 75.0);
        table.set_temp_limit_motor(90.0);
        assert_eq!(table.read_f32(REG_TEMPERATURE_LIMIT), 75.0);
        assert_eq!(table.temp_limit_motor(), 90.0);
    }

    #[test]
    fn test_each_thermal_zone_trips_independently() {
        for (zone, hot, flag) in [
            (ThermalZone::MOSFET, 80.0, error_flags::OVERHEAT_MOSFET),
            (ThermalZone::MCU, 80.0, error_flags::OVERHEAT_MCU),
            (ThermalZone::MOTOR, 80.0, error_flags::OVERHEAT_MOTOR),
        ] {
            let mut table = ControlTable::new();
            table.set_torque_enable(true);
            let readings = match zone {
                ThermalZone::MOSFET => ThermalReadings {
                    mosfet: hot,
                    ..ThermalReadings::unequipped()
                },
                ThermalZone::MCU => ThermalReadings {
                    mcu: hot,
                    ..ThermalReadings::unequipped()
                },
                ThermalZone::MOTOR => ThermalReadings {
                    motor: hot,
                    ..ThermalReadings::unequipped()
                },
            };

            table.evaluate_errors_zones(0.5, 5.0, readings);

            assert_ne!(table.hardware_error_status() & flag, 0);
            assert_ne!(table.hardware_error_status() & error_flags::OVERHEAT, 0);
            assert!(!table.torque_enable());

            // Other zones stay clear.
            for other in [ThermalZone::MOSFET, ThermalZone::MCU, ThermalZone::MOTOR] {
                if other != zone {
                    assert_eq!(table.hardware_error_status() & other.error_flag(), 0);
                }
            }
        }
    }

    #[test]
    fn test_multiple_zones_and_nan_samples() {
        let mut table = ControlTable::new();
        table.set_torque_enable(true);
        table.evaluate_errors_zones(
            0.5,
            5.0,
            ThermalReadings {
                mosfet: 80.0,
                mcu: 95.0,
                motor: f32::NAN,
            },
        );
        let status = table.hardware_error_status();
        assert_ne!(status & error_flags::OVERHEAT_MOSFET, 0);
        assert_ne!(status & error_flags::OVERHEAT_MCU, 0);
        assert_eq!(status & error_flags::OVERHEAT_MOTOR, 0);
        assert_ne!(status & error_flags::OVERHEAT, 0);
        assert!(!table.torque_enable());

        // All zones unequipped (NAN) must not trip any flag.
        let mut cold = ControlTable::new();
        cold.set_torque_enable(true);
        cold.evaluate_errors_zones(0.5, 5.0, ThermalReadings::unequipped());
        assert_eq!(cold.hardware_error_status(), 0);
        assert!(cold.torque_enable());
    }

    #[test]
    fn test_legacy_evaluate_errors_wrapper_treats_temp_as_mosfet() {
        let mut table = ControlTable::new();
        table.set_torque_enable(true);
        table.evaluate_errors(0.5, 5.0, 80.0);

        let status = table.hardware_error_status();
        assert_ne!(status & error_flags::OVERHEAT, 0);
        assert_ne!(status & error_flags::OVERHEAT_MOSFET, 0);
        assert_eq!(status & error_flags::OVERHEAT_MCU, 0);
        assert_eq!(status & error_flags::OVERHEAT_MOTOR, 0);
        assert!(!table.torque_enable());

        // The legacy overcurrent and bus-voltage checks remain intact.
        let mut table = ControlTable::new();
        table.evaluate_errors(2.0, 2.5, 45.0);
        let status = table.hardware_error_status();
        assert_ne!(status & error_flags::OVERCURRENT, 0);
        assert_ne!(status & error_flags::UNDERVOLTAGE, 0);
        assert_eq!(status & error_flags::OVERHEAT, 0);
    }

    // -----------------------------------------------------------------------
    // extended-telemetry-controls tests (tasks 1.1, 1.2, 2.1, 2.2, 3.1..3.4)
    // -----------------------------------------------------------------------

    #[test]
    fn test_extended_register_offsets_widths_and_alignment() {
        // Canonical allocation from design.md Decision 2.
        let expected: &[(usize, usize)] = &[
            (REG_HARDWARE_CAPABILITIES, 0x1F8),
            (REG_PRESENT_BUS_CURRENT, 0x180),
            (REG_PRESENT_BUS_POWER, 0x184),
            (REG_ACCUMULATED_ENERGY, 0x188),
            (REG_FOC_IQ_MEASURED, 0x18C),
            (REG_FOC_ID_MEASURED, 0x190),
            (REG_MODULATION_INDEX, 0x194),
            (REG_BRAKE_CHOPPER_DUTY, 0x198),
            (REG_PRESENT_TORQUE, 0x19C),
            (REG_PRESENT_ACCELERATION, 0x1A0),
            (REG_TRACKING_ERROR, 0x1A4),
            (REG_GEAR_DEFLECTION, 0x1A8),
            (REG_GOAL_TORQUE_FF, 0x1AC),
            (REG_IMPEDANCE_KP, 0x1B0),
            (REG_IMPEDANCE_KD, 0x1B4),
            (REG_MAG_FIELD_MAGNITUDE, 0x1B8),
            (REG_MAG_STATUS_FLAGS, 0x1BC),
            (REG_SENSOR_CRC_ERRORS, 0x1BE),
            (REG_WATCHDOG_TIMEOUT_MS, 0x1C0),
            (REG_WATCHDOG_TIME_LEFT_MS, 0x1C2),
            (REG_TRAJECTORY_STATUS, 0x1C4),
            (REG_IN_POSITION_BAND, 0x1C8),
            (REG_POSITION_DEADBAND, 0x1CC),
            (REG_LOOP_TIME_US, 0x1D0),
            (REG_MAX_LOOP_JITTER_US, 0x1D2),
            (REG_CPU_LOAD_PCT, 0x1D4),
            (REG_HARDWARE_ERROR_STATUS_EXT, 0x1D8),
            (REG_TOTAL_OPERATING_HOURS, 0x1DC),
            (REG_TOTAL_REVOLUTIONS, 0x1E0),
            (REG_FAULT_HISTORY, 0x1E8),
            (REG_FAULT_HISTORY_END, 0x1F8),
        ];
        for &(actual, want) in expected {
            assert_eq!(actual, want);
        }

        // Every new register fits inside the expanded table.
        assert!(REG_FAULT_HISTORY_END <= CONTROL_TABLE_SIZE);
        assert_eq!(REG_FAULT_HISTORY_END - REG_FAULT_HISTORY, 16);
        assert_eq!(FAULT_HISTORY_SLOTS * FAULT_RECORD_SIZE, 16);

        // 32/64-bit channels are naturally aligned.
        for off in [
            REG_HARDWARE_CAPABILITIES,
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
            REG_HARDWARE_ERROR_STATUS_EXT,
            REG_TOTAL_OPERATING_HOURS,
        ] {
            assert_eq!(off % 4, 0, "register 0x{off:03X} must be 32-bit aligned");
        }
        assert_eq!(REG_TOTAL_REVOLUTIONS % 8, 0, "f64 channel must be 64-bit aligned");
        for off in [
            REG_SENSOR_CRC_ERRORS,
            REG_WATCHDOG_TIMEOUT_MS,
            REG_WATCHDOG_TIME_LEFT_MS,
            REG_LOOP_TIME_US,
            REG_MAX_LOOP_JITTER_US,
        ] {
            assert_eq!(off % 2, 0, "u16 channel 0x{off:03X} must be 16-bit aligned");
        }

        // Reserved gaps stay reserved.
        assert_eq!(REG_THERMAL_RESERVED_START, 0x17A);
        assert_eq!(REG_THERMAL_RESERVED_END, 0x17F);
    }

    #[test]
    fn test_legacy_offsets_stable_after_expansion() {
        // Every legacy offset, including change 1's thermal registers, is intact.
        assert_eq!(REG_MODEL_NUMBER, 0x00);
        assert_eq!(REG_HARDWARE_UID, 0x04);
        assert_eq!(REG_BOARD_NODE_ID, 0x10);
        assert_eq!(REG_BOARD_NAME, 0x11);
        assert_eq!(REG_LED, 0x120);
        assert_eq!(REG_STATUS_RETURN_LEVEL, 0x121);
        assert_eq!(REG_REBOOT_CMD, 0x122);
        assert_eq!(REG_SAVE_CONFIG_CMD, 0x123);
        assert_eq!(REG_PROFILE_VELOCITY, 0x124);
        assert_eq!(REG_PROFILE_ACCELERATION, 0x128);
        assert_eq!(REG_TORQUE_ENABLE, 0x12C);
        assert_eq!(REG_OPERATING_MODE, 0x12D);
        assert_eq!(REG_GOAL_POSITION, 0x130);
        assert_eq!(REG_GOAL_VELOCITY, 0x134);
        assert_eq!(REG_GOAL_CURRENT, 0x138);
        assert_eq!(REG_GOAL_VOLTAGE, 0x13C);
        assert_eq!(REG_HARDWARE_ERROR_STATUS, 0x140);
        assert_eq!(REG_PRESENT_TEMPERATURE, 0x142);
        assert_eq!(REG_PRESENT_POSITION, 0x144);
        assert_eq!(REG_PRESENT_BUS_VOLTAGE, 0x154);
        assert_eq!(REG_MULTI_TURN_REVOLUTIONS, 0x162);
        assert_eq!(REG_MULTI_TURN_ANGLE, 0x166);
        assert_eq!(REG_PRESENT_TEMP_MCU, 0x16A);
        assert_eq!(REG_PRESENT_TEMP_MOTOR, 0x16E);
        assert_eq!(REG_TEMP_LIMIT_MCU, 0x172);
        assert_eq!(REG_TEMP_LIMIT_MOTOR, 0x176);

        // Writing a new telemetry register must not disturb a legacy neighbour.
        let mut table = ControlTable::new();
        table.write_f32(REG_PRESENT_BUS_VOLTAGE, 12.0);
        table.write_f32(REG_PRESENT_TEMP_MCU, 44.0);
        table.set_present_bus_current(1.25);
        assert_eq!(table.read_f32(REG_PRESENT_BUS_VOLTAGE), 12.0);
        assert_eq!(table.present_temp_mcu(), 44.0);
    }

    #[test]
    fn test_unequipped_channels_default_nan_or_zero() {
        let table = ControlTable::new();
        for value in [
            table.present_bus_current(),
            table.present_bus_power(),
            table.accumulated_energy(),
            table.foc_iq_measured(),
            table.foc_id_measured(),
            table.modulation_index(),
            table.present_torque(),
            table.present_acceleration(),
            table.tracking_error(),
            table.gear_deflection(),
            table.goal_torque_ff(),
            table.impedance_kp(),
            table.impedance_kd(),
            table.mag_field_magnitude(),
            table.in_position_band(),
            table.position_deadband(),
            table.total_operating_hours(),
        ] {
            assert!(value.is_nan(), "float channel must default to NAN");
        }
        assert!(table.total_revolutions().is_nan());
        assert_eq!(table.brake_chopper_duty(), 0);
        assert_eq!(table.mag_status_flags(), 0);
        assert_eq!(table.sensor_crc_errors(), 0);
        assert_eq!(table.watchdog_timeout_ms(), 0);
        assert_eq!(table.watchdog_time_left_ms(), 0);
        assert_eq!(table.trajectory_status(), 0);
        assert_eq!(table.loop_time_us(), 0);
        assert_eq!(table.max_loop_jitter_us(), 0);
        assert_eq!(table.cpu_load_pct(), 0);
        assert_eq!(table.hardware_error_status_ext(), 0);
        assert_eq!(table.hardware_capabilities(), 0);
        for i in 0..FAULT_HISTORY_SLOTS {
            assert_eq!(table.fault_record(i), Some(FaultRecord { code: 0, zone: 0, timestamp_ms: 0 }));
        }
    }

    #[test]
    fn test_capability_bitmask_bits_and_firmware_publish() {
        let bits = [
            capabilities::CURRENT_SENSE,
            capabilities::DUAL_ENCODER,
            capabilities::TEMPERATURE,
            capabilities::BRAKE_CHOPPER,
            capabilities::MAGNETIC_DIAGNOSTICS,
            capabilities::POWER_TELEMETRY,
            capabilities::WATCHDOG,
            capabilities::RTOS_PROFILING,
        ];
        assert_eq!(capabilities::CURRENT_SENSE, 1 << 0);
        assert_eq!(capabilities::DUAL_ENCODER, 1 << 1);
        assert_eq!(capabilities::TEMPERATURE, 1 << 2);
        assert_eq!(capabilities::BRAKE_CHOPPER, 1 << 3);
        assert_eq!(capabilities::MAGNETIC_DIAGNOSTICS, 1 << 4);

        let mut table = ControlTable::new();
        let mut mask = 0u32;
        for bit in bits {
            mask |= bit;
            table.set_hardware_capabilities(mask);
            assert!(table.has_capability(bit));
        }
        assert_eq!(table.hardware_capabilities(), mask);
        assert_eq!(table.read_u32(REG_HARDWARE_CAPABILITIES), mask);
        // Unequipped bit stays clear.
        assert!(!table.has_capability(1 << 31));

        // RO access is a profile concern (bus writes rejected); the accessor
        // still permits firmware publication via set_hardware_capabilities.
        table.set_hardware_capabilities(0);
        assert_eq!(table.hardware_capabilities(), 0);
    }

    #[test]
    fn test_capability_mask_does_not_overlap_board_name() {
        const BOARD_NAME_END: usize = REG_BOARD_NAME + 15; // 0x11..0x1F
        assert_eq!(BOARD_NAME_END, 0x20);
        assert!(
            REG_HARDWARE_CAPABILITIES >= BOARD_NAME_END,
            "capability mask at 0x{:03X} overlaps BoardName 0x{:02X}..0x{:02X}",
            REG_HARDWARE_CAPABILITIES,
            REG_BOARD_NAME,
            BOARD_NAME_END - 1
        );
        assert_eq!(REG_HARDWARE_CAPABILITIES, 0x1F8);
        assert_eq!(REG_HARDWARE_CAPABILITIES % 4, 0);
        assert_eq!(REG_HARDWARE_CAPABILITIES + 4, CONTROL_TABLE_SIZE - 4);
        assert!(
            REG_HARDWARE_CAPABILITIES >= REG_FAULT_HISTORY_END,
            "capability mask must not overlap the fault-history FIFO"
        );

        let mut table = ControlTable::new();
        let mask = capabilities::DUAL_ENCODER
            | capabilities::TEMPERATURE
            | capabilities::POWER_TELEMETRY;
        table.set_hardware_capabilities(mask);
        let before = table.hardware_capabilities();

        // A full-length (15-byte) board name must leave the mask intact.
        table.set_board_name("a_very_long_board_name_exceeding_15");
        assert_eq!(table.board_name().len(), 15);
        assert_eq!(table.hardware_capabilities(), before);
        assert_eq!(table.read_u32(REG_HARDWARE_CAPABILITIES), mask);
    }

    #[test]
    fn test_extended_error_flags_do_not_disturb_legacy_word() {
        assert_eq!(error_flags_ext::STALL_DETECTED, 1 << 16);
        assert_eq!(error_flags_ext::BUS_WATCHDOG, 1 << 17);
        assert_eq!(error_flags_ext::SENSOR_LOSS, 1 << 18);
        assert_eq!(error_flags_ext::MAGNET_FAULT, 1 << 19);
        assert_eq!(error_flags_ext::PHASE_OPEN, 1 << 20);

        let mut table = ControlTable::new();
        table.set_hardware_error_status(0x07FF); // all legacy bits 0..10
        table.set_error_flag_ext(error_flags_ext::STALL_DETECTED);
        assert_eq!(table.read_u16(REG_HARDWARE_ERROR_STATUS), 0x07FF);
        assert_eq!(table.hardware_error_status_ext(), 1 << 16);

        for flag in [
            error_flags_ext::BUS_WATCHDOG,
            error_flags_ext::SENSOR_LOSS,
            error_flags_ext::MAGNET_FAULT,
            error_flags_ext::PHASE_OPEN,
        ] {
            table.set_error_flag_ext(flag);
            assert_eq!(table.hardware_error_status_ext() & flag, flag);
        }
        assert_eq!(table.hardware_error_status(), 0x07FF);
        assert_eq!(table.read_u16(REG_HARDWARE_ERROR_STATUS), 0x07FF);

        table.clear_error_flag_ext(error_flags_ext::STALL_DETECTED);
        assert_eq!(table.hardware_error_status_ext() & error_flags_ext::STALL_DETECTED, 0);
        assert_eq!(table.hardware_error_status(), 0x07FF);
    }

    #[test]
    fn test_power_energy_accessors_and_accumulation() {
        let mut table = ControlTable::new();
        table.set_present_bus_current(1.5);
        table.set_present_bus_power(7.5);
        table.set_foc_iq_measured(1.2);
        table.set_foc_id_measured(-0.3);
        table.set_modulation_index(0.8);
        table.set_brake_chopper_duty(180);
        assert_eq!(table.present_bus_current(), 1.5);
        assert_eq!(table.present_bus_power(), 7.5);
        assert_eq!(table.foc_iq_measured(), 1.2);
        assert_eq!(table.foc_id_measured(), -0.3);
        assert_eq!(table.modulation_index(), 0.8);
        assert_eq!(table.brake_chopper_duty(), 180);
        assert_eq!(table.read_f32(REG_PRESENT_BUS_CURRENT), 1.5);
        assert_eq!(table.read_u8(REG_BRAKE_CHOPPER_DUTY), 180);

        // 100 W for 36 s == 1 W·h. First sample starts from the NAN sentinel.
        table.accumulate_energy(100.0, 36.0);
        assert!((table.accumulated_energy() - 1.0).abs() < 1e-6);
        table.accumulate_energy(0.0, 10.0);
        assert!((table.accumulated_energy() - 1.0).abs() < 1e-6);

        // Regeneration cannot drive the odometer negative.
        let mut regen = ControlTable::new();
        regen.accumulate_energy(-50.0, 36.0);
        assert_eq!(regen.accumulated_energy(), 0.0);
    }

    #[test]
    fn test_dynamics_impedance_accessors() {
        let mut table = ControlTable::new();
        table.set_present_torque(0.25);
        table.set_present_acceleration(12.5);
        table.set_tracking_error(-0.01);
        table.set_gear_deflection(0.003);
        table.set_goal_torque_ff(0.4);
        table.set_impedance_kp(3.0);
        table.set_impedance_kd(0.15);
        assert_eq!(table.present_torque(), 0.25);
        assert_eq!(table.present_acceleration(), 12.5);
        assert_eq!(table.tracking_error(), -0.01);
        assert_eq!(table.gear_deflection(), 0.003);
        assert_eq!(table.goal_torque_ff(), 0.4);
        assert_eq!(table.impedance_kp(), 3.0);
        assert_eq!(table.impedance_kd(), 0.15);
        assert_eq!(table.read_f32(REG_GEAR_DEFLECTION), 0.003);
        assert_eq!(table.read_f32(REG_GOAL_TORQUE_FF), 0.4);
    }

    #[test]
    fn test_sensor_diagnostics_and_magnet_fault() {
        let mut table = ControlTable::new();
        table.set_mag_field_magnitude(42.5);
        table.set_mag_status_flags(0x01);
        table.record_crc_error();
        table.record_crc_error();
        assert_eq!(table.mag_field_magnitude(), 42.5);
        assert_eq!(table.mag_status_flags(), 0x01);
        assert_eq!(table.sensor_crc_errors(), 2);

        table.set_magnet_fault(0x80);
        assert_eq!(table.mag_status_flags(), 0x81);
        assert_eq!(table.hardware_error_status_ext() & error_flags_ext::MAGNET_FAULT,
                   error_flags_ext::MAGNET_FAULT);

        // Counter saturates at u16::MAX.
        table.set_sensor_crc_errors(u16::MAX);
        table.record_crc_error();
        assert_eq!(table.sensor_crc_errors(), u16::MAX);
    }

    #[test]
    fn test_watchdog_expiry_disarms_torque() {
        let mut table = ControlTable::new();
        table.set_torque_enable(true);
        table.set_watchdog_timeout_ms(100);
        table.feed_watchdog();
        assert_eq!(table.watchdog_time_left_ms(), 100);
        assert!(!table.tick_watchdog(40));
        assert_eq!(table.watchdog_time_left_ms(), 60);
        assert!(table.torque_enable());

        assert!(table.tick_watchdog(60));
        assert_eq!(table.watchdog_time_left_ms(), 0);
        assert!(!table.torque_enable());
        assert_eq!(table.hardware_error_status_ext() & error_flags_ext::BUS_WATCHDOG,
                   error_flags_ext::BUS_WATCHDOG);

        // Legacy 16-bit status is untouched by the watchdog.
        assert_eq!(table.hardware_error_status(), 0);

        // Disabled watchdog (timeout 0) never expires.
        let mut disabled = ControlTable::new();
        disabled.set_torque_enable(true);
        assert!(!disabled.tick_watchdog(5000));
        assert!(disabled.torque_enable());
    }

    #[test]
    fn test_trajectory_band_and_profiling() {
        let mut table = ControlTable::new();
        table.set_trajectory_status(3);
        table.set_position_deadband(0.05);
        table.update_tracking(1.0, 0.97, -1.0);
        assert_eq!(table.trajectory_status(), 3);
        assert!((table.tracking_error() - 0.03).abs() < 1e-6);
        assert_eq!(table.in_position_band(), 1.0);
        table.update_tracking(1.0, 0.5, -1.0);
        assert_eq!(table.in_position_band(), 0.0);

        table.set_loop_time_us(45);
        table.set_max_loop_jitter_us(7);
        table.set_cpu_load_pct(250);
        assert_eq!(table.loop_time_us(), 45);
        assert_eq!(table.max_loop_jitter_us(), 7);
        assert_eq!(table.cpu_load_pct(), 100);
        assert_eq!(table.read_u16(REG_LOOP_TIME_US), 45);
        assert_eq!(table.read_u16(REG_MAX_LOOP_JITTER_US), 7);
    }

    #[test]
    fn test_fault_history_wraparound_and_bounds() {
        let mut table = ControlTable::new();
        for i in 0..FAULT_HISTORY_SLOTS {
            table.push_fault_record(FaultRecord {
                code: (i + 1) as u8,
                zone: 0x10,
                timestamp_ms: (100 * (i + 1)) as u16,
            });
        }
        assert_eq!(table.fault_history_head(), 0);
        for i in 0..FAULT_HISTORY_SLOTS {
            let rec = table.fault_record(i).unwrap();
            assert_eq!(rec.code, (i + 1) as u8);
            assert_eq!(rec.timestamp_ms, (100 * (i + 1)) as u16);
        }

        let before = *table.as_bytes();
        table.push_fault_record(FaultRecord { code: 99, zone: 0x20, timestamp_ms: 500 });
        assert_eq!(table.fault_record(0).unwrap().code, 99);
        assert_eq!(table.fault_record(1).unwrap().code, 2);
        assert_eq!(table.fault_record(3).unwrap().code, 4);

        // No byte outside the 16-byte FIFO window moved.
        for i in 0..CONTROL_TABLE_SIZE {
            if !(REG_FAULT_HISTORY..REG_FAULT_HISTORY_END).contains(&i) {
                assert_eq!(table.as_bytes()[i], before[i], "byte 0x{i:03X} outside FIFO moved");
            }
        }
        // FIFO bytes beyond the four records (0x1F8..0x1FF) also unchanged.
        for i in REG_FAULT_HISTORY_END..CONTROL_TABLE_SIZE {
            assert_eq!(table.as_bytes()[i], before[i]);
        }

        assert_eq!(table.fault_record(FAULT_HISTORY_SLOTS), None);
        assert_eq!(FaultRecord::from_bytes([7, 8, 0x34, 0x12]).timestamp_ms, 0x1234);
        assert_eq!(FaultRecord { code: 7, zone: 8, timestamp_ms: 0x1234 }.to_bytes(), [7, 8, 0x34, 0x12]);
    }

    #[test]
    fn test_total_hours_and_revolutions_f64_odometer() {
        let mut table = ControlTable::new();
        table.accumulate_operating_hours(3600.0);
        assert!((table.total_operating_hours() - 1.0).abs() < 1e-6);
        table.accumulate_revolutions(1234.5);
        assert!((table.total_revolutions() - 1234.5).abs() < 1e-9);
        table.accumulate_revolutions(-234.5);
        assert!((table.total_revolutions() - 1000.0).abs() < 1e-9);
        assert_eq!(table.read_f64(REG_TOTAL_REVOLUTIONS), 1000.0);

        // Out-of-range f64 access is a safe zero/no-op.
        table.write_f64(CONTROL_TABLE_SIZE, 1.0);
        assert_eq!(table.read_f64(CONTROL_TABLE_SIZE), 0.0);
    }

    #[test]
    fn test_sensor_bus_and_config_eeprom_persistence() {
        let mut table = ControlTable::new();
        assert_eq!(table.sensor_bus_freq_hz(), 1_000_000);
        assert_eq!(table.sensor_range(), 1);
        assert_eq!(table.sensor_averaging(), 0);
        assert!(!table.sensor_crc_enable());

        table.set_sensor_bus_freq_hz(400_000);
        table.set_sensor_range(0);
        table.set_sensor_averaging(3);
        table.set_sensor_crc_enable(true);

        let saved_eeprom = *table.eeprom_bytes();
        let mut restored = ControlTable::new();
        restored.eeprom_bytes_mut().copy_from_slice(&saved_eeprom);

        assert_eq!(restored.sensor_bus_freq_hz(), 400_000);
        assert_eq!(restored.sensor_range(), 0);
        assert_eq!(restored.sensor_averaging(), 3);
        assert!(restored.sensor_crc_enable());
    }
}
