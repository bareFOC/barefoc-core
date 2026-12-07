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
//! | 0xE0 | CmdApplyConfig | u8 | RW | Transactional apply trigger (0x01 = validate + commit staged profile, bump ConfigGeneration) |
//! | 0xE1 | SecondaryId | u8 | RW | Secondary / group ID |
//! | 0xE1 | SecondaryId | u8 | RW | Secondary / group ID |
//! | 0xE2 | *(reserved)* | u8 | – | Reserved (legacy TopologyPreset register removed) |
//! | 0xE3 | CouplingMask | u8 | RW | Kinematics coupling bitmask: 0x01 (0,1), 0x02 (2,3), 0x04 (1,2), 0x08 (0,2), 0x10 (0,3), 0x20 (1,3) |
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
//! | 0x12E | Motor0Type | u8 | RW | Runtime motor type slot 0 (0=None, 1=BLDC, 2=DC, 3=Stepper; formerly command-block padding) |
//! | 0x12F | Motor1Type | u8 | RW | Runtime motor type slot 1 (formerly command-block padding) |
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
//! | 0x1D5 | Motor2Type | u8 | RW | Runtime motor type slot 2 (formerly reserved tail) |
//! | 0x1D6 | Motor3Type | u8 | RW | Runtime motor type slot 3 (formerly reserved tail; 0x1D7 stays reserved) |
//! | 0x1D8 | HardwareErrorStatusExt | u32 | RO | Extended 32-bit fault flags (bits 16..20) |
//! | 0x1DC | TotalOperatingHours | f32 | RO | Lifetime operating hours |
//! | 0x1E0 | TotalRevolutions | f64 | RO | Lifetime shaft revolutions |
//! | 0x1E8..0x1F8 | FaultHistory | 16B | RO | Four 4-byte fault records (ring buffer) |
//! | 0x1F8 | HardwareCapabilities | u32 | RO | Equipped-peripheral bitmask (see [`capabilities`]) |
//! | 0x1FC | ConfigGeneration | u32 | RO | Applied-config generation counter (increments on each successful transactional apply) |
//!
//! Per-joint outer-controller selection and ADRC tuning live in the
//! extended MultiBus space beyond the 512-byte table (the table has no
//! contiguous free span left), immediately after
//! `Driver{i}HalfBridgeCount` at `0x260..0x263`:
//!
//! | Address | Name | Type | Access | Description |
//! |---|---|---|---|---|
//! | 0x264..0x267 | OuterController{i}Mode | u8 x4 | RW | Per-joint outer loop selector (0=PID, 1=ADRC), joint 0..3 |
//! | 0x268 + 16i | AdrcOmegaC{i} | f32 | RW | ADRC controller bandwidth ωc (rad/s) |
//! | 0x26C + 16i | AdrcOmegaO{i} | f32 | RW | ADRC observer bandwidth ωo (rad/s) |
//! | 0x270 + 16i | AdrcB0{i} | f32 | RW | ADRC nominal control gain b0 |
//! | 0x274 + 16i | AdrcLimit{i} | f32 | RW | ADRC symmetric output limit (0=unlimited) |
//!
//! These are mirrored in dedicated `ControlTable` fields (like the driver
//! masks) and validated by the transactional apply; every joint defaults
//! to PID with the `DEFAULT_ADRC_*` tuning staged.
//!
//! `REG_PRESENT_TEMP_MOSFET` aliases `REG_PRESENT_TEMPERATURE` (`0x142`) and
//! `REG_TEMP_LIMIT_MOSFET` aliases `REG_TEMPERATURE_LIMIT` (`0x100`); no
//! existing register offset is moved. `REG_HARDWARE_CAPABILITIES` sits in the
//! RAM tail rather than the `REG_BOARD_NAME` field (`0x11..0x1F`), so a
//! full-length board-name write cannot corrupt it. `0x17A..0x17F` remains
//! reserved for future use, and `0x1D5..0x1D6` host `Motor2Type`/`Motor3Type`
//! (`0x1D7` stays reserved). The transactional-apply
//! registers (`REG_CMD_APPLY_CONFIG` at the formerly reserved `0xE0`,
//! `REG_CONFIG_GENERATION` at `0x1FC..0x1FF`) likewise only occupy
//! previously reserved space.

/// Total byte capacity of the standardized Control Table.

pub mod registers;
pub mod table;
#[cfg(test)]
mod tests;

pub use registers::*;
pub use table::*;
