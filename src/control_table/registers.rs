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

