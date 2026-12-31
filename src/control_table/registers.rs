//! Canonical control-table register offsets and enums, re-exported from `barefoc-registers`.

pub use barefoc_registers::offsets::*;
pub use barefoc_registers::{
    adrc_params_valid, burst_block_motor, capabilities, decode_driver_capable_motor_mask,
    decode_scan_freq_hz, decode_slot_supported_mask, encode_driver_capable_motor_mask,
    encode_scan_freq_hz, encode_slot_supported_mask, error_flags, error_flags_ext,
    reg_adrc_b0, reg_adrc_joint_base, reg_adrc_limit, reg_adrc_omega_c, reg_adrc_omega_o,
    reg_driver_capable_motor_mask, reg_driver_half_bridge_count, reg_motor_current_offset_b,
    reg_motor_type,
    reg_outer_controller_mode, reg_scan_sensor, reg_sensor_bus_addr, reg_sensor_supported_mask,
    reg_sensor_type, BurstBlock, FaultRecord, MotorType, OperatingMode, OuterControllerMode,
    SensorTransport, SensorType, ThermalReadings, ThermalZone, BURST_BLOCK_COMMAND,
    BURST_BLOCK_CONFIG_GENERATION, BURST_BLOCK_LIMITS_GAINS, BURST_BLOCK_MOTOR_BANK,
    BURST_BLOCK_SENSOR_BUS, BURST_BLOCK_SYSTEM, BURST_BLOCK_TELEMETRY, BAREBOOT_MAILBOX_TOKEN,
    CMD_APPLY_CONFIG, CMD_APPLY_CONFIG_REG, CMD_BOOTLOADER_REBOOT, CMD_CALIB_ALIGN,
    CMD_CALIB_SAVE, CMD_CALIB_SET_ORIGIN, CMD_CALIB_SWEEP, CMD_FACTORY_RESET,
    CMD_REBOOT_BOOTLOADER, CMD_RUN_CALIBRATION, CMD_SAVE_CONFIG, CMD_SCAN_SENSORS,
    CONFIG_GENERATION_LEN, CONTROL_TABLE_EXTENDED_SIZE, CONTROL_TABLE_SIZE,
    CROSS_RESET_MAILBOX_TOKEN, DEFAULT_ADRC_B0, DEFAULT_ADRC_LIMIT, DEFAULT_ADRC_OMEGA_C,
    DEFAULT_ADRC_OMEGA_O, DEFAULT_PWM_FREQUENCY_HZ, EEPROM_AREA_SIZE, FAULT_HISTORY_SLOTS,
    FAULT_RECORD_SIZE, MAX_JOINTS, MAX_PWM_FREQUENCY_HZ, MIN_PWM_FREQUENCY_HZ, MOTOR_BANK_START,
    MOTOR_MASK_LOCKED_BIT, MOTOR_SLOT_SIZE, MOTOR_TYPE_BLDC, MOTOR_TYPE_DC,
    MOTOR_TYPE_HALF_BRIDGE_CLAIM, MOTOR_TYPE_NONE, MOTOR_TYPE_STEPPER, OUTER_CONTROLLER_ADRC,
    OUTER_CONTROLLER_PID, RAM_AREA_SIZE, REG_ADRC_JOINT0_BASE, REG_ADRC_JOINT_STRIDE,
    REG_HIL_TELEMETRY_BASE, REG_HIL_TELEMETRY_END, REG_PHASE_CURRENT_A, REG_PHASE_CURRENT_B,
    REG_PHASE_CURRENT_C, REG_RAW_SENSOR_ANGLE, REG_SAMPLE_LOOP_TIME_US, REG_SAMPLE_TIMESTAMP_US,
    BURST_BLOCK_HIL_TELEMETRY, CONTROL_TABLE_ADRC_END, HIL_TELEMETRY_LEN,
    RUNTIME_PROFILE_BURST_BLOCKS, SCAN_SENSOR_RECORD_SIZE,
    SCAN_SENSOR_SLOTS, SENSOR_MASK_LOCKED_BIT, SENSOR_TYPE_AS5047P, SENSOR_TYPE_AS5048A,
    SENSOR_TYPE_AS5048B, SENSOR_TYPE_AS5600, SENSOR_TYPE_DEFAULT, SENSOR_TYPE_GENERIC_SSI,
    SENSOR_TYPE_HALL, SENSOR_TYPE_MA730, SENSOR_TYPE_MT6701, SENSOR_TYPE_NONE, SENSOR_TYPE_QEI,
    SENSOR_TYPE_TMAG5273, SENSOR_TYPE_VIRTUAL, TABLE_SIZE,
};

// ---------------------------------------------------------------------------
// Extended Auxiliary Sensor Telemetry Block (`0x2C0..0x304`)
// ---------------------------------------------------------------------------

/// Base offset of the extended auxiliary sensor telemetry block (`0x2C0`).
pub const REG_AUX_TELEMETRY_BASE: usize = 0x2C0;
/// Equipped auxiliary sensor capability bitmask (`u32`, `0x2C0`, RO).
pub const REG_AUX_CAPABILITY_MASK: usize = 0x2C0;

/// Base offset of the 40-byte unified IMU/Accel telemetry burst (`0x2C4`).
pub const REG_AUX_IMU_BASE: usize = 0x2C4;
/// IMU/Accel status bitmask (`u16`, `0x2C4`, RO).
pub const REG_IMU_STATUS: usize = 0x2C4;
/// IMU/Accel latched event bitmask (`u16`, `0x2C6`, R/W1C).
pub const REG_IMU_EVENTS: usize = 0x2C6;
/// IMU/Accel sample timestamp in microseconds (`u32`, `0x2C8`, RO).
pub const REG_IMU_TIMESTAMP_US: usize = 0x2C8;
/// IMU/Accel monotonic sample sequence counter (`u32`, `0x2CC`, RO).
pub const REG_IMU_SEQ: usize = 0x2CC;
/// IMU/Accel X linear acceleration in m/s² (`f32`, `0x2D0`, RO).
pub const REG_IMU_ACCEL_X: usize = 0x2D0;
/// IMU/Accel Y linear acceleration in m/s² (`f32`, `0x2D4`, RO).
pub const REG_IMU_ACCEL_Y: usize = 0x2D4;
/// IMU/Accel Z linear acceleration in m/s² (`f32`, `0x2D8`, RO).
pub const REG_IMU_ACCEL_Z: usize = 0x2D8;
/// IMU/Accel X angular velocity in rad/s (`f32`, `0x2DC`, RO).
pub const REG_IMU_GYRO_X: usize = 0x2DC;
/// IMU/Accel Y angular velocity in rad/s (`f32`, `0x2E0`, RO).
pub const REG_IMU_GYRO_Y: usize = 0x2E0;
/// IMU/Accel Z angular velocity in rad/s (`f32`, `0x2E4`, RO).
pub const REG_IMU_GYRO_Z: usize = 0x2E4;
/// IMU/Accel die temperature in °C (`f32`, `0x2E8`, RO).
pub const REG_IMU_TEMP_C: usize = 0x2E8;
/// Exclusive end of the unified IMU/Accel telemetry burst (`0x2EC`).
pub const REG_AUX_IMU_END: usize = 0x2EC;
/// Byte length of the unified IMU/Accel telemetry burst (`40`).
pub const AUX_IMU_TELEMETRY_LEN: usize = REG_AUX_IMU_END - REG_AUX_IMU_BASE;

/// Base offset of the 24-byte magnetometer telemetry burst (`0x2EC`).
pub const REG_AUX_MAG_BASE: usize = 0x2EC;
/// Magnetometer status bitmask (`u16`, `0x2EC`, RO; `0x2EE..0x2F0` reserved pad).
pub const REG_MAG_STATUS: usize = 0x2EC;
/// Magnetometer sample timestamp in microseconds (`u32`, `0x2F0`, RO).
pub const REG_MAG_TIMESTAMP_US: usize = 0x2F0;
/// Magnetometer monotonic sample sequence counter (`u32`, `0x2F4`, RO).
pub const REG_MAG_SEQ: usize = 0x2F4;
/// Magnetometer X magnetic flux density in µT (`f32`, `0x2F8`, RO).
pub const REG_MAG_X: usize = 0x2F8;
/// Magnetometer Y magnetic flux density in µT (`f32`, `0x2FC`, RO).
pub const REG_MAG_Y: usize = 0x2FC;
/// Magnetometer Z magnetic flux density in µT (`f32`, `0x300`, RO).
pub const REG_MAG_Z: usize = 0x300;
/// Exclusive end of the magnetometer telemetry burst (`0x304`).
pub const REG_AUX_MAG_END: usize = 0x304;
/// Byte length of the magnetometer telemetry burst (`24`).
pub const AUX_MAG_TELEMETRY_LEN: usize = REG_AUX_MAG_END - REG_AUX_MAG_BASE;
/// Exclusive end of the entire auxiliary sensor telemetry block (`0x304`).
pub const REG_AUX_TELEMETRY_END: usize = 0x304;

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
