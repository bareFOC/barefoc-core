//! # barefoc
//!
//! Pure-Rust, `no_std` port of the [Arduino SimpleFOC](https://simplefoc.com) library
//! ([GitHub: Arduino-FOC](https://github.com/simplefoc/Arduino-FOC)) targeting the
//! `embedded-hal` v1.0 trait ecosystem.
//!
//! ## Upstream Attribution
//!
//! BareFOC is directly ported from and inspired by the SimpleFOC project created by
//! Antun Skuric and the SimpleFOC community. All core Field Oriented Control (FOC)
//! algorithms, Clarke/Park transforms, space-vector PWM calculations, PID controllers,
//! sensor abstractions, and motor state machines are faithful translations of the
//! battle-tested C++ implementations in Arduino-FOC.
//!
//! - Website: <https://simplefoc.com>
//! - Upstream Repository: <https://github.com/simplefoc/Arduino-FOC>
//!
//! See [`PORTING_GUIDELINES.md`] for the full set of porting rules and
//! [`PORTING_STATUS.md`] for the per-module status and progress log.
//!
//! [`PORTING_GUIDELINES.md`]: https://github.com/simplefoc/Rust-FOC/blob/main/PORTING_GUIDELINES.md
//! [`PORTING_STATUS.md`]: https://github.com/simplefoc/Rust-FOC/blob/main/PORTING_STATUS.md

#![cfg_attr(docsrs, feature(doc_auto_cfg))]
#![no_std]

// ---------------------------------------------------------------------------
// Module placeholders. The crate layout is fixed by §2 of PORTING_GUIDELINES.md;
// each module is ported in its own commit and is intentionally empty here.
// ---------------------------------------------------------------------------

pub mod math;
pub use math::{deg_to_rad, rad_to_deg, _DEG_TO_RAD, _RAD_TO_DEG};

pub mod common;


pub mod traits;

pub mod control_table;
pub use control_table::table::{resolve_2dof_pair, split_pair_mut};
pub use control_table::ControlTable;

/// Minimum valid 7-bit MultiBus/I2C target node address (`0x08`).
pub const MIN_NODE_ID: u8 = 0x08;
/// Maximum valid 7-bit MultiBus/I2C target node address (`0x77`).
pub const MAX_NODE_ID: u8 = 0x77;

/// Returns `true` if `id` is within the valid 7-bit bus node address range (`0x08..=0x77`).
#[inline]
pub const fn is_valid_node_id(id: u8) -> bool {
    id >= MIN_NODE_ID && id <= MAX_NODE_ID
}

pub use common::line_buffer::LineBuffer;

pub mod safety;
pub use safety::{SafetyConfig, SafetyInput, SafetyOutput, SafetySupervisor};

pub mod macros;
pub use macros::UnifiedTransportBridge;

pub use traits::{BlobStorage, ConfigStorage};
pub use traits::{CANONICAL_HEX_LEN, HardwareUid, MAX_UID_BYTES, StaticUid};
pub use traits::{CsaGainControl, CsaGainError, FocPlatform, NoopWatchdog, Watchdog};

pub mod sensors;
pub use sensors::aux::{
    AuxCapability, AuxEvent, AuxSensor, AuxSensorConfig, AuxSensorEffectiveConfig,
    AuxSensorReading, AuxSensorStatus, I2cRegBus, ImuSample, MagSample, RegBus, SpiRegBus, _G,
};
pub use sensors::lut::{SensorLut1D, LUT_HEADER_LEN, LUT_MAGIC, LUT_VERSION};
pub use sensors::discovery::{
    scan_i2c_all, scan_i2c_all_with_health, scan_i2c_bus, scan_i2c_range,
    scan_i2c_range_with_health, scan_i2c_standard, DiscoveredSensor, MAX_DISCOVERED_SENSORS,
    SCAN_FLAG_LIVE, SCAN_FLAG_UNRESPONSIVE, SCAN_FLAG_ZERO_FIELD, STANDARD_I2C_FREQUENCIES_HZ,
    STANDARD_SENSOR_SCAN_ADDRS,
};
pub use sensors::proxy::{
    execute_sensor_proxy, SensorProxyBackend, SensorProxyBus, SensorProxyCmd, SensorProxyRequest,
    SensorProxyStatus, SENSOR_PROXY_BUS_I2C, SENSOR_PROXY_BUS_SPI, SENSOR_PROXY_BUS_UART,
    SENSOR_PROXY_CMD_NONE, SENSOR_PROXY_CMD_READ, SENSOR_PROXY_CMD_TRANSFER,
    SENSOR_PROXY_CMD_WRITE, SENSOR_PROXY_MAX_LEN, SENSOR_PROXY_STATUS_BUSY,
    SENSOR_PROXY_STATUS_BUS_ERR, SENSOR_PROXY_STATUS_MOTORS_ARMED, SENSOR_PROXY_STATUS_OK,
    SENSOR_PROXY_STATUS_UNSUPPORTED_BUS,
};

pub mod drivers;

pub mod current_sense;

pub mod motor;

pub mod communication;

#[cfg(feature = "kinematics")]
pub mod kinematics;
