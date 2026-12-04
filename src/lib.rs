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

pub mod common;


pub mod traits;

pub mod control_table;
pub use control_table::ControlTable;

pub mod safety;
pub use safety::{SafetyConfig, SafetyInput, SafetyOutput, SafetySupervisor};

pub mod macros;
pub use macros::UnifiedTransportBridge;

#[cfg(feature = "boot")]
pub mod boot;

// BareBoot application-side entry abstraction (optional `boot` feature).
#[cfg(feature = "boot")]
pub use traits::{BootTargetProvider, BootloaderHandoff};
pub use traits::{BlobStorage, ConfigStorage};
pub use traits::{CANONICAL_HEX_LEN, HardwareUid, MAX_UID_BYTES, StaticUid};
pub use traits::{CsaGainControl, CsaGainError, FocPlatform, NoopWatchdog, Watchdog};

pub mod sensors;
pub use sensors::discovery::{
    scan_i2c_bus, scan_i2c_standard, DiscoveredSensor, MAX_DISCOVERED_SENSORS,
    STANDARD_I2C_FREQUENCIES_HZ,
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
