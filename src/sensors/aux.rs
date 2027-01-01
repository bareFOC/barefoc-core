//! # Auxiliary Sensors & Shared Register Bus
//!
//! Provides a `#![no_std]`, zero-heap abstraction for auxiliary sensors
//! (accelerometers, 6-axis IMUs, magnetometers, temperature/tap sensors)
//! that stream calibrated SI values alongside the motor FOC loop.
//!
//! ## Shared Register Bus (`RegBus`)
//!
//! Register-based sensors implement initialization and polling once against
//! [`RegBus`]. Callers supply either [`I2cRegBus<I>`] (for any
//! `embedded_hal::i2c::I2c`) or [`SpiRegBus<S>`] (for any
//! `embedded_hal::spi::SpiDevice`, with configurable read-bit mask such as
//! `0x80` MSB-read).
//!
//! ## Snap-and-Report Configuration
//!
//! [`AuxSensorConfig`] captures only common physical knobs (`odr_hz`,
//! `accel_range_g`, `gyro_range_dps`, `tap_enable`). Each driver snaps each
//! requested value to its nearest supported hardware step and returns the
//! actual programmed values in [`AuxSensorEffectiveConfig`].
//!
//! Chip-specific extras (e.g. FIFO watermarks, SFLP/Qvar) remain inside each
//! driver crate's own configuration types and never leak into `barefoc-core`.

use core::ops::{BitAnd, BitOr, BitOrAssign};
use embedded_hal::i2c::I2c;
use embedded_hal::spi::{Operation as SpiOperation, SpiDevice};

/// Standard acceleration due to gravity ($\text{m/s}^2$).
pub const _G: f32 = 9.806_65;

/// Conversion factor from degrees to radians ($\pi / 180$).
pub use crate::math::_DEG_TO_RAD;

/// Bitmask advertising which auxiliary measurement capabilities are equipped.
///
/// Matches the canonical `AuxCapabilityMask` (`u32`, `0x2C0`, RO) register layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(transparent)]
pub struct AuxCapability(pub u32);

impl AuxCapability {
    /// No auxiliary sensor capabilities equipped.
    pub const NONE: Self = Self(0);
    /// 3-axis linear accelerometer ($\text{m/s}^2$).
    pub const ACCEL3: Self = Self(1 << 0);
    /// 3-axis angular rate gyroscope ($\text{rad/s}$).
    pub const GYRO3: Self = Self(1 << 1);
    /// Auxiliary sensor die temperature ($^\circ\text{C}$).
    pub const TEMP: Self = Self(1 << 2);
    /// Hardware tap / double-tap event detection.
    pub const TAP: Self = Self(1 << 3);
    /// 3-axis magnetometer ($\mu\text{T}$).
    pub const MAG3: Self = Self(1 << 4);

    /// Raw bit representation.
    #[inline]
    pub const fn bits(self) -> u32 {
        self.0
    }

    /// Construct from raw bits, preserving only defined capability flags.
    #[inline]
    pub const fn from_bits_truncate(bits: u32) -> Self {
        let all = Self::ACCEL3.0
            | Self::GYRO3.0
            | Self::TEMP.0
            | Self::TAP.0
            | Self::MAG3.0;
        Self(bits & all)
    }

    /// Returns `true` if no capability bits are set.
    #[inline]
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Returns `true` if all bits in `other` are set in `self`.
    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    /// Set all bits in `other`.
    #[inline]
    pub fn insert(&mut self, other: Self) {
        self.0 |= other.0;
    }

    /// Clear all bits in `other`.
    #[inline]
    pub fn remove(&mut self, other: Self) {
        self.0 &= !other.0;
    }
}

impl BitOr for AuxCapability {
    type Output = Self;
    #[inline]
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

impl BitOrAssign for AuxCapability {
    #[inline]
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

impl BitAnd for AuxCapability {
    type Output = Self;
    #[inline]
    fn bitand(self, rhs: Self) -> Self {
        Self(self.0 & rhs.0)
    }
}

/// Bitmask describing auxiliary sensor health and sample validity.
///
/// Matches the canonical `ImuStatus` (`u16`, `0x2C4`) and `MagStatus` (`u16`, `0x2EC`) fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(transparent)]
pub struct AuxSensorStatus(pub u16);

impl AuxSensorStatus {
    /// Uninitialized / idle.
    pub const OK: Self = Self(0);
    /// Device detected and initialized.
    pub const READY: Self = Self(1 << 0);
    /// Sample payload contains a valid new measurement.
    pub const DATA_VALID: Self = Self(1 << 1);
    /// Sample has not refreshed since the previous read.
    pub const STALE: Self = Self(1 << 2);
    /// Transport / bus I/O error occurred.
    pub const BUS_ERROR: Self = Self(1 << 3);
    /// Sensor `WHO_AM_I` mismatch or absent on bus.
    pub const NOT_PRESENT: Self = Self(1 << 4);
    /// Configuration failed or could not be applied.
    pub const CONFIG_ERROR: Self = Self(1 << 5);
    /// Measurement saturated or internal FIFO overflowed.
    pub const OVERFLOW: Self = Self(1 << 6);

    /// Raw bit representation.
    #[inline]
    pub const fn bits(self) -> u16 {
        self.0
    }

    /// Construct from raw bits.
    #[inline]
    pub const fn from_bits(bits: u16) -> Self {
        Self(bits)
    }

    /// Returns `true` if all bits in `other` are set in `self`.
    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    /// Set all bits in `other`.
    #[inline]
    pub fn insert(&mut self, other: Self) {
        self.0 |= other.0;
    }

    /// Clear all bits in `other`.
    #[inline]
    pub fn remove(&mut self, other: Self) {
        self.0 &= !other.0;
    }

    /// Returns `true` if any error bit is set.
    #[inline]
    pub const fn has_error(self) -> bool {
        (self.0 & (Self::BUS_ERROR.0 | Self::NOT_PRESENT.0 | Self::CONFIG_ERROR.0 | Self::OVERFLOW.0)) != 0
    }
}

impl BitOr for AuxSensorStatus {
    type Output = Self;
    #[inline]
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

impl BitOrAssign for AuxSensorStatus {
    #[inline]
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

impl BitAnd for AuxSensorStatus {
    type Output = Self;
    #[inline]
    fn bitand(self, rhs: Self) -> Self {
        Self(self.0 & rhs.0)
    }
}

/// Latched event flags reported in `ImuEvents` (`u16`, `0x2C6`, R/W1C).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(transparent)]
pub struct AuxEvent(pub u16);

impl AuxEvent {
    /// No events latched.
    pub const NONE: Self = Self(0);
    /// Single-tap event detected.
    pub const SINGLE_TAP: Self = Self(1 << 0);
    /// Double-tap event detected.
    pub const DOUBLE_TAP: Self = Self(1 << 1);
    /// Free-fall event detected.
    pub const FREE_FALL: Self = Self(1 << 2);
    /// Wake-up / motion threshold event detected.
    pub const WAKE_UP: Self = Self(1 << 3);

    /// Raw bit representation.
    #[inline]
    pub const fn bits(self) -> u16 {
        self.0
    }

    /// Returns `true` if all bits in `other` are set in `self`.
    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    /// Set all bits in `other`.
    #[inline]
    pub fn insert(&mut self, other: Self) {
        self.0 |= other.0;
    }
}

impl BitOr for AuxEvent {
    type Output = Self;
    #[inline]
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

impl BitOrAssign for AuxEvent {
    #[inline]
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

/// Normalized, hardware-agnostic auxiliary sensor configuration request.
///
/// Drivers snap each knob to their nearest supported hardware step and report
/// the actual programmed configuration in [`AuxSensorEffectiveConfig`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AuxSensorConfig {
    /// Requested output data rate in Hz (e.g. `100`, `250`, `480`).
    pub odr_hz: u16,
    /// Requested accelerometer full-scale range in ±g (e.g. `2`, `4`, `8`, `16`).
    pub accel_range_g: u8,
    /// Requested gyroscope full-scale range in ±dps (e.g. `125`..=`4000`).
    pub gyro_range_dps: u16,
    /// Request hardware tap detection if supported by the sensor.
    pub tap_enable: bool,
}

impl Default for AuxSensorConfig {
    fn default() -> Self {
        Self {
            odr_hz: 120,
            accel_range_g: 4,
            gyro_range_dps: 500,
            tap_enable: false,
        }
    }
}

/// Actual hardware configuration applied after snapping an [`AuxSensorConfig`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AuxSensorEffectiveConfig {
    /// Effective output data rate in Hz.
    pub odr_hz: u16,
    /// Effective accelerometer full-scale range in ±g (`0` if unsupported).
    pub accel_range_g: u8,
    /// Effective gyroscope full-scale range in ±dps (`0` if unsupported).
    pub gyro_range_dps: u16,
    /// Whether hardware tap detection is enabled.
    pub tap_enabled: bool,
}

/// Unified IMU / accelerometer telemetry sample in SI units.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ImuSample {
    /// Health and validity flags (`ImuStatus`).
    pub status: AuxSensorStatus,
    /// Event flags (`ImuEvents`, e.g. tap/double-tap).
    pub events: u16,
    /// MCU microsecond timestamp of the sample (`ImuTimestampUs`).
    pub timestamp_us: u32,
    /// Monotonic sample sequence counter (`ImuSeq`).
    pub seq: u32,
    /// Linear acceleration `[x, y, z]` in $\text{m/s}^2$.
    pub accel_mps2: [f32; 3],
    /// Angular velocity `[x, y, z]` in $\text{rad/s}$ (`[0.0; 3]` when `GYRO3` is absent).
    pub gyro_rads: [f32; 3],
    /// Die temperature in $^\circ\text{C}$ (`0.0` when `TEMP` is absent).
    pub temp_c: f32,
}

/// Magnetometer telemetry sample in SI units.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MagSample {
    /// Health and validity flags (`MagStatus`).
    pub status: AuxSensorStatus,
    /// MCU microsecond timestamp of the sample (`MagTimestampUs`).
    pub timestamp_us: u32,
    /// Monotonic sample sequence counter (`MagSeq`).
    pub seq: u32,
    /// Magnetic flux density `[x, y, z]` in $\mu\text{T}$.
    pub mag_ut: [f32; 3],
}

/// Tagged auxiliary sensor reading returned by [`AuxSensor::read_sample`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AuxSensorReading {
    /// Sample from an accelerometer or 6-axis IMU.
    Imu(ImuSample),
    /// Sample from a 3-axis magnetometer.
    Mag(MagSample),
}

impl AuxSensorReading {
    /// Returns the sample timestamp in microseconds.
    #[inline]
    pub const fn timestamp_us(&self) -> u32 {
        match self {
            Self::Imu(s) => s.timestamp_us,
            Self::Mag(s) => s.timestamp_us,
        }
    }

    /// Returns the sample status bitmask.
    #[inline]
    pub const fn status(&self) -> AuxSensorStatus {
        match self {
            Self::Imu(s) => s.status,
            Self::Mag(s) => s.status,
        }
    }
}

/// Hardware-agnostic contract for on-MCU auxiliary sensors.
pub trait AuxSensor {
    /// Driver-specific error type.
    type Error;

    /// Returns the bitmask of capabilities supported by this sensor instance.
    fn capabilities(&self) -> AuxCapability;

    /// Probe, reset/configure, and apply snapped [`AuxSensorConfig`] settings.
    fn init(&mut self, cfg: AuxSensorConfig) -> Result<AuxSensorEffectiveConfig, Self::Error>;

    /// Poll a fresh sample, stamping it with the caller-supplied `timestamp_us`.
    fn read_sample(&mut self, timestamp_us: u32) -> Result<AuxSensorReading, Self::Error>;
}

/// Default retry backoff interval (in microseconds) after an auxiliary sensor bus error.
pub const AUX_DEFAULT_ERROR_BACKOFF_US: u32 = 100_000;

/// Bus-sharing role for an auxiliary sensor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AuxSensorRole {
    /// Dedicated auxiliary sensor bus (default, safe to poll while motors are armed).
    #[default]
    Aux,
    /// Shared with a motor commutation encoder bus (requires `allow_shared_foc = true`).
    Foc,
}

/// Scheduling and fault-isolation policy for low-priority auxiliary sensor polling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AuxPollPolicy {
    /// Nominal polling interval in microseconds.
    pub interval_us: u32,
    /// Retry backoff interval in microseconds after a transport error.
    pub error_backoff_us: u32,
    /// Bus-sharing role (`Aux` or `Foc`).
    pub role: AuxSensorRole,
    /// Explicit opt-in allowing polling when `role == AuxSensorRole::Foc`.
    pub allow_shared_foc: bool,
}

impl AuxPollPolicy {
    /// Build a policy from a polling rate in Hz (`rate_hz` is clamped to `>= 1`).
    #[inline]
    pub const fn from_rate_hz(
        rate_hz: u16,
        role: AuxSensorRole,
        allow_shared_foc: bool,
    ) -> Self {
        let hz = if rate_hz == 0 { 1 } else { rate_hz as u32 };
        let interval_us = 1_000_000 / hz;
        Self {
            interval_us,
            error_backoff_us: AUX_DEFAULT_ERROR_BACKOFF_US,
            role,
            allow_shared_foc,
        }
    }

    /// Returns `true` if polling is permitted under this policy.
    #[inline]
    pub const fn is_permitted(&self) -> bool {
        matches!(self.role, AuxSensorRole::Aux) || self.allow_shared_foc
    }
}

impl Default for AuxPollPolicy {
    fn default() -> Self {
        Self::from_rate_hz(200, AuxSensorRole::Aux, false)
    }
}

/// Result of one non-blocking [`AuxSensorPoller::poll_if_due`] step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AuxPollOutcome {
    /// Next poll deadline has not elapsed yet.
    NotDue,
    /// Polling suppressed because the sensor is on a `Foc` bus without `allow_shared_foc`.
    BlockedByFocRole,
    /// Poll succeeded and returned a fresh sample.
    Sample(AuxSensorReading),
    /// Poll failed; the motor MUST NOT fault. Status carries `BUS_ERROR | STALE`.
    BusError {
        /// Updated sensor status bitmask (`BUS_ERROR | STALE`).
        status: AuxSensorStatus,
        /// Number of consecutive failed polls since the last success.
        consecutive_errors: u32,
        /// Timestamp (in microseconds) of the next backed-off retry.
        next_retry_us: u32,
    },
}

/// Low-priority, fault-isolated polling helper for [`AuxSensor`] instances.
///
/// Never panics or propagates bus errors into the motor FOC loop. On any
/// transport failure it marks status with [`AuxSensorStatus::BUS_ERROR`] and
/// [`AuxSensorStatus::STALE`], backs off to `error_backoff_us` (default
/// 100 ms), and automatically resets backoff on the next successful read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AuxSensorPoller {
    policy: AuxPollPolicy,
    next_due_us: u32,
    has_polled: bool,
    consecutive_errors: u32,
    status: AuxSensorStatus,
}

impl AuxSensorPoller {
    /// Create a new poller with the given scheduling and safety policy.
    #[inline]
    pub const fn new(policy: AuxPollPolicy) -> Self {
        Self {
            policy,
            next_due_us: 0,
            has_polled: false,
            consecutive_errors: 0,
            status: AuxSensorStatus::OK,
        }
    }

    /// Returns the configured policy.
    #[inline]
    pub const fn policy(&self) -> &AuxPollPolicy {
        &self.policy
    }

    /// Returns `true` if polling is allowed for the configured bus role.
    #[inline]
    pub const fn is_permitted(&self) -> bool {
        self.policy.is_permitted()
    }

    /// Returns the most recent tracked [`AuxSensorStatus`].
    #[inline]
    pub const fn status(&self) -> AuxSensorStatus {
        self.status
    }

    /// Returns the consecutive bus-error count since the last valid sample.
    #[inline]
    pub const fn consecutive_errors(&self) -> u32 {
        self.consecutive_errors
    }

    /// Returns the next scheduled poll timestamp (in microseconds).
    #[inline]
    pub const fn next_due_us(&self) -> u32 {
        self.next_due_us
    }

    /// Returns `true` if `now_us` has reached or passed the next scheduled deadline.
    #[inline]
    pub const fn is_due(&self, now_us: u32) -> bool {
        !self.has_polled || now_us.wrapping_sub(self.next_due_us) < (1u32 << 31)
    }

    /// Reset poll timing and error state (e.g. after re-initializing the sensor).
    pub fn reset(&mut self) {
        self.next_due_us = 0;
        self.has_polled = false;
        self.consecutive_errors = 0;
        self.status = AuxSensorStatus::OK;
    }

    /// Poll `sensor` if permitted and due at `now_us`.
    ///
    /// On error, sets `BUS_ERROR | STALE`, clears `DATA_VALID`, increments
    /// `consecutive_errors`, and schedules the next retry at
    /// `now_us + error_backoff_us`. On recovery, clears error flags, resets
    /// `consecutive_errors` to `0`, and resumes `interval_us` polling.
    pub fn poll_if_due<S: AuxSensor>(&mut self, sensor: &mut S, now_us: u32) -> AuxPollOutcome {
        if !self.is_permitted() {
            return AuxPollOutcome::BlockedByFocRole;
        }
        if !self.is_due(now_us) {
            return AuxPollOutcome::NotDue;
        }

        self.has_polled = true;
        match sensor.read_sample(now_us) {
            Ok(reading) => {
                self.consecutive_errors = 0;
                self.status = reading.status();
                self.next_due_us = now_us.wrapping_add(self.policy.interval_us);
                AuxPollOutcome::Sample(reading)
            }
            Err(_) => {
                self.consecutive_errors = self.consecutive_errors.saturating_add(1);
                let mut next_status = self.status;
                next_status.remove(AuxSensorStatus::DATA_VALID);
                next_status.insert(AuxSensorStatus::BUS_ERROR | AuxSensorStatus::STALE);
                self.status = next_status;
                let next_retry_us = now_us.wrapping_add(self.policy.error_backoff_us);
                self.next_due_us = next_retry_us;
                AuxPollOutcome::BusError {
                    status: next_status,
                    consecutive_errors: self.consecutive_errors,
                    next_retry_us,
                }
            }
        }
    }
}

/// Shared register-oriented bus abstraction enabling single-source I2C and SPI drivers.
pub trait RegBus {
    /// Underlying transport error type.
    type Error;

    /// Read `buf.len()` consecutive bytes starting at register `reg`.
    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Self::Error>;

    /// Write a single byte `val` to register `reg`.
    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), Self::Error>;

    /// Convenience helper to read a single register byte.
    fn read_reg(&mut self, reg: u8) -> Result<u8, Self::Error> {
        let mut buf = [0u8; 1];
        self.read_regs(reg, &mut buf)?;
        Ok(buf[0])
    }
}

/// [`RegBus`] adapter over any `embedded_hal::i2c::I2c` bus and 7-bit address.
#[derive(Debug, Clone, Copy)]
pub struct I2cRegBus<I> {
    i2c: I,
    addr: u8,
}

impl<I> I2cRegBus<I> {
    /// Wrap `i2c` targeting 7-bit device address `addr`.
    #[inline]
    pub const fn new(i2c: I, addr: u8) -> Self {
        Self { i2c, addr }
    }

    /// Returns the configured 7-bit I2C address.
    #[inline]
    pub const fn addr(&self) -> u8 {
        self.addr
    }

    /// Shared reference to the inner I2C peripheral.
    #[inline]
    pub const fn inner(&self) -> &I {
        &self.i2c
    }

    /// Mutable reference to the inner I2C peripheral.
    #[inline]
    pub fn inner_mut(&mut self) -> &mut I {
        &mut self.i2c
    }

    /// Consume the adapter and return the inner I2C peripheral.
    #[inline]
    pub fn into_inner(self) -> I {
        self.i2c
    }
}

impl<I: I2c> RegBus for I2cRegBus<I> {
    type Error = I::Error;

    #[inline]
    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Self::Error> {
        self.i2c.write_read(self.addr, &[reg], buf)
    }

    #[inline]
    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), Self::Error> {
        self.i2c.write(self.addr, &[reg, val])
    }
}

/// [`RegBus`] adapter over any `embedded_hal::spi::SpiDevice` with configurable
/// read/write command bit masks.
///
/// For sensors such as STK8328 and LSM6DSV where MSB `1` indicates a read and
/// MSB `0` indicates a write, use [`SpiRegBus::new_msb_read`].
#[derive(Debug, Clone, Copy)]
pub struct SpiRegBus<S> {
    spi: S,
    read_mask: u8,
    write_mask: u8,
}

impl<S> SpiRegBus<S> {
    /// Wrap `spi` with the standard MSB-read protocol (`read_mask = 0x80`, `write_mask = 0x7F`).
    #[inline]
    pub const fn new_msb_read(spi: S) -> Self {
        Self::new_with_masks(spi, 0x80, 0x7F)
    }

    /// Wrap `spi` with `read_mask` ORed onto read addresses and `!read_mask` ANDed onto writes.
    #[inline]
    pub const fn new(spi: S, read_mask: u8) -> Self {
        Self::new_with_masks(spi, read_mask, !read_mask)
    }

    /// Wrap `spi` with explicit `read_mask` (OR) and `write_mask` (AND).
    #[inline]
    pub const fn new_with_masks(spi: S, read_mask: u8, write_mask: u8) -> Self {
        Self {
            spi,
            read_mask,
            write_mask,
        }
    }

    /// Configured read-address OR mask.
    #[inline]
    pub const fn read_mask(&self) -> u8 {
        self.read_mask
    }

    /// Configured write-address AND mask.
    #[inline]
    pub const fn write_mask(&self) -> u8 {
        self.write_mask
    }

    /// Shared reference to the inner SPI device.
    #[inline]
    pub const fn inner(&self) -> &S {
        &self.spi
    }

    /// Mutable reference to the inner SPI device.
    #[inline]
    pub fn inner_mut(&mut self) -> &mut S {
        &mut self.spi
    }

    /// Consume the adapter and return the inner SPI device.
    #[inline]
    pub fn into_inner(self) -> S {
        self.spi
    }
}

impl<S: SpiDevice> RegBus for SpiRegBus<S> {
    type Error = S::Error;

    #[inline]
    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Self::Error> {
        let addr = [reg | self.read_mask];
        let mut ops = [SpiOperation::Write(&addr), SpiOperation::Read(buf)];
        self.spi.transaction(&mut ops)
    }

    #[inline]
    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), Self::Error> {
        let frame = [reg & self.write_mask, val];
        self.spi.write(&frame)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct MockErr;

    impl embedded_hal::i2c::Error for MockErr {
        fn kind(&self) -> embedded_hal::i2c::ErrorKind {
            embedded_hal::i2c::ErrorKind::Other
        }
    }

    impl embedded_hal::spi::Error for MockErr {
        fn kind(&self) -> embedded_hal::spi::ErrorKind {
            embedded_hal::spi::ErrorKind::Other
        }
    }

    struct FakeI2c {
        last_addr: u8,
        regs: [u8; 256],
    }

    impl FakeI2c {
        fn new() -> Self {
            Self {
                last_addr: 0,
                regs: [0; 256],
            }
        }
    }

    impl embedded_hal::i2c::ErrorType for FakeI2c {
        type Error = MockErr;
    }

    impl I2c for FakeI2c {
        fn transaction(
            &mut self,
            address: u8,
            operations: &mut [embedded_hal::i2c::Operation<'_>],
        ) -> Result<(), Self::Error> {
            self.last_addr = address;
            let mut reg = 0usize;
            for op in operations {
                match op {
                    embedded_hal::i2c::Operation::Write(bytes) => {
                        if let Some((&first, rest)) = bytes.split_first() {
                            reg = first as usize;
                            for (i, &b) in rest.iter().enumerate() {
                                self.regs[(reg + i) & 0xFF] = b;
                            }
                        }
                    }
                    embedded_hal::i2c::Operation::Read(buf) => {
                        for (i, slot) in buf.iter_mut().enumerate() {
                            *slot = self.regs[(reg + i) & 0xFF];
                        }
                    }
                }
            }
            Ok(())
        }
    }

    struct FakeSpi {
        regs: [u8; 256],
        last_cmd: u8,
    }

    impl FakeSpi {
        fn new() -> Self {
            Self {
                regs: [0; 256],
                last_cmd: 0,
            }
        }
    }

    impl embedded_hal::spi::ErrorType for FakeSpi {
        type Error = MockErr;
    }

    impl SpiDevice for FakeSpi {
        fn transaction(&mut self, operations: &mut [SpiOperation<'_, u8>]) -> Result<(), Self::Error> {
            let mut reg = 0usize;
            let mut is_read = false;
            for op in operations {
                match op {
                    SpiOperation::Write(bytes) => {
                        if let Some((&cmd, rest)) = bytes.split_first() {
                            self.last_cmd = cmd;
                            is_read = (cmd & 0x80) != 0;
                            reg = (cmd & 0x7F) as usize;
                            if !is_read {
                                for (i, &b) in rest.iter().enumerate() {
                                    self.regs[(reg + i) & 0x7F] = b;
                                }
                            }
                        }
                    }
                    SpiOperation::Read(buf) => {
                        assert!(is_read, "SPI read without read bit set");
                        for (i, slot) in buf.iter_mut().enumerate() {
                            *slot = self.regs[(reg + i) & 0x7F];
                        }
                    }
                    _ => {}
                }
            }
            Ok(())
        }
    }

    #[test]
    fn capability_and_status_bitflags() {
        let mut cap = AuxCapability::ACCEL3 | AuxCapability::GYRO3;
        assert!(cap.contains(AuxCapability::ACCEL3));
        assert!(cap.contains(AuxCapability::GYRO3));
        assert!(!cap.contains(AuxCapability::TEMP));
        assert!(!cap.is_empty());

        cap.insert(AuxCapability::TEMP);
        assert!(cap.contains(AuxCapability::TEMP));
        cap.remove(AuxCapability::GYRO3);
        assert!(!cap.contains(AuxCapability::GYRO3));

        let truncated = AuxCapability::from_bits_truncate(0xFFFF_FFFF);
        assert_eq!(
            truncated.bits(),
            (AuxCapability::ACCEL3
                | AuxCapability::GYRO3
                | AuxCapability::TEMP
                | AuxCapability::TAP
                | AuxCapability::MAG3)
                .bits()
        );

        let mut status = AuxSensorStatus::READY | AuxSensorStatus::DATA_VALID;
        assert!(!status.has_error());
        status |= AuxSensorStatus::BUS_ERROR;
        assert!(status.has_error());
        assert!(status.contains(AuxSensorStatus::READY));
    }

    #[test]
    fn i2c_reg_bus_read_write_round_trip() {
        let mut fake = FakeI2c::new();
        fake.regs[0x0F] = 0x70;
        fake.regs[0x20] = 0x11;
        fake.regs[0x21] = 0x22;
        fake.regs[0x22] = 0x33;

        let mut bus = I2cRegBus::new(fake, 0x6A);
        assert_eq!(bus.addr(), 0x6A);
        assert_eq!(bus.read_reg(0x0F).unwrap(), 0x70);

        let mut buf = [0u8; 3];
        bus.read_regs(0x20, &mut buf).unwrap();
        assert_eq!(buf, [0x11, 0x22, 0x33]);

        bus.write_reg(0x10, 0x5A).unwrap();
        assert_eq!(bus.read_reg(0x10).unwrap(), 0x5A);
        assert_eq!(bus.inner().last_addr, 0x6A);
    }

    #[test]
    fn spi_reg_bus_masks_read_and_write() {
        let mut fake = FakeSpi::new();
        fake.regs[0x0F] = 0x70;
        fake.regs[0x28] = 0xAA;
        fake.regs[0x29] = 0xBB;

        let mut bus = SpiRegBus::new_msb_read(fake);
        assert_eq!(bus.read_mask(), 0x80);
        assert_eq!(bus.write_mask(), 0x7F);

        assert_eq!(bus.read_reg(0x0F).unwrap(), 0x70);
        assert_eq!(bus.inner().last_cmd, 0x8F);

        let mut buf = [0u8; 2];
        bus.read_regs(0x28, &mut buf).unwrap();
        assert_eq!(buf, [0xAA, 0xBB]);
        assert_eq!(bus.inner().last_cmd, 0xA8);

        // Even if caller passes a register with bit 7 set, write masks it off.
        bus.write_reg(0x90, 0x42).unwrap();
        assert_eq!(bus.inner().last_cmd, 0x10);
        assert_eq!(bus.read_reg(0x10).unwrap(), 0x42);
    }

    #[test]
    fn reading_helpers_delegate_fields() {
        let imu = AuxSensorReading::Imu(ImuSample {
            status: AuxSensorStatus::READY | AuxSensorStatus::DATA_VALID,
            timestamp_us: 1234,
            ..Default::default()
        });
        assert_eq!(imu.timestamp_us(), 1234);
        assert!(imu.status().contains(AuxSensorStatus::DATA_VALID));

        let mag = AuxSensorReading::Mag(MagSample {
            status: AuxSensorStatus::STALE,
            timestamp_us: 5678,
            ..Default::default()
        });
        assert_eq!(mag.timestamp_us(), 5678);
        assert!(mag.status().contains(AuxSensorStatus::STALE));
    }

    struct StubAuxSensor {
        fail: bool,
        reads: u32,
    }

    impl AuxSensor for StubAuxSensor {
        type Error = MockErr;

        fn capabilities(&self) -> AuxCapability {
            AuxCapability::ACCEL3 | AuxCapability::GYRO3
        }

        fn init(&mut self, cfg: AuxSensorConfig) -> Result<AuxSensorEffectiveConfig, Self::Error> {
            Ok(AuxSensorEffectiveConfig {
                odr_hz: cfg.odr_hz,
                accel_range_g: cfg.accel_range_g,
                gyro_range_dps: cfg.gyro_range_dps,
                tap_enabled: cfg.tap_enable,
            })
        }

        fn read_sample(&mut self, timestamp_us: u32) -> Result<AuxSensorReading, Self::Error> {
            self.reads += 1;
            if self.fail {
                return Err(MockErr);
            }
            Ok(AuxSensorReading::Imu(ImuSample {
                status: AuxSensorStatus::READY | AuxSensorStatus::DATA_VALID,
                timestamp_us,
                seq: self.reads,
                accel_mps2: [0.0, 0.0, _G],
                ..Default::default()
            }))
        }
    }

    #[test]
    fn poller_schedules_backs_off_and_recovers() {
        let policy = AuxPollPolicy::from_rate_hz(200, AuxSensorRole::Aux, false);
        assert_eq!(policy.interval_us, 5_000);
        assert_eq!(policy.error_backoff_us, AUX_DEFAULT_ERROR_BACKOFF_US);

        let mut poller = AuxSensorPoller::new(policy);
        let mut sensor = StubAuxSensor { fail: false, reads: 0 };

        // First poll fires immediately.
        assert!(matches!(
            poller.poll_if_due(&mut sensor, 1_000),
            AuxPollOutcome::Sample(_)
        ));
        assert_eq!(sensor.reads, 1);
        assert_eq!(poller.next_due_us(), 6_000);
        assert!(poller.status().contains(AuxSensorStatus::DATA_VALID));

        // Before deadline -> NotDue.
        assert_eq!(poller.poll_if_due(&mut sensor, 5_999), AuxPollOutcome::NotDue);
        assert_eq!(sensor.reads, 1);

        // Inject bus error -> sets BUS_ERROR | STALE, clears DATA_VALID, backs off 100ms.
        sensor.fail = true;
        match poller.poll_if_due(&mut sensor, 6_000) {
            AuxPollOutcome::BusError {
                status,
                consecutive_errors,
                next_retry_us,
            } => {
                assert!(status.contains(AuxSensorStatus::BUS_ERROR));
                assert!(status.contains(AuxSensorStatus::STALE));
                assert!(!status.contains(AuxSensorStatus::DATA_VALID));
                assert_eq!(consecutive_errors, 1);
                assert_eq!(next_retry_us, 106_000);
            }
            other => panic!("expected BusError, got {other:?}"),
        }

        // Still backed off at +50ms.
        assert_eq!(poller.poll_if_due(&mut sensor, 56_000), AuxPollOutcome::NotDue);
        assert_eq!(sensor.reads, 2);

        // Second error increments counter and backs off again.
        match poller.poll_if_due(&mut sensor, 106_000) {
            AuxPollOutcome::BusError {
                consecutive_errors,
                next_retry_us,
                ..
            } => {
                assert_eq!(consecutive_errors, 2);
                assert_eq!(next_retry_us, 206_000);
            }
            other => panic!("expected BusError, got {other:?}"),
        }

        // Recovery clears error flags, resets counter, and restores nominal interval.
        sensor.fail = false;
        assert!(matches!(
            poller.poll_if_due(&mut sensor, 206_000),
            AuxPollOutcome::Sample(_)
        ));
        assert_eq!(poller.consecutive_errors(), 0);
        assert!(!poller.status().has_error());
        assert!(!poller.status().contains(AuxSensorStatus::STALE));
        assert!(poller.status().contains(AuxSensorStatus::DATA_VALID));
        assert_eq!(poller.next_due_us(), 211_000);
    }

    #[test]
    fn poller_respects_foc_role_opt_in() {
        let mut sensor = StubAuxSensor { fail: false, reads: 0 };

        let blocked = AuxSensorPoller::new(AuxPollPolicy::from_rate_hz(
            100,
            AuxSensorRole::Foc,
            false,
        ));
        let mut blocked = blocked;
        assert!(!blocked.is_permitted());
        assert_eq!(
            blocked.poll_if_due(&mut sensor, 0),
            AuxPollOutcome::BlockedByFocRole
        );
        assert_eq!(sensor.reads, 0);

        let mut allowed = AuxSensorPoller::new(AuxPollPolicy::from_rate_hz(
            100,
            AuxSensorRole::Foc,
            true,
        ));
        assert!(allowed.is_permitted());
        assert!(matches!(
            allowed.poll_if_due(&mut sensor, 0),
            AuxPollOutcome::Sample(_)
        ));
        assert_eq!(sensor.reads, 1);
    }

    #[test]
    fn poller_handles_u32_wraparound() {
        let policy = AuxPollPolicy::from_rate_hz(200, AuxSensorRole::Aux, false);
        let mut poller = AuxSensorPoller::new(policy);
        let mut sensor = StubAuxSensor { fail: false, reads: 0 };

        let start = u32::MAX - 2_000;
        assert!(matches!(
            poller.poll_if_due(&mut sensor, start),
            AuxPollOutcome::Sample(_)
        ));
        let expected_next = start.wrapping_add(5_000);
        assert_eq!(poller.next_due_us(), expected_next);
        assert_eq!(
            poller.poll_if_due(&mut sensor, expected_next.wrapping_sub(1)),
            AuxPollOutcome::NotDue
        );
        assert!(matches!(
            poller.poll_if_due(&mut sensor, expected_next),
            AuxPollOutcome::Sample(_)
        ));
    }
}
