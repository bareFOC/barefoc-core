//! # traits::temperature — multi-zone temperature sensor abstraction
//!
//! Defines the [`TemperatureSensor`] contract used by BareFOC's thermal
//! protection path. The trait is `#![no_std]`, zero-heap, and deliberately
//! independent of any concrete MCU family so that NTC thermistors on the
//! inverter PCB and factory-calibrated MCU silicon sensors share one interface.
//!
//! Contract source: [`bareFOC/src/control_table.rs`](../../control_table.rs)
//! (`ControlTable::evaluate_errors_zones`, `REG_PRESENT_TEMP_MCU`,
//! `REG_PRESENT_TEMP_MOTOR`) and [`bareFOC/src/traits/adc.rs`](adc.rs)
//! (`AdcPin`, the raw-sample source for resistive sensors).
//!
//! Upstream Arduino-FOC has no direct temperature sensor base class; this
//! abstraction is a BareFOC-side addition following the same monomorphization
//! pattern as [`crate::traits::sensor::Sensor`] and [`crate::traits::current_sense::CurrentSense`].

/// A no-heap temperature sensor returning degrees Celsius.
///
/// Implementations may wrap an ADC channel (e.g. an NTC divider) or read a
/// factory-calibrated internal silicon channel. Errors are returned as a
/// caller-defined type `E`, which keeps the trait usable with both simple
/// `()` converters and typed bus errors without dynamic dispatch.
///
/// Contract source: `bareFOC/src/control_table.rs` (multi-zone thermal
/// telemetry registers) and `bareFOC/src/traits/adc.rs` (raw ADC sample source).
pub trait TemperatureSensor {
    /// Driver/conversion error type returned by [`Self::read_temperature`].
    type Error;

    /// Read one temperature sample in degrees Celsius.
    ///
    /// Returns `Ok(f32)` for a valid sample, or a typed error when the
    /// conversion or bus read failed. Implementations must not allocate.
    fn read_temperature(&mut self) -> Result<f32, Self::Error>;
}

#[cfg(test)]
mod tests {
    use super::*;

    struct FixedSensor(f32);

    impl TemperatureSensor for FixedSensor {
        type Error = ();

        fn read_temperature(&mut self) -> Result<f32, Self::Error> {
            if self.0.is_nan() {
                Err(())
            } else {
                Ok(self.0)
            }
        }
    }

    #[test]
    fn test_temperature_sensor_read_and_error() {
        let mut sensor = FixedSensor(42.5);
        assert_eq!(sensor.read_temperature(), Ok(42.5));

        let mut unequipped = FixedSensor(f32::NAN);
        assert_eq!(unequipped.read_temperature(), Err(()));
    }
}
