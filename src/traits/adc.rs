//! # traits::adc — ADC pin abstraction
//!
//! Provides a minimal `AdcPin` trait for reading raw ADC values.
//! This trait is used by the `current_sense` module to abstract
//! hardware-specific ADC reads while remaining `#![no_std]` compliant.
//!
//! Per `PORTING_GUIDELINES.md`, this follows the same monomorphization
//! pattern as `embedded-hal` traits (Pattern 1), ensuring zero-cost
//! abstraction and allowing the compiler to inline the `read` call.
//!
//! Also defines [`CsaGainControl`] for programmable current-sense amplifiers
//! (internal STM32G4 OPAMPs, SPI-configurable gate drivers such as DRV8316),
//! used by auto-ranging / HFI commissioning.
//!
//! Contract source: `reports/hal_portability_audit.md` §2.2 and
//! `barefoc-hal/barefoc-stm32/src/opamp.rs` (`Stm32G4OpAmp`).

/// A trait for reading raw ADC values from a pin/channel.
///
/// Implementors should return the raw ADC count (e.g., 12-bit or 16-bit).
/// The conversion to voltage or current is handled by the current sense
/// implementation via configured gains and offsets.
pub trait AdcPin {
    /// Reads the raw ADC value.
    ///
    /// Requires `&mut self` because most hardware ADC peripherals
    /// require mutable access to initiate a conversion and read the result.
    fn read(&mut self) -> u16;
}

/// Hardware-agnostic synchronous BEMF sample (`COMMON` and floating phase in Volts).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BemfSample {
    /// Scaled virtual-neutral `COMMON` voltage in Volts.
    pub common_v: f32,
    /// Scaled floating-phase terminal voltage in Volts.
    pub phase_v: f32,
}

/// Hardware-agnostic PWM-synchronized BEMF sampler trait (Option A).
///
/// Implemented by each platform HAL using its native PWM-to-ADC trigger
/// (e.g., `TIM1_TRGO` on STM32, PWM `WRAP` DREQ on RP2350/RP2040, `MCPWM TEZ` on ESP32).
pub trait BemfSampler {
    /// Selects the active floating phase (`PHASE_OFF`) for the next PWM-triggered sample.
    fn set_floating_phase(&mut self, phase: crate::motor::FloatingPhase);

    /// Polls for the latest PWM-synchronized BEMF sample without blocking.
    fn poll_bemf_sample(&self) -> Option<BemfSample>;
}

/// Hardware-agnostic `V0`-valley current + bus-voltage sample for sinusoidal FOC.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LowSideFocSampleData {
    /// Stationary-frame Clarke currents `(i_alpha, i_beta)` in Amps.
    pub i_ab: (f32, f32),
    /// Measured or inferred bus voltage $V_{bus}$ in Volts.
    pub v_bus: f32,
    /// Scaled virtual-neutral `COMMON` voltage $V_{cm}$ in Volts (BEMF reference).
    pub common_v: f32,
    /// Scaled phase terminal voltages $[V_a, V_b, V_c]$ in Volts (BEMF source).
    pub ph_v: [f32; 3],
    /// Scaled floating-phase terminal voltage in Volts.
    pub ph_float_v: f32,
}

/// Hardware-agnostic PWM-valley (`V0`) current + `Vbus` sampler trait (Option B1/B2).
///
/// Implemented by each platform HAL using its native PWM-to-ADC trigger.
pub trait LowSideFocSampler {
    /// Polls for the latest `V0`-synchronized current and bus-voltage sample without blocking.
    fn poll_foc_sample(&self) -> Option<LowSideFocSampleData>;

    /// Clamps a normalized PWM duty cycle `[0.0, 1.0]` to preserve the `V0` CSA window during HFI.
    fn clamp_hfi_duty(&self, duty: f32) -> f32 {
        duty
    }
}

/// Error returned by [`CsaGainControl::set_gain`] when the requested gain
/// cannot be realised by the hardware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CsaGainError {
    /// The requested V/A gain is outside the amplifier's supported range.
    OutOfRange,
    /// The underlying bus / peripheral write failed.
    WriteFailed,
    /// The amplifier does not support programmable gain.
    Unsupported,
}

/// Hardware-agnostic control for programmable-gain current-sense amplifiers.
///
/// Implemented by internal op-amps configured in PGA mode (e.g.
/// `Stm32G4OpAmp`) and by SPI-configurable gate drivers exposing a CSA gain
/// register (e.g. DRV8316). Auto-ranging commissioning and HFI tuning use
/// this trait to select a gain and read back the realised V/A value.
pub trait CsaGainControl {
    /// Program the amplifier gain in volts per ampere.
    ///
    /// Returns the realised gain in V/A, which may differ from `gain_v_per_a`
    /// when hardware quantises to discrete steps. Implementations must not
    /// allocate and should be idempotent.
    fn set_gain(&mut self, gain_v_per_a: f32) -> Result<f32, CsaGainError>;
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Quantising PGA mock: rounds to whole V/A and rejects gains above 10.
    struct QuantizedPga {
        gain: f32,
    }

    impl CsaGainControl for QuantizedPga {
        fn set_gain(&mut self, gain_v_per_a: f32) -> Result<f32, CsaGainError> {
            if !gain_v_per_a.is_finite() || gain_v_per_a < 0.0 || gain_v_per_a > 10.0 {
                return Err(CsaGainError::OutOfRange);
            }
            self.gain = gain_v_per_a.round();
            Ok(self.gain)
        }
    }

    #[test]
    fn csa_gain_quantizes_and_reports_realized_value() {
        let mut pga = QuantizedPga { gain: 0.0 };
        assert_eq!(pga.set_gain(4.6), Ok(5.0));
        assert_eq!(pga.set_gain(2.2), Ok(2.0));
    }

    #[test]
    fn csa_gain_rejects_out_of_range() {
        let mut pga = QuantizedPga { gain: 1.0 };
        assert_eq!(pga.set_gain(-1.0), Err(CsaGainError::OutOfRange));
        assert_eq!(pga.set_gain(11.0), Err(CsaGainError::OutOfRange));
        assert_eq!(pga.set_gain(f32::NAN), Err(CsaGainError::OutOfRange));
    }
}
