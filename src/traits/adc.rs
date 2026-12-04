//! # traits::adc — ADC pin abstraction
//!
//! Provides a minimal `AdcPin` trait for reading raw ADC values.
//! This trait is used by the `current_sense` module to abstract
//! hardware-specific ADC reads while remaining `#![no_std]` compliant.
//!
//! Per `PORTING_GUIDELINES.md`, this follows the same monomorphization
//! pattern as `embedded-hal` traits (Pattern 1), ensuring zero-cost
//! abstraction and allowing the compiler to inline the `read` call.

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
