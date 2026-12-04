//! # current_sense::dc — selectable DC current-sense wrapper
//!
//! Extracted from `bareFOC/src/runners/board.rs` so board runners and library
//! consumers share one DC current-sense enum.
//!
//! Upstream reference:
//! [`DCMotor.cpp`](source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp).

#![allow(non_camel_case_types)]

use crate::common::time::Clock;
use crate::current_sense::current_mirror::CurrentMirrorSense;
use crate::math::PhaseCurrent;
use crate::motor::dc::DummyCurrentSense;
use crate::traits::adc::AdcPin;
use crate::traits::current_sense::{CurrentSense, CurrentSenseBase};

/// DC current-sense backend: a current mirror (`IPROPI`/`ISENS`) or a dummy.
///
/// The enum keeps the concrete ADC pin and clock generic so the same wrapper
/// works across STM32, RP2040, ESP32, and host tests.
pub enum DcCurrentSense<P, C>
where
    P: AdcPin,
    C: Clock,
{
    /// Current mirror with external sense resistor.
    Mirror(CurrentMirrorSense<P, C>),
    /// No current sensing available.
    Dummy(DummyCurrentSense),
}

impl<P, C> DcCurrentSense<P, C>
where
    P: AdcPin,
    C: Clock,
{
    /// Returns `true` when a physical current-sense backend is attached.
    pub fn has_current_sense(&self) -> bool {
        matches!(self, Self::Mirror(_))
    }

    /// Read the raw unsigned current magnitude in Amperes.
    pub fn get_current_magnitude(&mut self) -> f32 {
        match self {
            Self::Mirror(cs) => cs.get_current_magnitude(),
            Self::Dummy(_) => 0.0,
        }
    }
}

impl<P, C> CurrentSense for DcCurrentSense<P, C>
where
    P: AdcPin,
    C: Clock,
{
    type Error = ();

    fn base(&self) -> &CurrentSenseBase {
        match self {
            Self::Mirror(cs) => cs.base(),
            Self::Dummy(cs) => cs.base(),
        }
    }

    fn base_mut(&mut self) -> &mut CurrentSenseBase {
        match self {
            Self::Mirror(cs) => cs.base_mut(),
            Self::Dummy(cs) => cs.base_mut(),
        }
    }

    fn init(&mut self) -> Result<(), Self::Error> {
        match self {
            Self::Mirror(cs) => cs.init().map_err(|_| ()),
            Self::Dummy(cs) => cs.init().map_err(|_| ()),
        }
    }

    fn get_phase_currents(&mut self) -> PhaseCurrent {
        match self {
            Self::Mirror(cs) => cs.get_phase_currents(),
            Self::Dummy(cs) => cs.get_phase_currents(),
        }
    }

    fn set_sign(&mut self, sign: f32) {
        if let Self::Mirror(cs) = self {
            CurrentSense::set_sign(cs, sign);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::time::mock::MockClock;

    struct MockAdcPin(u16);

    impl AdcPin for MockAdcPin {
        fn read(&mut self) -> u16 {
            self.0
        }
    }

    fn mirror() -> DcCurrentSense<MockAdcPin, MockClock> {
        DcCurrentSense::Mirror(CurrentMirrorSense::new(
            MockAdcPin(1000),
            200.0,
            1500.0,
            3.3,
            12,
        ))
    }

    #[test]
    fn mirror_reports_present_and_dummy_does_not() {
        let mut present = mirror();
        assert!(present.has_current_sense());
        assert!(present.get_current_magnitude() > 0.0);

        let mut dummy = DcCurrentSense::<MockAdcPin, MockClock>::Dummy(DummyCurrentSense::new());
        assert!(!dummy.has_current_sense());
        assert_eq!(dummy.get_current_magnitude(), 0.0);
    }

    #[test]
    fn positive_sign_keeps_mirror_current_positive() {
        let mut cs = mirror();
        cs.set_sign(1.0);
        let current = cs.get_phase_currents();
        assert!(current.a > 0.0);
        assert_eq!(current.b, 0.0);
        assert_eq!(current.c, 0.0);
    }

    #[test]
    fn negative_sign_inverts_mirror_current() {
        let mut cs = mirror();
        cs.set_sign(-1.0);
        let current = cs.get_phase_currents();
        assert!(current.a < 0.0);
    }

    #[test]
    fn zero_sign_is_treated_as_positive() {
        let mut cs = mirror();
        cs.set_sign(0.0);
        let current = cs.get_phase_currents();
        assert!(current.a > 0.0);
    }
}
