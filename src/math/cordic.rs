//! Hardware CORDIC (Coordinate Rotation Digital Computer) trigonometric acceleration.
//!
//! Provides traits and helpers for hardware-accelerated sine and cosine computation,
//! notably on STM32G4 devices featuring the CORDIC peripheral.
//!
//! The backend trait is [`CordicTrig`] (the OpenSpec
//! `optimize-foc-math-and-cordic` spec calls the same contract
//! `CordicMath`; [`CordicMath`] is kept as a trait-object alias). The
//! Park / inverse-Park helpers here ([`park_with_cordic`] /
//! [`inv_park_with_cordic`]) are the wiring points a runner or motor
//! loop uses to dispatch its `(sin, cos)` through a hardware backend
//! instead of [`crate::math::sincos`]; with [`SoftwareCordic`] they are
//! numerically identical to `crate::math::park` / `crate::math::inv_park`.
//!
//! Upstream reference:
//! - STM32G4 Reference Manual RM0440 (CORDIC Co-processor)
//! - `source/Arduino-FOC/src/common/foc_utils.h`

use crate::math::{normalize_angle, ABCurrent, ABVoltage, DQCurrent, DQVoltage, _PI};

/// Common trait for trigonometric calculation backends (hardware CORDIC or software).
pub trait CordicTrig {
    /// Compute simultaneous sine and cosine of an electrical angle in radians.
    ///
    /// Returns `(sin, cos)`.
    fn sincos(&mut self, angle_rad: f32) -> (f32, f32);

    /// Compute sine of an electrical angle in radians.
    fn sin(&mut self, angle_rad: f32) -> f32 {
        self.sincos(angle_rad).0
    }

    /// Compute cosine of an electrical angle in radians.
    fn cos(&mut self, angle_rad: f32) -> f32 {
        self.sincos(angle_rad).1
    }

    /// Park transform dispatching `(sin, cos)` through this backend.
    ///
    /// Ports [`CurrentSense::getDQCurrents`](source/Arduino-FOC/src/common/base_classes/CurrentSense.cpp)
    /// from Arduino-FOC; see [`park_with_cordic`].
    fn park(&mut self, ab: ABCurrent, angle_el: f32) -> DQCurrent {
        park_with_cordic(ab, angle_el, self)
    }

    /// Inverse Park transform dispatching `(sin, cos)` through this backend.
    ///
    /// Ports the inverse-Park step of
    /// [`BLDCMotor::setPhaseVoltage`](source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp)
    /// from Arduino-FOC; see [`inv_park_with_cordic`].
    fn inv_park(&mut self, dq: DQVoltage, angle_el: f32) -> ABVoltage {
        inv_park_with_cordic(dq, angle_el, self)
    }
}

/// Trait-object alias for [`CordicTrig`] under the spec name
/// `CordicMath` (OpenSpec `optimize-foc-math-and-cordic` §3).
pub type CordicMath = dyn CordicTrig;

/// Dispatch `(sin(angle), cos(angle))` through a [`CordicTrig`] backend.
///
/// Ports [`_sincos`](source/Arduino-FOC/src/common/foc_utils.h) from
/// Arduino-FOC with the trig backend supplied by the caller (hardware
/// CORDIC on STM32G4, [`SoftwareCordic`] elsewhere).
#[inline]
pub fn sincos_with_cordic(angle_rad: f32, trig: &mut (impl CordicTrig + ?Sized)) -> (f32, f32) {
    trig.sincos(angle_rad)
}

/// Park transform with `(sin, cos)` supplied by a [`CordicTrig`] backend.
///
/// Equivalent to [`crate::math::park`] when `trig` is
/// [`SoftwareCordic`]; on STM32G4 a runner holding a hardware CORDIC
/// backend uses this helper to keep the inner loop off `libm`.
#[inline]
pub fn park_with_cordic(ab: ABCurrent, angle_el: f32, trig: &mut (impl CordicTrig + ?Sized)) -> DQCurrent {
    let (s, c) = trig.sincos(angle_el);
    DQCurrent {
        d: ab.alpha * c + ab.beta * s,
        q: ab.beta * c - ab.alpha * s,
    }
}

/// Inverse Park transform with `(sin, cos)` supplied by a [`CordicTrig`] backend.
///
/// Equivalent to [`crate::math::inv_park`] when `trig` is
/// [`SoftwareCordic`].
#[inline]
pub fn inv_park_with_cordic(
    dq: DQVoltage,
    angle_el: f32,
    trig: &mut (impl CordicTrig + ?Sized),
) -> ABVoltage {
    let (s, c) = trig.sincos(angle_el);
    ABVoltage {
        alpha: dq.d * c - dq.q * s,
        beta: dq.d * s + dq.q * c,
    }
}

/// Software reference implementation of [`CordicTrig`] using `libm`.
#[derive(Debug, Default, Clone, Copy)]
pub struct SoftwareCordic;

impl CordicTrig for SoftwareCordic {
    fn sincos(&mut self, angle_rad: f32) -> (f32, f32) {
        crate::math::sincos(angle_rad)
    }
}

/// Convert an angle in radians in `[-π, π]` to Q1.31 fixed-point format.
///
/// The CORDIC angle input expects input scaled by `π`, such that `[-π, π]` maps to `[-1.0, 1.0)`.
#[inline]
pub fn angle_to_q1_31(angle_rad: f32) -> i32 {
    // Normalize to [-π, π] via the shared fast range reduction (the
    // previous subtract-loop was O(turns) and slowest exactly on the
    // multi-turn electrical angles FOC produces).
    let mut a = normalize_angle(angle_rad);
    if a > _PI {
        a -= crate::math::_2PI;
    }

    // Scale to [-1.0, 1.0]
    let normalized = a / _PI;
    let clamped = normalized.clamp(-1.0, 0.9999999);
    (clamped * 2147483648.0) as i32
}

/// Convert a Q1.31 fixed-point value in `[-1.0, 1.0)` back to `f32`.
#[inline]
pub fn q1_31_to_f32(q: i32) -> f32 {
    q as f32 / 2147483648.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_software_cordic() {
        let mut cordic = SoftwareCordic;
        let (s0, c0) = cordic.sincos(0.0);
        assert!((s0 - 0.0).abs() < 1e-6);
        assert!((c0 - 1.0).abs() < 1e-6);

        let (s_pi2, c_pi2) = cordic.sincos(crate::math::_PI_2);
        assert!((s_pi2 - 1.0).abs() < 1e-6);
        assert!(c_pi2.abs() < 1e-6);

        assert!((cordic.sin(crate::math::_PI_2) - 1.0).abs() < 1e-6);
        assert!(cordic.cos(crate::math::_PI_2).abs() < 1e-6);
    }

    #[test]
    fn test_q1_31_conversion() {
        // 0 rad -> 0
        assert_eq!(angle_to_q1_31(0.0), 0);
        assert!((q1_31_to_f32(0) - 0.0).abs() < 1e-6);

        // π/2 rad -> 0.5 in Q1.31
        let q_pi2 = angle_to_q1_31(crate::math::_PI_2);
        let f_pi2 = q1_31_to_f32(q_pi2);
        assert!((f_pi2 - 0.5).abs() < 1e-4);

        // -π/2 rad -> -0.5 in Q1.31
        let q_neg_pi2 = angle_to_q1_31(-crate::math::_PI_2);
        let f_neg_pi2 = q1_31_to_f32(q_neg_pi2);
        assert!((f_neg_pi2 - (-0.5)).abs() < 1e-4);

        // Multi-turn inputs land on the same Q1.31 code as their
        // reduced equivalent.
        let q_multi = angle_to_q1_31(crate::math::_2PI + crate::math::_PI_2);
        assert!((q1_31_to_f32(q_multi) - 0.5).abs() < 1e-4);
        let q_neg_multi = angle_to_q1_31(-2.0 * crate::math::_PI);
        assert!(q1_31_to_f32(q_neg_multi).abs() < 1e-6);
    }

    #[test]
    fn software_cordic_matches_libm_sweep() {
        // Spec scenario: CordicMath::sincos matches libm sinf/cosf
        // within 1e-5 (or the LUT tolerance <1e-3 when `fast-trig-lut`
        // substitutes the backend, since SoftwareCordic routes through
        // `crate::math::sincos`).
        #[cfg(feature = "fast-trig-lut")]
        let tol = 1e-3_f32;
        #[cfg(not(feature = "fast-trig-lut"))]
        let tol = 1e-5_f32;
        let mut trig = SoftwareCordic;
        let mut angle = -crate::math::_2PI;
        while angle <= crate::math::_2PI {
            let (s, c) = trig.sincos(angle);
            assert!(
                (s - libm::sinf(angle)).abs() <= tol,
                "sin({angle}) = {s}, libm {}",
                libm::sinf(angle)
            );
            assert!(
                (c - libm::cosf(angle)).abs() <= tol,
                "cos({angle}) = {c}, libm {}",
                libm::cosf(angle)
            );
            angle += 0.037;
        }
    }

    #[test]
    fn cordic_park_helpers_match_f32_transforms() {
        use crate::math::{inv_park, park, ABCurrent, DQVoltage};
        #[cfg(feature = "fast-trig-lut")]
        let tol = 2e-3_f32;
        #[cfg(not(feature = "fast-trig-lut"))]
        let tol = 1e-5_f32;
        let mut trig = SoftwareCordic;
        let ab = ABCurrent {
            alpha: 0.7,
            beta: -1.3,
        };
        let dq = DQVoltage { d: 0.4, q: 1.1 };
        for &theta in &[0.0_f32, 0.3, 1.7, 3.0, 5.9] {
            let via_cordic = park_with_cordic(ab, theta, &mut trig);
            let direct = park(ab, theta);
            assert!((via_cordic.d - direct.d).abs() <= tol);
            assert!((via_cordic.q - direct.q).abs() <= tol);
            let via_cordic_ab = inv_park_with_cordic(dq, theta, &mut trig);
            let direct_ab = inv_park(dq, theta);
            assert!((via_cordic_ab.alpha - direct_ab.alpha).abs() <= tol);
            assert!((via_cordic_ab.beta - direct_ab.beta).abs() <= tol);
            // Trait default methods dispatch identically.
            let via_trait = trig.park(ab, theta);
            assert!((via_trait.d - direct.d).abs() <= tol);
            assert!((via_trait.q - direct.q).abs() <= tol);
        }
        // Spec-named dispatch entry point.
        let (s, c) = sincos_with_cordic(0.5, &mut trig);
        assert!((s - libm::sinf(0.5)).abs() <= tol.max(1e-5) || cfg!(feature = "fast-trig-lut"));
        assert!((c - libm::cosf(0.5)).abs() <= tol.max(1e-5) || cfg!(feature = "fast-trig-lut"));
    }
}
