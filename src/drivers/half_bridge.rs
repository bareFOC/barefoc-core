//! Unified half-bridge stage and runtime motor-type modulation.
//!
//! Upstream reference: `source/Arduino-FOC/src/drivers/BLDCDriver3PWM.cpp`,
//! `source/Arduino-FOC/src/drivers/BLDCDriver6PWM.cpp`,
//! `source/Arduino-FOC/src/drivers/StepperDriver4PWM.cpp`, and
//! `source/Arduino-FOC-drivers/src/drivers/dc/DCDriver2PWM.cpp` — the four
//! concrete drivers this stage generalises. A hardware-only gate driver
//! (data-driven preset in `bare-bsp`, e.g. `drv8311h`, `drv8411a`,
//! `generic_3pwm`) is driven through the single [`HalfBridgeStage`] trait;
//! the runtime [`MotorType`](barefoc_registers::MotorType) selects the
//! modulation strategy without recompiling a per-topology runner:
//!
//! - `Bldc` (claims 3 half-bridges): centred sine modulation from DQ voltage
//!   via inverse-Park, `duty = 0.5 ± v_phase / (2 · V_limit)`.
//! - `Dc` (claims 2 half-bridges): centre-aligned complementary H-bridge
//!   `[0.5 + u/2, 0.5 − u/2]` (keeps bootstrap capacitors refreshed); a third
//!   half-bridge on a 3-HB stage is disabled (Hi-Z).
//! - `Stepper` (claims 4 half-bridges): two complementary H-bridges
//!   `[0.5 ± u_a/2, 0.5 ± u_b/2]`.
//! - `None`: every claimed half-bridge of the window is disabled.

use barefoc_registers::MotorType;

/// Clamp a normalised drive effort / duty to `[0, 1]` (non-finite → `0.5`).
fn duty01(v: f32) -> f32 {
    if !v.is_finite() {
        0.5
    } else {
        crate::math::constrain(v, 0.0, 1.0)
    }
}

/// Centre-aligned complementary DC H-bridge duties for normalised effort
/// `u ∈ [-1, 1]`: `[0.5 + u/2, 0.5 − u/2]`.
///
/// Upstream reference: `DCDriver2PWM::setPwm` in
/// `source/Arduino-FOC-drivers/src/drivers/dc/DCDriver2PWM.cpp`.
pub fn dc_hbridge_duties(u: f32) -> [f32; 2] {
    let u = if u.is_finite() {
        crate::math::constrain(u, -1.0, 1.0)
    } else {
        0.0
    };
    [duty01(0.5 + 0.5 * u), duty01(0.5 - 0.5 * u)]
}

/// Two-phase stepper duties for normalised efforts `u_a`/`u_b ∈ [-1, 1]`:
/// `[0.5 + u_a/2, 0.5 − u_a/2, 0.5 + u_b/2, 0.5 − u_b/2]`.
///
/// Upstream reference: `StepperDriver4PWM::setPwm` in
/// `source/Arduino-FOC/src/drivers/StepperDriver4PWM.cpp`.
pub fn stepper_duties(u_a: f32, u_b: f32) -> [f32; 4] {
    let [a0, a1] = dc_hbridge_duties(u_a);
    let [b0, b1] = dc_hbridge_duties(u_b);
    [a0, a1, b0, b1]
}

/// Centred sine-modulation BLDC duties (3 half-bridges) from DQ voltage.
///
/// Inverse-Park (`crate::math::inv_park`, ported from
/// `source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp`) gives the
/// αβ vector; phase voltages are `v_a = α`,
/// `v_b = −α/2 + (√3/2)·β`, `v_c = −α/2 − (√3/2)·β`, and each duty is
/// `0.5 + 0.5 · v_phase / V_limit` clamped to `[0, 1]`. A non-positive or
/// non-finite limit yields neutral `0.5` duties. (The sector-based
/// SpaceVectorPWM branch remains available in `BLDCMotor::set_phase_voltage`.)
pub fn bldc_duties(u_d: f32, u_q: f32, theta_e: f32, voltage_limit: f32) -> [f32; 3] {
    if !voltage_limit.is_finite() || voltage_limit <= 0.0 {
        return [0.5, 0.5, 0.5];
    }
    let ab = crate::math::inv_park(crate::math::DQVoltage { d: u_d, q: u_q }, theta_e);
    let (alpha, beta) = (ab.alpha, ab.beta);
    let half_sqrt3 = 0.5 * crate::math::_SQRT3;
    let va = alpha;
    let vb = -0.5 * alpha + half_sqrt3 * beta;
    let vc = -0.5 * alpha - half_sqrt3 * beta;
    [
        duty01(0.5 + 0.5 * va / voltage_limit),
        duty01(0.5 + 0.5 * vb / voltage_limit),
        duty01(0.5 + 0.5 * vc / voltage_limit),
    ]
}

/// A stage of independently driven half-bridges (`set_duty` + enable/Hi-Z).
///
/// Backed on firmware by the shared generic half-bridge wiring for
/// hardware-only driver presets (see `bare-bsp` driver presets); SPI/UART
/// configurable chips keep their dedicated driver crates.
pub trait HalfBridgeStage {
    /// Number of half-bridge channels on this stage (`0` = indexed STEP/DIR).
    fn half_bridge_count(&self) -> u8;
    /// Set the duty cycle (`0..1`) of half-bridge `hb_idx`; out-of-range
    /// indices are ignored.
    fn set_duty(&mut self, hb_idx: usize, duty_0_to_1: f32);
    /// Enable (`true`) or place in Hi-Z (`false`) half-bridge `hb_idx`.
    fn set_enabled(&mut self, hb_idx: usize, enabled: bool);
}

/// In-memory [`HalfBridgeStage`] recording duties/enables (host tests, SIL
/// simulation, and `barefoc-labwired`); also the reference behaviour for
/// firmware adapters over concrete PWM channels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GenericHalfBridgeStage {
    /// Half-bridge count (≤ 4).
    pub count: u8,
    /// Last duty written per half-bridge index.
    pub duties: [f32; 4],
    /// Last enable state per half-bridge index.
    pub enabled: [bool; 4],
}

impl GenericHalfBridgeStage {
    /// Create a stage with `count` half-bridges (clamped to 4), all duties
    /// neutral (`0.5`) and disabled.
    pub const fn new(count: u8) -> Self {
        let count = if count > 4 { 4 } else { count };
        Self {
            count,
            duties: [0.5; 4],
            enabled: [false; 4],
        }
    }

    /// Current recorded duty of half-bridge `hb_idx` (`0.5` if out of range).
    pub fn duty(&self, hb_idx: usize) -> f32 {
        self.duties.get(hb_idx).copied().unwrap_or(0.5)
    }

    /// Current recorded enable state of half-bridge `hb_idx`.
    pub fn is_enabled(&self, hb_idx: usize) -> bool {
        self.enabled.get(hb_idx).copied().unwrap_or(false)
    }
}

impl HalfBridgeStage for GenericHalfBridgeStage {
    fn half_bridge_count(&self) -> u8 {
        self.count
    }

    fn set_duty(&mut self, hb_idx: usize, duty_0_to_1: f32) {
        if hb_idx < self.count as usize {
            if let Some(d) = self.duties.get_mut(hb_idx) {
                *d = duty01(duty_0_to_1);
            }
        }
    }

    fn set_enabled(&mut self, hb_idx: usize, enabled: bool) {
        if hb_idx < self.count as usize {
            if let Some(e) = self.enabled.get_mut(hb_idx) {
                *e = enabled;
            }
        }
    }
}

/// Drive effort inputs for [`apply_unified_modulation`], tagged by the
/// runtime [`MotorType`] they belong to.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum UnifiedDriveInput {
    /// BLDC DQ voltage + electrical angle + voltage limit.
    Bldc {
        /// Direct-axis voltage `u_d` (V).
        u_d: f32,
        /// Quadrature-axis voltage `u_q` (V).
        u_q: f32,
        /// Electrical rotor angle θ_e (rad).
        theta_e: f32,
        /// Phase-voltage limit (V); duties saturate at this amplitude.
        voltage_limit: f32,
    },
    /// DC centre-aligned H-bridge effort `u ∈ [-1, 1]`.
    Dc {
        /// Normalised H-bridge effort.
        u: f32,
    },
    /// 2-phase stepper efforts `u_a`, `u_b ∈ [-1, 1]`.
    Stepper {
        /// Phase-A H-bridge effort.
        u_a: f32,
        /// Phase-B H-bridge effort.
        u_b: f32,
    },
    /// Channel disabled: the claimed window is placed in Hi-Z.
    None,
}

impl UnifiedDriveInput {
    /// The [`MotorType`] this input drives.
    pub const fn motor_type(&self) -> MotorType {
        match self {
            Self::Bldc { .. } => MotorType::Bldc,
            Self::Dc { .. } => MotorType::Dc,
            Self::Stepper { .. } => MotorType::Stepper,
            Self::None => MotorType::None,
        }
    }
}

/// Apply unified [`MotorType`] modulation to the half-bridge window starting
/// at `base_hb` on `stage`.
///
/// Returns `false` (writing nothing) when the stage has fewer half-bridges
/// than the motor type claims (`Bldc` 3, `Dc` 2, `Stepper` 4). For `Dc` on a
/// larger stage, half-bridges beyond the claimed pair within the window are
/// disabled (Hi-Z) so an unused third half-bridge never drives. Claimed
/// half-bridges are enabled before their duties are written.
pub fn apply_unified_modulation<S: HalfBridgeStage>(
    stage: &mut S,
    base_hb: usize,
    input: UnifiedDriveInput,
) -> bool {
    let ty = input.motor_type();
    let claim = ty.half_bridge_claim() as usize;
    let available = stage.half_bridge_count() as usize;
    if base_hb + claim > available {
        return false;
    }
    // Disable the rest of a 4-wide window first (Hi-Z for the unused third
    // half-bridge of a DC motor on a 3-HB stage, and every leg for None).
    let window = 4usize.min(available - base_hb);
    for i in 0..window {
        stage.set_enabled(base_hb + i, false);
    }
    match input {
        UnifiedDriveInput::None => true,
        UnifiedDriveInput::Dc { u } => {
            let [d0, d1] = dc_hbridge_duties(u);
            for (i, d) in [d0, d1].iter().enumerate() {
                stage.set_enabled(base_hb + i, true);
                stage.set_duty(base_hb + i, *d);
            }
            true
        }
        UnifiedDriveInput::Bldc {
            u_d,
            u_q,
            theta_e,
            voltage_limit,
        } => {
            for (i, d) in bldc_duties(u_d, u_q, theta_e, voltage_limit).iter().enumerate() {
                stage.set_enabled(base_hb + i, true);
                stage.set_duty(base_hb + i, *d);
            }
            true
        }
        UnifiedDriveInput::Stepper { u_a, u_b } => {
            for (i, d) in stepper_duties(u_a, u_b).iter().enumerate() {
                stage.set_enabled(base_hb + i, true);
                stage.set_duty(base_hb + i, *d);
            }
            true
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dc_hbridge_is_centre_aligned_and_complementary() {
        assert_eq!(dc_hbridge_duties(0.0), [0.5, 0.5]);
        assert_eq!(dc_hbridge_duties(1.0), [1.0, 0.0]);
        assert_eq!(dc_hbridge_duties(-1.0), [0.0, 1.0]);
        assert_eq!(dc_hbridge_duties(0.5), [0.75, 0.25]);
        // Out-of-range effort saturates; non-finite degrades to neutral.
        assert_eq!(dc_hbridge_duties(9.0), [1.0, 0.0]);
        assert_eq!(dc_hbridge_duties(f32::NAN), [0.5, 0.5]);
    }

    #[test]
    fn stepper_duties_pair_two_hbridges() {
        assert_eq!(stepper_duties(1.0, -1.0), [1.0, 0.0, 0.0, 1.0]);
        assert_eq!(stepper_duties(0.0, 0.0), [0.5; 4]);
    }

    #[test]
    fn bldc_duties_centred_sine() {
        // Zero voltage → neutral duties; bad limit → neutral.
        assert_eq!(bldc_duties(0.0, 0.0, 1.0, 5.0), [0.5, 0.5, 0.5]);
        assert_eq!(bldc_duties(1.0, 1.0, 0.0, 0.0), [0.5, 0.5, 0.5]);
        // u_d at limit, theta=0 → alpha=limit → phase A saturates high.
        let d = bldc_duties(5.0, 0.0, 0.0, 5.0);
        assert!((d[0] - 1.0).abs() < 1e-6, "phase A duty {}", d[0]);
        assert!((d[1] - 0.25).abs() < 1e-6, "phase B duty {}", d[1]);
        assert!((d[2] - 0.25).abs() < 1e-6, "phase C duty {}", d[2]);
        // All duties stay in [0,1] across angles/efforts.
        for i in 0..16 {
            let theta = i as f32 * 0.3927;
            for d in bldc_duties(3.0, 2.0, theta, 5.0) {
                assert!((0.0..=1.0).contains(&d));
            }
        }
    }

    #[test]
    fn dc_on_3hb_stage_hizs_third_half_bridge() {
        let mut stage = GenericHalfBridgeStage::new(3);
        let ok = apply_unified_modulation(&mut stage, 0, UnifiedDriveInput::Dc { u: 1.0 });
        assert!(ok);
        assert!(stage.is_enabled(0) && stage.is_enabled(1));
        assert!(!stage.is_enabled(2), "third half-bridge must be Hi-Z");
        assert_eq!((stage.duty(0), stage.duty(1)), (1.0, 0.0));
    }

    #[test]
    fn stepper_requires_four_half_bridges() {
        let mut stage = GenericHalfBridgeStage::new(3);
        assert!(!apply_unified_modulation(
            &mut stage,
            0,
            UnifiedDriveInput::Stepper { u_a: 0.5, u_b: -0.5 }
        ));
        let mut stage4 = GenericHalfBridgeStage::new(4);
        assert!(apply_unified_modulation(
            &mut stage4,
            0,
            UnifiedDriveInput::Stepper { u_a: 0.5, u_b: -0.5 }
        ));
        assert_eq!(
            [stage4.duty(0), stage4.duty(1), stage4.duty(2), stage4.duty(3)],
            [0.75, 0.25, 0.25, 0.75]
        );
        assert!(stage4.enabled.iter().all(|e| *e));
    }

    #[test]
    fn bldc_and_none_modulation() {
        let mut stage = GenericHalfBridgeStage::new(3);
        assert!(apply_unified_modulation(
            &mut stage,
            0,
            UnifiedDriveInput::Bldc {
                u_d: 0.0,
                u_q: 0.0,
                theta_e: 0.0,
                voltage_limit: 5.0,
            }
        ));
        assert!(stage.enabled[..3].iter().all(|e| *e));
        assert!(apply_unified_modulation(&mut stage, 0, UnifiedDriveInput::None));
        assert!(stage.enabled.iter().all(|e| !*e));
        // Window base offset honours stage bounds.
        let mut stage = GenericHalfBridgeStage::new(4);
        assert!(!apply_unified_modulation(
            &mut stage,
            2,
            UnifiedDriveInput::Bldc {
                u_d: 0.0,
                u_q: 0.0,
                theta_e: 0.0,
                voltage_limit: 5.0,
            }
        ));
    }

    #[test]
    fn generic_stage_clamps_count_and_ignores_oob() {
        let mut stage = GenericHalfBridgeStage::new(9);
        assert_eq!(stage.half_bridge_count(), 4);
        stage.set_duty(7, 1.0);
        stage.set_enabled(7, true);
        assert_eq!(stage.duty(7), 0.5);
        assert!(!stage.is_enabled(7));
    }
}
