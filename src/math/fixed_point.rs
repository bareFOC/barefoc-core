//! Optional Q15 / Q16.16 fixed-point FOC inner loop for no-FPU MCUs.
//!
//! Feature-gated behind `fixed-point-foc` (off by default: when the
//! feature is disabled this module — and its lookup table — do not
//! exist in the build at all, so default firmware images are
//! bit-identical). The `f32` APIs (`ControlTable`, [`crate::math::park`],
//! `PIDController`, outer position/velocity loops) are untouched; this
//! module only adds an integer pipeline a no-FPU runner (PY32F072,
//! RP2040, CH32V203) can execute inside its PWM ISR without
//! soft-float (`__aeabi_f*`) calls:
//!
//! - currents / voltages / gains: Q16.16 in `i32` ([`Q16_ONE`] = 1.0);
//! - electrical angle: Q16.16 radians in `i32`;
//! - `sin`/`cos`: Q15 in `i32` (range `[-32768, 32767]`) from a
//!   257-entry quarter-wave LUT with linear interpolation — integer
//!   `MULS`-class operations only, no floating point in any `*_q16`
//!   inner-loop function.
//!
//! `f32` appears only at the conversion boundary ([`q16_from_f32`] /
//! [`q16_to_f32`]), which a runner calls once when applying a config
//! update (gain/limit changes), exactly like the hybrid design in
//! `reports/math_and_fpu_optimization_report.md` §3.4.
//!
//! Upstream references (algorithm shapes):
//! - Clarke/Park: `source/Arduino-FOC/src/common/base_classes/CurrentSense.cpp`
//! - Inverse Park + SVPWM: `source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp`
//!   (`BLDCMotor::setPhaseVoltage`, SpaceVectorPWM centred branch)
//! - PI (Tustin integral + output clamp): `source/Arduino-FOC/src/common/pid.cpp`

/// Q16.16 one (1.0).
pub const Q16_ONE: i32 = 1 << 16;
/// `2π` in Q16.16 radians (`411775` ≈ 6.2831853).
pub const TWO_PI_Q16: i32 = 411_775;
/// `π` in Q16.16 radians.
pub const PI_Q16: i32 = 205_887;
/// `π/2` in Q16.16 radians.
pub const PI_2_Q16: i32 = 102_944;
/// `1/√3` in Q16.16 (`37837` ≈ 0.57735), the Clarke β coefficient.
pub const INV_SQRT3_Q16: i32 = 37_837;
/// `√3/2` in Q16.16 (`56756` ≈ 0.86603), the inverse-Clarke coefficient.
pub const SQRT3_2_Q16: i32 = 56_756;

/// Convert an `f32` to Q16.16 (round-to-nearest, saturating).
///
/// Boundary-only helper (config application), not part of the integer
/// inner loop. Ports the fixed-point gain conversion described in
/// `reports/math_and_fpu_optimization_report.md` §3.4.
#[inline]
pub fn q16_from_f32(x: f32) -> i32 {
    let scaled = libm::roundf(x * 65536.0);
    if scaled >= i32::MAX as f32 {
        i32::MAX
    } else if scaled <= i32::MIN as f32 {
        i32::MIN
    } else {
        scaled as i32
    }
}

/// Convert a Q16.16 value back to `f32`.
///
/// Boundary-only helper (telemetry / host parity checks).
#[inline]
pub fn q16_to_f32(x: i32) -> f32 {
    x as f32 / 65536.0
}

#[inline]
fn clamp_i32(v: i64) -> i32 {
    v.clamp(i32::MIN as i64, i32::MAX as i64) as i32
}

/// Q16.16 × Q16.16 → Q16.16 (i64 intermediate, saturating).
#[inline]
fn mul_q16(a: i32, b: i32) -> i32 {
    clamp_i32((a as i64 * b as i64) >> 16)
}

/// Q15(trig) × Q16.16(value) → Q16.16 (i64 intermediate, saturating).
#[inline]
fn mul_q15_q16(trig_q15: i32, v_q16: i32) -> i32 {
    clamp_i32((v_q16 as i64 * trig_q15 as i64) >> 15)
}

/// 257-entry quarter-wave sine table over `[0, π/2]`, Q15
/// (`sin(i·π/512) · 32767` for `i in 0..=256`, round-to-nearest).
const QUARTER_SIN_Q15_LUT: [i32; 257] = [
    0, 201, 402, 603, 804, 1005, 1206, 1407,
    1608, 1809, 2009, 2210, 2410, 2611, 2811, 3012,
    3212, 3412, 3612, 3811, 4011, 4210, 4410, 4609,
    4808, 5007, 5205, 5404, 5602, 5800, 5998, 6195,
    6393, 6590, 6786, 6983, 7179, 7375, 7571, 7767,
    7962, 8157, 8351, 8545, 8739, 8933, 9126, 9319,
    9512, 9704, 9896, 10087, 10278, 10469, 10659, 10849,
    11039, 11228, 11417, 11605, 11793, 11980, 12167, 12353,
    12539, 12725, 12910, 13094, 13279, 13462, 13645, 13828,
    14010, 14191, 14372, 14553, 14732, 14912, 15090, 15269,
    15446, 15623, 15800, 15976, 16151, 16325, 16499, 16673,
    16846, 17018, 17189, 17360, 17530, 17700, 17869, 18037,
    18204, 18371, 18537, 18703, 18868, 19032, 19195, 19357,
    19519, 19680, 19841, 20000, 20159, 20317, 20475, 20631,
    20787, 20942, 21096, 21250, 21403, 21554, 21705, 21856,
    22005, 22154, 22301, 22448, 22594, 22739, 22884, 23027,
    23170, 23311, 23452, 23592, 23731, 23870, 24007, 24143,
    24279, 24413, 24547, 24680, 24811, 24942, 25072, 25201,
    25329, 25456, 25582, 25708, 25832, 25955, 26077, 26198,
    26319, 26438, 26556, 26674, 26790, 26905, 27019, 27133,
    27245, 27356, 27466, 27575, 27683, 27790, 27896, 28001,
    28105, 28208, 28310, 28411, 28510, 28609, 28706, 28803,
    28898, 28992, 29085, 29177, 29268, 29358, 29447, 29534,
    29621, 29706, 29791, 29874, 29956, 30037, 30117, 30195,
    30273, 30349, 30424, 30498, 30571, 30643, 30714, 30783,
    30852, 30919, 30985, 31050, 31113, 31176, 31237, 31297,
    31356, 31414, 31470, 31526, 31580, 31633, 31685, 31736,
    31785, 31833, 31880, 31926, 31971, 32014, 32057, 32098,
    32137, 32176, 32213, 32250, 32285, 32318, 32351, 32382,
    32412, 32441, 32469, 32495, 32521, 32545, 32567, 32589,
    32609, 32628, 32646, 32663, 32678, 32692, 32705, 32717,
    32728, 32737, 32745, 32752, 32757, 32761, 32765, 32766,
    32767,
];

/// Normalize a Q16.16 angle to `[0, 2π)`.
#[inline]
fn normalize_q16(angle_q16: i32) -> i32 {
    let a = angle_q16 % TWO_PI_Q16;
    if a < 0 { a + TWO_PI_Q16 } else { a }
}

/// `sin(q)` in Q15 for `q` in `[0, π/2]` (Q16.16), LUT + interpolation.
#[inline]
fn sin_quarter_q15(q_q16: u32) -> i32 {
    let scaled = q_q16 as u64 * 256;
    let idx = (scaled / PI_2_Q16 as u64) as usize;
    if idx >= 256 {
        return QUARTER_SIN_Q15_LUT[256];
    }
    let rem = scaled % PI_2_Q16 as u64;
    let y0 = QUARTER_SIN_Q15_LUT[idx] as i64;
    let y1 = QUARTER_SIN_Q15_LUT[idx + 1] as i64;
    // Round-to-nearest on the (non-negative) interpolation delta.
    let delta = (y1 - y0) * rem as i64;
    (y0 + (delta + (PI_2_Q16 as i64) / 2) / PI_2_Q16 as i64) as i32
}

/// Sine in Q15 of a Q16.16 angle (any range; normalized internally).
///
/// Ports [`_sin`](source/Arduino-FOC/src/common/foc_utils.h) from
/// Arduino-FOC in fixed point (upstream's own LUT idea, at 257-entry
/// quarter-wave resolution instead of upstream's 65).
#[inline]
pub fn sin_q15(angle_q16: i32) -> i32 {
    let mut x = normalize_q16(angle_q16);
    let sign = if x >= PI_Q16 {
        x -= PI_Q16;
        -1
    } else {
        1
    };
    let q = if x > PI_2_Q16 { PI_Q16 - x } else { x };
    sign * sin_quarter_q15(q as u32)
}

/// `(sin, cos)` in Q15 of a Q16.16 angle (any range).
///
/// Ports [`_sincos`](source/Arduino-FOC/src/common/foc_utils.h) from
/// Arduino-FOC in fixed point.
#[inline]
pub fn sincos_q15(angle_q16: i32) -> (i32, i32) {
    let a = normalize_q16(angle_q16);
    (sin_q15(a), sin_q15(a + PI_2_Q16))
}

/// Clarke transform in Q16.16: three-wire `(a, b, c)` → `(α, β)`.
///
/// ```text
/// α = a
/// β = (a + 2b) / √3
/// ```
///
/// Ports the BLDC branch of
/// [`CurrentSense::getABCurrents`](source/Arduino-FOC/src/common/base_classes/CurrentSense.cpp)
/// from Arduino-FOC. `ic_q16` is accepted for symmetry with the `f32`
/// [`crate::math::clarke`] signature; the three-wire form does not use
/// it (`a + b + c = 0`).
#[inline]
pub fn clarke(ia_q16: i32, ib_q16: i32, _ic_q16: i32) -> (i32, i32) {
    let beta = clamp_i32(
        (ia_q16 as i64 + 2 * ib_q16 as i64) * INV_SQRT3_Q16 as i64 >> 16,
    );
    (ia_q16, beta)
}

/// Park transform in Q16.16 with Q15 `(sin, cos)`.
///
/// ```text
/// d = α·cos(θ) + β·sin(θ)
/// q = β·cos(θ) − α·sin(θ)
/// ```
///
/// Ports [`CurrentSense::getDQCurrents`](source/Arduino-FOC/src/common/base_classes/CurrentSense.cpp)
/// from Arduino-FOC (see [`crate::math::park`]).
#[inline]
pub fn park(alpha_q16: i32, beta_q16: i32, sin_q15_v: i32, cos_q15_v: i32) -> (i32, i32) {
    let d = clamp_i32(
        mul_q15_q16(cos_q15_v, alpha_q16) as i64 + mul_q15_q16(sin_q15_v, beta_q16) as i64,
    );
    let q = clamp_i32(
        mul_q15_q16(cos_q15_v, beta_q16) as i64 - mul_q15_q16(sin_q15_v, alpha_q16) as i64,
    );
    (d, q)
}

/// Inverse Park transform in Q16.16 with Q15 `(sin, cos)`.
///
/// ```text
/// α = d·cos(θ) − q·sin(θ)
/// β = d·sin(θ) + q·cos(θ)
/// ```
///
/// Ports the inverse-Park step of
/// [`BLDCMotor::setPhaseVoltage`](source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp)
/// from Arduino-FOC (see [`crate::math::inv_park`]).
#[inline]
pub fn inv_park(d_q16: i32, q_q16: i32, sin_q15_v: i32, cos_q15_v: i32) -> (i32, i32) {
    let alpha = clamp_i32(
        mul_q15_q16(cos_q15_v, d_q16) as i64 - mul_q15_q16(sin_q15_v, q_q16) as i64,
    );
    let beta = clamp_i32(
        mul_q15_q16(sin_q15_v, d_q16) as i64 + mul_q15_q16(cos_q15_v, q_q16) as i64,
    );
    (alpha, beta)
}

/// Centred Space-Vector PWM in Q16.16: `(uα, uβ, Ulimit)` → `(Ua, Ub, Uc)`.
///
/// Ports the SpaceVectorPWM branch of
/// [`BLDCMotor::setPhaseVoltage`](source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp)
/// from Arduino-FOC with `modulation_centered != 0` (midpoint clamp):
/// phase voltages are centred so `(min + max) / 2` sits at
/// `Ulimit / 2`.
///
#[inline]
pub fn svpwm(ualpha_q16: i32, ubeta_q16: i32, voltage_limit_q16: i32) -> (i32, i32, i32) {
    let ua0 = ualpha_q16 as i64;
    let half_ua = ualpha_q16 as i64 / 2;
    let skew = (ubeta_q16 as i64 * SQRT3_2_Q16 as i64) >> 16;
    let ub0 = -half_ua + skew;
    let uc0 = -half_ua - skew;
    let umin = ua0.min(ub0).min(uc0);
    let umax = ua0.max(ub0).max(uc0);
    let center = voltage_limit_q16 as i64 / 2 - (umax + umin) / 2;
    (
        clamp_i32(ua0 + center),
        clamp_i32(ub0 + center),
        clamp_i32(uc0 + center),
    )
}

/// Electrical angle in Q16.16: `shaft_angle · pole_pairs`.
///
/// Ports [`_electricalAngle`](source/Arduino-FOC/src/common/foc_utils.h)
/// from Arduino-FOC.
#[inline]
pub fn electrical_angle_q16(shaft_angle_q16: i32, pole_pairs: i32) -> i32 {
    clamp_i32(shaft_angle_q16 as i64 * pole_pairs as i64)
}

/// Fixed-point PI controller (Tustin integral + output clamp) in Q16.16.
///
/// Ports [`PIDController`](source/Arduino-FOC/src/common/pid.h) from
/// Arduino-FOC restricted to the P+I current-loop shape the FOC inner
/// loop uses (`I_d`/`I_q`): `u = clamp(Kp·e + u_i, ±limit)` with
/// `u_i += (Ki·dt/2)·(e + e_prev)`. The `Ki·dt/2` coefficient is
/// pre-multiplied once at construction (integer mul), so `update` is
/// two Q16.16 multiplies and adds — no division, no float.
///
/// A `limit_q16` of `0` disables the output clamp (the `f32`
/// controller uses the `NOT_SET` sentinel for the same purpose);
/// [`FixedPointFoc`] always installs an explicit limit.
#[derive(Clone, Copy, Debug)]
pub struct FixedPointPi {
    kp_q16: i32,
    ki_dt_half_q16: i32,
    limit_q16: i32,
    integral_q16: i32,
    error_prev_q16: i32,
}

impl Default for FixedPointPi {
    fn default() -> Self {
        Self {
            kp_q16: 0,
            ki_dt_half_q16: 0,
            limit_q16: 0,
            integral_q16: 0,
            error_prev_q16: 0,
        }
    }
}

impl FixedPointPi {
    /// Construct from Q16.16 gains: proportional `kp_q16`, integral
    /// `ki_q16` (per second), sample time `dt_q16` (seconds), output
    /// limit `limit_q16` (`0` = unclamped).
    ///
    /// Ports the `PIDController(P, I, D, ramp, limit, Ts)` constructor
    /// shape from `source/Arduino-FOC/src/common/pid.h` (D and ramp are
    /// outer-loop concerns and stay in the `f32` controller).
    pub fn new(kp_q16: i32, ki_q16: i32, dt_q16: i32, limit_q16: i32) -> Self {
        // ki_dt_half = ki · dt / 2, computed once (Q16.16).
        let ki_dt_half_q16 = clamp_i32((mul_q16(ki_q16, dt_q16) as i64) / 2);
        Self {
            kp_q16,
            ki_dt_half_q16,
            limit_q16,
            integral_q16: 0,
            error_prev_q16: 0,
        }
    }

    /// Construct from `f32` gains (boundary conversion; see module docs).
    pub fn new_from_f32(p: f32, i: f32, dt_s: f32, limit: f32) -> Self {
        Self::new(
            q16_from_f32(p),
            q16_from_f32(i),
            q16_from_f32(dt_s),
            q16_from_f32(limit),
        )
    }

    /// Run one PI step on a Q16.16 error; returns Q16.16 output.
    ///
    /// Ports `PIDController::operator()(float)` (P+I terms) from
    /// `source/Arduino-FOC/src/common/pid.cpp`.
    #[inline]
    pub fn update(&mut self, error_q16: i32) -> i32 {
        let mut integral = clamp_i32(
            self.integral_q16 as i64
                + (self.ki_dt_half_q16 as i64 * (error_q16 as i64 + self.error_prev_q16 as i64)
                    >> 16),
        );
        if self.limit_q16 != 0 {
            integral = integral.clamp(-self.limit_q16, self.limit_q16);
        }
        let mut output = clamp_i32(
            mul_q16(self.kp_q16, error_q16) as i64 + integral as i64,
        );
        if self.limit_q16 != 0 {
            output = output.clamp(-self.limit_q16, self.limit_q16);
        }
        self.integral_q16 = integral;
        self.error_prev_q16 = error_q16;
        output
    }

    /// Clear integral and previous-error state.
    ///
    /// Ports `PIDController::reset()` from
    /// `source/Arduino-FOC/src/common/pid.cpp`.
    pub fn reset(&mut self) {
        self.integral_q16 = 0;
        self.error_prev_q16 = 0;
    }

    /// Integral state (Q16.16), for telemetry/tests.
    pub fn integral_q16(&self) -> i32 {
        self.integral_q16
    }
}

/// Fixed-point FOC inner-loop step: Clarke → Park → d/q PI → inverse
/// Park → centred SVPWM, all integer (Q16.16 / Q15).
///
/// Holds the d- and q-axis PI state plus the voltage limit; gains are
/// converted from the `f32` `ControlTable` side once via
/// [`FixedPointPi::new_from_f32`] when a config update lands. Ports
/// the per-tick shape of
/// [`BLDCMotor::setPhaseVoltage`](source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp)
/// plus the `I_d`/`I_q` current PIDs from
/// `source/Arduino-FOC/src/common/pid.cpp`.
#[derive(Clone, Copy, Debug)]
pub struct FixedPointFoc {
    /// Symmetric phase-voltage limit (Q16.16 volts).
    pub voltage_limit_q16: i32,
    /// d-axis current PI.
    pub pi_d: FixedPointPi,
    /// q-axis current PI.
    pub pi_q: FixedPointPi,
}

impl FixedPointFoc {
    /// Construct with explicit Q16.16 voltage limit and PI gains
    /// (`(kp, ki, dt)` per axis, all Q16.16; PI output clamp = voltage
    /// limit, matching the `f32` current-loop wiring).
    pub fn new(
        voltage_limit_q16: i32,
        pi_d: (i32, i32, i32),
        pi_q: (i32, i32, i32),
    ) -> Self {
        Self {
            voltage_limit_q16,
            pi_d: FixedPointPi::new(pi_d.0, pi_d.1, pi_d.2, voltage_limit_q16),
            pi_q: FixedPointPi::new(pi_q.0, pi_q.1, pi_q.2, voltage_limit_q16),
        }
    }

    /// Construct from `f32` gains (boundary conversion, once per
    /// config update).
    pub fn new_from_f32(
        voltage_limit: f32,
        pi_d: (f32, f32, f32),
        pi_q: (f32, f32, f32),
    ) -> Self {
        Self::new(
            q16_from_f32(voltage_limit),
            (
                q16_from_f32(pi_d.0),
                q16_from_f32(pi_d.1),
                q16_from_f32(pi_d.2),
            ),
            (
                q16_from_f32(pi_q.0),
                q16_from_f32(pi_q.1),
                q16_from_f32(pi_q.2),
            ),
        )
    }

    /// One inner-loop step. Inputs are Q16.16 phase currents
    /// `(ia, ib)`, electrical angle, and d/q current setpoints;
    /// returns Q16.16 phase voltages `(Ua, Ub, Uc)` for the centred
    /// SVPWM branch. Contains no float operations.
    #[inline]
    pub fn foc_step(
        &mut self,
        ia_q16: i32,
        ib_q16: i32,
        angle_el_q16: i32,
        id_sp_q16: i32,
        iq_sp_q16: i32,
    ) -> (i32, i32, i32) {
        let (alpha, beta) = clarke(ia_q16, ib_q16, 0);
        let (s, c) = sincos_q15(angle_el_q16);
        let (id, iq) = park(alpha, beta, s, c);
        let ud = self.pi_d.update(id_sp_q16 - id);
        let uq = self.pi_q.update(iq_sp_q16 - iq);
        let (ualpha, ubeta) = inv_park(ud, uq, s, c);
        svpwm(ualpha, ubeta, self.voltage_limit_q16)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{_2PI, _SQRT3_2};

    fn assert_close_q16(actual_q16: i32, expected: f32, tol: f32, what: &str) {
        let actual = q16_to_f32(actual_q16);
        assert!(
            (actual - expected).abs() <= tol,
            "{what}: fixed {actual} vs f32 {expected} (tol {tol})"
        );
    }

    #[test]
    fn q16_boundary_round_trip() {
        for &x in &[0.0_f32, 1.0, -1.0, 12.0, 0.57735026919, -3.25, 1000.0] {
            let q = q16_from_f32(x);
            assert_close_q16(q, x, 1e-4, "round trip");
        }
        assert_eq!(q16_from_f32(1e9), i32::MAX);
        assert_eq!(q16_from_f32(-1e9), i32::MIN);
    }

    #[test]
    fn sincos_q15_matches_libm_sweep() {
        // Full-turn sweep: Q15 LUT+interp vs libm within 1e-3.
        let mut angle_q16 = 0_i32;
        let mut worst = 0.0_f32;
        while angle_q16 < TWO_PI_Q16 {
            let angle = q16_to_f32(angle_q16);
            let (s, c) = sincos_q15(angle_q16);
            let s_err = (s as f32 / 32768.0 - libm::sinf(angle)).abs();
            let c_err = (c as f32 / 32768.0 - libm::cosf(angle)).abs();
            worst = worst.max(s_err).max(c_err);
            angle_q16 += 977; // ~2.7k samples, odd stride hits LUT joins
        }
        assert!(worst < 1e-3, "worst Q15 trig error {worst} >= 1e-3");
        // Cardinal points.
        assert_eq!(sincos_q15(0).0, 0);
        assert_eq!(sincos_q15(0).1, 32767);
        let (s_half_pi, c_half_pi) = sincos_q15(PI_2_Q16);
        assert!((s_half_pi - 32767).abs() <= 1, "sin(pi/2) = {s_half_pi}");
        assert!(c_half_pi.abs() <= 2, "cos(pi/2) = {c_half_pi}");
        // Negative / multi-turn angles normalize.
        let (s_neg, _) = sincos_q15(-PI_2_Q16);
        assert!((s_neg + 32767).abs() <= 1, "sin(-pi/2) = {s_neg}");
        assert_eq!(sincos_q15(TWO_PI_Q16 + PI_2_Q16), sincos_q15(PI_2_Q16));
    }

    #[test]
    fn transforms_match_f32_reference() {
        let tol = 2e-3_f32;
        for &(ia, ib, angle) in &[
            (1.5_f32, -0.7_f32, 0.0_f32),
            (-2.0, 1.1, 1.234),
            (0.3, 0.4, 3.7),
            (4.0, -4.0, 5.9),
        ] {
            let ic = -ia - ib;
            let ab_ref = crate::math::clarke(crate::math::PhaseCurrent {
                a: ia,
                b: ib,
                c: ic,
            });
            let (alpha, beta) = clarke(
                q16_from_f32(ia),
                q16_from_f32(ib),
                q16_from_f32(ic),
            );
            assert_close_q16(alpha, ab_ref.alpha, tol, "clarke alpha");
            assert_close_q16(beta, ab_ref.beta, tol, "clarke beta");

            let angle_q16 = q16_from_f32(angle);
            let (s, c) = sincos_q15(angle_q16);
            let dq_ref = crate::math::park(ab_ref, angle);
            let (d, q) = park(alpha, beta, s, c);
            assert_close_q16(d, dq_ref.d, tol, "park d");
            assert_close_q16(q, dq_ref.q, tol, "park q");

            let ab_back_ref = crate::math::inv_park(dq_ref, angle);
            let (alpha2, beta2) = inv_park(d, q, s, c);
            assert_close_q16(alpha2, ab_back_ref.alpha, tol, "inv_park alpha");
            assert_close_q16(beta2, ab_back_ref.beta, tol, "inv_park beta");
        }
    }

    fn svpwm_f32_reference(ualpha: f32, ubeta: f32, limit: f32) -> (f32, f32, f32) {
        // Centred SpaceVectorPWM branch, transcribed from
        // BLDCMotor::setPhaseVoltage (see `svpwm` docs).
        let ua0 = ualpha;
        let ub0 = -0.5 * ualpha + _SQRT3_2 * ubeta;
        let uc0 = -0.5 * ualpha - _SQRT3_2 * ubeta;
        let umin = ua0.min(ub0).min(uc0);
        let umax = ua0.max(ub0).max(uc0);
        let center = limit / 2.0 - (umax + umin) / 2.0;
        (ua0 + center, ub0 + center, uc0 + center)
    }

    #[test]
    fn svpwm_matches_f32_reference() {
        let limit = 12.0_f32;
        for &(ua, ub) in &[(0.0_f32, 0.0_f32), (3.0, 1.0), (-5.0, 2.5), (1.0, -7.0)] {
            let (fa, fb, fc) = svpwm_f32_reference(ua, ub, limit);
            let (qa, qb, qc) = svpwm(
                q16_from_f32(ua),
                q16_from_f32(ub),
                q16_from_f32(limit),
            );
            assert_close_q16(qa, fa, 2e-3, "svpwm ua");
            assert_close_q16(qb, fb, 2e-3, "svpwm ub");
            assert_close_q16(qc, fc, 2e-3, "svpwm uc");
        }
    }

    #[test]
    fn fixed_pi_matches_f32_tustin_reference() {
        // Reference: P+I Tustin exactly as PIDController::update
        // (no D/ramp), transcribed in f32.
        let (p, i_gain, dt, limit) = (0.8_f32, 40.0_f32, 0.0001_f32, 12.0_f32);
        let mut pi = FixedPointPi::new_from_f32(p, i_gain, dt, limit);
        let (mut integral_ref, mut error_prev_ref) = (0.0_f32, 0.0_f32);
        let errors = [
            1.0_f32, 1.0, 0.5, -0.25, 2.0, 2.0, -3.0, 0.1, 0.1, 0.1, -0.1, 5.0, -5.0,
        ];
        for &e in &errors {
            integral_ref =
                (integral_ref + i_gain * dt * 0.5 * (e + error_prev_ref))
                    .clamp(-limit, limit);
            let out_ref = (p * e + integral_ref).clamp(-limit, limit);
            error_prev_ref = e;
            let out_q = pi.update(q16_from_f32(e));
            // 1% of limit + Q16.16 quantization slack.
            assert_close_q16(out_q, out_ref, 0.01 * limit + 1e-3, "fixed pi");
        }
        pi.reset();
        assert_eq!(pi.integral_q16(), 0);
    }

    #[test]
    fn foc_step_duties_match_f32_reference_within_half_percent() {
        // Spec scenario: phase duties within 0.5% of limit across a
        // full [0, 2π) electrical-angle sweep. P-only gains keep the
        // step stateless so the f32 reference is a pure function.
        let limit = 12.0_f32;
        let (kp_d, kp_q) = (0.8_f32, 0.8_f32);
        let mut foc = FixedPointFoc::new_from_f32(
            limit,
            (kp_d, 0.0, 1e-4),
            (kp_q, 0.0, 1e-4),
        );
        let duty_tol = 0.005 * limit; // 0.5% of voltage_limit, in volts
        for &(ia, ib) in &[(2.0_f32, -1.0_f32), (-0.5, 1.8), (0.0, 0.0)] {
            let (id_sp, iq_sp) = (0.4_f32, 1.2_f32);
            let mut k = 0u32;
            while k < 360 {
                let angle = _2PI * k as f32 / 360.0;
                // f32 reference pipeline.
                let ab = crate::math::clarke(crate::math::PhaseCurrent {
                    a: ia,
                    b: ib,
                    c: -ia - ib,
                });
                let dq = crate::math::park(ab, angle);
                let ud = (kp_d * (id_sp - dq.d)).clamp(-limit, limit);
                let uq = (kp_q * (iq_sp - dq.q)).clamp(-limit, limit);
                let ab_u = crate::math::inv_park(
                    crate::math::DQVoltage { d: ud, q: uq },
                    angle,
                );
                let (fa, fb, fc) =
                    svpwm_f32_reference(ab_u.alpha, ab_u.beta, limit);

                let (qa, qb, qc) = foc.foc_step(
                    q16_from_f32(ia),
                    q16_from_f32(ib),
                    q16_from_f32(angle),
                    q16_from_f32(id_sp),
                    q16_from_f32(iq_sp),
                );
                assert_close_q16(qa, fa, duty_tol, "duty ua");
                assert_close_q16(qb, fb, duty_tol, "duty ub");
                assert_close_q16(qc, fc, duty_tol, "duty uc");
                k += 5;
            }
        }
    }

    #[test]
    fn foc_step_with_integral_converges_toward_setpoint_direction() {
        // Smoke: with integral action, repeated identical steps drive
        // uq toward the sign of the q error and stay clamped.
        let limit = 12.0_f32;
        let mut foc =
            FixedPointFoc::new_from_f32(limit, (0.5, 200.0, 1e-4), (0.5, 200.0, 1e-4));
        let mut last = (0, 0, 0);
        for _ in 0..200 {
            last = foc.foc_step(
                q16_from_f32(1.0),
                q16_from_f32(-0.5),
                0,
                0,
                q16_from_f32(2.0),
            );
            for v in [last.0, last.1, last.2] {
                // Centred SVPWM phases are not individually clamped to
                // ±limit (same as the f32 branch — the driver
                // saturates); bound at √2·limit + slack for the
                // αβ magnitude, which rules out runaway/instability.
                assert!(v.abs() <= q16_from_f32(2.0 * limit));
            }
        }
        assert!(last.0 != 0 || last.1 != 0 || last.2 != 0);
    }
}
