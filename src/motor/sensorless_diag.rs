//! # sensorless_diag — reusable `#![no_std]` helpers for sensorless bench diagnostics
//!
//! Extracted from `bareFOC/src/runners/motor_channel.rs` so angle wrapping,
//! coast-down flux-linkage (`lambda_m`) estimation, and observer error math
//! live in `barefoc-core` with host `cargo test` coverage.

use crate::math::normalize_angle;

/// Conversion factor from `rad/s` to mechanical `RPM` (`30 / π`).
pub const RAD_S_TO_RPM: f32 = 30.0 / core::f32::consts::PI;

/// Wrap an angle delta in radians into `(-π, π]`.
#[inline]
pub fn wrap_angle_pi(mut delta: f32) -> f32 {
    while delta > core::f32::consts::PI {
        delta -= core::f32::consts::TAU;
    }
    while delta < -core::f32::consts::PI {
        delta += core::f32::consts::TAU;
    }
    delta
}

/// Wrap an integer angle error in degrees into `(-180, 180]`.
#[inline]
pub fn wrap_deg_180(mut deg: i32) -> i32 {
    if deg > 180 {
        deg -= 360;
    } else if deg < -180 {
        deg += 360;
    }
    deg
}

/// Convert angular velocity in `rad/s` to `RPM`.
#[inline]
pub fn rad_s_to_rpm(rad_s: f32) -> f32 {
    rad_s * RAD_S_TO_RPM
}

/// Compute mechanical-frame electrical-angle error in degrees between an
/// observer's electrical angle and the encoder's electrical angle.
#[inline]
pub fn electrical_error_deg(
    est_elec_rad: f32,
    mech_angle_rad: f32,
    pole_pairs: f32,
    dir_sign: f32,
) -> i32 {
    let mt_el = normalize_angle(mech_angle_rad * pole_pairs).to_degrees() as i32;
    let est_mech = normalize_angle(dir_sign * est_elec_rad).to_degrees() as i32;
    wrap_deg_180(est_mech - mt_el)
}

/// Online peak/half-period BEMF estimator used by all-Hi-Z coast-down (`H`)
/// flux-linkage (`lambda_m`) characterization.
#[derive(Clone, Copy, Debug, Default)]
pub struct CoastdownEstimator {
    /// Peak absolute phase-to-common voltage observed so far (V).
    pub peak_v: f32,
    prev_sign: i32,
    last_cross_us: u64,
    /// Most recent zero-crossing half-period (µs).
    pub half_period_us: u32,
    /// Whether at least one full half-period has been observed.
    pub have_period: bool,
}

impl CoastdownEstimator {
    /// Create a fresh coast-down estimator.
    pub const fn new() -> Self {
        Self {
            peak_v: 0.0,
            prev_sign: 0,
            last_cross_us: 0,
            half_period_us: 0,
            have_period: false,
        }
    }

    /// Feed one floating-phase voltage sample `e_v = ph_v - common_v` at timestamp `now_us`.
    pub fn observe(&mut self, e_v: f32, now_us: u64) {
        let abs_e = libm::fabsf(e_v);
        if abs_e > self.peak_v {
            self.peak_v = abs_e;
        }
        let sign = if e_v >= 0.0 { 1 } else { -1 };
        if self.prev_sign != 0 && sign != self.prev_sign {
            if self.last_cross_us != 0 {
                self.half_period_us = now_us.saturating_sub(self.last_cross_us) as u32;
                self.have_period = true;
            }
            self.last_cross_us = now_us;
        }
        self.prev_sign = sign;
    }

    /// Estimate flux linkage `λ_m` in micro-Webers (`µWb`).
    /// Returns `0.0` until at least one half-period has been captured.
    pub fn lambda_uwb(&self) -> f32 {
        if self.have_period && self.half_period_us > 0 {
            let t_e = 2.0 * self.half_period_us as f32 * 1.0e-6;
            self.peak_v * t_e / core::f32::consts::TAU * 1.0e6
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wrap_helpers_keep_principal_range() {
        assert!((wrap_angle_pi(core::f32::consts::TAU + 0.25) - 0.25).abs() < 1e-5);
        assert!((wrap_angle_pi(-core::f32::consts::TAU - 0.25) + 0.25).abs() < 1e-5);
        assert_eq!(wrap_deg_180(200), -160);
        assert_eq!(wrap_deg_180(-200), 160);
        assert_eq!(wrap_deg_180(90), 90);
    }

    #[test]
    fn coastdown_estimator_recovers_lambda_uwb() {
        let mut est = CoastdownEstimator::new();
        // 1.0 V peak, 1000 µs electrical half-period -> T_e = 2 ms -> lambda = 2000/TAU ≈ 318.3 µWb
        est.observe(1.0, 0);
        est.observe(-1.0, 1_000);
        est.observe(1.0, 2_000);
        assert!(est.have_period);
        assert_eq!(est.half_period_us, 1_000);
        let expected = 1.0 * 0.002 / core::f32::consts::TAU * 1.0e6;
        assert!((est.lambda_uwb() - expected).abs() < 1e-2);
    }

    #[test]
    fn electrical_error_deg_handles_direction_sign() {
        let err = electrical_error_deg(0.5, 0.5 / 7.0, 7.0, 1.0);
        assert!(err.abs() <= 1);
        let err_inv = electrical_error_deg(-0.5, 0.5 / 7.0, 7.0, -1.0);
        assert!(err_inv.abs() <= 1);
    }
}
