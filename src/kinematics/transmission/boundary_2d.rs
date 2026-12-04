//! # transmission::boundary_2d — Polar 2-DOF Workspace Boundary LUT
//!
//! Models arbitrary, asymmetric, coupled 2-DOF joint workspaces (gimbals,
//! differential wrists, tendon joints) as a star-domain radial envelope
//! $r_{\max}(\phi)$ around a home center $(\alpha_0, \beta_0)$.

use crate::math::_2PI;

/// Polar star-domain workspace boundary LUT with `K` uniform angular bins.
///
/// For `K = 16`, occupies 80 bytes with zero heap allocation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundaryLut2D<const K: usize> {
    /// Home origin `[alpha_0, beta_0]` in joint radians.
    pub center: [f32; 2],
    /// Radial workspace limits at uniform azimuths $\phi_k = 2\pi k / K$ (rad).
    pub r_max: [f32; K],
    /// Inward safety margin subtracted from interpolated radius (rad).
    pub margin: f32,
    /// Whether runtime boundary clamping is active.
    pub enabled: bool,
}

impl<const K: usize> Default for BoundaryLut2D<K> {
    fn default() -> Self {
        Self::disabled()
    }
}

impl<const K: usize> BoundaryLut2D<K> {
    /// Create a disabled pass-through boundary LUT.
    pub const fn disabled() -> Self {
        Self {
            center: [0.0, 0.0],
            r_max: [0.0; K],
            margin: 0.0,
            enabled: false,
        }
    }

    /// Create an enabled polar boundary LUT around `center` with `r_max` and `margin`.
    pub const fn new(center: [f32; 2], r_max: [f32; K], margin: f32) -> Self {
        Self {
            center,
            r_max,
            margin,
            enabled: true,
        }
    }

    /// Wrap an angle in radians into `[0, 2π)`.
    #[inline]
    fn wrap_2pi(mut phi: f32) -> f32 {
        while phi < 0.0 {
            phi += _2PI;
        }
        while phi >= _2PI {
            phi -= _2PI;
        }
        phi
    }

    /// Interpolated safe radius `(r_lim(phi) - margin).max(0.0)` at azimuth `phi` (rad).
    #[inline]
    pub fn radius_at(&self, phi: f32) -> f32 {
        if K == 0 {
            return 0.0;
        }
        if K == 1 {
            return (self.r_max[0] - self.margin).max(0.0);
        }
        let phi_w = Self::wrap_2pi(phi);
        let step = _2PI / (K as f32);
        let u = phi_w / step;
        let idx0 = (u as usize) % K;
        let idx1 = (idx0 + 1) % K;
        let frac = u - ((u as usize) as f32);
        let r_lim = (1.0 - frac) * self.r_max[idx0] + frac * self.r_max[idx1];
        (r_lim - self.margin).max(0.0)
    }

    /// Returns `true` if `target` is inside the safe boundary (or if disabled).
    #[inline]
    pub fn is_inside(&self, target: [f32; 2]) -> bool {
        if !self.enabled || K < 4 {
            return true;
        }
        let dx = target[0] - self.center[0];
        let dy = target[1] - self.center[1];
        let r2 = dx * dx + dy * dy;
        let phi = libm::atan2f(dy, dx);
        let r_safe = self.radius_at(phi);
        r2 <= r_safe * r_safe
    }

    /// Returns `true` when the calibrated workspace lies strictly within `±π` of `center`,
    /// guaranteeing a unique `2π` unwrap branch for every pose inside the workspace.
    #[inline]
    pub fn fits_within_pi(&self) -> bool {
        if !self.enabled || K < 4 {
            return false;
        }
        let max_r = crate::math::_PI - 0.1;
        let mut i = 0usize;
        while i < K {
            if self.r_max[i] >= max_r {
                return false;
            }
            i += 1;
        }
        true
    }

    /// Project `target` radially onto the safe workspace interior if out of bounds.
    ///
    /// Targets already inside the boundary are returned unmodified without calling `sqrtf`.
    #[inline]
    pub fn clamp(&self, target: [f32; 2]) -> [f32; 2] {
        if !self.enabled || K < 4 {
            return target;
        }
        let dx = target[0] - self.center[0];
        let dy = target[1] - self.center[1];
        let r2 = dx * dx + dy * dy;
        if r2 <= 1e-12 {
            return target;
        }
        let phi = libm::atan2f(dy, dx);
        let r_safe = self.radius_at(phi);
        if r2 <= r_safe * r_safe {
            return target;
        }
        if r_safe <= 0.0 {
            return self.center;
        }
        let scale = r_safe / libm::sqrtf(r2);
        [self.center[0] + dx * scale, self.center[1] + dy * scale]
    }

    /// Identify the most prominent corner/vertex ray `(corner_phi, corner_stop)` for
    /// deterministic `CornerAtBoot` homing.
    pub fn sharpest_corner(&self) -> (f32, [f32; 2]) {
        if K == 0 {
            return (0.0, self.center);
        }
        let mut best_k = 0usize;
        let mut best_r = self.r_max[0];
        let mut k = 1usize;
        while k < K {
            if self.r_max[k] > best_r {
                best_r = self.r_max[k];
                best_k = k;
            }
            k += 1;
        }
        let phi = _2PI * (best_k as f32) / (K as f32);
        let c = crate::math::trig_lut::cos_lut(phi);
        let s = crate::math::trig_lut::sin_lut(phi);
        let stop = [
            self.center[0] + best_r * c,
            self.center[1] + best_r * s,
        ];
        (phi, stop)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disabled_boundary_passes_through() {
        let lut = BoundaryLut2D::<16>::disabled();
        assert!(lut.is_inside([10.0, -10.0]));
        assert_eq!(lut.clamp([10.0, -10.0]), [10.0, -10.0]);
    }

    #[test]
    fn circular_boundary_clamps_radially_with_margin() {
        let lut = BoundaryLut2D::<16>::new([0.1, -0.2], [0.5; 16], 0.05);
        // Inside: (0.1 + 0.2, -0.2 + 0.2) -> r = 0.2828 < 0.45
        assert!(lut.is_inside([0.3, 0.0]));
        assert_eq!(lut.clamp([0.3, 0.0]), [0.3, 0.0]);

        // Outside along +X: clamped to 0.1 + 0.45 = 0.55
        let clamped = lut.clamp([1.5, -0.2]);
        assert!((clamped[0] - 0.55).abs() < 1e-5);
        assert!((clamped[1] - (-0.2)).abs() < 1e-5);
    }

    #[test]
    fn asymmetric_one_sided_stop_clamps_independently() {
        let mut r_max = [0.6f32; 16];
        r_max[0] = 0.8; // +alpha (phi = 0)
        r_max[8] = 0.4; // -alpha (phi = pi)
        let lut = BoundaryLut2D::<16>::new([0.0, 0.0], r_max, 0.02);

        let pos = lut.clamp([1.2, 0.0]);
        assert!((pos[0] - 0.78).abs() < 1e-5);
        assert!(pos[1].abs() < 1e-5);

        let neg = lut.clamp([-1.2, 0.0]);
        assert!((neg[0] - (-0.38)).abs() < 1e-5);
        assert!(neg[1].abs() < 1e-5);
    }

    #[test]
    fn diamond_boundary_interpolates_diagonals() {
        // Diamond: vertices at 0, pi/2, pi, 3pi/2 with r=1.0; diagonals at r=0.7071
        let mut r_max = [0.0f32; 16];
        for k in 0..16 {
            let phi = _2PI * (k as f32) / 16.0;
            let denom = libm::fabsf(libm::cosf(phi)) + libm::fabsf(libm::sinf(phi));
            r_max[k] = 1.0 / denom;
        }
        let lut = BoundaryLut2D::<16>::new([0.0, 0.0], r_max, 0.0);
        // At 45 deg (k = 2), |x| + |y| = 1 => r = 1/sqrt(2) ≈ 0.7071
        let clamped = lut.clamp([1.0, 1.0]);
        assert!((clamped[0] - 0.5).abs() < 1e-4);
        assert!((clamped[1] - 0.5).abs() < 1e-4);
    }
}
