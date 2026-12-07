//! # transmission::differential — 2-DOF coupled differential transmission
//!
//! Models coupled 2-motor to 2-joint transmissions (such as robotic pitch/roll
//! differential wrists and spherical gimbals) with forward/inverse mapping and
//! transpose-Jacobian effort reflection.
//!
//! ## Precomputed inverse (config-update caching)
//!
//! [`CoupledDifferential`] caches `det` and `inv_matrix` whenever the
//! transmission matrix is installed via [`CoupledDifferential::set_matrix`]
//! (including construction through `symmetric`/`from_matrix`), so the hot
//! loop never recomputes a determinant or matrix inverse per tick. The
//! cached inverse is `inv_matrix = (1/det) * [d -b; -c a]`; for a singular
//! matrix (`|det| < 1e-9`) the inverse is stored as all zeros and
//! `inverse_2d` returns `[0.0, 0.0]`, matching the historical behaviour.
//! The cached product form can differ from the previous per-call
//! `inv_det * (d*x - b*y)` evaluation order by at most a few ULP; tests
//! assert equivalence within `1e-6` relative tolerance.
//!
//! `matrix` remains a public field for register-bridge compatibility, so
//! direct field writes bypass cache refresh; `inverse_2d` detects that
//! case (matrix != the matrix the cache was built from) and falls back to
//! an on-the-fly inverse for that call. Prefer `set_matrix()`.

use super::Transmission;

/// Determinant magnitude below which a 2x2 transmission matrix is singular.
const SINGULAR_DET_EPS: f32 = 1e-9;

/// Coupled 2-motor to 2-joint differential transmission.
///
/// Represents the linear transformation:
/// $\mathbf{\theta}_j = \mathbf{T} \mathbf{\theta}_m$
/// where $\mathbf{T} = \begin{bmatrix} t_{11} & t_{12} \\ t_{21} & t_{22} \end{bmatrix}$.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoupledDifferential {
    /// 2x2 forward transformation matrix $\mathbf{T}$.
    pub matrix: [[f32; 2]; 2],
    /// Joint zero offsets $[\alpha_0, \beta_0]$ in radians.
    pub joint_offsets: [f32; 2],
    /// Cached determinant `det(T)`, recomputed by [`Self::set_matrix`].
    pub det: f32,
    /// Cached inverse matrix `T^{-1}` (all zeros when singular),
    /// recomputed by [`Self::set_matrix`].
    pub inv_matrix: [[f32; 2]; 2],
    /// Matrix the cached inverse was derived from (desync guard for
    /// direct public-field writes).
    cached_matrix: [[f32; 2]; 2],
}

/// Compute `(det, inv)` for a 2x2 matrix; `inv` is zeros when singular.
fn det_and_inverse(matrix: [[f32; 2]; 2]) -> (f32, [[f32; 2]; 2]) {
    let (a, b, c, d) = (matrix[0][0], matrix[0][1], matrix[1][0], matrix[1][1]);
    let det = a * d - b * c;
    if det.abs() < SINGULAR_DET_EPS {
        return (det, [[0.0, 0.0], [0.0, 0.0]]);
    }
    let inv_det = 1.0 / det;
    (
        det,
        [
            [inv_det * d, inv_det * -b],
            [inv_det * -c, inv_det * a],
        ],
    )
}

impl CoupledDifferential {
    /// Create a standard symmetric differential wrist with reduction ratio $R$.
    ///
    /// Relationship:
    /// $\alpha = \frac{\theta_{m1} + \theta_{m2}}{2 R}$
    /// $\beta = \frac{\theta_{m1} - \theta_{m2}}{2 R}$
    pub fn symmetric(gear_ratio: f32) -> Self {
        let r = if gear_ratio == 0.0 { 1.0 } else { gear_ratio.abs() };
        let scale = 0.5 / r;
        Self::from_matrix([
            [scale, scale],
            [scale, -scale],
        ])
    }

    /// Create a custom coupled differential from a 2x2 coupling matrix.
    /// Precomputes `det`/`inv_matrix` once at construction.
    pub fn from_matrix(matrix: [[f32; 2]; 2]) -> Self {
        let (det, inv_matrix) = det_and_inverse(matrix);
        Self {
            matrix,
            joint_offsets: [0.0, 0.0],
            det,
            inv_matrix,
            cached_matrix: matrix,
        }
    }

    /// Install a new transmission matrix and recompute the cached
    /// `det`/`inv_matrix` exactly once. Subsequent [`Self::inverse_2d`]
    /// calls reuse the cache without determinant/inversion math.
    pub fn set_matrix(&mut self, matrix: [[f32; 2]; 2]) {
        self.matrix = matrix;
        let (det, inv_matrix) = det_and_inverse(matrix);
        self.det = det;
        self.inv_matrix = inv_matrix;
        self.cached_matrix = matrix;
    }

    /// Install a single matrix element, refreshing the cached inverse.
    /// Used by register bridges that write one DiffMatrix register at a time.
    pub fn set_matrix_element(&mut self, row: usize, col: usize, value: f32) {
        if row < 2 && col < 2 {
            let mut matrix = self.matrix;
            matrix[row][col] = value;
            self.set_matrix(matrix);
        }
    }

    /// Whether the cached inverse is singular (`|det| < 1e-9`); in that
    /// case `inverse_2d` returns `[0.0, 0.0]`.
    pub fn is_singular(&self) -> bool {
        self.det.abs() < SINGULAR_DET_EPS
    }

    /// Set joint zero offsets $[\alpha_0, \beta_0]$.
    pub fn with_offsets(mut self, offsets: [f32; 2]) -> Self {
        self.joint_offsets = offsets;
        self
    }

    /// Forward kinematics: computes joint angles $[\alpha, \beta]$ from motor angles $[\theta_{m1}, \theta_{m2}]$.
    pub fn forward_2d(&self, mot_angles: [f32; 2]) -> [f32; 2] {
        let alpha = self.matrix[0][0] * mot_angles[0] + self.matrix[0][1] * mot_angles[1] + self.joint_offsets[0];
        let beta = self.matrix[1][0] * mot_angles[0] + self.matrix[1][1] * mot_angles[1] + self.joint_offsets[1];
        [alpha, beta]
    }

    /// Inverse kinematics: computes motor angles $[\theta_{m1}, \theta_{m2}]$ from joint angles $[\alpha, \beta]`.
    ///
    /// Uses the cached `inv_matrix` installed by `set_matrix`; if the
    /// public `matrix` field was written directly and desynced from the
    /// cache, falls back to an on-the-fly inverse for this call.
    pub fn inverse_2d(&self, joint_angles: [f32; 2]) -> [f32; 2] {
        let adj_alpha = joint_angles[0] - self.joint_offsets[0];
        let adj_beta = joint_angles[1] - self.joint_offsets[1];

        let inv = if self.matrix == self.cached_matrix {
            if self.is_singular() {
                return [0.0, 0.0];
            }
            self.inv_matrix
        } else {
            let (det, inv) = det_and_inverse(self.matrix);
            if det.abs() < SINGULAR_DET_EPS {
                return [0.0, 0.0];
            }
            inv
        };

        let m1 = inv[0][0] * adj_alpha + inv[0][1] * adj_beta;
        let m2 = inv[1][0] * adj_alpha + inv[1][1] * adj_beta;

        [m1, m2]
    }

    /// Instantaneous 2x2 Jacobian matrix: $\mathbf{J} = \mathbf{T}$.
    #[inline]
    pub fn jacobian_2d(&self) -> [[f32; 2]; 2] {
        self.matrix
    }

    /// Effort reflection: maps joint torques $[\tau_\alpha, \tau_\beta]$ to motor torques
    /// via the transpose Jacobian: $\boldsymbol{\tau}_m = \mathbf{J}^T \boldsymbol{\tau}_j$.
    pub fn reflect_torques(&self, joint_torques: [f32; 2]) -> [f32; 2] {
        let tau_m1 = self.matrix[0][0] * joint_torques[0] + self.matrix[1][0] * joint_torques[1];
        let tau_m2 = self.matrix[0][1] * joint_torques[0] + self.matrix[1][1] * joint_torques[1];
        [tau_m1, tau_m2]
    }
}

impl Transmission<2, 2> for CoupledDifferential {
    fn forward(&self, mot_angles: &[f32; 2]) -> [f32; 2] {
        self.forward_2d(*mot_angles)
    }

    fn inverse(&self, joint_angles: &[f32; 2]) -> [f32; 2] {
        self.inverse_2d(*joint_angles)
    }

    fn jacobian(&self, _mot_angles: &[f32; 2]) -> [[f32; 2]; 2] {
        self.jacobian_2d()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pre-precompute reference: determinant + inverse evaluated per call.
    fn reference_inverse_2d(matrix: [[f32; 2]; 2], offsets: [f32; 2], joint: [f32; 2]) -> [f32; 2] {
        let adj = [joint[0] - offsets[0], joint[1] - offsets[1]];
        let (a, b, c, d) = (matrix[0][0], matrix[0][1], matrix[1][0], matrix[1][1]);
        let det = a * d - b * c;
        if det.abs() < 1e-9 {
            return [0.0, 0.0];
        }
        let inv_det = 1.0 / det;
        [
            inv_det * (d * adj[0] - b * adj[1]),
            inv_det * (-c * adj[0] + a * adj[1]),
        ]
    }

    fn assert_close(actual: [f32; 2], expected: [f32; 2], ctx: &str) {
        for i in 0..2 {
            let tol = 1e-6 * expected[i].abs().max(1.0);
            assert!(
                (actual[i] - expected[i]).abs() <= tol,
                "{ctx}: index {i}: {} vs {} (tol {tol})",
                actual[i],
                expected[i]
            );
        }
    }

    #[test]
    fn set_matrix_caches_det_and_inverse() {
        let mut diff = CoupledDifferential::symmetric(2.0);
        // symmetric(2): [[0.25, 0.25], [0.25, -0.25]], det = -0.125
        assert_eq!(diff.det, -0.125);
        assert_eq!(diff.inv_matrix, [[2.0, 2.0], [2.0, -2.0]]);

        diff.set_matrix([[0.5, 0.1], [-0.2, 0.4]]);
        let expected_det = 0.5 * 0.4 - 0.1 * -0.2;
        assert_eq!(diff.det, expected_det);
        let inv_det = 1.0 / expected_det;
        assert_eq!(
            diff.inv_matrix,
            [[inv_det * 0.4, inv_det * -0.1], [inv_det * 0.2, inv_det * 0.5]]
        );
    }

    #[test]
    fn cached_inverse_matches_per_call_reference() {
        let matrices = [
            [[0.25, 0.25], [0.25, -0.25]],
            [[0.5, 0.1], [-0.2, 0.4]],
            [[1.0, 0.0], [0.0, 2.0]],
            [[0.3, -0.7], [0.9, 0.2]],
        ];
        let joints = [[0.4, -1.2], [0.0, 0.0], [3.1, 2.7]];
        for matrix in matrices {
            let diff = CoupledDifferential::from_matrix(matrix).with_offsets([0.1, -0.2]);
            for joint in joints {
                assert_close(
                    diff.inverse_2d(joint),
                    reference_inverse_2d(matrix, [0.1, -0.2], joint),
                    "from_matrix",
                );
            }
            // Same result after re-installing via set_matrix (cache refresh).
            let mut diff2 = CoupledDifferential::symmetric(3.0);
            diff2.set_matrix(matrix);
            diff2 = diff2.with_offsets([0.1, -0.2]);
            for joint in joints {
                assert_close(
                    diff2.inverse_2d(joint),
                    reference_inverse_2d(matrix, [0.1, -0.2], joint),
                    "set_matrix",
                );
            }
        }
    }

    #[test]
    fn singular_matrix_inverse_is_zero() {
        let diff = CoupledDifferential::from_matrix([[1.0, 2.0], [2.0, 4.0]]);
        assert!(diff.is_singular());
        assert_eq!(diff.inverse_2d([0.5, -0.5]), [0.0, 0.0]);
    }

    #[test]
    fn direct_field_write_falls_back_to_fresh_inverse() {
        // Register-bridge style direct mutation bypasses set_matrix; the
        // result must still track the new matrix (desync guard).
        let mut diff = CoupledDifferential::symmetric(2.0);
        diff.matrix = [[0.5, 0.0], [0.0, 0.5]];
        let expected = reference_inverse_2d(diff.matrix, [0.0, 0.0], [0.4, -0.8]);
        assert_close(diff.inverse_2d([0.4, -0.8]), expected, "direct write");
    }

    #[test]
    fn set_matrix_element_refreshes_cache() {
        let mut diff = CoupledDifferential::symmetric(2.0);
        diff.set_matrix_element(0, 0, 0.5);
        diff.set_matrix_element(1, 1, -0.5);
        assert_eq!(diff.matrix, [[0.5, 0.25], [0.25, -0.5]]);
        let expected = reference_inverse_2d(diff.matrix, [0.0, 0.0], [0.4, -0.8]);
        assert_close(diff.inverse_2d([0.4, -0.8]), expected, "element write");
    }
}
