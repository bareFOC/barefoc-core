//! 65-entry quarter-wave sine/cosine lookup table with linear interpolation.
//!
//! Used when the `fast-trig-lut` feature is enabled on no-FPU targets
//! (e.g. RP2040 Cortex-M0+, PY32F072 Cortex-M0+).

use super::{normalize_angle, _PI, _PI_2};

/// 65-entry quarter-wave sine table over `[0, pi/2]` (`sin(i * pi / 128)` for `i in 0..=64`).
const QUARTER_SIN_LUT: [f32; 65] = [
    0.00000000, 0.02454123, 0.04906767, 0.07356456, 0.09801714, 0.12241068, 0.14673047, 0.17096189,
    0.19509032, 0.21910124, 0.24298018, 0.26671276, 0.29028468, 0.31368174, 0.33688985, 0.35989504,
    0.38268343, 0.40524131, 0.42755509, 0.44961133, 0.47139674, 0.49289819, 0.51410274, 0.53499762,
    0.55557023, 0.57580819, 0.59569930, 0.61523159, 0.63439328, 0.65317284, 0.67155895, 0.68954054,
    0.70710678, 0.72424708, 0.74095113, 0.75720885, 0.77301045, 0.78834643, 0.80320753, 0.81758481,
    0.83146961, 0.84485357, 0.85772861, 0.87008699, 0.88192126, 0.89322430, 0.90398929, 0.91420976,
    0.92387953, 0.93299280, 0.94154407, 0.94952818, 0.95694034, 0.96377607, 0.97003125, 0.97570213,
    0.98078528, 0.98527764, 0.98917651, 0.99247953, 0.99518473, 0.99729046, 0.99879546, 0.99969882,
    1.00000000,
];

/// Fast sine approximation using a 65-entry quarter-wave LUT and linear interpolation.
#[inline]
pub fn sin_lut(a: f32) -> f32 {
    // Wrap into [0, 2*PI) via the shared fast range reduction (no
    // `f32 %` software division; see `normalize_angle`).
    let mut x = normalize_angle(a);

    // Fold into [0, PI] with sign
    let sign = if x >= _PI {
        x -= _PI;
        -1.0_f32
    } else {
        1.0_f32
    };

    // Fold into [0, PI/2]
    let q = if x > _PI_2 { _PI - x } else { x };

    // Map [0, PI/2] -> [0.0, 64.0]
    let scaled = (q / _PI_2) * 64.0_f32;
    let idx = (scaled as usize).min(63);
    let frac = scaled - idx as f32;
    let y0 = QUARTER_SIN_LUT[idx];
    let y1 = QUARTER_SIN_LUT[idx + 1];
    sign * (y0 + frac * (y1 - y0))
}

/// Fast cosine approximation via quarter-wave phase shift.
#[inline]
pub fn cos_lut(a: f32) -> f32 {
    sin_lut(a + _PI_2)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_fast_trig_lut_accuracy() {
        let mut max_sin_err = 0.0_f32;
        let mut max_cos_err = 0.0_f32;
        for i in -360..=720 {
            let a = (i as f32) * (_PI / 180.0);
            let s_err = (sin_lut(a) - libm::sinf(a)).abs();
            let c_err = (cos_lut(a) - libm::cosf(a)).abs();
            if s_err > max_sin_err {
                max_sin_err = s_err;
            }
            if c_err > max_cos_err {
                max_cos_err = c_err;
            }
        }
        assert!(max_sin_err < 1e-3, "max sin error too high: {max_sin_err}");
        assert!(max_cos_err < 1e-3, "max cos error too high: {max_cos_err}");
    }
}
