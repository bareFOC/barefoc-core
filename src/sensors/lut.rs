//! # sensors::lut — 1D magnetic sensor linearization lookup table
//!
//! Provides a compact, `#![no_std]`, zero-allocation piecewise-linear lookup
//! table ([`SensorLut1D`]) for linearizing off-axis or tilted 3D Hall sensors
//! (e.g. TMAG5273 / TMAG5173) where `atan2(Bu, Bv)` is nonlinear relative to the
//! true mechanical angle.
//!
//! Supports both bounded 1-DOF joints (`wrap_2pi = false`, clamped at endpoints)
//! and continuous 360° shafts (`wrap_2pi = true`, periodic wrap-around).
//!
//! References upstream: N/A (BareFOC extension for off-axis magnetic sensing).

use crate::math::_2PI;

/// Binary magic header for NVM-serialized [`SensorLut1D`] blobs.
pub const LUT_MAGIC: [u8; 4] = *b"SLUT";
/// Binary format version for NVM-serialized [`SensorLut1D`] blobs.
pub const LUT_VERSION: u8 = 1;
/// Size of the serialized header in bytes.
pub const LUT_HEADER_LEN: usize = 8;

const FLAG_ENABLED: u8 = 1 << 0;
const FLAG_WRAP_2PI: u8 = 1 << 1;

/// Minimum strict monotonicity step between adjacent raw angle knots (radians).
const MONOTONIC_EPS: f32 = 1e-7;

/// Compact 1D piecewise-linear sensor linearization lookup table with up to `N` knots.
///
/// Maps raw sensor angles (`raw_rad`) to true mechanical angles (`mech_rad`).
/// When constructed via [`SensorLut1D::from_knots`], knots are guaranteed to be
/// finite, count in `2..=N`, and sorted strictly ascending by `raw_rad`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorLut1D<const N: usize> {
    /// Whether linearization is active. When `false`, [`apply`](Self::apply) and
    /// [`inverse`](Self::inverse) act as identity pass-throughs.
    pub enabled: bool,
    /// When `true`, inputs wrap periodically modulo `2π` for continuous 360° shafts.
    /// When `false`, inputs are clamped safely to the table endpoints for bounded joints.
    pub wrap_2pi: bool,
    /// Number of valid knots in `raw_rad` and `mech_rad` (`2..=N` when enabled).
    pub len: u8,
    /// Raw (sensor) angles in radians, sorted strictly ascending in `0..len`.
    pub raw_rad: [f32; N],
    /// True mechanical angles in radians corresponding to each `raw_rad` knot.
    pub mech_rad: [f32; N],
}

impl<const N: usize> Default for SensorLut1D<N> {
    fn default() -> Self {
        Self::disabled()
    }
}

impl<const N: usize> SensorLut1D<N> {
    /// Creates a disabled (identity pass-through) LUT.
    #[inline]
    pub const fn disabled() -> Self {
        Self {
            enabled: false,
            wrap_2pi: false,
            len: 0,
            raw_rad: [0.0; N],
            mech_rad: [0.0; N],
        }
    }

    /// Returns `true` if the LUT is enabled and contains at least 2 valid knots.
    #[inline]
    pub const fn is_enabled(&self) -> bool {
        self.enabled && (self.len as usize) >= 2 && (self.len as usize) <= N
    }

    /// Returns packed status flags: bit0 = `enabled`, bit1 = `wrap_2pi`.
    #[inline]
    pub const fn flags_byte(&self) -> u8 {
        let mut f = 0u8;
        if self.is_enabled() {
            f |= FLAG_ENABLED;
        }
        if self.wrap_2pi {
            f |= FLAG_WRAP_2PI;
        }
        f
    }

    /// Clears all knots and disables the LUT.
    #[inline]
    pub fn clear(&mut self) {
        *self = Self::disabled();
    }

    /// Checks whether `raw_rad[0..len]` is strictly ascending by more than `MONOTONIC_EPS`.
    fn is_strictly_ascending(&self) -> bool {
        let n = self.len as usize;
        if n < 2 || n > N {
            return false;
        }
        for i in 0..(n - 1) {
            if !self.raw_rad[i].is_finite()
                || !self.raw_rad[i + 1].is_finite()
                || !self.mech_rad[i].is_finite()
                || !self.mech_rad[i + 1].is_finite()
                || (self.raw_rad[i + 1] - self.raw_rad[i]) <= MONOTONIC_EPS
            {
                return false;
            }
        }
        true
    }

    /// Enables or disables the LUT while preserving knots.
    ///
    /// Enabling succeeds only when at least 2 finite, strictly ascending knots exist.
    pub fn set_enabled(&mut self, enabled: bool) -> bool {
        if !enabled {
            self.enabled = false;
            return true;
        }
        if self.is_strictly_ascending() {
            self.enabled = true;
            true
        } else {
            self.enabled = false;
            false
        }
    }

    /// Inserts or replaces a knot at `index` (clamped to `self.len` when appending),
    /// sorts all valid knots ascending by `raw_rad`, and enables the LUT when at least
    /// 2 strictly monotonic knots are present.
    ///
    /// Returns `false` if `index >= N` or either angle is non-finite.
    pub fn set_knot(&mut self, index: usize, raw: f32, mech: f32) -> bool {
        if index >= N || !raw.is_finite() || !mech.is_finite() {
            return false;
        }
        let cur_len = self.len as usize;
        let (slot, new_len) = if index < cur_len {
            (index, cur_len)
        } else if cur_len < N {
            (cur_len, cur_len + 1)
        } else {
            return false;
        };
        self.raw_rad[slot] = raw;
        self.mech_rad[slot] = mech;
        self.len = new_len as u8;

        // Insertion sort ascending by raw_rad (zero-alloc, O(N) on nearly-sorted data).
        for i in 1..new_len {
            let kr = self.raw_rad[i];
            let km = self.mech_rad[i];
            let mut j = i;
            while j > 0 && self.raw_rad[j - 1] > kr {
                self.raw_rad[j] = self.raw_rad[j - 1];
                self.mech_rad[j] = self.mech_rad[j - 1];
                j -= 1;
            }
            self.raw_rad[j] = kr;
            self.mech_rad[j] = km;
        }

        if new_len >= 2 && self.is_strictly_ascending() {
            self.enabled = true;
        } else {
            self.enabled = false;
        }
        true
    }

    /// Returns the number of bytes required to serialize `knot_count` knots.
    #[inline]
    pub const fn serialized_size(knot_count: usize) -> usize {
        LUT_HEADER_LEN + knot_count * 8
    }

    /// Constructs a [`SensorLut1D`] from paired raw and mechanical angle knot slices.
    ///
    /// Returns `None` if:
    /// - `raw.len() != mech.len()`
    /// - `raw.len() < 2`, `raw.len() > N`, or `raw.len() > u8::MAX as usize`
    /// - any value in `raw` or `mech` is non-finite (`NaN` or `±Inf`)
    /// - `raw` is not strictly monotonic (ascending or descending)
    ///
    /// Descending `raw` inputs are automatically reversed (along with `mech`) so that
    /// internal knots are always stored strictly ascending by `raw_rad`.
    pub fn from_knots(raw: &[f32], mech: &[f32], wrap_2pi: bool) -> Option<Self> {
        let count = raw.len();
        if count != mech.len() || count < 2 || count > N || count > u8::MAX as usize {
            return None;
        }

        for i in 0..count {
            if !raw[i].is_finite() || !mech[i].is_finite() {
                return None;
            }
        }

        let diff0 = raw[1] - raw[0];
        if libm::fabsf(diff0) <= MONOTONIC_EPS {
            return None;
        }
        let ascending = diff0 > 0.0;
        for i in 1..(count - 1) {
            let diff = raw[i + 1] - raw[i];
            if ascending && diff <= MONOTONIC_EPS {
                return None;
            }
            if !ascending && diff >= -MONOTONIC_EPS {
                return None;
            }
        }

        let mut raw_rad = [0.0_f32; N];
        let mut mech_rad = [0.0_f32; N];
        if ascending {
            for i in 0..count {
                raw_rad[i] = raw[i];
                mech_rad[i] = mech[i];
            }
        } else {
            for i in 0..count {
                let src = count - 1 - i;
                raw_rad[i] = raw[src];
                mech_rad[i] = mech[src];
            }
        }

        Some(Self {
            enabled: true,
            wrap_2pi,
            len: count as u8,
            raw_rad,
            mech_rad,
        })
    }

    /// Convenience constructor for a bounded 2-point linear calibration (`wrap_2pi = false`).
    pub fn from_two_point(raw_a: f32, raw_b: f32, mech_a: f32, mech_b: f32) -> Option<Self> {
        Self::from_knots(&[raw_a, raw_b], &[mech_a, mech_b], false)
    }

    /// Applies the forward piecewise-linear mapping `raw -> mech`.
    ///
    /// - When disabled (`!self.is_enabled()`), returns `raw` unchanged.
    /// - When `wrap_2pi == false`, clamps inputs outside `[raw_rad[0], raw_rad[len - 1]]`
    ///   to the endpoint mechanical angle so out-of-range noise cannot blow up.
    /// - When `wrap_2pi == true`, wraps `raw` into `[raw_rad[0], raw_rad[0] + 2π)` and
    ///   interpolates across the periodic seam if the last knot stops short of a full turn.
    pub fn apply(&self, raw: f32) -> f32 {
        if !self.is_enabled() {
            return raw;
        }
        let n = self.len as usize;
        let r0 = self.raw_rad[0];
        let r_last = self.raw_rad[n - 1];

        let x = if self.wrap_2pi {
            wrap_into_period(raw, r0, _2PI)
        } else {
            raw
        };

        if x <= r0 {
            return self.mech_rad[0];
        }
        if x >= r_last {
            if self.wrap_2pi {
                let gap = (r0 + _2PI) - r_last;
                if gap > MONOTONIC_EPS {
                    let sign = if self.mech_rad[n - 1] >= self.mech_rad[0] {
                        1.0
                    } else {
                        -1.0
                    };
                    let m_end = self.mech_rad[0] + sign * _2PI;
                    let t = (x - r_last) / gap;
                    return self.mech_rad[n - 1] + t * (m_end - self.mech_rad[n - 1]);
                }
            }
            return self.mech_rad[n - 1];
        }

        let lo = search_ascending(&self.raw_rad[..n], x);
        let hi = lo + 1;
        let denom = self.raw_rad[hi] - self.raw_rad[lo];
        let t = if libm::fabsf(denom) > MONOTONIC_EPS {
            (x - self.raw_rad[lo]) / denom
        } else {
            0.0
        };
        self.mech_rad[lo] + t * (self.mech_rad[hi] - self.mech_rad[lo])
    }

    /// Applies the inverse piecewise-linear mapping `mech -> raw`.
    ///
    /// Assumes `mech_rad[0..len]` is monotonic (ascending or descending).
    /// Returns `mech` unchanged when disabled.
    pub fn inverse(&self, mech: f32) -> f32 {
        if !self.is_enabled() {
            return mech;
        }
        let n = self.len as usize;
        let m0 = self.mech_rad[0];
        let m_last = self.mech_rad[n - 1];
        let increasing = m_last >= m0;

        if increasing {
            let y = if self.wrap_2pi {
                wrap_into_period(mech, m0, _2PI)
            } else {
                mech
            };
            if y <= m0 {
                return self.raw_rad[0];
            }
            if y >= m_last {
                if self.wrap_2pi {
                    let gap = (m0 + _2PI) - m_last;
                    if gap > MONOTONIC_EPS {
                        let r_end = self.raw_rad[0] + _2PI;
                        let t = (y - m_last) / gap;
                        return self.raw_rad[n - 1] + t * (r_end - self.raw_rad[n - 1]);
                    }
                }
                return self.raw_rad[n - 1];
            }
            let lo = search_ascending(&self.mech_rad[..n], y);
            let hi = lo + 1;
            let denom = self.mech_rad[hi] - self.mech_rad[lo];
            let t = if libm::fabsf(denom) > MONOTONIC_EPS {
                (y - self.mech_rad[lo]) / denom
            } else {
                0.0
            };
            self.raw_rad[lo] + t * (self.raw_rad[hi] - self.raw_rad[lo])
        } else {
            let y = if self.wrap_2pi {
                wrap_into_period_desc(mech, m0, _2PI)
            } else {
                mech
            };
            if y >= m0 {
                return self.raw_rad[0];
            }
            if y <= m_last {
                if self.wrap_2pi {
                    let gap = m_last - (m0 - _2PI);
                    if gap > MONOTONIC_EPS {
                        let r_end = self.raw_rad[0] + _2PI;
                        let t = (m_last - y) / gap;
                        return self.raw_rad[n - 1] + t * (r_end - self.raw_rad[n - 1]);
                    }
                }
                return self.raw_rad[n - 1];
            }
            let lo = search_descending(&self.mech_rad[..n], y);
            let hi = lo + 1;
            let denom = self.mech_rad[hi] - self.mech_rad[lo];
            let t = if libm::fabsf(denom) > MONOTONIC_EPS {
                (y - self.mech_rad[lo]) / denom
            } else {
                0.0
            };
            self.raw_rad[lo] + t * (self.raw_rad[hi] - self.raw_rad[lo])
        }
    }

    /// Resamples a dense monotonic raw-angle capture (e.g. from a slow open-loop
    /// sweep between mechanical stops) into `N` evenly-spaced knots mapping
    /// `raw_i -> mech_i`, with `mech_i` linearly spaced between `mech_min` and
    /// `mech_max`.
    ///
    /// Handles both ascending and descending raw sweeps. Always creates a bounded
    /// (`wrap_2pi = false`) LUT.
    pub fn fit_uniform_from_monotonic(
        samples: &[f32],
        mech_min: f32,
        mech_max: f32,
    ) -> Option<Self> {
        if N < 2 || N > u8::MAX as usize || samples.len() < 2 {
            return None;
        }
        if !mech_min.is_finite() || !mech_max.is_finite() || libm::fabsf(mech_max - mech_min) <= MONOTONIC_EPS {
            return None;
        }

        let sc = samples.len();
        for s in samples {
            if !s.is_finite() {
                return None;
            }
        }

        let diff0 = samples[1] - samples[0];
        if libm::fabsf(diff0) <= MONOTONIC_EPS {
            return None;
        }
        let ascending = diff0 > 0.0;
        for i in 1..(sc - 1) {
            let diff = samples[i + 1] - samples[i];
            if ascending && diff <= MONOTONIC_EPS {
                return None;
            }
            if !ascending && diff >= -MONOTONIC_EPS {
                return None;
            }
        }

        let mut raw_knots = [0.0_f32; N];
        let mut mech_knots = [0.0_f32; N];
        let last_sample = (sc - 1) as f32;
        let last_knot = (N - 1) as f32;

        for i in 0..N {
            let frac_k = (i as f32) / last_knot;
            let u = frac_k * last_sample;
            let mut idx = u as usize;
            if idx >= sc - 1 {
                idx = sc - 2;
            }
            let frac_s = u - (idx as f32);
            raw_knots[i] = samples[idx] + frac_s * (samples[idx + 1] - samples[idx]);
            mech_knots[i] = mech_min + frac_k * (mech_max - mech_min);
        }

        Self::from_knots(&raw_knots, &mech_knots, false)
    }

    /// Serializes the LUT into a compact little-endian byte buffer for NVM storage.
    ///
    /// Returns the number of bytes written, or `0` if `out` is too small.
    ///
    /// Layout:
    /// - `[0..4]`: magic (`b"SLUT"`)
    /// - `[4]`: version (`1`)
    /// - `[5]`: flags (bit 0 = `enabled`, bit 1 = `wrap_2pi`)
    /// - `[6]`: `len` (valid knot count, `0` when disabled)
    /// - `[7]`: reserved (`0`)
    /// - `[8..]`: `len` little-endian `f32` values for `raw_rad`, followed by
    ///   `len` little-endian `f32` values for `mech_rad`.
    pub fn serialize(&self, out: &mut [u8]) -> usize {
        if !self.is_enabled() {
            if out.len() < LUT_HEADER_LEN {
                return 0;
            }
            out[0..4].copy_from_slice(&LUT_MAGIC);
            out[4] = LUT_VERSION;
            out[5] = 0;
            out[6] = 0;
            out[7] = 0;
            return LUT_HEADER_LEN;
        }

        let n = self.len as usize;
        let total = Self::serialized_size(n);
        if out.len() < total {
            return 0;
        }

        let mut flags = FLAG_ENABLED;
        if self.wrap_2pi {
            flags |= FLAG_WRAP_2PI;
        }

        out[0..4].copy_from_slice(&LUT_MAGIC);
        out[4] = LUT_VERSION;
        out[5] = flags;
        out[6] = self.len;
        out[7] = 0;

        let mut off = LUT_HEADER_LEN;
        for i in 0..n {
            out[off..off + 4].copy_from_slice(&self.raw_rad[i].to_le_bytes());
            off += 4;
        }
        for i in 0..n {
            out[off..off + 4].copy_from_slice(&self.mech_rad[i].to_le_bytes());
            off += 4;
        }
        total
    }

    /// Deserializes a [`SensorLut1D`] from a little-endian byte buffer produced
    /// by [`serialize`](Self::serialize).
    ///
    /// Returns `None` on truncated buffers, bad magic/version/flags, invalid knot
    /// counts, non-finite values, or non-monotonic raw angles.
    pub fn deserialize(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < LUT_HEADER_LEN {
            return None;
        }
        if bytes[0..4] != LUT_MAGIC || bytes[4] != LUT_VERSION || bytes[7] != 0 {
            return None;
        }
        let flags = bytes[5];
        if flags & !(FLAG_ENABLED | FLAG_WRAP_2PI) != 0 {
            return None;
        }
        let enabled = (flags & FLAG_ENABLED) != 0;
        let wrap_2pi = (flags & FLAG_WRAP_2PI) != 0;
        let count = bytes[6] as usize;

        if !enabled {
            return if count == 0 && !wrap_2pi {
                Some(Self::disabled())
            } else {
                None
            };
        }

        if count < 2 || count > N {
            return None;
        }
        let needed = Self::serialized_size(count);
        if bytes.len() < needed {
            return None;
        }

        let mut raw = [0.0_f32; N];
        let mut mech = [0.0_f32; N];
        let mut off = LUT_HEADER_LEN;
        for i in 0..count {
            let b = [bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]];
            raw[i] = f32::from_le_bytes(b);
            off += 4;
        }
        for i in 0..count {
            let b = [bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]];
            mech[i] = f32::from_le_bytes(b);
            off += 4;
        }

        Self::from_knots(&raw[..count], &mech[..count], wrap_2pi)
    }
}

/// Wraps `x` into `[base, base + period)`.
#[inline]
fn wrap_into_period(x: f32, base: f32, period: f32) -> f32 {
    let shifted = x - base;
    let wrapped = shifted - libm::floorf(shifted / period) * period;
    base + wrapped
}

/// Wraps `x` into `(base - period, base]`.
#[inline]
fn wrap_into_period_desc(x: f32, base: f32, period: f32) -> f32 {
    let shifted = base - x;
    let wrapped = shifted - libm::floorf(shifted / period) * period;
    base - wrapped
}

/// Binary search on a strictly ascending slice `xs` where `xs[0] < x < xs[last]`.
/// Returns `lo` such that `xs[lo] <= x < xs[lo + 1]`.
#[inline]
fn search_ascending(xs: &[f32], x: f32) -> usize {
    let mut lo = 0;
    let mut hi = xs.len() - 1;
    while hi - lo > 1 {
        let mid = (lo + hi) / 2;
        if xs[mid] <= x {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

/// Binary search on a strictly descending slice `xs` where `xs[0] > x > xs[last]`.
/// Returns `lo` such that `xs[lo] >= x > xs[lo + 1]`.
#[inline]
fn search_descending(xs: &[f32], x: f32) -> usize {
    let mut lo = 0;
    let mut hi = xs.len() - 1;
    while hi - lo > 1 {
        let mid = (lo + hi) / 2;
        if xs[mid] >= x {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{_PI};

    const DEG_TO_RAD: f32 = _PI / 180.0;
    const RAD_TO_DEG: f32 = 180.0 / _PI;

    /// Simulated off-axis TMAG5273 dipole reading with large Bx bias and (+65, +112) mT shift.
    fn simulated_off_axis_raw_rad(mech_rad: f32) -> f32 {
        // True rotating dipole in Y-Z plane (amplitude ~45 mT) with strong off-axis distortion
        // and huge (+65, +112) mT shift plus a large Bx component coupling slightly into By/Bz.
        let bx = 180.0 + 12.0 * libm::sinf(mech_rad + 0.4);
        let by = 45.0 * libm::sinf(mech_rad) + 65.0 * 0.25 + 0.04 * bx;
        let bz = 45.0 * libm::cosf(mech_rad) + 112.0 * 0.25 - 0.03 * bx;
        libm::atan2f(by, bz)
    }

    #[test]
    fn disabled_passthrough() {
        let lut: SensorLut1D<16> = SensorLut1D::disabled();
        assert!(!lut.is_enabled());
        assert_eq!(lut.apply(-1.23), -1.23);
        assert_eq!(lut.apply(0.0), 0.0);
        assert_eq!(lut.apply(4.56), 4.56);
        assert_eq!(lut.inverse(2.34), 2.34);
    }

    #[test]
    fn from_knots_ascending_and_descending() {
        let raw_asc = [-1.0, 0.0, 1.5, 2.0];
        let mech_asc = [0.0, 0.5, 1.2, 2.0];
        let lut_asc: SensorLut1D<8> = SensorLut1D::from_knots(&raw_asc, &mech_asc, false).unwrap();
        assert!(lut_asc.is_enabled());
        assert_eq!(lut_asc.len, 4);
        assert!((lut_asc.apply(0.75) - 0.85).abs() < 1e-5);

        let raw_desc = [2.0, 1.5, 0.0, -1.0];
        let mech_desc = [2.0, 1.2, 0.5, 0.0];
        let lut_desc: SensorLut1D<8> =
            SensorLut1D::from_knots(&raw_desc, &mech_desc, false).unwrap();
        assert_eq!(lut_desc, lut_asc);

        // Non-monotonic, NaN, mismatched lengths, too few / too many knots rejected.
        assert!(SensorLut1D::<8>::from_knots(&[0.0, 1.0, 0.5], &[0.0, 1.0, 2.0], false).is_none());
        assert!(SensorLut1D::<8>::from_knots(&[0.0, f32::NAN], &[0.0, 1.0], false).is_none());
        assert!(SensorLut1D::<8>::from_knots(&[0.0, 1.0], &[0.0], false).is_none());
        assert!(SensorLut1D::<8>::from_knots(&[0.0], &[0.0], false).is_none());
        assert!(SensorLut1D::<2>::from_knots(&[0.0, 1.0, 2.0], &[0.0, 1.0, 2.0], false).is_none());
        assert!(SensorLut1D::<4>::from_knots(&[1.0, 1.0], &[0.0, 1.0], false).is_none());
    }

    #[test]
    fn from_two_point_and_endpoint_clamping() {
        let lut: SensorLut1D<4> = SensorLut1D::from_two_point(0.2, 1.2, -0.5, 1.5).unwrap();
        assert!(!lut.wrap_2pi);
        assert_eq!(lut.apply(-10.0), -0.5);
        assert_eq!(lut.apply(0.2), -0.5);
        assert!((lut.apply(0.7) - 0.5).abs() < 1e-6);
        assert_eq!(lut.apply(1.2), 1.5);
        assert_eq!(lut.apply(99.0), 1.5);

        assert_eq!(lut.inverse(-5.0), 0.2);
        assert!((lut.inverse(0.5) - 0.7).abs() < 1e-6);
        assert_eq!(lut.inverse(5.0), 1.2);
    }

    #[test]
    fn linearize_off_axis_tmag5273_under_1_deg_rms() {
        // Bounded 1-DOF joint sweep (e.g. -60° to +60°).
        const KNOTS: usize = 17;
        let mech_min = -60.0 * DEG_TO_RAD;
        let mech_max = 60.0 * DEG_TO_RAD;

        let mut raw_knots = [0.0_f32; KNOTS];
        let mut mech_knots = [0.0_f32; KNOTS];
        for i in 0..KNOTS {
            let t = (i as f32) / ((KNOTS - 1) as f32);
            let m = mech_min + t * (mech_max - mech_min);
            mech_knots[i] = m;
            raw_knots[i] = simulated_off_axis_raw_rad(m);
        }

        let lut: SensorLut1D<KNOTS> =
            SensorLut1D::from_knots(&raw_knots, &mech_knots, false).unwrap();

        let eval_count = 241;
        let mut raw_sq_err = 0.0_f32;
        let mut lut_sq_err = 0.0_f32;
        for i in 0..eval_count {
            let t = (i as f32) / ((eval_count - 1) as f32);
            let true_m = mech_min + t * (mech_max - mech_min);
            let raw = simulated_off_axis_raw_rad(true_m);
            let est_m = lut.apply(raw);
            let e_raw = (raw - true_m) * RAD_TO_DEG;
            let e_lut = (est_m - true_m) * RAD_TO_DEG;
            raw_sq_err += e_raw * e_raw;
            lut_sq_err += e_lut * e_lut;
        }
        let raw_rms_deg = libm::sqrtf(raw_sq_err / (eval_count as f32));
        let lut_rms_deg = libm::sqrtf(lut_sq_err / (eval_count as f32));

        assert!(
            raw_rms_deg > 10.0,
            "expected large raw distortion, got {raw_rms_deg:.2}°"
        );
        assert!(
            lut_rms_deg < 1.0,
            "expected linearized RMS < 1.0°, got {lut_rms_deg:.4}°"
        );
    }

    #[test]
    fn apply_inverse_roundtrip_bounded_and_wrap() {
        let raw = [0.0, 0.8, 1.9, 3.0];
        let mech = [0.0, 1.1, 2.0, 3.2];
        let lut: SensorLut1D<8> = SensorLut1D::from_knots(&raw, &mech, false).unwrap();
        for i in 0..=40 {
            let r = (i as f32) * 3.0 / 40.0;
            let m = lut.apply(r);
            let r2 = lut.inverse(m);
            assert!((r2 - r).abs() < 1e-4, "r={r}, m={m}, r2={r2}");
        }

        // Continuous 360° wrap-around across seam.
        const W: usize = 8;
        let mut r_w = [0.0_f32; W];
        let mut m_w = [0.0_f32; W];
        for i in 0..W {
            let base = (i as f32) * _2PI / (W as f32);
            r_w[i] = base;
            m_w[i] = base + 0.12 * libm::sinf(base);
        }
        let wlut: SensorLut1D<W> = SensorLut1D::from_knots(&r_w, &m_w, true).unwrap();
        for i in -10..=50 {
            let r = (i as f32) * _2PI / 40.0;
            let m = wlut.apply(r);
            let r_back = wlut.inverse(m);
            let diff = wrap_into_period(r_back - r + _PI, 0.0, _2PI) - _PI;
            assert!(libm::fabsf(diff) < 1e-3, "r={r}, m={m}, r_back={r_back}");
        }
    }

    #[test]
    fn fit_uniform_from_monotonic_asc_and_desc() {
        const S: usize = 121;
        let mech_min = -1.0_f32;
        let mech_max = 1.0_f32;
        let mut asc_samples = [0.0_f32; S];
        let mut desc_samples = [0.0_f32; S];
        for i in 0..S {
            let t = (i as f32) / ((S - 1) as f32);
            let m = mech_min + t * (mech_max - mech_min);
            asc_samples[i] = m + 0.18 * libm::sinf(m * 1.4) + 0.3;
            desc_samples[i] = asc_samples[i];
        }
        desc_samples.reverse();

        let lut_asc: SensorLut1D<16> =
            SensorLut1D::fit_uniform_from_monotonic(&asc_samples, mech_min, mech_max).unwrap();
        // Descending sweep where samples[0] is at mech_max and samples[last] is at mech_min.
        let lut_desc: SensorLut1D<16> =
            SensorLut1D::fit_uniform_from_monotonic(&desc_samples, mech_max, mech_min).unwrap();

        assert!(lut_asc.is_enabled());
        assert!(!lut_asc.wrap_2pi);
        assert_eq!(lut_asc.len, 16);

        // Check accuracy against true ascending curve.
        let mut sq = 0.0_f32;
        for i in 0..S {
            let t = (i as f32) / ((S - 1) as f32);
            let true_m = mech_min + t * (mech_max - mech_min);
            let err = lut_asc.apply(asc_samples[i]) - true_m;
            sq += err * err;

            // Descending sweep maps reversed samples from mech_min -> mech_max.
            let true_m_desc = mech_max - t * (mech_max - mech_min);
            let err_d = lut_desc.apply(desc_samples[i]) - true_m_desc;
            assert!(libm::fabsf(err_d) < 0.02, "err_d={err_d}");
        }
        let rms = libm::sqrtf(sq / (S as f32));
        assert!(rms < 0.005, "expected rms < 0.005 rad, got {rms}");
    }

    #[test]
    fn serialize_deserialize_roundtrip_and_reject_bad_data() {
        let raw = [0.0, 0.5, 1.2, 2.5];
        let mech = [0.0, 0.6, 1.3, 2.5];
        let lut: SensorLut1D<8> = SensorLut1D::from_knots(&raw, &mech, true).unwrap();

        let mut buf = [0u8; SensorLut1D::<8>::serialized_size(8)];
        let written = lut.serialize(&mut buf);
        assert_eq!(written, SensorLut1D::<8>::serialized_size(4));

        let decoded: SensorLut1D<8> = SensorLut1D::deserialize(&buf[..written]).unwrap();
        assert_eq!(decoded, lut);

        // Truncated payload (checked while enabled LUT bytes are still in `buf`).
        assert!(SensorLut1D::<8>::deserialize(&buf[..written - 1]).is_none());

        // Disabled round-trip.
        let dis: SensorLut1D<8> = SensorLut1D::disabled();
        let w_dis = dis.serialize(&mut buf);
        assert_eq!(w_dis, LUT_HEADER_LEN);
        assert_eq!(SensorLut1D::<8>::deserialize(&buf[..w_dis]).unwrap(), dis);

        // Buffer too small.
        let mut tiny = [0u8; 4];
        assert_eq!(lut.serialize(&mut tiny), 0);

        // Malformed inputs rejected (restore enabled LUT bytes first).
        let written = lut.serialize(&mut buf);
        assert!(SensorLut1D::<8>::deserialize(&buf[..7]).is_none());
        let mut bad = buf;
        bad[0] = b'X';
        assert!(SensorLut1D::<8>::deserialize(&bad[..written]).is_none());

        bad = buf;
        bad[4] = 99;
        assert!(SensorLut1D::<8>::deserialize(&bad[..written]).is_none());

        bad = buf;
        bad[5] |= 0x80;
        assert!(SensorLut1D::<8>::deserialize(&bad[..written]).is_none());

        bad = buf;
        bad[6] = 9; // > N
        assert!(SensorLut1D::<8>::deserialize(&bad[..written]).is_none());
    }

    #[test]
    fn set_knot_sort_enable_clear_and_flags() {
        let mut lut: SensorLut1D<4> = SensorLut1D::disabled();
        assert_eq!(lut.flags_byte(), 0);

        // Single knot: not enabled yet.
        assert!(lut.set_knot(0, 1.0, 2.0));
        assert_eq!(lut.len, 1);
        assert!(!lut.is_enabled());
        assert_eq!(lut.flags_byte(), 0);

        // Second knot out of order: sorted ascending & auto-enabled.
        assert!(lut.set_knot(1, 0.0, 0.0));
        assert_eq!(lut.len, 2);
        assert!(lut.is_enabled());
        assert_eq!(lut.raw_rad[0], 0.0);
        assert_eq!(lut.raw_rad[1], 1.0);
        assert_eq!(lut.flags_byte(), 0b01);
        assert!((lut.apply(0.5) - 1.0).abs() < 1e-6);

        // Toggle wrap_2pi flag.
        lut.wrap_2pi = true;
        assert_eq!(lut.flags_byte(), 0b11);

        // Disable keeps knots.
        assert!(lut.set_enabled(false));
        assert!(!lut.is_enabled());
        assert_eq!(lut.len, 2);
        assert_eq!(lut.flags_byte(), 0b10);

        // Re-enable succeeds with 2 monotonic knots.
        assert!(lut.set_enabled(true));
        assert!(lut.is_enabled());

        // Replace knot 0.
        assert!(lut.set_knot(0, -1.0, -2.0));
        assert_eq!(lut.len, 2);
        assert!((lut.apply(0.0) - 0.0).abs() < 1e-6);

        // Reject out-of-range index and non-finite inputs.
        assert!(!lut.set_knot(4, 2.0, 4.0));
        assert!(!lut.set_knot(2, f32::NAN, 1.0));
        assert!(!lut.set_knot(2, 2.0, f32::INFINITY));

        // Clear resets everything.
        lut.clear();
        assert!(!lut.is_enabled());
        assert_eq!(lut.len, 0);
        assert_eq!(lut.flags_byte(), 0);
        assert!(!lut.set_enabled(true));
    }
}
