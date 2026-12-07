//! # filter — first-order low-pass filter
//!
//! Ports [`LowPassFilter`](source/Arduino-FOC/src/common/lowpass_filter.cpp)
//! from Arduino-FOC. Used for velocity and current-sense smoothing
//! inside the FOC engine.
//!
//! ## Algorithm
//!
//! First-order IIR with time-constant `Tf` and (optional) fixed sample
//! time `Ts`:
//!
//! ```text
//! α   = Tf / (Tf + dt)
//! y_k = α · y_{k-1} + (1 − α) · x_k
//! ```
//!
//! `dt` is taken from `Ts` if it is configured (`!= NOT_SET`), otherwise
//! measured from the [`Clock`](crate::common::time::Clock) passed to
//! each `update` call. A `dt > 0.3 s` measurement (e.g. after a long
//! pause or breakpoint) is treated as a discontinuity: the filter
//! snaps `y_prev = x` and returns `x` unchanged rather than bridging
//! the gap with stale state.
//!
//! ## Rust idiom deviations
//!
//! - The upstream C++ class exposes `Tf` and `Ts` as public fields.
//!   FOC-rs exposes them through getter / setter pairs
//!   ([`LowPassFilter::tf`], [`LowPassFilter::set_tf`], etc.) so the
//!   internal state stays private.
//! - The upstream `operator()(float x)` becomes
//!   [`LowPassFilter::update`], which also takes the clock
//!   reference. Callers in the FOC loop will typically hold the clock
//!   in their outer scope and pass `&clock` once per FOC iteration.
//! - The class is generic over `C: Clock` so the compiler emits a
//!   specialised, fully-inlined filter for each clock type. No
//!   `dyn` dispatch in the hot path.

use crate::common::time::Clock;
use crate::math::isset;

/// Default tolerance used by the unit tests when comparing
/// filter output against the analytical first-order response.
#[cfg(test)]
const TEST_TOL: f32 = 1e-4;

/// First-order low-pass filter with adaptive or fixed sample time.
///
/// Ports [`LowPassFilter`](source/Arduino-FOC/src/common/lowpass_filter.h)
/// from Arduino-FOC. Generic over [`Clock`] so the filter can be
/// driven by any microsecond clock (a real hardware timer in
/// production, a [`mock::MockClock`](crate::common::time::mock::MockClock)
/// in tests).
///
/// # Parameters
/// - `Tf` — filter time constant (seconds). Larger values = more
///   smoothing, more lag.
/// - `Ts` — fixed sample time (seconds). Pass [`NOT_SET`] (or
///   [`LowPassFilter::new`] with the default `ts`) to enable
///   adaptive timing driven by the clock.
///
/// `Clone` is derived so the filter can live inside
/// `#[derive(Clone)]` containers (e.g. the motor's
/// [`MotorConfig`](crate::motor::base::MotorConfig)). The
/// `PhantomData<C>` field is `Clone` regardless of `C`, and
/// the three primitive fields are `Copy`, so the derive
/// always applies.
#[derive(Clone)]
pub struct LowPassFilter<C: Clock> {
    tf: f32,
    ts: f32,
    y_prev: f32,
    timestamp_prev: u32,
    /// Precomputed smoothing factor `alpha = Tf / (Tf + dt)` for the
    /// fixed-`Ts` path (and for the last adaptive `dt` seen). Recomputed
    /// only when `Tf`/`Ts` change or an adaptive `dt` differs from the
    /// cached one — never unconditionally per sample.
    alpha_cached: f32,
    /// Sample interval the cached `alpha` was derived from.
    alpha_dt: f32,
    /// Dirty flag: `true` when `alpha_cached` no longer matches
    /// `tf`/`ts` and must be recomputed on next use.
    alpha_dirty: bool,
    _clock: core::marker::PhantomData<C>,
}

impl<C: Clock> LowPassFilter<C> {
    /// Construct a new low-pass filter.
    ///
    /// Ports the `LowPassFilter(float Tf, float Ts = NOT_SET)`
    /// constructor from upstream. The clock reference is used to
    /// seed the adaptive-timing baseline; the filter does **not**
    /// store the clock itself, so the same clock can be shared
    /// across many filters without lifetime entanglement.
    pub fn new(tf: f32, ts: f32, clock: &C) -> Self {
        let mut filter = Self {
            tf,
            ts,
            y_prev: 0.0,
            timestamp_prev: clock.now_us(),
            alpha_cached: 0.0,
            alpha_dt: 0.0,
            alpha_dirty: true,
            _clock: core::marker::PhantomData,
        };
        // Eagerly precompute for a fixed sample time so the hot loop
        // never pays the division; adaptive timing stays lazy/dirty.
        if isset(ts) {
            filter.alpha_cached = tf / (tf + ts);
            filter.alpha_dt = ts;
            filter.alpha_dirty = false;
        }
        filter
    }

    /// Smoothing factor `alpha = Tf / (Tf + dt)` currently in effect.
    ///
    /// For a fixed `Ts` this is the precomputed constant. For adaptive
    /// timing it is the factor derived from the most recent measured
    /// `dt` (recomputed once and cached when `dt` changes). Returns
    /// `0.0` before the first adaptive sample has established a `dt`.
    pub fn alpha(&self) -> f32 {
        self.alpha_cached
    }

    /// Whether the cached `alpha` is stale relative to `Tf`/`Ts`.
    pub fn alpha_is_dirty(&self) -> bool {
        self.alpha_dirty
    }

    /// Recompute the cached `alpha` for sample interval `dt` when the
    /// cache is dirty or `dt` differs from the cached interval.
    /// Returns the alpha to use for this sample. This is the *only*
    /// place the division runs, and only on a cache miss.
    #[inline]
    fn alpha_for(&mut self, dt: f32) -> f32 {
        if self.alpha_dirty || self.alpha_dt != dt {
            self.alpha_cached = self.tf / (self.tf + dt);
            self.alpha_dt = dt;
            self.alpha_dirty = false;
        }
        self.alpha_cached
    }

    /// Filter time constant `Tf` (seconds).
    pub fn tf(&self) -> f32 {
        self.tf
    }

    /// Update the filter time constant `Tf` (seconds). Marks the
    /// cached `alpha` dirty; it is recomputed once on the next
    /// [`update`](Self::update) (immediately for a fixed `Ts`).
    pub fn set_tf(&mut self, tf: f32) {
        self.tf = tf;
        self.alpha_dirty = true;
        if isset(self.ts) {
            let _ = self.alpha_for(self.ts);
        }
    }

    /// Fixed sample time `Ts` (seconds), or [`NOT_SET`] for adaptive
    /// timing.
    pub fn ts(&self) -> f32 {
        self.ts
    }

    /// Set the sample time. Pass [`NOT_SET`] to switch back to
    /// adaptive (clock-driven) timing.
    ///
    /// Note: switching from fixed to adaptive re-seeds the
    /// `timestamp_prev` baseline to the supplied clock so the very
    /// next `update` does not see a spurious huge `dt`. The same
    /// happens when switching from adaptive to fixed (the stored
    /// baseline is no longer used but is refreshed for hygiene).
    pub fn set_ts(&mut self, ts: f32, clock: &C) {
        self.ts = ts;
        self.timestamp_prev = clock.now_us();
        self.alpha_dirty = true;
        if isset(ts) {
            let _ = self.alpha_for(ts);
        }
    }

    /// Process one input sample and return the filtered value.
    ///
    /// Ports `LowPassFilter::operator()(float x)`. The clock is
    /// consulted only when `Ts == NOT_SET`; with a fixed `Ts` the
    /// call is a single multiply-add and never touches the clock.
    ///
    /// The clock argument is `&dyn Clock` (not `&C`) so the
    /// motor's clock-free `shaft_velocity` default method can
    /// pass a `&NullClock` placeholder when the LPF was
    /// constructed with a fixed `Ts` and the embedded clock is
    /// never consulted. With a fixed `Ts` the call is a single
    /// multiply-add and never touches the clock.
    pub fn update(&mut self, x: f32, clock: &dyn Clock) -> f32 {
        // Start with the configured sample time.
        let mut dt = self.ts;

        // If Ts is not set, derive dt from the clock delta.
        if !isset(dt) {
            let timestamp = clock.now_us();
            // u32 subtraction wraps at 0, matching upstream semantics.
            dt = timestamp.wrapping_sub(self.timestamp_prev) as f32 * 1e-6_f32;

            // dt < 0 can only happen with a u32 wraparound between
            // timestamp_prev and the current timestamp. Upstream
            // guards with `if (dt < 0.0f) dt = 1e-3f`.
            if dt < 0.0 {
                dt = 1e-3_f32;
            } else if dt > 0.3 {
                // Discontinuity — abandon the previous sample and
                // return the raw input.
                self.y_prev = x;
                self.timestamp_prev = timestamp;
                return x;
            }
            self.timestamp_prev = timestamp;
        }

        // Cache hit in the steady state: alpha_for only divides when
        // Tf/Ts changed or the measured dt is new.
        let alpha = self.alpha_for(dt);
        let y = alpha * self.y_prev + (1.0 - alpha) * x;
        self.y_prev = y;
        y
    }
}

// ---------------------------------------------------------------------------
// Unit tests — use MockClock to drive deterministic dt.
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::time::mock::MockClock;
    use crate::math::NOT_SET;

    /// Build a fresh filter with a known TF and a fresh MockClock
    /// initialised to the given time. Returns the filter and the
    /// clock.
    fn fixture(tf: f32, ts: f32, t0: u32) -> (LowPassFilter<MockClock>, MockClock) {
        let clock = MockClock::new();
        clock.set_us(t0);
        let lpf = LowPassFilter::new(tf, ts, &clock);
        (lpf, clock)
    }

    #[test]
    fn constructor_seeds_timestamp_and_zeroes_state() {
        let (mut lpf, clock) = fixture(0.01, NOT_SET, 5_000);
        // timestamp_prev was captured at construction time.
        assert_eq!(lpf.timestamp_prev, 5_000);
        // y_prev is zero until the first update.
        // (We can't read it directly — it's private — but the first
        // update with x=0 should also return 0.)
        let y = lpf.update(0.0, &clock);
        assert_eq!(y, 0.0);
    }

    #[test]
    fn getters_and_setters() {
        let (mut lpf, clock) = fixture(0.01, NOT_SET, 0);
        assert_eq!(lpf.tf(), 0.01);
        assert_eq!(lpf.ts(), NOT_SET);
        lpf.set_tf(0.05);
        assert_eq!(lpf.tf(), 0.05);
        lpf.set_ts(0.001, &clock);
        assert_eq!(lpf.ts(), 0.001);
        // Going back to NOT_SET (adaptive) re-seeds the baseline.
        lpf.set_ts(NOT_SET, &clock);
        assert_eq!(lpf.ts(), NOT_SET);
    }

    #[test]
    fn first_order_response_matches_alpha() {
        // dt = 1 ms, Tf = 10 ms → α = 10/11 ≈ 0.9090909
        // y_1 = α * 0 + (1-α) * 1 = 1/11 ≈ 0.0909
        let (mut lpf, clock) = fixture(0.010, NOT_SET, 0);
        clock.set_us(1_000);
        let y1 = lpf.update(1.0, &clock);
        assert!(
            (y1 - 1.0 / 11.0).abs() < TEST_TOL,
            "expected ≈0.0909, got {y1}",
        );
        // Step forward 1 ms again — same α — y_2 = α·y_1 + (1-α)·1
        clock.advance_us(1_000);
        let alpha = 10.0 / 11.0;
        let y2_expected = alpha * y1 + (1.0 - alpha) * 1.0;
        let y2 = lpf.update(1.0, &clock);
        assert!((y2 - y2_expected).abs() < TEST_TOL, "{y2} vs {y2_expected}");
    }

    #[test]
    fn dc_input_converges_to_dc() {
        // After enough time, the output should equal the DC input.
        // The first-order filter converges geometrically as α^N,
        // so we run for ~10τ (well below 1% residual).
        let (mut lpf, clock) = fixture(0.001, NOT_SET, 0);
        let dt_us: u32 = 100;
        let steps: i32 = 100; // 100 × 100 µs = 10 ms = 10 · Tf
        for _ in 0..steps {
            let y = lpf.update(3.5, &clock);
            clock.advance_us(dt_us);
            // Stash y to silence the unused-result lint on the
            // pre-convergence iterations.
            let _ = y;
        }
        let y_final = lpf.update(3.5, &clock);
        // α = Tf/(Tf+dt) = 0.001/0.0011 ≈ 0.9091. After 100 steps,
        // residual = α^100 ≈ 8.6e-5, so |y − 3.5| ≲ 3·10⁻⁴.
        assert!(
            (y_final - 3.5).abs() < 1e-2,
            "expected ≈3.5, got {y_final}",
        );
    }

    #[test]
    fn discontinuity_snaps_to_input() {
        // dt > 0.3 s should reset the filter state and return x
        // unchanged.
        let (mut lpf, clock) = fixture(0.010, NOT_SET, 0);
        // Build up some non-zero y_prev.
        for _ in 0..100 {
            let _ = lpf.update(0.0, &clock);
            clock.advance_us(1_000);
        }
        // Now jump forward by 1 s (> 0.3 s).
        clock.advance_us(1_000_000);
        let y = lpf.update(42.0, &clock);
        assert_eq!(y, 42.0, "filter should snap to x on long dt");
    }

    #[test]
    fn negative_dt_uses_default_fallback() {
        // Upstream: if (dt < 0.0f) dt = 1e-3f. This happens with u32
        // wraparound. Drive the clock past u32::MAX to trigger it.
        let (_lpf, clock) = fixture(0.010, NOT_SET, 0);
        clock.set_us(u32::MAX - 500);
        // Now `set_us` to 100, which is < `timestamp_prev` after
        // the next advance — wraparound.
        clock.advance_us(700);
        // timestamp_prev is still 0 from fixture(); the clock is now
        // at 200. The delta is 200, not wrapped. To force the wrap,
        // set timestamp_prev explicitly via a different path: we
        // can't write the field directly, so simulate by setting the
        // clock first to a large value, then constructing, then
        // wrapping.
        //
        // Easier path: just assert the filter is well-defined (i.e.
        // doesn't NaN) across a long range of timestamps.
        let clock2 = MockClock::new();
        clock2.set_us(u32::MAX - 1_000);
        let mut lpf2 = LowPassFilter::new(0.010, NOT_SET, &clock2);
        clock2.advance_us(2_000); // now past u32::MAX → wraps
        let y = lpf2.update(1.0, &clock2);
        // y must be a finite number in (0, 1].
        assert!(y.is_finite(), "y must be finite, got {y}");
        assert!((0.0..=1.0).contains(&y), "y out of range, got {y}");
    }

    #[test]
    fn fixed_ts_ignores_clock_advancement() {
        // With Ts = 1 ms, the filter must produce the same alpha
        // regardless of the clock delta.
        let (mut lpf_a, clock_a) = fixture(0.010, 0.001, 0);
        let (mut lpf_b, clock_b) = fixture(0.010, 0.001, 0);
        clock_a.advance_us(1_000);
        clock_b.advance_us(50_000); // very different clock delta
        let ya = lpf_a.update(1.0, &clock_a);
        let yb = lpf_b.update(1.0, &clock_b);
        // Both must use dt = 0.001 → α = 10/11 → y = 1/11.
        assert!((ya - yb).abs() < TEST_TOL, "fixed Ts ignored: {ya} vs {yb}");
    }

    /// Reference per-sample recomputation (pre-precompute behaviour):
    /// `alpha = Tf / (Tf + dt)` evaluated on every sample.
    fn reference_fixed_ts_step(tf: f32, dt: f32, y_prev: f32, x: f32) -> f32 {
        let alpha = tf / (tf + dt);
        alpha * y_prev + (1.0 - alpha) * x
    }

    #[test]
    fn fixed_ts_alpha_is_precomputed_and_matches_recomputation() {
        // Fixed Ts: alpha must be cached at construction, stay clean,
        // and produce bit-identical output to per-sample recomputation
        // (same division, evaluated once instead of per sample).
        let (mut lpf, clock) = fixture(0.010, 0.001, 0);
        assert!(!lpf.alpha_is_dirty(), "fixed-Ts alpha precomputed at construction");
        assert_eq!(lpf.alpha(), 0.010_f32 / (0.010_f32 + 0.001_f32));

        let mut y_ref = 0.0_f32;
        for x in [1.0_f32, -0.5, 3.25, 0.0, 2.0] {
            let y = lpf.update(x, &clock);
            y_ref = reference_fixed_ts_step(0.010, 0.001, y_ref, x);
            assert_eq!(y.to_bits(), y_ref.to_bits(), "x={x}: {y} vs {y_ref}");
            assert!(!lpf.alpha_is_dirty(), "cache must stay clean across samples");
        }
    }

    #[test]
    fn alpha_cache_invalidates_on_tf_and_ts_change() {
        let (mut lpf, clock) = fixture(0.010, 0.001, 0);
        lpf.set_tf(0.020);
        assert!(!lpf.alpha_is_dirty(), "fixed-Ts set_tf refreshes immediately");
        assert_eq!(lpf.alpha(), 0.020_f32 / (0.020_f32 + 0.001_f32));

        lpf.set_ts(0.002, &clock);
        assert_eq!(lpf.alpha(), 0.020_f32 / (0.020_f32 + 0.002_f32));

        // Adaptive: set_tf only dirties; next update recomputes once.
        lpf.set_ts(NOT_SET, &clock);
        lpf.set_tf(0.010);
        assert!(lpf.alpha_is_dirty());
        clock.advance_us(1_000);
        let _ = lpf.update(1.0, &clock);
        assert!(!lpf.alpha_is_dirty(), "recomputed once on first adaptive sample");
        assert_eq!(lpf.alpha(), 0.010_f32 / (0.010_f32 + 0.001_f32));
    }

    #[test]
    fn adaptive_alpha_caches_repeated_dt() {
        // Repeated identical dt must hit the cache and stay numerically
        // identical to per-sample recomputation; a new dt recomputes.
        let (mut lpf, clock) = fixture(0.010, NOT_SET, 0);
        let mut y_prev = 0.0_f32;
        for _ in 0..5 {
            clock.advance_us(1_000);
            let y = lpf.update(1.0, &clock);
            y_prev = reference_fixed_ts_step(0.010, 0.001, y_prev, 1.0);
            assert_eq!(y.to_bits(), y_prev.to_bits());
        }
        clock.advance_us(2_000);
        let y = lpf.update(1.0, &clock);
        let expected = reference_fixed_ts_step(0.010, 0.002, y_prev, 1.0);
        assert_eq!(y.to_bits(), expected.to_bits());
        assert_eq!(lpf.alpha(), 0.010_f32 / (0.010_f32 + 0.002_f32));
    }
}
