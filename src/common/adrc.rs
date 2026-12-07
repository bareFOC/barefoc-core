//! # adrc — 2nd-order linear ADRC (LADRC) joint controller
//!
//! Active Disturbance Rejection Control for the outer joint position loop,
//! as specified by the `add-adrc-kinematics-controller` OpenSpec change
//! (design: `openspec/changes/add-adrc-kinematics-controller/design.md`).
//! There is no upstream SimpleFOC class for ADRC — the theory reference is
//! Gao's bandwidth-parameterization method for linear ADRC:
//!
//! - Z. Gao, "Scaling and bandwidth-parameterization based tuning techniques
//!   for active disturbance rejection control," *IEEE Trans. Ind. Informat.*,
//!   2006 — observer/controller gains are placed by choosing a controller
//!   bandwidth `ωc` and an observer bandwidth `ωo`.
//!
//! ## Plant model and algorithm
//!
//! The joint is modelled as a nominal double integrator driven by the outer
//! command `u` (joint velocity setpoint, rad/s):
//!
//! ```text
//! θ̈ = b0 · u + f(θ, θ̇, τext, ΔJ)
//! ```
//!
//! where `b0` is the nominal control gain (≈ `Kt / Jnom` in torque units, or
//! the nominal inverse-inertia scale in velocity units) and `f` lumps every
//! unmodelled effect: gravity torque, payload inertia mismatch, tendon /
//! gearbox friction, and 2-DOF cross-coupling reaction torques. A 3-state
//! Extended State Observer (ESO) estimates `[θ̂, θ̂̇, f̂] = [z1, z2, z3]`:
//!
//! ```text
//! e  = z1 − θmeas
//! ż1 = z2 − β1·e
//! ż2 = z3 + b0·usat − β2·e
//! ż3 = −β3·e
//! ```
//!
//! and the disturbance-cancelling PD law is
//!
//! ```text
//! u = (kp·(θref − z1) − kd·z2 − z3) / b0
//! ```
//!
//! ## Bandwidth parameterization (Gao)
//!
//! ```text
//! β1 = 3·ωo,   β2 = 3·ωo²,   β3 = ωo³        (observer poles at −ωo)
//! kp = ωc²,    kd = 2·ωc                     (controller poles at −ωc)
//! ```
//!
//! `β1..β3`, `kp`, `kd` are *precomputed* whenever `ωc`, `ωo`, or `b0`
//! changes (the same dirty-flag pattern as
//! [`LowPassFilter`](super::filter::LowPassFilter)'s cached `alpha`): setters
//! mark the gains dirty and recompute them immediately (the fixed-step
//! analogue of the filter's eager fixed-`Ts` path), and [`update`](Self::update)
//! re-checks the dirty flag before stepping. The per-tick hot path never
//! recomputes gains — it is a handful of multiply-adds.
//!
//! ## Saturation anti-windup (`u_sat` feedback)
//!
//! The ESO is driven by the *saturated* command from the previous tick
//! (`last_u_sat`), never the raw `u`. When the output clamps at `limit`
//! (velocity / current limit, or a `BoundaryLut2D` clamp upstream), the
//! observer therefore explains the measured motion with the command the
//! plant actually received, and `z3` converges to the true lumped
//! disturbance instead of winding up against the unreachable raw command.
//!
//! ## Stability & noise guards
//!
//! - `b0`, `ωc`, `ωo` must be finite and strictly positive; setters reject
//!   invalid values (returning `false`, state untouched) and
//!   [`try_new`](Self::try_new) returns `None`.
//! - Because `β3 = ωo³`, high observer bandwidth amplifies encoder
//!   quantization noise. At a 1 kHz outer loop keep `ωo ≤ 120 rad/s`
//!   (typically `ωo ≈ 3–5·ωc`); this is guidance, not a hard reject — the
//!   hard validity envelope lives in
//!   `barefoc_registers::adrc_params_valid`.
//! - Underestimating `b0` relative to the true gain raises the effective
//!   loop gain and can ring; tune `b0` slightly high.
//! - [`reset`](Self::reset) re-seeds the observer (`z1 = meas`, `z2 = z3 =
//!   last_u_sat = 0`) and must be called on enable / mode switch so a stale
//!   disturbance estimate does not kick the joint.
//!
//! ## Rust idiom deviations
//!
//! - [`update`](Self::update) is the design's `update(target, meas, dt)`
//!   signature (the upstream `PIDController::operator()(error)` shape does
//!   not apply: ADRC needs the measured position and the step explicitly).
//! - `limit <= 0` (or `NOT_SET`-style sentinel values) means *unlimited*,
//!   mirroring [`PIDController`](super::pid::PIDController)'s
//!   `isset(limit)` convention; a finite positive limit clamps `u`.
//! - A non-finite or non-positive `dt` (or non-finite target/measurement)
//!   freezes the step and returns the previous `last_u_sat`, so a bad
//!   sample cannot poison the observer state.

use crate::math::NOT_SET;

/// Default controller bandwidth `ωc` (rad/s) for [`AdrcController::default`].
pub const DEFAULT_ADRC_OMEGA_C: f32 = 15.0;
/// Default observer bandwidth `ωo` (rad/s) for [`AdrcController::default`].
///
/// Conservative for a 1 kHz outer loop (see the module-level noise guard).
pub const DEFAULT_ADRC_OMEGA_O: f32 = 60.0;
/// Default nominal control gain `b0` for [`AdrcController::default`].
pub const DEFAULT_ADRC_B0: f32 = 1.0;
/// Default symmetric output limit (command units) for
/// [`AdrcController::default`]; mirrors the outer-PID limit default.
pub const DEFAULT_ADRC_LIMIT: f32 = 50.0;

/// 2nd-order linear ADRC controller with a 3-state Extended State Observer.
///
/// See the [module documentation](self) for the ESO equations, Gao's
/// bandwidth parameterization, and the `u_sat` anti-windup loop. State is
/// `z1, z2, z3, last_u_sat` plus the three tuning parameters and the
/// precomputed gains.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdrcController {
    /// Observer state `ẑ1` — estimated joint position `θ̂` (rad).
    z1: f32,
    /// Observer state `z2` — estimated joint velocity `θ̂̇` (rad/s).
    z2: f32,
    /// Observer state `z3` — estimated lumped disturbance `f̂`
    /// (command-input units scaled by `b0`, i.e. rad/s² when `u` is rad/s).
    z3: f32,
    /// Saturated command applied on the previous tick; fed back into the
    /// ESO (the anti-windup path).
    last_u_sat: f32,
    /// Controller bandwidth `ωc` (rad/s).
    omega_c: f32,
    /// Observer bandwidth `ωo` (rad/s).
    omega_o: f32,
    /// Nominal control gain `b0`.
    b0: f32,
    /// Symmetric output clamp `[-limit, +limit]`; `<= 0` / `NOT_SET` =
    /// unlimited.
    limit: f32,
    /// Precomputed observer gain `β1 = 3·ωo`.
    beta1: f32,
    /// Precomputed observer gain `β2 = 3·ωo²`.
    beta2: f32,
    /// Precomputed observer gain `β3 = ωo³`.
    beta3: f32,
    /// Precomputed proportional gain `kp = ωc²`.
    kp: f32,
    /// Precomputed derivative gain `kd = 2·ωc`.
    kd: f32,
    /// Dirty flag: `true` when the precomputed gains no longer match
    /// `omega_c` / `omega_o` / `b0`. Set by every parameter setter;
    /// cleared by the (eager) recompute in the setter and re-checked at
    /// the top of [`update`](Self::update) — never recomputed per step
    /// on the clean path.
    gains_dirty: bool,
}

impl Default for AdrcController {
    /// Conservative defaults: `ωc = 15 rad/s`, `ωo = 60 rad/s`, `b0 = 1`,
    /// `limit = 50` (see the `DEFAULT_ADRC_*` constants).
    fn default() -> Self {
        Self::try_new(
            DEFAULT_ADRC_OMEGA_C,
            DEFAULT_ADRC_OMEGA_O,
            DEFAULT_ADRC_B0,
            DEFAULT_ADRC_LIMIT,
        )
        .unwrap_or_else(|| Self::fallback())
    }
}

impl AdrcController {
    /// Hard-coded safe controller used only if the default constants were
    /// ever edited into an invalid state (keeps `Default` total).
    fn fallback() -> Self {
        Self {
            z1: 0.0,
            z2: 0.0,
            z3: 0.0,
            last_u_sat: 0.0,
            omega_c: DEFAULT_ADRC_OMEGA_C,
            omega_o: DEFAULT_ADRC_OMEGA_O,
            b0: DEFAULT_ADRC_B0,
            limit: DEFAULT_ADRC_LIMIT,
            beta1: 0.0,
            beta2: 0.0,
            beta3: 0.0,
            kp: 0.0,
            kd: 0.0,
            gains_dirty: true,
        }
    }

    /// Construct a controller, returning `None` when any parameter is out
    /// of range (`ωc`, `ωo`, `b0` must be finite and `> 0`; `limit` must
    /// be finite and `>= 0`, where `0` / [`NOT_SET`] means unlimited).
    pub fn try_new(omega_c: f32, omega_o: f32, b0: f32, limit: f32) -> Option<Self> {
        if !valid_bandwidth(omega_c) || !valid_bandwidth(omega_o) || !valid_b0(b0) || !valid_limit(limit) {
            return None;
        }
        let mut ctrl = Self {
            z1: 0.0,
            z2: 0.0,
            z3: 0.0,
            last_u_sat: 0.0,
            omega_c,
            omega_o,
            b0,
            limit: normalize_limit(limit),
            beta1: 0.0,
            beta2: 0.0,
            beta3: 0.0,
            kp: 0.0,
            kd: 0.0,
            gains_dirty: true,
        };
        ctrl.recompute_gains();
        Some(ctrl)
    }

    /// Construct a controller with the given parameters, falling back to
    /// [`Default`] when any parameter is invalid. Prefer
    /// [`try_new`](Self::try_new) when the caller must distinguish a
    /// rejected tuning from a substituted one.
    pub fn new(omega_c: f32, omega_o: f32, b0: f32, limit: f32) -> Self {
        Self::try_new(omega_c, omega_o, b0, limit).unwrap_or_default()
    }

    /// Recompute `β1..β3`, `kp`, `kd` from the current `ωc` / `ωo` and
    /// clear the dirty flag. Called eagerly by the setters (parameter
    /// change is rare) and defensively by [`update`](Self::update).
    fn recompute_gains(&mut self) {
        self.beta1 = 3.0 * self.omega_o;
        self.beta2 = 3.0 * self.omega_o * self.omega_o;
        self.beta3 = self.omega_o * self.omega_o * self.omega_o;
        self.kp = self.omega_c * self.omega_c;
        self.kd = 2.0 * self.omega_c;
        self.gains_dirty = false;
    }

    /// Whether the precomputed gains are stale (pending recompute).
    /// Observed `false` after any setter or [`update`](Self::update) on
    /// the public API — the flag exists so the hot path can guarantee it
    /// never recomputes gains per step.
    pub fn gains_dirty(&self) -> bool {
        self.gains_dirty
    }

    /// Controller bandwidth `ωc` (rad/s).
    pub fn omega_c(&self) -> f32 {
        self.omega_c
    }

    /// Set controller bandwidth `ωc`; recomputes `kp` / `kd` eagerly.
    /// Returns `false` (state untouched) when `omega_c` is not finite
    /// and positive.
    pub fn set_omega_c(&mut self, omega_c: f32) -> bool {
        if !valid_bandwidth(omega_c) {
            return false;
        }
        self.omega_c = omega_c;
        self.gains_dirty = true;
        self.recompute_gains();
        true
    }

    /// Observer bandwidth `ωo` (rad/s).
    pub fn omega_o(&self) -> f32 {
        self.omega_o
    }

    /// Set observer bandwidth `ωo`; recomputes `β1..β3` eagerly.
    /// Returns `false` (state untouched) when `omega_o` is not finite
    /// and positive. Guidance: keep `ωo ≤ 120 rad/s` at a 1 kHz outer
    /// loop (`β3 = ωo³` amplifies encoder quantization noise).
    pub fn set_omega_o(&mut self, omega_o: f32) -> bool {
        if !valid_bandwidth(omega_o) {
            return false;
        }
        self.omega_o = omega_o;
        self.gains_dirty = true;
        self.recompute_gains();
        true
    }

    /// Nominal control gain `b0`.
    pub fn b0(&self) -> f32 {
        self.b0
    }

    /// Set nominal gain `b0` (stored for the control law; the precomputed
    /// gains do not depend on it, but the dirty flag is still raised and
    /// cleared through the same recompute path). Returns `false` (state
    /// untouched) when `b0` is not finite and positive.
    pub fn set_b0(&mut self, b0: f32) -> bool {
        if !valid_b0(b0) {
            return false;
        }
        self.b0 = b0;
        self.gains_dirty = true;
        self.recompute_gains();
        true
    }

    /// Atomically set `ωc`, `ωo`, and `b0`: when any value is invalid the
    /// whole tuning is rejected (no partial update) and `false` is
    /// returned. On success the gains are recomputed exactly once.
    pub fn set_parameters(&mut self, omega_c: f32, omega_o: f32, b0: f32) -> bool {
        if !valid_bandwidth(omega_c) || !valid_bandwidth(omega_o) || !valid_b0(b0) {
            return false;
        }
        self.omega_c = omega_c;
        self.omega_o = omega_o;
        self.b0 = b0;
        self.gains_dirty = true;
        self.recompute_gains();
        true
    }

    /// Symmetric output limit (`<= 0` / [`NOT_SET`] = unlimited).
    pub fn limit(&self) -> f32 {
        self.limit
    }

    /// Set the symmetric output clamp. `0` or negative-sentinel
    /// ([`NOT_SET`]) values select unlimited output; a finite positive
    /// value clamps `u` to `[-limit, +limit]` and that clamped value is
    /// what the ESO sees next tick. Returns `false` only for non-finite
    /// (NaN / ±∞ other than the `NOT_SET` sentinel) inputs.
    pub fn set_limit(&mut self, limit: f32) -> bool {
        if !valid_limit(limit) {
            return false;
        }
        self.limit = normalize_limit(limit);
        true
    }

    /// Observer gain `β1 = 3·ωo` (precomputed).
    pub fn beta1(&self) -> f32 {
        self.beta1
    }
    /// Observer gain `β2 = 3·ωo²` (precomputed).
    pub fn beta2(&self) -> f32 {
        self.beta2
    }
    /// Observer gain `β3 = ωo³` (precomputed).
    pub fn beta3(&self) -> f32 {
        self.beta3
    }
    /// Proportional gain `kp = ωc²` (precomputed).
    pub fn kp(&self) -> f32 {
        self.kp
    }
    /// Derivative gain `kd = 2·ωc` (precomputed).
    pub fn kd(&self) -> f32 {
        self.kd
    }

    /// Estimated joint position `z1 = θ̂` (rad).
    pub fn z1(&self) -> f32 {
        self.z1
    }
    /// Estimated joint velocity `z2 = θ̂̇` (rad/s).
    pub fn z2(&self) -> f32 {
        self.z2
    }
    /// Estimated lumped disturbance `z3 = f̂`.
    pub fn z3(&self) -> f32 {
        self.z3
    }
    /// Saturated command applied on the previous tick (`u_sat`).
    pub fn last_u_sat(&self) -> f32 {
        self.last_u_sat
    }

    /// Re-seed the observer from a measurement: `z1 = meas`, `z2 = 0`,
    /// `z3 = 0`, `last_u_sat = 0`. Call on enable and on every outer
    /// controller mode switch so a stale disturbance estimate cannot
    /// kick the joint. Tuning parameters are untouched.
    pub fn reset(&mut self, meas: f32) {
        self.z1 = if meas.is_finite() { meas } else { 0.0 };
        self.z2 = 0.0;
        self.z3 = 0.0;
        self.last_u_sat = 0.0;
    }

    /// Run one ADRC step and return the saturated command `u_sat`.
    ///
    /// ```text
    /// e = z1 − meas
    /// z1 += dt·(z2 − β1·e)
    /// z2 += dt·(z3 + b0·last_u_sat − β2·e)
    /// z3 += dt·(−β3·e)
    /// u = (kp·(target − z1) − kd·z2 − z3) / b0
    /// u_sat = clamp(u, −limit, +limit)   (skipped when unlimited)
    /// ```
    ///
    /// The ESO update uses `last_u_sat` from the *previous* tick — the
    /// actual saturated command the plant received — which is the
    /// anti-windup path. A non-finite or non-positive `dt`, or a
    /// non-finite `target` / `meas`, freezes the step (state unchanged)
    /// and returns the previous `last_u_sat`.
    pub fn update(&mut self, target: f32, meas: f32, dt: f32) -> f32 {
        if self.gains_dirty {
            self.recompute_gains();
        }
        if !dt.is_finite() || dt <= 0.0 || !target.is_finite() || !meas.is_finite() {
            return self.last_u_sat;
        }

        // ESO (forward Euler on the pre-step state; `e` and the `z3` /
        // `last_u_sat` terms all read the state as of the last tick).
        let e = self.z1 - meas;
        let (z1, z2, z3) = (self.z1, self.z2, self.z3);
        self.z1 = z1 + dt * (z2 - self.beta1 * e);
        self.z2 = z2 + dt * (z3 + self.b0 * self.last_u_sat - self.beta2 * e);
        self.z3 = z3 + dt * (-self.beta3 * e);

        // Disturbance-cancelling PD law on the observer state.
        let u = (self.kp * (target - self.z1) - self.kd * self.z2 - self.z3) / self.b0;
        let u_sat = self.clamp_output(u);
        self.last_u_sat = u_sat;
        u_sat
    }

    /// Clamp `u` to `[-limit, +limit]` when a finite positive limit is
    /// configured; pass through unchanged when unlimited.
    fn clamp_output(&self, u: f32) -> f32 {
        if self.limit > 0.0 && self.limit.is_finite() {
            if u > self.limit {
                self.limit
            } else if u < -self.limit {
                -self.limit
            } else {
                u
            }
        } else {
            u
        }
    }
}

/// `ωc` / `ωo` validity: finite and strictly positive (design §2 guard).
fn valid_bandwidth(v: f32) -> bool {
    v.is_finite() && v > 0.0
}

/// `b0` validity: finite and strictly positive (design §2 guard).
fn valid_b0(v: f32) -> bool {
    v.is_finite() && v > 0.0
}

/// `limit` validity: finite and `>= 0` (with `NOT_SET` accepted as the
/// unlimited sentinel).
fn valid_limit(v: f32) -> bool {
    v == NOT_SET || (v.is_finite() && v >= 0.0)
}

/// Canonical stored limit: `NOT_SET` and `0` both mean unlimited (`0.0`).
fn normalize_limit(v: f32) -> f32 {
    if v == NOT_SET || v == 0.0 {
        0.0
    } else {
        v
    }
}

// ---------------------------------------------------------------------------
// Host simulation tests — fixed-step 2nd-order plant, no hardware.
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::pid::PIDController;
    use crate::common::time::mock::MockClock;
    use crate::math::NOT_SET;

    const DT: f32 = 0.001; // 1 kHz outer loop

    /// Nominal plant: `θ̈ = b_true·u + fdist`, semi-implicit Euler.
    struct Plant {
        theta: f32,
        vel: f32,
        b_true: f32,
        fdist: f32,
    }

    impl Plant {
        fn new(b_true: f32, fdist: f32) -> Self {
            Self {
                theta: 0.0,
                vel: 0.0,
                b_true,
                fdist,
            }
        }
        fn step(&mut self, u: f32, dt: f32) {
            let acc = self.b_true * u + self.fdist;
            self.vel += acc * dt;
            self.theta += self.vel * dt;
        }
    }

    /// Drive `ctrl` against `plant` at fixed `target` for `seconds` at
    /// 1 kHz; returns `(final_theta, max_theta, final_err)`.
    fn run_adrc(ctrl: &mut AdrcController, plant: &mut Plant, target: f32, seconds: f32) -> (f32, f32, f32) {
        ctrl.reset(plant.theta);
        let steps = (seconds / DT) as usize;
        let mut max_theta = plant.theta;
        for _ in 0..steps {
            let u = ctrl.update(target, plant.theta, DT);
            plant.step(u, DT);
            if plant.theta > max_theta {
                max_theta = plant.theta;
            }
        }
        (plant.theta, max_theta, target - plant.theta)
    }

    #[test]
    fn gains_are_precomputed_from_bandwidths() {
        let c = AdrcController::new(20.0, 80.0, 10.0, NOT_SET);
        // β1 = 3ωo, β2 = 3ωo², β3 = ωo³; kp = ωc², kd = 2ωc.
        assert!((c.beta1() - 240.0).abs() < 1e-3);
        assert!((c.beta2() - 19_200.0).abs() < 1.0);
        assert!((c.beta3() - 512_000.0).abs() < 1.0);
        assert!((c.kp() - 400.0).abs() < 1e-3);
        assert!((c.kd() - 40.0).abs() < 1e-3);
        assert!(!c.gains_dirty(), "constructor must precompute eagerly");
        assert_eq!(c.limit(), 0.0, "NOT_SET limit stores as unlimited");
    }

    #[test]
    fn parameter_change_recomputes_gains_once_and_clears_dirty() {
        let mut c = AdrcController::new(20.0, 80.0, 10.0, 30.0);
        assert!(c.set_omega_o(120.0));
        assert!(!c.gains_dirty(), "setter recomputes eagerly");
        assert!((c.beta1() - 360.0).abs() < 1e-3);
        assert!((c.beta2() - 43_200.0).abs() < 1.0);
        assert!((c.beta3() - 1_728_000.0).abs() < 2.0);
        // Controller gains untouched by an observer-bandwidth change.
        assert!((c.kp() - 400.0).abs() < 1e-3);

        assert!(c.set_parameters(10.0, 40.0, 5.0));
        assert!((c.kp() - 100.0).abs() < 1e-3);
        assert!((c.kd() - 20.0).abs() < 1e-3);
        assert!((c.beta1() - 120.0).abs() < 1e-3);
        assert!((c.b0() - 5.0).abs() < 1e-6);
        assert!(!c.gains_dirty());
        // A clean step must not disturb the precomputed gains.
        let (b3, kp) = (c.beta3(), c.kp());
        let _ = c.update(1.0, 0.0, DT);
        assert_eq!((c.beta3(), c.kp()), (b3, kp));
        assert!(!c.gains_dirty(), "update must not recompute on the clean path");
    }

    #[test]
    fn invalid_parameters_are_rejected_without_touching_state() {
        assert!(AdrcController::try_new(0.0, 60.0, 1.0, 10.0).is_none());
        assert!(AdrcController::try_new(15.0, -1.0, 1.0, 10.0).is_none());
        assert!(AdrcController::try_new(15.0, 60.0, 0.0, 10.0).is_none());
        assert!(AdrcController::try_new(15.0, 60.0, f32::NAN, 10.0).is_none());
        assert!(AdrcController::try_new(15.0, 60.0, 1.0, f32::NAN).is_none());
        assert!(AdrcController::try_new(15.0, 60.0, 1.0, -2.0).is_none());

        let mut c = AdrcController::new(15.0, 60.0, 2.0, 10.0);
        assert!(!c.set_b0(0.0));
        assert!(!c.set_b0(-3.0));
        assert!(!c.set_omega_c(f32::INFINITY));
        assert!(!c.set_omega_o(0.0));
        assert_eq!((c.omega_c(), c.omega_o(), c.b0()), (15.0, 60.0, 2.0));
        // Atomic: one bad field rejects the whole tuning.
        assert!(!c.set_parameters(20.0, 80.0, 0.0));
        assert_eq!((c.omega_c(), c.omega_o(), c.b0()), (15.0, 60.0, 2.0));
        assert!(c.set_parameters(20.0, 80.0, 4.0));
        assert_eq!((c.omega_c(), c.omega_o(), c.b0()), (20.0, 80.0, 4.0));
        // new() falls back to defaults rather than an invalid tuning.
        let d = AdrcController::new(0.0, 0.0, 0.0, 10.0);
        assert_eq!(d, AdrcController::default());
    }

    #[test]
    fn reset_seeds_observer_from_measurement() {
        let mut c = AdrcController::new(15.0, 60.0, 1.0, 10.0);
        for _ in 0..100 {
            let _ = c.update(2.0, 0.5, DT);
        }
        c.reset(1.25);
        assert_eq!((c.z1(), c.z2(), c.z3(), c.last_u_sat()), (1.25, 0.0, 0.0, 0.0));
        // Tuning survives reset.
        assert_eq!((c.omega_c(), c.omega_o(), c.b0(), c.limit()), (15.0, 60.0, 1.0, 10.0));
    }

    #[test]
    fn bad_dt_or_samples_freeze_the_step() {
        let mut c = AdrcController::new(15.0, 60.0, 1.0, 10.0);
        c.reset(0.5);
        let u = c.update(1.0, 0.5, DT);
        let state = (c.z1(), c.z2(), c.z3());
        assert_eq!(c.update(1.0, 0.5, 0.0), u, "dt=0 returns previous u_sat");
        assert_eq!(c.update(1.0, 0.5, -DT), u);
        assert_eq!(c.update(f32::NAN, 0.5, DT), u);
        assert_eq!(c.update(1.0, f32::INFINITY, DT), u);
        assert_eq!((c.z1(), c.z2(), c.z3()), state, "frozen steps leave the ESO untouched");
    }

    #[test]
    fn output_is_clamped_to_limit() {
        let mut c = AdrcController::new(20.0, 80.0, 1.0, 2.5);
        c.reset(0.0);
        for _ in 0..50 {
            let u = c.update(10.0, 0.0, DT);
            assert!(libm::fabsf(u) <= 2.5, "u={u} exceeds limit");
        }
        assert_eq!(c.last_u_sat(), 2.5);
        // Unlimited controller passes the raw law through.
        let mut open = AdrcController::new(20.0, 80.0, 1.0, NOT_SET);
        open.reset(0.0);
        let u = open.update(10.0, 0.0, DT);
        assert!(u > 100.0, "unlimited u should be large, got {u}");
    }

    #[test]
    fn eso_converges_to_true_disturbance_in_closed_loop() {
        // Nominal plant (b_true = b0) with constant disturbance f = 5:
        // at steady state the ESO must reproduce the plant exactly —
        // z1 = θ, z2 = θ̇ = 0, z3 = f (the lumped disturbance).
        let mut c = AdrcController::new(20.0, 80.0, 10.0, 30.0);
        let mut plant = Plant::new(10.0, 5.0);
        let (theta, _, err) = run_adrc(&mut c, &mut plant, 1.0, 3.0);
        assert!(err.abs() < 0.01, "err={err}");
        assert!((c.z1() - theta).abs() < 0.01, "z1={} theta={theta}", c.z1());
        assert!(c.z2().abs() < 0.05, "z2={} expected ≈0 at rest", c.z2());
        assert!((c.z3() - 5.0).abs() < 0.3, "z3={} expected ≈5 (true disturbance)", c.z3());
    }

    #[test]
    fn eso_velocity_estimate_tracks_a_ramp_target() {
        // Ramp target θref = 0.5·t on the nominal plant: the observer's
        // velocity estimate must track the true velocity (0.5 rad/s)
        // and z1 the true position, with z3 → 0 (no disturbance).
        let mut c = AdrcController::new(20.0, 80.0, 10.0, 30.0);
        let mut plant = Plant::new(10.0, 0.0);
        c.reset(0.0);
        for k in 0..2000usize {
            let target = 0.5 * k as f32 * DT;
            let u = c.update(target, plant.theta, DT);
            plant.step(u, DT);
        }
        assert!((c.z2() - 0.5).abs() < 0.02, "z2={} expected ≈0.5", c.z2());
        assert!((c.z1() - plant.theta).abs() < 0.01, "z1={} theta={}", c.z1(), plant.theta);
        assert!(c.z3().abs() < 0.05, "z3={} expected ≈0", c.z3());
    }

    #[test]
    fn step_tracking_across_1x_to_5x_inertia_without_retuning() {
        // Plant b_true = b0/ratio: ratio = inertia multiplier. The same
        // tuning (ωc=8, ωo=80, b0=10 — a fast observer relative to the
        // controller, per Gao's ωo ≈ 5–10·ωc robustness guidance) must
        // track a 1 rad step at every ratio, with a constant
        // disturbance f = 5 rad/s² present.
        for ratio in [1.0_f32, 2.0, 3.0, 5.0] {
            let mut c = AdrcController::new(8.0, 80.0, 10.0, 30.0);
            let mut plant = Plant::new(10.0 / ratio, 5.0);
            let (theta, max_theta, err) = run_adrc(&mut c, &mut plant, 1.0, 5.0);
            assert!(
                err.abs() < 0.01,
                "ratio {ratio}: final err {err} (theta {theta}) exceeds 0.01 rad"
            );
            assert!(
                max_theta < 1.25,
                "ratio {ratio}: overshoot to {max_theta} exceeds 25% of the 1 rad step"
            );
            assert!(plant.vel.abs() < 0.05, "ratio {ratio}: residual vel {}", plant.vel);
            // z3 absorbed the disturbance + inertia mismatch and settled
            // at its steady value (b0·f/b_true = 5·ratio ≤ 25), bounded —
            // no windup.
            assert!(
                c.z3() > 0.0 && c.z3() < 100.0,
                "ratio {ratio}: z3={} not settled in (0, 100)",
                c.z3()
            );
        }
    }

    /// P-only PID baseline on the same plant (the classic outer-loop
    /// shape: velocity command = P·error, no disturbance estimator).
    fn run_pid_baseline(p: f32, b_true: f32, fdist: f32, target: f32, seconds: f32) -> f32 {
        let clock = MockClock::new();
        let mut pid = PIDController::new(p, 0.0, 0.0, NOT_SET, 30.0, DT, &clock);
        let mut plant = Plant::new(b_true, fdist);
        for _ in 0..(seconds / DT) as usize {
            let u = pid.update(target - plant.theta, &clock);
            plant.step(u, DT);
        }
        target - plant.theta
    }

    #[test]
    fn adrc_rejects_constant_disturbance_far_better_than_pid_baseline() {
        // 5× inertia + constant disturbance: a P-only outer PID tuned for
        // the nominal plant leaves a large steady-state error; ADRC's
        // ESO cancels the disturbance, driving the error ≈ 0.
        let pid_err = run_pid_baseline(4.0, 10.0 / 5.0, 5.0, 1.0, 5.0);
        let mut c = AdrcController::new(8.0, 80.0, 10.0, 30.0);
        let mut plant = Plant::new(10.0 / 5.0, 5.0);
        let (_, _, adrc_err) = run_adrc(&mut c, &mut plant, 1.0, 5.0);
        assert!(
            pid_err.abs() > 0.05,
            "baseline sanity: P-PID should leave visible steady error, got {pid_err}"
        );
        assert!(
            adrc_err.abs() < pid_err.abs() * 0.1,
            "ADRC err {adrc_err} must be <10% of PID err {pid_err}"
        );
    }

    #[test]
    fn saturation_anti_windup_bounds_z3_at_the_true_disturbance() {
        // Measurement pinned at 0 with a saturating limit: the ESO is fed
        // u_sat = +limit, so z3 converges to the bounded value that
        // explains zero motion (−b0·limit), instead of accumulating
        // against the raw (huge) unsaturated command.
        let (b0, limit) = (10.0_f32, 1.0_f32);
        let mut c = AdrcController::new(20.0, 80.0, b0, limit);
        c.reset(0.0);
        for _ in 0..3000 {
            let u = c.update(10.0, 0.0, DT);
            assert!(libm::fabsf(u) <= limit);
        }
        let expected = -b0 * limit;
        assert!(
            (c.z3() - expected).abs() < 1.0,
            "z3={} expected ≈{expected} (bounded by u_sat feedback)",
            c.z3()
        );
        assert!(c.z1().abs() < 0.01 && c.z2().abs() < 0.05);
    }

    #[test]
    fn saturation_recovery_has_no_windup_overshoot() {
        // Hard step into a tight limit, then reverse: with u_sat
        // feedback the joint settles without the overshoot a wound-up
        // observer would produce.
        let mut c = AdrcController::new(10.0, 40.0, 10.0, 3.0);
        let mut plant = Plant::new(10.0, 0.0);
        let (_, max1, _) = run_adrc(&mut c, &mut plant, 3.0, 2.0);
        assert!(max1 < 3.15, "saturated approach overshot to {max1}");
        // Continue (do NOT reset: recovery from saturation is the point).
        let start = plant.theta;
        let mut max_back = start;
        for _ in 0..2000 {
            let u = c.update(-1.0, plant.theta, DT);
            plant.step(u, DT);
            if plant.theta > max_back {
                max_back = plant.theta;
            }
        }
        let err = -1.0 - plant.theta;
        assert!(err.abs() < 0.01, "reverse settle err {err}");
        assert!(max_back <= start + 0.05, "reverse kick to {max_back} from {start}");
    }

    #[test]
    fn defaults_match_the_register_crate_constants() {
        assert_eq!(DEFAULT_ADRC_OMEGA_C, barefoc_registers::DEFAULT_ADRC_OMEGA_C);
        assert_eq!(DEFAULT_ADRC_OMEGA_O, barefoc_registers::DEFAULT_ADRC_OMEGA_O);
        assert_eq!(DEFAULT_ADRC_B0, barefoc_registers::DEFAULT_ADRC_B0);
        assert_eq!(DEFAULT_ADRC_LIMIT, barefoc_registers::DEFAULT_ADRC_LIMIT);
        let d = AdrcController::default();
        assert_eq!(
            (d.omega_c(), d.omega_o(), d.b0(), d.limit()),
            (
                barefoc_registers::DEFAULT_ADRC_OMEGA_C,
                barefoc_registers::DEFAULT_ADRC_OMEGA_O,
                barefoc_registers::DEFAULT_ADRC_B0,
                barefoc_registers::DEFAULT_ADRC_LIMIT,
            )
        );
    }
}
