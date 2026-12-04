//! Standstill `di/dt` linear-regression commissioning sweep (Option B1/B2).
//!
//! Upstream reference: `source/Arduino-FOC/src/common/foc_utils.cpp` (phase
//! resistance / inductance handling) and the SimpleFOC motor-parameter docs under
//! `source/simplefoc.github.io/docs/`. The sweep excites one stationary axis at a
//! time, reconstructs `di/dt` from an oversampled phase-current window, and
//! recovers `(R_eff, L_d, L_q)` from a least-squares fit of
//!
//! ```text
//! u_phase = R_eff * i_phase + L * di_phase/dt + V_dead * sign(di_phase/dt)
//! ```
//!
//! Hardware verification is bench-bound: the Miniata `1104` / `2804` / `5010`
//! outrunners must be measured against the `MT6701` ground truth with the real
//! `DRV8311H` dead time. The numerics below are host-tested both in isolation and
//! against a synthetic `RL` plant.

use libm::fabsf;

/// Miniata bench outrunner targeted by the commissioning sweep.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommissioningMotor {
    /// `1104` 4300 KV drone outrunner.
    Outrunner1104,
    /// `2804` 1400 KV drone outrunner.
    Outrunner2804,
    /// `5010` 750 KV drone outrunner.
    Outrunner5010,
}

/// Expected phase parameters for a [`CommissioningMotor`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorProfile {
    /// Rotor pole pairs.
    pub pole_pairs: u8,
    /// Expected effective phase resistance in Ohms (`R_phase + 2 * R_DS(on)`).
    pub r_eff_ohm: f32,
    /// Expected d-axis inductance in Henry.
    pub l_d_h: f32,
    /// Expected q-axis inductance in Henry.
    pub l_q_h: f32,
    /// Expected permanent-magnet flux linkage in Wb.
    pub lambda_m_wb: f32,
}

impl CommissioningMotor {
    /// Returns the bench prior for this outrunner.
    pub const fn profile(self) -> MotorProfile {
        match self {
            Self::Outrunner1104 => MotorProfile {
                pole_pairs: 7,
                r_eff_ohm: 0.76,
                l_d_h: 18e-6,
                l_q_h: 19e-6,
                lambda_m_wb: 0.00022,
            },
            Self::Outrunner2804 => MotorProfile {
                pole_pairs: 7,
                r_eff_ohm: 0.42,
                l_d_h: 42e-6,
                l_q_h: 46e-6,
                lambda_m_wb: 0.0011,
            },
            Self::Outrunner5010 => MotorProfile {
                pole_pairs: 7,
                r_eff_ohm: 0.25,
                l_d_h: 118e-6,
                l_q_h: 122e-6,
                lambda_m_wb: 0.012,
            },
        }
    }
}

/// One oversampled standstill `di/dt` observation for the excited phase.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DiDtPoint {
    /// Phase voltage applied during the measurement window in Volts.
    pub u_phase_v: f32,
    /// Mean phase current during the measurement window in Amps.
    pub i_phase_a: f32,
    /// Reconstructed current slope in A/s.
    pub di_dt_a_s: f32,
}

/// Least-squares fit of the `u = R i + L di/dt` model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DiDtFit {
    /// Fitted effective phase resistance in Ohms.
    pub r_eff_ohm: f32,
    /// Fitted inductance in Henry.
    pub l_h: f32,
    /// Coefficient of determination of the fit (`0..=1`).
    pub r2: f32,
}

/// Removes the dead-time / diode drop from an applied phase voltage.
#[inline]
fn dead_time_corrected(u_phase_v: f32, di_dt_a_s: f32, v_dead_v: f32) -> f32 {
    if di_dt_a_s >= 0.0 {
        u_phase_v - v_dead_v
    } else {
        u_phase_v + v_dead_v
    }
}

/// Fits `u = R i + L di/dt` by ordinary least squares over both axes.
///
/// Returns `None` when fewer than three points are supplied or the regressors are
/// collinear, which happens when every sample shares one current slope.
pub fn fit_didt(points: &[DiDtPoint], v_dead_v: f32) -> Option<DiDtFit> {
    if points.len() < 3 {
        return None;
    }

    let n = points.len() as f32;
    let mut sy = 0.0f32;
    let (mut sx1x1, mut sx2x2, mut sx1x2) = (0.0f32, 0.0f32, 0.0f32);
    let (mut sx1y, mut sx2y) = (0.0f32, 0.0f32);

    for p in points {
        let x1 = p.i_phase_a;
        let x2 = p.di_dt_a_s;
        let y = dead_time_corrected(p.u_phase_v, x2, v_dead_v);
        sy += y;
        sx1x1 += x1 * x1;
        sx2x2 += x2 * x2;
        sx1x2 += x1 * x2;
        sx1y += x1 * y;
        sx2y += x2 * y;
    }

    // Normal equations for the two regressors (no intercept: the model has none).
    let (a11, a12, a22) = (sx1x1, sx1x2, sx2x2);
    let (b1, b2) = (sx1y, sx2y);
    let det = a11 * a22 - a12 * a12;
    if fabsf(det) < 1e-12 {
        return None;
    }
    let r_eff = (b1 * a22 - b2 * a12) / det;
    let l_h = (a11 * b2 - a12 * b1) / det;
    if !r_eff.is_finite() || !l_h.is_finite() || l_h <= 0.0 || r_eff < 0.0 {
        return None;
    }

    // Coefficient of determination over the measured samples.
    let mean_y = sy / n;
    let mut ss_tot = 0.0f32;
    let mut ss_res = 0.0f32;
    for p in points {
        let y = dead_time_corrected(p.u_phase_v, p.di_dt_a_s, v_dead_v);
        let pred = r_eff * p.i_phase_a + l_h * p.di_dt_a_s;
        ss_tot += (y - mean_y) * (y - mean_y);
        ss_res += (y - pred) * (y - pred);
    }
    let r2 = if ss_tot > 1e-12 {
        (1.0 - ss_res / ss_tot).clamp(0.0, 1.0)
    } else {
        0.0
    };

    Some(DiDtFit { r_eff_ohm: r_eff, l_h, r2 })
}

/// Fits one axis inductance with a fixed `R_eff` (through-origin least squares).
pub fn fit_axis_inductance(points: &[DiDtPoint], r_eff_ohm: f32, v_dead_v: f32) -> Option<f32> {
    if points.len() < 2 {
        return None;
    }
    let (mut sxy, mut sxx) = (0.0f32, 0.0f32);
    for p in points {
        let y = dead_time_corrected(p.u_phase_v, p.di_dt_a_s, v_dead_v) - r_eff_ohm * p.i_phase_a;
        sxy += p.di_dt_a_s * y;
        sxx += p.di_dt_a_s * p.di_dt_a_s;
    }
    if sxx < 1e-9 {
        return None;
    }
    let l_h = sxy / sxx;
    if l_h.is_finite() && l_h > 0.0 {
        Some(l_h)
    } else {
        None
    }
}

/// Stimulus / measurement configuration for [`run_didt_sweep`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepConfig {
    /// Number of voltage levels per axis (`>= 3`).
    pub levels: u8,
    /// Maximum applied phase voltage in Volts.
    pub max_voltage_v: f32,
    /// Samples to discard after each voltage step before measuring.
    pub settle_samples: u32,
    /// Current samples used for the per-level `di/dt` regression.
    pub measure_samples: u32,
    /// Sampling period in seconds; must stay far below `L/R` (e.g. `50e-6` for a
    /// 20 kHz ADC frame, or a dedicated faster conversion for small outrunners).
    pub sample_period_s: f32,
    /// Inverter dead-time / diode drop in Volts.
    pub v_dead_v: f32,
}

impl Default for SweepConfig {
    fn default() -> Self {
        Self {
            levels: 4,
            max_voltage_v: 1.0,
            settle_samples: 2,
            measure_samples: 6,
            sample_period_s: 50e-6,
            v_dead_v: 0.10,
        }
    }
}

/// Recovered commissioning parameters for one outrunner.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommissioningResult {
    /// Fitted effective phase resistance in Ohms.
    pub r_eff_ohm: f32,
    /// Fitted d-axis inductance in Henry.
    pub l_d_h: f32,
    /// Fitted q-axis inductance in Henry.
    pub l_q_h: f32,
    /// Coefficient of determination of the joint fit (`0..=1`).
    pub quality: f32,
}

/// Maximum number of regression points retained per axis.
pub const MAX_AXIS_POINTS: usize = 8;

/// Maximum number of regression points retained across both axes.
pub const MAX_SWEEP_POINTS: usize = MAX_AXIS_POINTS * 2;


/// Runs the standstill `di/dt` commissioning sweep on one stationary axis pair.
///
/// `apply_alphabeta` commands a stationary `(u_alpha, u_beta)` voltage vector and
/// `poll_iabc` returns the latest `(i_a, i_b, i_c)` frame, or `None` while the
/// sample is not ready. The alpha axis is excited to recover `L_d` (sensed on
/// phase `A`) and the beta axis to recover `L_q` (sensed on phase `B`). The rotor
/// must stay parked and the PWM stage enabled for the whole sweep.
///
/// Returns `None` when the excitation is too weak, a fit is singular, or the fitted
/// parameters leave the plausible band around the [`CommissioningMotor`] prior.
pub fn run_didt_sweep<A, S>(
    motor: CommissioningMotor,
    cfg: &SweepConfig,
    mut apply_alphabeta: A,
    mut poll_iabc: S,
) -> Option<CommissioningResult>
where
    A: FnMut(f32, f32),
    S: FnMut() -> Option<(f32, f32, f32)>,
{
    if cfg.levels < 3 || cfg.measure_samples < 2 || cfg.sample_period_s <= 0.0 {
        return None;
    }

    let levels = (cfg.levels as usize).min(MAX_AXIS_POINTS);
    let mut d_points = [DiDtPoint {
        u_phase_v: 0.0,
        i_phase_a: 0.0,
        di_dt_a_s: 0.0,
    }; MAX_AXIS_POINTS];
    let mut q_points = d_points;
    let mut window = [0.0f32; 64];
    let measure = (cfg.measure_samples as usize).min(window.len());

    // Per-unit `sin(2*pi/3)`: beta-axis excitation drives phase B at this fraction.
    const SIN_120: f32 = 0.866_025_4;

    for level in 1..=levels {
        let v = cfg.max_voltage_v * (level as f32 / levels as f32);

        for axis in 0..2usize {
            let (u_alpha, u_beta) = if axis == 0 { (v, 0.0) } else { (0.0, v) };
            let (phase, u_phase_v) = if axis == 0 {
                (0usize, v)
            } else {
                (1usize, SIN_120 * v)
            };

            apply_alphabeta(u_alpha, u_beta);
            for _ in 0..cfg.settle_samples {
                let _ = poll_iabc();
            }

            let mut count = 0usize;
            while count < measure {
                let Some(iabc) = poll_iabc() else {
                    continue;
                };
                window[count] = match phase {
                    0 => iabc.0,
                    _ => iabc.1,
                };
                count += 1;
            }
            if count < 2 {
                return None;
            }
            // Instantaneous start-of-window secant: the RL model `u = R i + L di/dt`
            // only holds sample-by-sample, so a long least-squares window would be
            // biased by the exponential curvature whenever `sample_period_s` is not
            // far below `L/R`.
            let slope = (window[1] - window[0]) / cfg.sample_period_s;
            let point = DiDtPoint {
                u_phase_v,
                i_phase_a: window[0],
                di_dt_a_s: slope,
            };
            if axis == 0 {
                d_points[level - 1] = point;
            } else {
                q_points[level - 1] = point;
            }
        }
    }

    // Stop the excitation before running the numerics.
    apply_alphabeta(0.0, 0.0);

    let mut all: [DiDtPoint; MAX_SWEEP_POINTS] = [DiDtPoint {
        u_phase_v: 0.0,
        i_phase_a: 0.0,
        di_dt_a_s: 0.0,
    }; MAX_SWEEP_POINTS];
    for k in 0..levels {
        all[k] = d_points[k];
        all[levels + k] = q_points[k];
    }

    let joint = fit_didt(&all[..levels * 2], cfg.v_dead_v)?;
    let l_d = fit_axis_inductance(&d_points[..levels], joint.r_eff_ohm, cfg.v_dead_v)?;
    let l_q = fit_axis_inductance(&q_points[..levels], joint.r_eff_ohm, cfg.v_dead_v)?;

    // Plausibility gate against the motor prior: a disconnected phase, a stuck ADC
    // channel, or a locked rotor produces parameters far outside the bench band.
    let prior = motor.profile();
    let plausible = |value: f32, expect: f32| {
        value > expect * 0.2 && value < expect * 5.0
    };
    if !plausible(joint.r_eff_ohm, prior.r_eff_ohm)
        || !plausible(l_d, prior.l_d_h)
        || !plausible(l_q, prior.l_q_h)
    {
        return None;
    }

    Some(CommissioningResult {
        r_eff_ohm: joint.r_eff_ohm,
        l_d_h: l_d,
        l_q_h: l_q,
        quality: joint.r2,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::RefCell;

    fn point(u: f32, i: f32, didt: f32) -> DiDtPoint {
        DiDtPoint {
            u_phase_v: u,
            i_phase_a: i,
            di_dt_a_s: didt,
        }
    }

    #[test]
    fn fit_didt_recovers_resistance_and_inductance() {
        let (r, l) = (0.25f32, 118e-6f32);
        // Current and slope must not be collinear or the two-regressor fit is singular.
        let points = [
            point(r * 1.0 + l * 50_000.0, 1.0, 50_000.0),
            point(r * 2.0 + l * 30_000.0, 2.0, 30_000.0),
            point(r * 3.0 + l * 70_000.0, 3.0, 70_000.0),
            point(r * 4.0 + l * 20_000.0, 4.0, 20_000.0),
        ];
        let fit = fit_didt(&points, 0.0).unwrap();
        assert!((fit.r_eff_ohm - r).abs() < 1e-3, "r={}", fit.r_eff_ohm);
        assert!((fit.l_h - l).abs() < 1e-7, "l={}", fit.l_h);
        assert!(fit.r2 > 0.999, "r2={}", fit.r2);
    }

    #[test]
    fn fit_didt_subtracts_dead_time_drop() {
        let (r, l) = (0.76f32, 18e-6f32);
        let v_dead = 0.10f32;
        let mut points = [point(0.0, 0.0, 0.0); 4];
        for (k, p) in points.iter_mut().enumerate() {
            let i = (k + 1) as f32;
            let didt = 30_000.0 + 10_000.0 * k as f32;
            *p = point(r * i + l * didt + v_dead, i, didt);
        }
        let fit = fit_didt(&points, v_dead).unwrap();
        assert!((fit.r_eff_ohm - r).abs() < 1e-3);
        assert!((fit.l_h - l).abs() < 1e-8);
    }

    #[test]
    fn fit_axis_inductance_requires_excitation() {
        let flat = [point(1.0, 2.0, 0.0), point(1.0, 2.0, 0.0), point(1.0, 2.0, 0.0)];
        assert!(fit_axis_inductance(&flat, 0.25, 0.0).is_none());
    }


    #[test]
    fn profiles_cover_bench_outrunners() {
        for motor in [
            CommissioningMotor::Outrunner1104,
            CommissioningMotor::Outrunner2804,
            CommissioningMotor::Outrunner5010,
        ] {
            let p = motor.profile();
            assert_eq!(p.pole_pairs, 7);
            assert!(p.r_eff_ohm > 0.0 && p.l_d_h > 0.0 && p.l_q_h >= p.l_d_h);
            assert!(p.lambda_m_wb > 0.0);
        }
        assert!(CommissioningMotor::Outrunner5010.profile().l_d_h > 10e-6);
    }

    /// Minimal synchronous `RL` plant: one explicit-Euler step per `poll`.
    struct Plant {
        u_alpha: f32,
        u_beta: f32,
        i_a: f32,
        i_b: f32,
        r: f32,
        l_d: f32,
        l_q: f32,
        dt: f32,
    }

    impl Plant {
        fn new() -> Self {
            Self {
                u_alpha: 0.0,
                u_beta: 0.0,
                i_a: 0.0,
                i_b: 0.0,
                r: 0.25,
                l_d: 118e-6,
                l_q: 122e-6,
                dt: 50e-6,
            }
        }

        fn step(&mut self) {
            self.i_a += (self.u_alpha - self.r * self.i_a) / self.l_d * self.dt;
            let u_b = 0.866_025_4 * self.u_beta;
            self.i_b += (u_b - self.r * self.i_b) / self.l_q * self.dt;
        }
    }

    #[test]
    fn sweep_recovers_bench_parameters_from_synthetic_plant() {
        let plant = RefCell::new(Plant::new());
        let cfg = SweepConfig {
            levels: 4,
            max_voltage_v: 0.8,
            settle_samples: 4,
            measure_samples: 8,
            sample_period_s: 50e-6,
            v_dead_v: 0.0,
        };

        let result = run_didt_sweep(
            CommissioningMotor::Outrunner5010,
            &cfg,
            |a, b| {
                let mut p = plant.borrow_mut();
                p.u_alpha = a;
                p.u_beta = b;
            },
            || {
                let mut p = plant.borrow_mut();
                p.step();
                Some((p.i_a, p.i_b, -(p.i_a + p.i_b)))
            },
        )
        .unwrap();

        assert!((result.r_eff_ohm - 0.25).abs() < 0.08, "r={}", result.r_eff_ohm);
        assert!((result.l_d_h - 118e-6).abs() < 40e-6, "ld={}", result.l_d_h);
        assert!((result.l_q_h - 122e-6).abs() < 40e-6, "lq={}", result.l_q_h);
        assert!(result.quality > 0.9, "quality={}", result.quality);
    }

    #[test]
    fn sweep_rejects_weak_excitation() {
        let cfg = SweepConfig::default();
        let result = run_didt_sweep(
            CommissioningMotor::Outrunner1104,
            &cfg,
            |_, _| {},
            || Some((0.0, 0.0, 0.0)),
        );
        assert!(result.is_none());
    }
}
