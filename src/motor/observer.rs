//! Unified sensorless rotor observers for Option A, Option B1 (`OrtegaFluxFoc`),
//! and Option B2 (`HybridHfiFoc`).
//!
//! Decouples rotor angle/velocity estimation ([`RotorEstimator`]) from
//! `SpaceVectorPWM` / `Trapezoid_120` modulation in `#![no_std]` `f32` using `libm`.

use crate::math::{normalize_angle, _2PI, _PI};
use crate::motor::sensorless::BemfZeroCrossDetector;

/// Output of a [`RotorEstimator::update`] tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EstimatorOutput {
    /// Estimated rotor electrical angle in radians `[0, 2π)`.
    pub electrical_angle: f32,
    /// Estimated rotor electrical angular velocity in rad/s.
    pub electrical_velocity: f32,
    /// Observer lock confidence in `[0.0, 1.0]`.
    pub lock_confidence: f32,
    /// Optional high-frequency or polarity-pulse voltage injection `(ud_inj, uq_inj)` in Volts.
    pub u_dq_injection: (f32, f32),
    /// Requested Flux-Intensifying (`FI`) $d$-axis bias current in Amps (`>= 0.0`).
    pub fi_id_bias: f32,
}

/// Unified `#![no_std]`, zero-allocation rotor state estimator trait.
pub trait RotorEstimator {
    /// Updates the observer with stationary-frame voltages `u_ab` (Volts),
    /// phase currents `i_ab` (Amps), bus voltage `v_bus` (Volts), and step `dt_s` (seconds).
    fn update(
        &mut self,
        u_ab: (f32, f32),
        i_ab: (f32, f32),
        v_bus: f32,
        dt_s: f32,
    ) -> EstimatorOutput;

    /// Resets the observer state to a known electrical angle and velocity.
    fn reset(&mut self, initial_angle: f32, initial_velocity: f32);
}

/// Option A adapter implementing [`RotorEstimator`] for [`BemfZeroCrossDetector`].
#[derive(Debug, Clone)]
pub struct BemfZeroCrossEstimator {
    detector: BemfZeroCrossDetector,
}

impl BemfZeroCrossEstimator {
    /// Wraps an existing [`BemfZeroCrossDetector`].
    pub fn new(detector: BemfZeroCrossDetector) -> Self {
        Self { detector }
    }

    /// Returns a mutable reference to the inner [`BemfZeroCrossDetector`].
    pub fn detector_mut(&mut self) -> &mut BemfZeroCrossDetector {
        &mut self.detector
    }
}

impl RotorEstimator for BemfZeroCrossEstimator {
    fn update(
        &mut self,
        _u_ab: (f32, f32),
        _i_ab: (f32, f32),
        _v_bus: f32,
        _dt_s: f32,
    ) -> EstimatorOutput {
        EstimatorOutput {
            electrical_angle: self.detector.sector_electrical_angle(),
            electrical_velocity: self.detector.estimated_electrical_velocity(),
            lock_confidence: if self.detector.zc_count() > 0 { 1.0 } else { 0.0 },
            u_dq_injection: (0.0, 0.0),
            fi_id_bias: 0.0,
        }
    }

    fn reset(&mut self, initial_angle: f32, initial_velocity: f32) {
        let sector = ((normalize_angle(initial_angle) / (_2PI / 6.0)) as u8) % 6;
        self.detector
            .reset(sector, initial_velocity >= 0.0, 0, 2_000);
    }
}

/// Configuration for [`ActiveFluxOrtegaObserver`] (Option B1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrtegaConfig {
    /// Effective phase resistance $R_{eff} = R_s + R_{DS(on)}$ in Ohms.
    pub r_eff_ohm: f32,
    /// Quadrature-axis inductance $L_q$ in Henries (used for Active Flux $\psi_a = \psi - L_q i$).
    pub l_q_h: f32,
    /// Permanent-magnet flux linkage $\lambda_m$ in Webers.
    pub lambda_m_wb: f32,
    /// Static inverter dead-time voltage drop $V_{dead}$ in Volts.
    pub v_dead_v: f32,
    /// Ortega nonlinear flux-magnitude correction gain $\gamma$.
    pub gamma: f32,
    /// Active DC-offset integrator rejection gain.
    pub dc_offset_gain: f32,
    /// DQ PLL proportional gain.
    pub pll_kp: f32,
    /// DQ PLL integral gain.
    pub pll_ki: f32,
    /// Minimum electrical angular velocity (rad/s) for full lock confidence.
    pub min_lock_elec_vel_rad_s: f32,
}

impl Default for OrtegaConfig {
    fn default() -> Self {
        Self {
            r_eff_ohm: 0.65,
            l_q_h: 120e-6,
            lambda_m_wb: 0.0025,
            v_dead_v: 0.0,
            gamma: 200_000.0,
            dc_offset_gain: 5.0,
            pll_kp: 200.0,
            pll_ki: 8_000.0,
            min_lock_elec_vel_rad_s: 60.0,
        }
    }
}

/// Option B1 Active-Flux Ortega nonlinear flux observer with DQ PLL.
///
/// Tracks $\psi_{\alpha,\beta}$ with $R_{eff}$ + dead-time compensation and
/// computes Active Flux $\psi_{a\alpha,\beta} = \psi_{\alpha,\beta} - L_q i_{\alpha,\beta}$
/// so heavy $I_q$ saturation does not bias the estimated rotor angle.
#[derive(Debug, Clone)]
pub struct ActiveFluxOrtegaObserver {
    config: OrtegaConfig,
    psi_alpha: f32,
    psi_beta: f32,
    dc_alpha: f32,
    dc_beta: f32,
    theta_hat: f32,
    omega_hat: f32,
}

impl ActiveFluxOrtegaObserver {
    /// Creates a new [`ActiveFluxOrtegaObserver`].
    pub fn new(config: OrtegaConfig) -> Self {
        Self {
            config,
            psi_alpha: config.lambda_m_wb,
            psi_beta: 0.0,
            dc_alpha: 0.0,
            dc_beta: 0.0,
            theta_hat: 0.0,
            omega_hat: 0.0,
        }
    }

    /// Returns the observer configuration.
    #[inline]
    pub fn config(&self) -> &OrtegaConfig {
        &self.config
    }

    /// Updates $R_{eff}$ at runtime (e.g., for thermal resistance scaling).
    #[inline]
    pub fn set_r_eff(&mut self, r_eff_ohm: f32) {
        self.config.r_eff_ohm = r_eff_ohm.max(0.001);
    }
}

impl RotorEstimator for ActiveFluxOrtegaObserver {
    fn update(
        &mut self,
        u_ab: (f32, f32),
        i_ab: (f32, f32),
        _v_bus: f32,
        dt_s: f32,
    ) -> EstimatorOutput {
        let dt = dt_s.clamp(1e-6, 0.01);
        let (ua, ub) = u_ab;
        let (ia, ib) = i_ab;

        // Smooth dead-time compensation aligned with current polarity.
        let i_mag = libm::sqrtf(ia * ia + ib * ib).max(0.05);
        let v_dead_a = self.config.v_dead_v * (ia / i_mag);
        let v_dead_b = self.config.v_dead_v * (ib / i_mag);

        let psi_a_alpha = self.psi_alpha - self.config.l_q_h * ia;
        let psi_a_beta = self.psi_beta - self.config.l_q_h * ib;

        let lambda_sq = self.config.lambda_m_wb * self.config.lambda_m_wb;
        let norm_sq = psi_a_alpha * psi_a_alpha + psi_a_beta * psi_a_beta;
        let err_sq = lambda_sq - norm_sq;

        // Clamp nonlinear correction to keep explicit Euler stable for large dt.
        let corr_gain = (0.5 * self.config.gamma * err_sq).clamp(-5000.0, 5000.0);

        let d_psi_alpha = (ua - v_dead_a)
            - self.config.r_eff_ohm * ia
            - self.dc_alpha
            + corr_gain * psi_a_alpha;
        let d_psi_beta = (ub - v_dead_b)
            - self.config.r_eff_ohm * ib
            - self.dc_beta
            + corr_gain * psi_a_beta;

        self.psi_alpha += d_psi_alpha * dt;
        self.psi_beta += d_psi_beta * dt;

        // Active DC-offset rejection tracks slow flux asymmetry.
        let dc_k = self.config.dc_offset_gain * dt;
        self.dc_alpha += dc_k * (self.psi_alpha - self.config.l_q_h * ia - psi_a_alpha);
        self.dc_beta += dc_k * (self.psi_beta - self.config.l_q_h * ib - psi_a_beta);

        let act_alpha = self.psi_alpha - self.config.l_q_h * ia;
        let act_beta = self.psi_beta - self.config.l_q_h * ib;
        let theta_raw = normalize_angle(libm::atan2f(act_beta, act_alpha));

        // DQ PLL angle & velocity extraction.
        let mut phase_err = theta_raw - self.theta_hat;
        if phase_err > _PI {
            phase_err -= _2PI;
        } else if phase_err < -_PI {
            phase_err += _2PI;
        }
        self.omega_hat += self.config.pll_ki * phase_err * dt;
        self.theta_hat = normalize_angle(
            self.theta_hat + (self.omega_hat + self.config.pll_kp * phase_err) * dt,
        );

        let act_mag = libm::sqrtf(act_alpha * act_alpha + act_beta * act_beta);
        let mag_conf = (1.0
            - libm::fabsf(self.config.lambda_m_wb - act_mag)
                / self.config.lambda_m_wb.max(1e-6))
        .clamp(0.0, 1.0);
        let vel_conf = (libm::fabsf(self.omega_hat)
            / self.config.min_lock_elec_vel_rad_s.max(1.0))
        .clamp(0.0, 1.0);

        EstimatorOutput {
            electrical_angle: self.theta_hat,
            electrical_velocity: self.omega_hat,
            lock_confidence: mag_conf * vel_conf,
            u_dq_injection: (0.0, 0.0),
            fi_id_bias: 0.0,
        }
    }

    fn reset(&mut self, initial_angle: f32, initial_velocity: f32) {
        let ang = normalize_angle(initial_angle);
        self.theta_hat = ang;
        self.omega_hat = initial_velocity;
        self.psi_alpha = self.config.lambda_m_wb * libm::cosf(ang);
        self.psi_beta = self.config.lambda_m_wb * libm::sinf(ang);
        self.dc_alpha = 0.0;
        self.dc_beta = 0.0;
    }
}

/// High-frequency injection axis mode for [`HybridHfiObserver`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HfiMode {
    /// Standard $d$-axis square-wave injection ($0^\circ$).
    Daxis,
    /// 45-degree coupled injection (`HFI_45`) for saturation-resilient outrunner lock under load.
    Coupled45,
}

/// Operating stage of [`HybridHfiObserver`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HfiStage {
    /// 5–10 ms bipolar $d$-axis saturation pulses for N/S polarity resolution.
    PolarityLock,
    /// Pure `V0`-synced HFI tracking at zero / low speed.
    HfiTracking,
    /// Hysteresis crossover blend between HFI and Active-Flux Ortega.
    OrtegaBlending,
    /// High-speed Active-Flux Ortega tracking (HFI & `FI` bias ramped to zero).
    OrtegaClosedLoop,
}

/// Configuration for [`HybridHfiObserver`] (Option B2).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HfiConfig {
    /// Underlying Active-Flux Ortega observer configuration for mid/high speed.
    pub ortega: OrtegaConfig,
    /// Injection axis mode (`Daxis` or `Coupled45`).
    pub mode: HfiMode,
    /// Square-wave HFI carrier amplitude $V_{hf}$ in Volts.
    pub v_hf: f32,
    /// Maximum Flux-Intensifying (`FI`) $d$-axis bias current in Amps (`>= 0.0`).
    pub fi_id_bias_max: f32,
    /// $I_q \to \Delta\theta_{sat}$ cross-saturation decoupling slope (rad/A).
    pub iq_sat_decouple_rad_per_a: f32,
    /// Standstill polarity pulse voltage in Volts.
    pub polarity_pulse_v: f32,
    /// Number of PWM ticks per polarity direction during standstill N/S lock.
    pub polarity_pulse_ticks: u16,
    /// Lower hysteresis speed (rad/s electrical) to re-enter HFI on deceleration.
    pub crossover_low_elec_vel: f32,
    /// Upper hysteresis speed (rad/s electrical) to hand over completely to Ortega.
    pub crossover_high_elec_vel: f32,
    /// HFI PLL proportional gain.
    pub hfi_pll_kp: f32,
    /// HFI PLL integral gain.
    pub hfi_pll_ki: f32,
}

impl Default for HfiConfig {
    fn default() -> Self {
        Self {
            ortega: OrtegaConfig::default(),
            mode: HfiMode::Coupled45,
            v_hf: 1.5,
            fi_id_bias_max: 0.5,
            iq_sat_decouple_rad_per_a: 0.0,
            polarity_pulse_v: 2.0,
            polarity_pulse_ticks: 160,
            crossover_low_elec_vel: 80.0,
            crossover_high_elec_vel: 140.0,
            hfi_pll_kp: 180.0,
            hfi_pll_ki: 6_000.0,
        }
    }
}

/// Option B2 `V0`-synced Square-Wave / 45-degree HFI observer with Flux-Intensifying
/// (`FI`) saturation bias, standstill N/S polarity lock, and pre-synchronized Ortega handover.
#[derive(Debug, Clone)]
pub struct HybridHfiObserver {
    config: HfiConfig,
    ortega: ActiveFluxOrtegaObserver,
    stage: HfiStage,
    theta_hat: f32,
    omega_hat: f32,
    prev_i_ab: (f32, f32),
    carrier_sign: f32,
    polarity_tick: u16,
    pos_peak_sum: f32,
    neg_peak_sum: f32,
    polarity_resolved: bool,
}

impl HybridHfiObserver {
    /// Creates a new [`HybridHfiObserver`] starting in `PolarityLock`.
    pub fn new(config: HfiConfig) -> Self {
        let ortega = ActiveFluxOrtegaObserver::new(config.ortega);
        Self {
            config,
            ortega,
            stage: HfiStage::PolarityLock,
            theta_hat: 0.0,
            omega_hat: 0.0,
            prev_i_ab: (0.0, 0.0),
            carrier_sign: 1.0,
            polarity_tick: 0,
            pos_peak_sum: 0.0,
            neg_peak_sum: 0.0,
            polarity_resolved: false,
        }
    }

    /// Returns the current [`HfiStage`].
    #[inline]
    pub fn stage(&self) -> HfiStage {
        self.stage
    }

    /// Returns whether standstill N/S polarity has been resolved.
    #[inline]
    pub fn polarity_resolved(&self) -> bool {
        self.polarity_resolved
    }
}

impl RotorEstimator for HybridHfiObserver {
    fn update(
        &mut self,
        u_ab: (f32, f32),
        i_ab: (f32, f32),
        v_bus: f32,
        dt_s: f32,
    ) -> EstimatorOutput {
        let dt = dt_s.clamp(1e-6, 0.01);
        let (ia, ib) = i_ab;
        let di_a = ia - self.prev_i_ab.0;
        let di_b = ib - self.prev_i_ab.1;
        self.prev_i_ab = i_ab;

        // Continuously pre-seed ActiveFluxOrtegaObserver so crossover is bumpless.
        let ortega_out = self.ortega.update(u_ab, i_ab, v_bus, dt);

        if self.stage == HfiStage::PolarityLock {
            let half = self.config.polarity_pulse_ticks.max(4);
            let total = half.saturating_mul(2);
            let pulse_sign = if self.polarity_tick < half { 1.0 } else { -1.0 };

            let c = libm::cosf(self.theta_hat);
            let s = libm::sinf(self.theta_hat);
            let i_d = ia * c + ib * s;
            if pulse_sign > 0.0 {
                self.pos_peak_sum += libm::fabsf(i_d);
            } else {
                self.neg_peak_sum += libm::fabsf(i_d);
            }

            self.polarity_tick = self.polarity_tick.saturating_add(1);
            if self.polarity_tick >= total {
                if self.neg_peak_sum > self.pos_peak_sum {
                    self.theta_hat = normalize_angle(self.theta_hat + _PI);
                }
                self.polarity_resolved = true;
                self.stage = HfiStage::HfiTracking;
                self.ortega.reset(self.theta_hat, 0.0);
            }

            return EstimatorOutput {
                electrical_angle: self.theta_hat,
                electrical_velocity: 0.0,
                lock_confidence: 0.25,
                u_dq_injection: (pulse_sign * self.config.polarity_pulse_v, 0.0),
                fi_id_bias: 0.0,
            };
        }

        // Single-rate V0-only demodulation: alternate +/-V_hf at f_pwm/2.
        let prev_sign = self.carrier_sign;
        self.carrier_sign = -self.carrier_sign;

        let inj_offset = match self.config.mode {
            HfiMode::Daxis => 0.0,
            HfiMode::Coupled45 => _PI * 0.25,
        };
        let demod_angle = normalize_angle(self.theta_hat + inj_offset);
        let c = libm::cosf(demod_angle);
        let s = libm::sinf(demod_angle);

        // Rotate algebraic delta current into injection-aligned q-axis to extract angle error.
        let di_q_hf = (-di_a * s + di_b * c) * prev_sign;
        let i_q = -ia * libm::sinf(self.theta_hat) + ib * libm::cosf(self.theta_hat);
        let sat_comp = self.config.iq_sat_decouple_rad_per_a * i_q;

        // Normalize error by carrier amplitude so PLL gains stay well-scaled.
        let hfi_err = (di_q_hf / self.config.v_hf.max(0.1)) - sat_comp * 0.01;
        self.omega_hat += self.config.hfi_pll_ki * hfi_err * dt;
        self.theta_hat = normalize_angle(
            self.theta_hat + (self.omega_hat + self.config.hfi_pll_kp * hfi_err) * dt,
        );

        let abs_vel = libm::fabsf(self.omega_hat).max(libm::fabsf(ortega_out.electrical_velocity));
        let low = self.config.crossover_low_elec_vel;
        let high = self.config.crossover_high_elec_vel.max(low + 1.0);

        self.stage = if abs_vel >= high {
            HfiStage::OrtegaClosedLoop
        } else if abs_vel >= low {
            HfiStage::OrtegaBlending
        } else {
            HfiStage::HfiTracking
        };

        let blend = ((abs_vel - low) / (high - low)).clamp(0.0, 1.0);
        let hfi_weight = 1.0 - blend;

        // Blend angle smoothly toward Ortega above crossover; keep Ortega seeded below crossover.
        if self.stage == HfiStage::HfiTracking {
            self.ortega.reset(self.theta_hat, self.omega_hat);
        }

        let out_angle = if blend <= 0.0 {
            self.theta_hat
        } else if blend >= 1.0 {
            self.theta_hat = ortega_out.electrical_angle;
            self.omega_hat = ortega_out.electrical_velocity;
            ortega_out.electrical_angle
        } else {
            let mut diff = ortega_out.electrical_angle - self.theta_hat;
            if diff > _PI {
                diff -= _2PI;
            } else if diff < -_PI {
                diff += _2PI;
            }
            normalize_angle(self.theta_hat + blend * diff)
        };

        let out_vel = hfi_weight * self.omega_hat + blend * ortega_out.electrical_velocity;
        let u_inj = match self.config.mode {
            HfiMode::Daxis => (self.carrier_sign * self.config.v_hf * hfi_weight, 0.0),
            HfiMode::Coupled45 => {
                let comp = self.carrier_sign * self.config.v_hf * hfi_weight * 0.707_106_77;
                (comp, comp)
            }
        };

        EstimatorOutput {
            electrical_angle: out_angle,
            electrical_velocity: out_vel,
            lock_confidence: (hfi_weight * 0.9 + blend * ortega_out.lock_confidence).clamp(0.0, 1.0),
            u_dq_injection: u_inj,
            fi_id_bias: self.config.fi_id_bias_max * hfi_weight,
        }
    }

    fn reset(&mut self, initial_angle: f32, initial_velocity: f32) {
        self.theta_hat = normalize_angle(initial_angle);
        self.omega_hat = initial_velocity;
        self.prev_i_ab = (0.0, 0.0);
        self.carrier_sign = 1.0;
        self.polarity_tick = 0;
        self.pos_peak_sum = 0.0;
        self.neg_peak_sum = 0.0;
        self.polarity_resolved = false;
        self.stage = HfiStage::PolarityLock;
        self.ortega.reset(initial_angle, initial_velocity);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn active_flux_ortega_tracks_rotating_spmsm() {
        let cfg = OrtegaConfig {
            r_eff_ohm: 0.55,
            l_q_h: 120e-6,
            lambda_m_wb: 0.0025,
            v_dead_v: 0.0,
            gamma: 200_000.0,
            dc_offset_gain: 2.0,
            pll_kp: 250.0,
            pll_ki: 12_000.0,
            min_lock_elec_vel_rad_s: 50.0,
        };
        let mut obs = ActiveFluxOrtegaObserver::new(cfg);
        obs.reset(0.0, 0.0);

        let dt = 1.0 / 25_000.0;
        let omega_true = 400.0_f32;
        let iq = 1.5_f32;
        let mut theta_true = 0.0_f32;
        let mut last_out = obs.update((0.0, 0.0), (0.0, 0.0), 12.0, dt);

        // Simulate 150 ms of steady rotation with q-axis current.
        for _ in 0..3750 {
            theta_true = normalize_angle(theta_true + omega_true * dt);
            let s = libm::sinf(theta_true);
            let c = libm::cosf(theta_true);
            let ia = -iq * s;
            let ib = iq * c;
            // u = R*i + d/dt(L*i + lambda_m*[cos, sin])
            let ua = cfg.r_eff_ohm * ia - omega_true * (cfg.lambda_m_wb * s + cfg.l_q_h * iq * c);
            let ub = cfg.r_eff_ohm * ib + omega_true * (cfg.lambda_m_wb * c - cfg.l_q_h * iq * s);
            last_out = obs.update((ua, ub), (ia, ib), 12.0, dt);
        }

        let mut err = theta_true - last_out.electrical_angle;
        if err > _PI {
            err -= _2PI;
        } else if err < -_PI {
            err += _2PI;
        }
        assert!(libm::fabsf(err) < 0.2, "Ortega angle error too large: {}", err);
        assert!(
            libm::fabsf(last_out.electrical_velocity - omega_true) < 40.0,
            "Ortega vel error: {}",
            last_out.electrical_velocity
        );
        assert!(last_out.lock_confidence > 0.7);
    }

    #[test]
    fn hybrid_hfi_resolves_polarity_and_blends_to_ortega() {
        let mut cfg = HfiConfig::default();
        cfg.polarity_pulse_ticks = 10;
        cfg.crossover_low_elec_vel = 80.0;
        cfg.crossover_high_elec_vel = 140.0;
        let mut obs = HybridHfiObserver::new(cfg);

        let dt = 1.0 / 32_000.0;
        // Inject asymmetric saturation current during polarity lock (negative > positive -> 180 deg flip).
        for k in 0..20 {
            let id_mag = if k < 10 { 0.8 } else { 1.4 };
            let out = obs.update((0.0, 0.0), (id_mag, 0.0), 12.0, dt);
            if k < 19 {
                assert_eq!(obs.stage(), HfiStage::PolarityLock);
                assert!(out.u_dq_injection.0.abs() > 0.0);
            }
        }
        assert!(obs.polarity_resolved());
        assert_eq!(obs.stage(), HfiStage::HfiTracking);
        assert!(libm::fabsf(obs.theta_hat - _PI) < 0.1);
    }
}
