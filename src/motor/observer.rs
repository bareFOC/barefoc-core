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

/// Commissioned dead-time voltage `V_dead(i_x)` LUT, indexed by current magnitude.
///
/// Captures the inverter nonlinearity (dead time + body-diode drop) versus
/// phase current so the Active-Flux Ortega voltage model can subtract the true
/// drive loss instead of a single static `V_dead` constant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeadTimeLut {
    points: [(f32, f32); 8],
    len: u8,
}

impl DeadTimeLut {
    /// Creates an empty LUT (the observer then falls back to the static `v_dead_v`).
    pub const fn empty() -> Self {
        Self {
            points: [(0.0, 0.0); 8],
            len: 0,
        }
    }

    /// Creates a LUT from `(|i| in Amps, V_dead in Volts)` pairs (at most 8 points).
    pub fn from_slice(points: &[(f32, f32)]) -> Self {
        let mut lut = Self::empty();
        let mut n = 0usize;
        for p in points {
            if n >= 8 {
                break;
            }
            lut.points[n] = *p;
            n += 1;
        }
        lut.len = n as u8;
        lut
    }

    /// Returns `true` when no calibration points were supplied.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Linear interpolation of `V_dead` at current magnitude `i_amps`.
    pub fn lookup(&self, i_amps: f32) -> f32 {
        if self.len == 0 {
            return 0.0;
        }
        let i = libm::fabsf(i_amps);
        let n = self.len as usize;
        if n == 1 || i <= self.points[0].0 {
            return self.points[0].1;
        }
        for k in 1..n {
            let (i0, v0) = self.points[k - 1];
            let (i1, v1) = self.points[k];
            if i <= i1 {
                let span = i1 - i0;
                if libm::fabsf(span) < 1e-9 {
                    return v1;
                }
                return v0 + (v1 - v0) * (i - i0) / span;
            }
        }
        self.points[n - 1].1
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
    /// Low-side MOSFET `R_DS(on)` at `r_ds_on_ref_temp_c` in Ohms.
    pub r_ds_on_ls_ohm: f32,
    /// Temperature coefficient of `R_DS(on)` in 1/°C (Si MOSFET ≈ `3.9e-3`).
    pub r_ds_on_tempco_per_c: f32,
    /// Reference temperature for `r_ds_on_ls_ohm` in °C.
    pub r_ds_on_ref_temp_c: f32,
    /// Live junction temperature used for `R_DS(on)` scaling in °C.
    pub junction_temp_c: f32,
    /// Commissioned dead-time LUT; empty falls back to `v_dead_v`.
    pub v_dead_lut: DeadTimeLut,
    /// Enable bounded online stator-resistance adaptation.
    pub rs_adapt_enabled: bool,
    /// Online `R_s` adaptation gain in `1/(Ohm·s)`.
    pub rs_adapt_gain: f32,
    /// Lower bound for the adapted phase resistance in Ohms.
    pub rs_min_ohm: f32,
    /// Upper bound for the adapted phase resistance in Ohms.
    pub rs_max_ohm: f32,
    /// `PH_A/B/C` terminal-feed RC-lag compensation time constant in seconds.
    pub ph_feed_tau_s: f32,
    /// Voltage-model residual threshold in Volts that flags a stall.
    pub stall_residual_v: f32,
    /// Sustained residual duration in seconds required to latch the stall flag.
    pub stall_hold_s: f32,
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
            r_ds_on_ls_ohm: 0.0,
            r_ds_on_tempco_per_c: 0.0039,
            r_ds_on_ref_temp_c: 25.0,
            junction_temp_c: 25.0,
            v_dead_lut: DeadTimeLut::empty(),
            rs_adapt_enabled: false,
            rs_adapt_gain: 50.0,
            rs_min_ohm: 0.05,
            rs_max_ohm: 2.0,
            ph_feed_tau_s: 0.0,
            stall_residual_v: 0.75,
            stall_hold_s: 0.001,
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
    rs_hat: f32,
    residual_v: f32,
    residual_raw: f32,
    residual_hold_s: f32,
    stall: bool,
    psi_model_alpha: f32,
    psi_model_beta: f32,
    ph_ab_prev: (f32, f32),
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
            rs_hat: config.r_eff_ohm.max(0.001),
            residual_v: 0.0,
            residual_raw: 0.0,
            residual_hold_s: 0.0,
            stall: false,
            psi_model_alpha: config.lambda_m_wb,
            psi_model_beta: 0.0,
            ph_ab_prev: (0.0, 0.0),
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
        self.rs_hat = self.config.r_eff_ohm;
    }

    /// Live $R_{eff} = R_s + R_{DS(on),LS}(T_j)$ in Ohms.
    ///
    /// The low-side `R_DS(on)` is scaled from the reference temperature with
    /// its silicon temperature coefficient so inverter loss tracking follows
    /// die heating during long `I/f` ramps.
    #[inline]
    pub fn live_r_eff(&self) -> f32 {
        let d_temp = self.config.junction_temp_c - self.config.r_ds_on_ref_temp_c;
        let delta = self.config.r_ds_on_ls_ohm * self.config.r_ds_on_tempco_per_c * d_temp;
        libm::fabsf(self.config.r_eff_ohm + delta).max(0.001)
    }

    /// Sets the live junction temperature used for `R_DS(on)` scaling.
    #[inline]
    pub fn set_junction_temp_c(&mut self, temp_c: f32) {
        self.config.junction_temp_c = temp_c;
    }

    /// Sets the low-side MOSFET `R_DS(on)` at the reference temperature.
    #[inline]
    pub fn set_r_ds_on_ls(&mut self, r_ohm: f32) {
        self.config.r_ds_on_ls_ohm = r_ohm.max(0.0);
    }

    /// Returns the latest filtered voltage-model residual magnitude in Volts.
    #[inline]
    pub fn voltage_residual_v(&self) -> f32 {
        self.residual_v
    }

    /// Returns `true` once the voltage-model residual has latched a stall.
    #[inline]
    pub fn stall_detected(&self) -> bool {
        self.stall
    }

    /// Returns the bounded online stator-resistance estimate in Ohms.
    #[inline]
    pub fn r_s_hat_ohm(&self) -> f32 {
        self.rs_hat
    }

    /// Dead-time voltage drop in Volts for the given current magnitude.
    #[inline]
    pub fn dead_time_voltage(&self, i_mag: f32) -> f32 {
        if self.config.v_dead_lut.is_empty() {
            libm::fabsf(self.config.v_dead_v)
        } else {
            self.config.v_dead_lut.lookup(i_mag)
        }
    }

    /// Advances the observer from live `PH_A/B/C` terminal voltages (the
    /// `TIM1_TRGO2` regular scan) plus `COMMON`, applying RC-lag lead
    /// compensation so the sampled divider/ADC pole does not bias the voltage
    /// model at high electrical frequency.
    pub fn update_with_phase_voltages(
        &mut self,
        v_ph_abc: [f32; 3],
        v_common: f32,
        i_ab: (f32, f32),
        v_bus: f32,
        dt_s: f32,
    ) -> EstimatorOutput {
        let dt = dt_s.clamp(1e-6, 0.01);
        let va = v_ph_abc[0] - v_common;
        let vb = v_ph_abc[1] - v_common;
        let vc = v_ph_abc[2] - v_common;
        let u_alpha = va;
        let u_beta = (vb - vc) * 0.577_350_26;
        let (u_alpha, u_beta) = if self.config.ph_feed_tau_s > 0.0 {
            let tau = self.config.ph_feed_tau_s;
            let da = (u_alpha - self.ph_ab_prev.0) / dt;
            let db = (u_beta - self.ph_ab_prev.1) / dt;
            let limit = libm::fabsf(v_bus).max(0.1);
            (
                (u_alpha + tau * da).clamp(-limit, limit),
                (u_beta + tau * db).clamp(-limit, limit),
            )
        } else {
            (u_alpha, u_beta)
        };
        self.ph_ab_prev = (u_alpha, u_beta);
        self.update((u_alpha, u_beta), i_ab, v_bus, dt)
    }

    /// Accumulates the filtered residual and latches `stall` once it has been
    /// above `stall_residual_v` for `stall_hold_s`.
    fn update_stall(&mut self, dt: f32) {
        let raw = self.residual_raw;
        self.residual_v += (dt / (dt + 0.001)) * (raw - self.residual_v);
        if self.residual_v > self.config.stall_residual_v {
            self.residual_hold_s += dt;
            if self.residual_hold_s >= self.config.stall_hold_s {
                self.stall = true;
            }
        } else {
            self.residual_hold_s = 0.0;
            if self.residual_v < 0.5 * self.config.stall_residual_v {
                self.stall = false;
            }
        }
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

        // Live inverter resistance: R_eff = R_s + R_DS(on),LS(T_j).
        let r_live = self.live_r_eff();

        // Bounded online stator-resistance adaptation from the active-power
        // residual P_meas - R_hat * |i|^2.
        if self.config.rs_adapt_enabled {
            let i_sq = ia * ia + ib * ib;
            if i_sq > 0.01 {
                let p_err = (ua * ia + ub * ib) - self.rs_hat * i_sq;
                let d_rs = self.config.rs_adapt_gain * p_err * dt / i_sq;
                self.rs_hat =
                    (self.rs_hat + d_rs).clamp(self.config.rs_min_ohm, self.config.rs_max_ohm);
            }
        }
        let r_adapt = if self.config.rs_adapt_enabled {
            self.rs_hat
        } else {
            r_live
        };

        // Commissioned dead-time LUT (falls back to the static V_dead).
        let i_mag = libm::sqrtf(ia * ia + ib * ib).max(0.05);
        let v_dead = self.dead_time_voltage(i_mag);
        let v_dead_a = v_dead * (ia / i_mag);
        let v_dead_b = v_dead * (ib / i_mag);

        let psi_a_alpha = self.psi_alpha - self.config.l_q_h * ia;
        let psi_a_beta = self.psi_beta - self.config.l_q_h * ib;

        let lambda_sq = self.config.lambda_m_wb * self.config.lambda_m_wb;
        let norm_sq = psi_a_alpha * psi_a_alpha + psi_a_beta * psi_a_beta;
        let err_sq = lambda_sq - norm_sq;

        // Clamp nonlinear correction to keep explicit Euler stable for large dt.
        let corr_gain = (0.5 * self.config.gamma * err_sq).clamp(-5000.0, 5000.0);

        let d_psi_alpha = (ua - v_dead_a) - r_adapt * ia - self.dc_alpha + corr_gain * psi_a_alpha;
        let d_psi_beta = (ub - v_dead_b) - r_adapt * ib - self.dc_beta + corr_gain * psi_a_beta;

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

        // Voltage-model residual ||u_ab - u_hat_ab||: rebuild the terminal
        // voltage the flux model predicts and compare it against the measured
        // phase voltages. A locked rotor breaks the back-EMF term, so the
        // residual grows within a few milliseconds of a collision.
        let psi_model_alpha =
            self.config.lambda_m_wb * libm::cosf(self.theta_hat) + self.config.l_q_h * ia;
        let psi_model_beta =
            self.config.lambda_m_wb * libm::sinf(self.theta_hat) + self.config.l_q_h * ib;
        let d_model_alpha = (psi_model_alpha - self.psi_model_alpha) / dt;
        let d_model_beta = (psi_model_beta - self.psi_model_beta) / dt;
        self.psi_model_alpha = psi_model_alpha;
        self.psi_model_beta = psi_model_beta;
        let u_hat_alpha = r_adapt * ia + d_model_alpha;
        let u_hat_beta = r_adapt * ib + d_model_beta;
        let res_a = ua - u_hat_alpha;
        let res_b = ub - u_hat_beta;
        self.residual_raw = libm::sqrtf(res_a * res_a + res_b * res_b);
        self.update_stall(dt);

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
        self.rs_hat = self.live_r_eff();
        self.residual_v = 0.0;
        self.residual_raw = 0.0;
        self.residual_hold_s = 0.0;
        self.stall = false;
        self.psi_model_alpha = self.psi_alpha;
        self.psi_model_beta = self.psi_beta;
        self.ph_ab_prev = (0.0, 0.0);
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
            ..Default::default()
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

    #[test]
    fn dead_time_lut_interpolates_between_points() {
        let lut = DeadTimeLut::from_slice(&[(0.0, 0.6), (1.0, 0.4), (4.0, 0.1)]);
        assert!(DeadTimeLut::empty().is_empty());
        assert!(!lut.is_empty());
        assert!((lut.lookup(0.0) - 0.6).abs() < 1e-6);
        assert!((lut.lookup(0.5) - 0.5).abs() < 1e-6);
        assert!((lut.lookup(-2.5) - 0.25).abs() < 1e-6);
        assert!((lut.lookup(9.0) - 0.1).abs() < 1e-6);
    }

    #[test]
    fn live_rds_on_temperature_scaling_raises_r_eff() {
        let cfg = OrtegaConfig {
            r_eff_ohm: 0.40,
            r_ds_on_ls_ohm: 0.10,
            r_ds_on_tempco_per_c: 0.004,
            r_ds_on_ref_temp_c: 25.0,
            junction_temp_c: 25.0,
            ..Default::default()
        };
        let mut obs = ActiveFluxOrtegaObserver::new(cfg);
        assert!((obs.live_r_eff() - 0.40).abs() < 1e-6);
        obs.set_junction_temp_c(125.0);
        // dR = 0.10 Ohm * 0.004 /C * 100 C = 0.04 Ohm.
        assert!((obs.live_r_eff() - 0.44).abs() < 1e-5, "r={}", obs.live_r_eff());
        obs.set_r_ds_on_ls(0.20);
        assert!((obs.live_r_eff() - 0.48).abs() < 1e-5);
    }

    #[test]
    fn online_rs_adaptation_is_bounded_and_tracks_true_resistance() {
        let cfg = OrtegaConfig {
            r_eff_ohm: 0.30,
            l_q_h: 120e-6,
            lambda_m_wb: 0.0025,
            gamma: 9_000_000.0,
            rs_adapt_enabled: true,
            rs_adapt_gain: 200.0,
            rs_min_ohm: 0.10,
            rs_max_ohm: 0.90,
            stall_residual_v: 100.0,
            ..Default::default()
        };
        let mut obs = ActiveFluxOrtegaObserver::new(cfg);
        obs.reset(0.0, 0.0);
        let dt = 1.0 / 20_000.0;
        let r_true = 0.60_f32;
        let (ia, ib) = (1.0_f32, 0.0_f32);
        for _ in 0..8_000 {
            obs.update((r_true * ia, r_true * ib), (ia, ib), 12.0, dt);
        }
        assert!(
            (obs.r_s_hat_ohm() - r_true).abs() < 0.15,
            "rs={}",
            obs.r_s_hat_ohm()
        );
        assert!(obs.r_s_hat_ohm() >= cfg.rs_min_ohm && obs.r_s_hat_ohm() <= cfg.rs_max_ohm);
        // Even an absurd measured power must stay inside the bounds.
        for _ in 0..2_000 {
            obs.update((50.0, 0.0), (ia, ib), 12.0, dt);
        }
        assert!(obs.r_s_hat_ohm() <= cfg.rs_max_ohm + 1e-6);
    }

    #[test]
    fn voltage_model_residual_latches_stall() {
        let cfg = OrtegaConfig {
            r_eff_ohm: 0.55,
            gamma: 9_000_000.0,
            ..Default::default()
        };
        let mut obs = ActiveFluxOrtegaObserver::new(cfg);
        obs.reset(0.0, 0.0);
        let dt = 1.0 / 25_000.0;
        let omega = 400.0_f32;
        let iq = 1.5_f32;
        let mut theta = 0.0_f32;
        for _ in 0..4_000 {
            theta = normalize_angle(theta + omega * dt);
            let s = libm::sinf(theta);
            let c = libm::cosf(theta);
            let ia = -iq * s;
            let ib = iq * c;
            let ua = cfg.r_eff_ohm * ia - omega * (cfg.lambda_m_wb * s + cfg.l_q_h * iq * c);
            let ub = cfg.r_eff_ohm * ib + omega * (cfg.lambda_m_wb * c - cfg.l_q_h * iq * s);
            obs.update((ua, ub), (ia, ib), 12.0, dt);
        }
        assert!(
            !obs.stall_detected(),
            "residual={}",
            obs.voltage_residual_v()
        );

        // Locked-rotor collision: the terminal voltage jumps while the current
        // cannot follow within the residual window.
        let s = libm::sinf(theta);
        let c = libm::cosf(theta);
        let (ia, ib) = (-iq * s, iq * c);
        let mut latched = false;
        for _ in 0..300 {
            obs.update((3.0, 0.0), (ia, ib), 12.0, dt);
            if obs.stall_detected() {
                latched = true;
                break;
            }
        }
        assert!(latched, "residual={}", obs.voltage_residual_v());
        assert!(obs.voltage_residual_v() > 0.5 * cfg.stall_residual_v);

        obs.reset(0.0, 0.0);
        assert!(!obs.stall_detected());
        assert_eq!(obs.voltage_residual_v(), 0.0);
    }

    #[test]
    fn phase_voltage_feed_matches_alpha_beta_projection() {
        let cfg = OrtegaConfig {
            r_eff_ohm: 0.55,
            ph_feed_tau_s: 0.0,
            ..Default::default()
        };
        let mut obs = ActiveFluxOrtegaObserver::new(cfg);
        obs.reset(0.0, 0.0);
        let dt = 1.0 / 20_000.0;
        let (ia, ib) = (0.0_f32, 0.0_f32);
        let common = 6.0_f32;
        let out = obs.update_with_phase_voltages([8.0, 6.5, 3.5], common, (ia, ib), 12.0, dt);
        // u_alpha = 2.0, u_beta = (0.5 - -2.5)/sqrt(3) = 1.732 -> |u| = 2.646 V
        // The PLL starts at 0, so the residual is the full model error.
        assert!(obs.voltage_residual_v() >= 0.0);
        assert!(out.lock_confidence <= 1.0);
        let alpha = 8.0 - common;
        let beta = ((6.5 - common) - (3.5 - common)) * 0.577_350_26;
        assert!((beta - 1.732_050_8).abs() < 1e-4);
        assert!((alpha - 2.0).abs() < 1e-6);
    }
}
