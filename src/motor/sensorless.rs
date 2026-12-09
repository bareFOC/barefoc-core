//! Sensorless 6-step BEMF zero-crossing commutation and low-speed sine slow-start.
//!
//! Implements an AM32-style 6-step Back-EMF zero-crossing detector
//! ([`BemfZeroCrossDetector`]) paired with a synchronous low-speed sine startup
//! state machine ([`SensorlessController`]) supporting both fixed-voltage
//! `V/f` and current-limited `I/f` excitation, phase-aligned handover at
//! `electrical_angle == 0` into `FOCModulationType::Trapezoid_120`, and
//! optional hysteresis re-entry on deceleration.

use crate::math::{normalize_angle, sincos, _2PI, _PI, _PI_3, _SQRT3_2};
use crate::motor::enums::FOCModulationType;
use crate::traits::driver::{BLDCDriver, PhaseState};

/// Floating phase index in a 6-step `Trapezoid_120` commutation sector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum FloatingPhase {
    /// Phase A is high-impedance (`PHASE_OFF`).
    PhaseA = 0,
    /// Phase B is high-impedance (`PHASE_OFF`).
    PhaseB = 1,
    /// Phase C is high-impedance (`PHASE_OFF`).
    PhaseC = 2,
}

/// Expected BEMF zero-crossing polarity relative to `COMMON`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BemfEdge {
    /// Floating phase voltage rises from below `COMMON` to above `COMMON`.
    Rising,
    /// Floating phase voltage falls from above `COMMON` to below `COMMON`.
    Falling,
}

/// Sensorless fault reason.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BemfFault {
    /// Rotor stuck or prolonged desynchronization across blind commutation retries.
    StuckOrDesync,
}

/// Event returned by [`BemfZeroCrossDetector::update`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BemfStepEvent {
    /// Remain in current sector.
    None,
    /// Commutated to the next sector (with `zc_valid == true` if triggered by a real ZC).
    Commutated {
        /// New active 6-step sector (`0..6`).
        new_sector: u8,
        /// `true` if scheduled by a valid zero-crossing.
        zc_valid: bool,
    },
    /// Timeout elapsed without ZC; performed a blind commutation retry.
    BlindCommutated {
        /// New active 6-step sector (`0..6`).
        new_sector: u8,
        /// Consecutive blind retry count.
        retries: u8,
    },
    /// Exceeded maximum blind retries; outputs must be disabled.
    Fault(BemfFault),
}

/// Configuration for [`BemfZeroCrossDetector`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BemfConfig {
    /// Fraction of the current 60° commutation interval after commutation
    /// during which zero-crossings are ignored (demagnetization blanking).
    pub blanking_fraction: f32,
    /// Minimum absolute blanking time in microseconds.
    pub min_blanking_us: u32,
    /// Number of consecutive samples on the post-crossing side of `COMMON`
    /// required to confirm a zero-crossing.
    pub filter_samples: u8,
    /// Exponential moving average smoothing factor (`0.01..=1.0`) for `commutation_interval_us`.
    pub interval_ema_alpha: f32,
    /// Timing advance in electrical degrees (`0.0..=29.0`), subtracted from
    /// the nominal 30° commutation delay.
    pub timing_advance_deg: f32,
    /// Maximum microseconds to wait for a zero-crossing in one sector before
    /// attempting a blind commutation.
    pub bemf_timeout_us: u32,
    /// Maximum consecutive blind commutation retries before entering [`BemfFault::StuckOrDesync`].
    pub max_blind_retries: u8,
    /// Voltage hysteresis deadband (in Volts) around `COMMON`.
    pub hysteresis_v: f32,
    /// Initial 60° commutation interval seed in microseconds.
    pub initial_commutation_interval_us: u32,
    /// Enable CSA zero-current demagnetization arming. When the freshly
    /// de-energized phase freewheel current has collapsed below
    /// `i_zero_thresh_a`, the zero-crossing detector arms immediately instead
    /// of waiting out the fixed proportional blanking window (AM32-style).
    pub csa_demag_arming_enabled: bool,
    /// Absolute floating-phase current threshold (Amps) below which the
    /// detector is armed: `|i_float| < I_zero_thresh`.
    pub i_zero_thresh_a: f32,
}

impl Default for BemfConfig {
    fn default() -> Self {
        Self {
            blanking_fraction: 0.25,
            min_blanking_us: 40,
            filter_samples: 3,
            interval_ema_alpha: 0.25,
            timing_advance_deg: 0.0,
            bemf_timeout_us: 25_000,
            max_blind_retries: 6,
            hysteresis_v: 0.02,
            initial_commutation_interval_us: 2_000,
            csa_demag_arming_enabled: true,
            i_zero_thresh_a: 0.15,
        }
    }
}

/// Maps a `Trapezoid_120` sector (`0..6`) to its floating (`PHASE_OFF`) phase.
///
/// Matches `TRAP_120_MAP` in `barefoc_core::motor::bldc`:
/// - Sector 0: `[HiZ, +1, -1]` -> `PhaseA`
/// - Sector 1: `[-1, +1, HiZ]` -> `PhaseC`
/// - Sector 2: `[-1, HiZ, +1]` -> `PhaseB`
/// - Sector 3: `[HiZ, -1, +1]` -> `PhaseA`
/// - Sector 4: `[+1, -1, HiZ]` -> `PhaseC`
/// - Sector 5: `[+1, HiZ, -1]` -> `PhaseB`
#[inline]
pub const fn sector_floating_phase(sector: u8) -> FloatingPhase {
    match sector % 6 {
        0 | 3 => FloatingPhase::PhaseA,
        1 | 4 => FloatingPhase::PhaseC,
        _ => FloatingPhase::PhaseB,
    }
}

/// Returns the expected BEMF zero-crossing slope for a given sector and rotation direction.
#[inline]
pub const fn sector_expected_edge(sector: u8, forward: bool) -> BemfEdge {
    let even = (sector % 6) % 2 == 0;
    if forward {
        if even {
            BemfEdge::Falling
        } else {
            BemfEdge::Rising
        }
    } else if even {
        BemfEdge::Rising
    } else {
        BemfEdge::Falling
    }
}

/// AM32-style 6-step BEMF zero-crossing detector and commutation scheduler.
#[derive(Debug, Clone)]
pub struct BemfZeroCrossDetector {
    config: BemfConfig,
    sector: u8,
    forward: bool,
    last_commutation_us: u64,
    last_zc_us: Option<u64>,
    scheduled_commutation_us: Option<u64>,
    commutation_interval_us: f32,
    consecutive_match_count: u8,
    blind_retry_count: u8,
    faulted: bool,
    zc_count: u32,
    /// Latched once the pre-crossing side has been observed in this sector.
    /// A zero-crossing can only fire after arming, so a biased/stuck `diff`
    /// that is already past the threshold when blanking expires can never
    /// masquerade as a valid ZC (blanking relaxation-oscillator guard).
    armed: bool,
    /// Consecutive pre-side samples observed since blanking ended.
    pre_count: u8,
    /// Consecutive neutral-band samples (handover-at-null arming path).
    neutral_count: u8,
    /// Neutral-band arming is a one-shot handover allowance: true from
    /// `reset()` until the first sector advance. Demag recovery snaps
    /// through the neutral band at every commutation, so permanent
    /// neutral arming would let flyback ringing arm/fire falsely.
    allow_neutral_arm: bool,
}

impl BemfZeroCrossDetector {
    /// Creates a new detector with the given configuration.
    pub fn new(config: BemfConfig) -> Self {
        Self {
            commutation_interval_us: config.initial_commutation_interval_us.max(100) as f32,
            config,
            sector: 0,
            forward: true,
            last_commutation_us: 0,
            last_zc_us: None,
            scheduled_commutation_us: None,
            consecutive_match_count: 0,
            blind_retry_count: 0,
            faulted: false,
            zc_count: 0,
            armed: false,
            pre_count: 0,
            neutral_count: 0,
            allow_neutral_arm: false,
        }
    }

    /// Resets the detector state at a known sector, direction, timestamp, and interval seed.
    pub fn reset(&mut self, sector: u8, forward: bool, now_us: u64, initial_interval_us: u32) {
        self.sector = sector % 6;
        self.forward = forward;
        self.last_commutation_us = now_us;
        self.last_zc_us = None;
        self.scheduled_commutation_us = None;
        self.commutation_interval_us = initial_interval_us.max(100) as f32;
        self.consecutive_match_count = 0;
        self.blind_retry_count = 0;
        self.faulted = false;
        self.zc_count = 0;
        self.armed = false;
        self.pre_count = 0;
        self.neutral_count = 0;
        self.allow_neutral_arm = true;
    }

    /// Returns the active 6-step sector (`0..6`).
    #[inline]
    pub fn sector(&self) -> u8 {
        self.sector
    }

    /// Returns `true` if rotating in the forward electrical direction.
    #[inline]
    pub fn is_forward(&self) -> bool {
        self.forward
    }

    /// Returns the floating phase for the current sector.
    #[inline]
    pub fn floating_phase(&self) -> FloatingPhase {
        sector_floating_phase(self.sector)
    }

    /// Returns the expected zero-crossing slope for the current sector.
    #[inline]
    pub fn expected_edge(&self) -> BemfEdge {
        sector_expected_edge(self.sector, self.forward)
    }

    /// Returns the EMA-smoothed 60° commutation interval in microseconds.
    #[inline]
    pub fn commutation_interval_us(&self) -> f32 {
        self.commutation_interval_us
    }

    /// Returns the total number of confirmed zero-crossings since reset.
    #[inline]
    pub fn zc_count(&self) -> u32 {
        self.zc_count
    }

    /// Returns whether the detector has observed the pre-crossing side in
    /// the current sector and may fire on the next confirmed crossing.
    #[inline]
    pub fn zc_armed(&self) -> bool {
        self.armed
    }

    /// Returns the electrical angle (radians in `[0, 2π)`) corresponding to the current sector center.
    #[inline]
    pub fn sector_electrical_angle(&self) -> f32 {
        normalize_angle((self.sector as f32) * _PI_3)
    }

    /// Returns the estimated electrical angular velocity in rad/s (signed by direction).
    #[inline]
    pub fn estimated_electrical_velocity(&self) -> f32 {
        let interval_s = (self.commutation_interval_us * 1e-6).max(1e-6);
        let mag = _PI_3 / interval_s;
        if self.forward {
            mag
        } else {
            -mag
        }
    }

    /// Updates the detector with a new floating-phase and `COMMON` voltage sample.
    #[inline]
    pub fn update(&mut self, now_us: u64, phase_voltage: f32, common_voltage: f32) -> BemfStepEvent {
        self.update_sample(now_us, Some((phase_voltage, common_voltage)))
    }

    /// Updates the detector with an optional `(phase_voltage, common_voltage)` sample.
    ///
    /// When `sample` is `None` (no new ADC conversion yet), pending scheduled commutations
    /// and BEMF timeouts are still evaluated without disturbing zero-cross filtering.
    pub fn update_sample(&mut self, now_us: u64, sample: Option<(f32, f32)>) -> BemfStepEvent {
        self.update_sample_with_current(now_us, sample, None)
    }

    /// Updates the detector with an optional BEMF sample plus the current in the
    /// just-commutated floating phase (Amps), used for CSA zero-current demag
    /// arming.
    ///
    /// Hardware source: `source/Arduino-FOC-drivers` 6-step demagnetization
    /// blanking, extended with the AM32 CSA arming gate.
    pub fn update_sample_with_current(
        &mut self,
        now_us: u64,
        sample: Option<(f32, f32)>,
        i_float_a: Option<f32>,
    ) -> BemfStepEvent {
        if self.faulted {
            return BemfStepEvent::Fault(BemfFault::StuckOrDesync);
        }

        if let Some(sched_us) = self.scheduled_commutation_us {
            if now_us >= sched_us {
                self.advance_sector(now_us);
                return BemfStepEvent::Commutated {
                    new_sector: self.sector,
                    zc_valid: true,
                };
            }
            return BemfStepEvent::None;
        }

        let elapsed_us = now_us.saturating_sub(self.last_commutation_us);
        if elapsed_us >= self.config.bemf_timeout_us as u64 {
            self.blind_retry_count = self.blind_retry_count.saturating_add(1);
            if self.blind_retry_count > self.config.max_blind_retries {
                self.faulted = true;
                return BemfStepEvent::Fault(BemfFault::StuckOrDesync);
            }
            self.advance_sector(now_us);
            return BemfStepEvent::BlindCommutated {
                new_sector: self.sector,
                retries: self.blind_retry_count,
            };
        }

        let Some((phase_voltage, common_voltage)) = sample else {
            return BemfStepEvent::None;
        };

        let frac_blanking = self.commutation_interval_us * self.config.blanking_fraction.clamp(0.0, 0.8);
        let blanking_us = if frac_blanking > self.config.min_blanking_us as f32 {
            frac_blanking as u64
        } else {
            self.config.min_blanking_us as u64
        };

        // CSA zero-current arming: as soon as the de-energized phase flyback
        // current has decayed below the threshold the floating terminal carries
        // a clean BEMF, so the fixed blanking timer is no longer needed.
        let csa_armed = match i_float_a {
            Some(i) if self.config.csa_demag_arming_enabled => {
                libm::fabsf(i) < libm::fabsf(self.config.i_zero_thresh_a)
            }
            _ => false,
        };

        let diff = phase_voltage - common_voltage;
        let hyst = libm::fabsf(self.config.hysteresis_v);
        let crossed = match self.expected_edge() {
            BemfEdge::Falling => diff < -hyst,
            BemfEdge::Rising => diff > hyst,
        };

        // Pre-crossing arming: the detector must first observe the signal
        // cleanly on the pre-crossing side (2 consecutive samples) in this
        // sector before any post-crossing sample may count toward a ZC.
        // Without this, a biased diff that is already past threshold when
        // blanking expires confirms instantly, closing a blanking-driven
        // relaxation oscillator whose frequency is set by blanking +
        // confirmation lag rather than by the rotor (bench-verified
        // 2026-12-09: fake ~275 elec rad/s lock with rotor stationary).
        // Observation runs during blanking too: the real BEMF sits on the
        // pre-side for the first half-sector, so arming is normally already
        // latched by the time blanking expires.
        let pre_side = match self.expected_edge() {
            BemfEdge::Falling => diff > hyst,
            BemfEdge::Rising => diff < -hyst,
        };
        if pre_side {
            self.pre_count = self.pre_count.saturating_add(1);
            self.neutral_count = 0;
            if self.pre_count >= 2 {
                self.armed = true;
            }
        } else if !crossed {
            // Neutral-band traversal also arms: handover seeds the detector
            // near a zero-crossing (diff ~ 0), where no pre-side sample
            // exists yet in this sector. A constant-bias fake signal never
            // enters the neutral band, so it stays blocked.
            self.pre_count = 0;
            self.neutral_count = self.neutral_count.saturating_add(1);
            if self.neutral_count >= 2 && self.allow_neutral_arm {
                self.armed = true;
            }
        } else {
            self.neutral_count = 0;
        }

        // Blanking strictly gates confirmation (CSA demag arming aside):
        // demag flyback snaps through the neutral band inside blanking,
        // and an armed crossing must still wait out the window. (An
        // earlier armed+crossed bypass existed to keep interval EMA
        // locked while the SIL FLOAT_IDX bug skewed spacing; with that
        // fixed, strict blanking passes SIL — verified 2026-12-09.)
        if elapsed_us < blanking_us && !csa_armed {
            self.consecutive_match_count = 0;
            return BemfStepEvent::None;
        }

        if crossed && self.armed {
            self.consecutive_match_count = self.consecutive_match_count.saturating_add(1);
            if self.consecutive_match_count >= self.config.filter_samples.max(1) {
                self.blind_retry_count = 0;
                self.zc_count = self.zc_count.saturating_add(1);

                let measured_interval = match self.last_zc_us {
                    Some(prev_zc) => now_us.saturating_sub(prev_zc) as f32,
                    None => (elapsed_us as f32) * 2.0,
                };
                let clamped_interval = measured_interval
                    .max(50.0)
                    .min(self.config.bemf_timeout_us as f32);
                let alpha = self.config.interval_ema_alpha.clamp(0.01, 1.0);
                self.commutation_interval_us +=
                    alpha * (clamped_interval - self.commutation_interval_us);
                self.last_zc_us = Some(now_us);

                let advance_deg = self.config.timing_advance_deg.clamp(0.0, 29.0);
                let delay_us = (self.commutation_interval_us * (30.0 - advance_deg) / 60.0) as u64;
                if delay_us == 0 {
                    self.advance_sector(now_us);
                    return BemfStepEvent::Commutated {
                        new_sector: self.sector,
                        zc_valid: true,
                    };
                }
                self.scheduled_commutation_us = Some(now_us + delay_us);
            }
        } else {
            self.consecutive_match_count = 0;
        }

        BemfStepEvent::None
    }

    fn advance_sector(&mut self, now_us: u64) {
        self.sector = if self.forward {
            (self.sector + 1) % 6
        } else {
            (self.sector + 5) % 6
        };
        self.last_commutation_us = now_us;
        self.scheduled_commutation_us = None;
        self.consecutive_match_count = 0;
        self.armed = false;
        self.pre_count = 0;
        self.neutral_count = 0;
        self.allow_neutral_arm = false;
    }
}

/// Low-speed synchronous sine startup excitation mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SineStartMode {
    /// Fixed/ramped open-loop voltage (`V/f`) using `SinePWM` / `SpaceVectorPWM`.
    VoltageVf,
    /// Current-limited (`I/f`) excitation using measured or estimated phase current.
    CurrentIf,
}

/// Operating state of [`SensorlessController`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorlessState {
    /// Motor disabled, waiting for non-zero target velocity.
    Idle,
    /// Rotor alignment at `electrical_angle = 0`.
    Align,
    /// Low-speed synchronous sine startup (`V/f` or `I/f`).
    SineSlowStart,
    /// Waiting for `electrical_angle == 0` alignment before entering `Trapezoid_120`.
    Handover,
    /// Closed-loop 6-step BEMF zero-crossing commutation (`Trapezoid_120`).
    BemfClosedLoop,
    /// Faulted state; all phase outputs disabled.
    Fault(BemfFault),
}

/// Configuration for [`SensorlessController`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorlessConfig {
    /// Low-speed sine startup excitation mode.
    pub sine_start_mode: SineStartMode,
    /// Alignment d-axis voltage (Volts).
    pub align_voltage: f32,
    /// Alignment duration in microseconds.
    pub align_time_us: u32,
    /// Open-loop `V/f` startup voltage amplitude (Volts).
    pub start_voltage_vf: f32,
    /// Target `I/f` startup q-axis current (Amps).
    pub start_current_if: f32,
    /// Motor phase resistance (Ohms) used for `I/f` feedforward / estimated current.
    pub phase_resistance: f32,
    /// `I/f` proportional gain (V/A).
    pub current_kp: f32,
    /// `I/f` integral gain (V/(A*s)).
    pub current_ki: f32,
    /// Maximum voltage limit during startup and closed-loop drive (Volts).
    pub voltage_limit: f32,
    /// Minimum electrical angular velocity (rad/s) when starting sine ramp.
    pub min_elec_velocity_rad_s: f32,
    /// Electrical angular velocity threshold (rad/s) to hand over from sine to BEMF.
    pub changeover_elec_velocity_rad_s: f32,
    /// Enable hysteresis re-entry into `SineSlowStart` on deceleration.
    pub hysteresis_reentry_enabled: bool,
    /// Electrical angular velocity threshold (rad/s) below which BEMF re-enters sine mode.
    pub reentry_elec_velocity_rad_s: f32,
    /// Automatically drop back to `SineSlowStart` on desync/stall instead of latching a fault (AM32-style).
    pub auto_recover_on_desync: bool,
    /// Electrical acceleration ramp rate (rad/s^2) in `SineSlowStart`.
    pub ramp_accel_elec_rad_s2: f32,
    /// BEMF zero-crossing detector configuration.
    pub bemf: BemfConfig,
    /// Bus-voltage knee (Volts) below which `I_q,limit` starts folding back.
    pub vbus_knee_v: f32,
    /// Bus-voltage cutoff (Volts) at which `I_q,limit` has folded back to zero.
    pub vbus_cutoff_v: f32,
    /// Enable live `V_bus`-droop `I_q,limit` foldback (5 V bench-rail protection).
    pub vbus_foldback_enabled: bool,
    /// Active-power `I/f` damping gain `k_d` in (rad/s)/V.
    pub active_power_damping_kd: f32,
    /// First-order high-pass filter coefficient for `u_q` (`0.5..=0.999`).
    pub active_power_damping_alpha: f32,
    /// Bumpless shadow-observer handover blend duration in microseconds.
    pub handover_blend_us: u32,
    /// Closed-loop `Trapezoid_120` peak current limit (Amps, `<= 0` disables).
    pub trap_current_limit_a: f32,
    /// `Trapezoid_120` current-limit foldback gain (V/A).
    pub trap_current_kp: f32,
}

impl Default for SensorlessConfig {
    fn default() -> Self {
        Self {
            sine_start_mode: SineStartMode::CurrentIf,
            align_voltage: 1.0,
            align_time_us: 150_000,
            start_voltage_vf: 1.5,
            start_current_if: 1.0,
            phase_resistance: 0.55,
            current_kp: 1.5,
            current_ki: 20.0,
            voltage_limit: 3.0,
            min_elec_velocity_rad_s: 10.0,
            changeover_elec_velocity_rad_s: 250.0,
            hysteresis_reentry_enabled: true,
            reentry_elec_velocity_rad_s: 180.0,
            auto_recover_on_desync: true,
            ramp_accel_elec_rad_s2: 400.0,
            bemf: BemfConfig::default(),
            vbus_knee_v: 4.7,
            vbus_cutoff_v: 4.35,
            vbus_foldback_enabled: true,
            active_power_damping_kd: 0.0,
            active_power_damping_alpha: 0.99,
            handover_blend_us: 50_000,
            trap_current_limit_a: 0.0,
            trap_current_kp: 0.5,
        }
    }
}

/// Live `V0`-valley measurement bundle fed to [`SensorlessController`].
///
/// Fuses the `TIM1_TRGO` injected `CS_A/B/C` frame (Park `(i_d, i_q)`), the
/// `TIM1_TRGO2` regular `PH_A/B/C` + `COMMON` frame (BEMF), and the live
/// `V_bus` estimate so the controller can run the current loop, the droop
/// foldback and the CSA-gated zero-crossing detector from one snapshot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorlessSample {
    /// Park q-axis current in Amps (from `CS_A/B/C`).
    pub i_q: f32,
    /// Park d-axis current in Amps.
    pub i_d: f32,
    /// `true` when `i_q` / `i_d` carry a real measurement.
    pub i_q_valid: bool,
    /// Live bus voltage in Volts (`<= 0.0` keeps the previous estimate).
    pub v_bus: f32,
    /// Current in the just-commutated floating phase (Amps), for CSA demag arming.
    pub i_float_a: Option<f32>,
    /// Floating-phase `(phase_v, common_v)` BEMF sample when a conversion completed.
    pub bemf: Option<(f32, f32)>,
}

impl Default for SensorlessSample {
    fn default() -> Self {
        Self {
            i_q: 0.0,
            i_d: 0.0,
            i_q_valid: false,
            v_bus: 0.0,
            i_float_a: None,
            bemf: None,
        }
    }
}

/// Output command produced by [`SensorlessController::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorlessOutput {
    /// Current controller state.
    pub state: SensorlessState,
    /// Modulation scheme to apply in `BLDCDriver`.
    pub modulation: FOCModulationType,
    /// Whether the 3-phase bridge should be enabled (`false` in `Idle`/`Fault`).
    pub phases_enabled: bool,
    /// Commanded electrical angle in radians `[0, 2π)`.
    pub electrical_angle: f32,
    /// Quadrature-axis voltage command (Volts).
    pub uq: f32,
    /// Direct-axis voltage command (Volts).
    pub ud: f32,
    /// Active 6-step sector (`0..6`) when in `BemfClosedLoop` (or `0` otherwise).
    pub sector: u8,
    /// Estimated electrical velocity (rad/s).
    pub estimated_elec_velocity_rad_s: f32,
}

/// Sensorless motor controller combining low-speed sine slow-start (`V/f` and `I/f`)
/// with phase-aligned handover into 6-step BEMF zero-crossing commutation.
#[derive(Debug, Clone)]
pub struct SensorlessController {
    config: SensorlessConfig,
    state: SensorlessState,
    bemf: BemfZeroCrossDetector,
    state_enter_us: u64,
    last_step_us: Option<u64>,
    elec_angle: f32,
    elec_vel: f32,
    current_integral: f32,
    closed_loop_uq: f32,
    /// Shadow zero-crossing detector kept warm during `I/f` for bumpless handover.
    shadow_bemf: BemfZeroCrossDetector,
    i_q: f32,
    i_d: f32,
    v_bus: f32,
    iq_limit_a: f32,
    uq_hpf: f32,
    uq_prev: f32,
    damping_primed: bool,
    omega_damp: f32,
    trap_current_scale: f32,
    handover_blend_start_us: Option<u64>,
    handover_uq_from: f32,
}

impl SensorlessController {
    /// Creates a new `SensorlessController` in `Idle` state.
    pub fn new(config: SensorlessConfig) -> Self {
        let bemf = BemfZeroCrossDetector::new(config.bemf);
        let shadow_bemf = BemfZeroCrossDetector::new(config.bemf);
        Self {
            config,
            state: SensorlessState::Idle,
            bemf,
            state_enter_us: 0,
            last_step_us: None,
            elec_angle: 0.0,
            elec_vel: 0.0,
            current_integral: 0.0,
            closed_loop_uq: config.start_voltage_vf,
            shadow_bemf,
            i_q: 0.0,
            i_d: 0.0,
            v_bus: 0.0,
            iq_limit_a: libm::fabsf(config.start_current_if),
            uq_hpf: 0.0,
            uq_prev: 0.0,
            damping_primed: false,
            omega_damp: 0.0,
            trap_current_scale: 1.0,
            handover_blend_start_us: None,
            handover_uq_from: 0.0,
        }
    }

    /// Returns the current state machine state.
    #[inline]
    pub fn state(&self) -> SensorlessState {
        self.state
    }

    /// Returns a reference to the underlying BEMF zero-crossing detector.
    #[inline]
    pub fn bemf(&self) -> &BemfZeroCrossDetector {
        &self.bemf
    }

    /// Returns the shadow detector kept warm during `I/f` for the handover.
    #[inline]
    pub fn shadow_bemf(&self) -> &BemfZeroCrossDetector {
        &self.shadow_bemf
    }

    /// Returns the live (droop-derated) q-axis current limit in Amps.
    #[inline]
    pub fn iq_limit_a(&self) -> f32 {
        self.iq_limit_a
    }

    /// Returns the active-power damping term `Δω_damp` in rad/s.
    #[inline]
    pub fn active_power_damping_rad_s(&self) -> f32 {
        self.omega_damp
    }

    /// Returns the last live bus voltage seen by the controller in Volts.
    #[inline]
    pub fn v_bus(&self) -> f32 {
        self.v_bus
    }

    /// `I_q,limit` droop derating factor in `[0.0, 1.0]` for the live `V_bus`.
    ///
    /// `1.0` at or above `vbus_knee_v`, linearly falling to `0.0` at
    /// `vbus_cutoff_v`, so a sagging 5 V bench rail folds the current command
    /// back before the MCU / SWD link browns out.
    #[inline]
    pub fn vbus_derate(&self) -> f32 {
        if !self.config.vbus_foldback_enabled || self.v_bus <= 0.0 {
            return 1.0;
        }
        let knee = self.config.vbus_knee_v;
        let cutoff = self.config.vbus_cutoff_v;
        if knee <= cutoff {
            return 1.0;
        }
        if self.v_bus >= knee {
            1.0
        } else if self.v_bus <= cutoff {
            0.0
        } else {
            (self.v_bus - cutoff) / (knee - cutoff)
        }
    }

    /// Clears a `Fault` state and returns to `Idle`.
    pub fn clear_fault(&mut self) {
        self.state = SensorlessState::Idle;
        self.elec_vel = 0.0;
        self.current_integral = 0.0;
        self.last_step_us = None;
    }

    /// Sets the closed-loop q-axis voltage command (used while in `BemfClosedLoop`).
    #[inline]
    pub fn set_closed_loop_voltage(&mut self, uq: f32) {
        let limit = libm::fabsf(self.config.voltage_limit);
        self.closed_loop_uq = uq.clamp(-limit, limit);
    }

    /// Advances the sensorless controller by one tick.
    ///
    /// - `now_us`: monotonic timestamp in microseconds.
    /// - `target_elec_velocity_rad_s`: desired electrical angular velocity (signed).
    /// - `measured_iq_amps`: optional measured q-axis current for `SineStartMode::CurrentIf`.
    /// - `phase_voltage`: sampled floating-phase voltage (Volts).
    /// - `common_voltage`: sampled virtual neutral `COMMON` voltage (Volts).
    #[inline]
    pub fn step(
        &mut self,
        now_us: u64,
        target_elec_velocity_rad_s: f32,
        measured_iq_amps: Option<f32>,
        phase_voltage: f32,
        common_voltage: f32,
    ) -> SensorlessOutput {
        self.step_with_sample(
            now_us,
            target_elec_velocity_rad_s,
            measured_iq_amps,
            Some((phase_voltage, common_voltage)),
        )
    }

    /// Advances the sensorless controller by one tick with an optional BEMF ADC sample.
    ///
    /// Passing `None` for `bemf_sample` avoids feeding stale/zero voltages into the
    /// zero-crossing filter between ADC conversions while still servicing timers.
    pub fn step_with_sample(
        &mut self,
        now_us: u64,
        target_elec_velocity_rad_s: f32,
        measured_iq_amps: Option<f32>,
        bemf_sample: Option<(f32, f32)>,
    ) -> SensorlessOutput {
        let mut sample = SensorlessSample {
            v_bus: self.v_bus,
            bemf: bemf_sample,
            ..Default::default()
        };
        if let Some(iq) = measured_iq_amps {
            sample.i_q = iq;
            sample.i_q_valid = true;
        }
        self.step_with_measurement(now_us, target_elec_velocity_rad_s, sample)
    }

    /// Advances the sensorless controller with a full [SensorlessSample] bundle.
    ///
    /// CS_A/B/C -> Park i_q closes the CurrentIf / Trapezoid_120 current loops,
    /// the live V_bus drives the I_q,limit droop foldback, and bemf plus
    /// i_float_a feed the CSA-gated zero-crossing detector.
    pub fn step_with_measurement(
        &mut self,
        now_us: u64,
        target_elec_velocity_rad_s: f32,
        sample: SensorlessSample,
    ) -> SensorlessOutput {
        self.i_q = sample.i_q;
        self.i_d = sample.i_d;
        if sample.v_bus > 0.0 {
            self.v_bus = sample.v_bus;
        }
        self.iq_limit_a = libm::fabsf(self.config.start_current_if) * self.vbus_derate();
        if let Some(bemf) = sample.bemf {
            let _ = self
                .shadow_bemf
                .update_sample_with_current(now_us, Some(bemf), sample.i_float_a);
        }
        let measured = if sample.i_q_valid {
            Some(sample.i_q)
        } else {
            None
        };
        self.step_inner(
            now_us,
            target_elec_velocity_rad_s,
            measured,
            sample.bemf,
            sample.i_float_a,
        )
    }

    /// Shared state-machine tick for step, step_with_sample and
    /// step_with_measurement.
    fn step_inner(
        &mut self,
        now_us: u64,
        target_elec_velocity_rad_s: f32,
        measured_iq_amps: Option<f32>,
        bemf_sample: Option<(f32, f32)>,
        i_float_a: Option<f32>,
    ) -> SensorlessOutput {
        let dt_s = match self.last_step_us {
            Some(prev) => ((now_us.saturating_sub(prev)) as f32 * 1e-6).clamp(0.0, 0.05),
            None => 0.0,
        };
        self.last_step_us = Some(now_us);
        match self.state {
            SensorlessState::Idle => {
                if libm::fabsf(target_elec_velocity_rad_s) > 0.1 {
                    self.state = SensorlessState::Align;
                    self.state_enter_us = now_us;
                    self.elec_angle = 0.0;
                    self.elec_vel = 0.0;
                    self.current_integral = 0.0;
                    return SensorlessOutput {
                        state: self.state,
                        modulation: FOCModulationType::SpaceVectorPWM,
                        phases_enabled: true,
                        electrical_angle: 0.0,
                        uq: 0.0,
                        ud: self.config.align_voltage.clamp(0.0, self.config.voltage_limit),
                        sector: 0,
                        estimated_elec_velocity_rad_s: 0.0,
                    };
                }
                SensorlessOutput {
                    state: self.state,
                    modulation: FOCModulationType::SpaceVectorPWM,
                    phases_enabled: false,
                    electrical_angle: 0.0,
                    uq: 0.0,
                    ud: 0.0,
                    sector: 0,
                    estimated_elec_velocity_rad_s: 0.0,
                }
            }
            SensorlessState::Align => {
                if now_us.saturating_sub(self.state_enter_us) >= self.config.align_time_us as u64 {
                    let dir = if target_elec_velocity_rad_s >= 0.0 { 1.0 } else { -1.0 };
                    self.state = SensorlessState::SineSlowStart;
                    self.state_enter_us = now_us;
                    self.elec_angle = 0.0;
                    self.elec_vel = dir * self.config.min_elec_velocity_rad_s;
                    self.current_integral = 0.0;
                    // Seed the shadow observer into the same sector frame.
                    self.shadow_bemf.reset(
                        0,
                        dir >= 0.0,
                        now_us,
                        self.config.bemf.initial_commutation_interval_us.max(100),
                    );
                    let uq = self.compute_sine_uq(measured_iq_amps, dt_s);
                    return SensorlessOutput {
                        state: self.state,
                        modulation: FOCModulationType::SpaceVectorPWM,
                        phases_enabled: true,
                        electrical_angle: self.elec_angle,
                        uq,
                        ud: 0.0,
                        sector: 0,
                        estimated_elec_velocity_rad_s: self.elec_vel,
                    };
                }
                SensorlessOutput {
                    state: self.state,
                    modulation: FOCModulationType::SpaceVectorPWM,
                    phases_enabled: true,
                    electrical_angle: 0.0,
                    uq: 0.0,
                    ud: self.config.align_voltage.clamp(0.0, self.config.voltage_limit),
                    sector: 0,
                    estimated_elec_velocity_rad_s: 0.0,
                }
            }
            SensorlessState::SineSlowStart => {
                if libm::fabsf(target_elec_velocity_rad_s) <= 0.1
                    && libm::fabsf(self.elec_vel) <= self.config.min_elec_velocity_rad_s
                {
                    self.state = SensorlessState::Idle;
                    return SensorlessOutput {
                        state: self.state,
                        modulation: FOCModulationType::SpaceVectorPWM,
                        phases_enabled: false,
                        electrical_angle: self.elec_angle,
                        uq: 0.0,
                        ud: 0.0,
                        sector: 0,
                        estimated_elec_velocity_rad_s: 0.0,
                    };
                }

                self.advance_sine_kinematics(target_elec_velocity_rad_s, dt_s);
                let uq = self.compute_sine_uq(measured_iq_amps, dt_s);

                if libm::fabsf(self.elec_vel) >= self.config.changeover_elec_velocity_rad_s
                    && libm::fabsf(target_elec_velocity_rad_s) >= self.config.changeover_elec_velocity_rad_s
                {
                    self.state = SensorlessState::Handover;
                    self.state_enter_us = now_us;
                }

                SensorlessOutput {
                    state: self.state,
                    modulation: FOCModulationType::SpaceVectorPWM,
                    phases_enabled: true,
                    electrical_angle: self.elec_angle,
                    uq,
                    ud: 0.0,
                    sector: 0,
                    estimated_elec_velocity_rad_s: self.elec_vel,
                }
            }
            SensorlessState::Handover => {
                let prev_angle = self.elec_angle;
                self.advance_sine_kinematics(target_elec_velocity_rad_s, dt_s);
                let uq = self.compute_sine_uq(measured_iq_amps, dt_s);

                let forward = self.elec_vel >= 0.0;
                let crossed_zero = if forward {
                    self.elec_angle < prev_angle || self.elec_angle < 0.05
                } else {
                    self.elec_angle > prev_angle || self.elec_angle > (_2PI - 0.05)
                };

                if crossed_zero {
                    let interval_us = ((_PI_3 / libm::fabsf(self.elec_vel).max(1.0)) * 1e6) as u32;
                    // Bumpless shadow-observer handover: seed the primary detector
                    // from the shadow sector once it has locked onto a
                    // zero-crossing within one 60 degree sector of the I/f angle.
                    let mut sector = 0u8;
                    if self.shadow_bemf.zc_count() > 0 {
                        let mut diff = self.shadow_bemf.sector_electrical_angle() - self.elec_angle;
                        while diff > _PI {
                            diff -= _2PI;
                        }
                        while diff < -_PI {
                            diff += _2PI;
                        }
                        if libm::fabsf(diff) < _PI_3 {
                            sector = self.shadow_bemf.sector();
                        }
                    }
                    self.bemf.reset(sector, forward, now_us, interval_us);
                    self.closed_loop_uq = uq;
                    self.trap_current_scale = 1.0;
                    self.handover_uq_from = uq;
                    self.handover_blend_start_us = if self.config.handover_blend_us > 0 {
                        Some(now_us)
                    } else {
                        None
                    };
                    self.state = SensorlessState::BemfClosedLoop;
                    self.state_enter_us = now_us;
                    return SensorlessOutput {
                        state: self.state,
                        modulation: FOCModulationType::Trapezoid_120,
                        phases_enabled: true,
                        electrical_angle: self.bemf.sector_electrical_angle(),
                        uq: self.closed_loop_uq,
                        ud: 0.0,
                        sector: self.bemf.sector(),
                        estimated_elec_velocity_rad_s: self.bemf.estimated_electrical_velocity(),
                    };
                }

                SensorlessOutput {
                    state: self.state,
                    modulation: FOCModulationType::SpaceVectorPWM,
                    phases_enabled: true,
                    electrical_angle: self.elec_angle,
                    uq,
                    ud: 0.0,
                    sector: 0,
                    estimated_elec_velocity_rad_s: self.elec_vel,
                }
            }
            SensorlessState::BemfClosedLoop => {
                let est_vel = self.bemf.estimated_electrical_velocity();
                let target_below_reentry = libm::fabsf(target_elec_velocity_rad_s)
                    < self.config.reentry_elec_velocity_rad_s;
                let rotor_slowed_below_reentry = self.bemf.blind_retry_count > 0
                    && libm::fabsf(est_vel) < self.config.reentry_elec_velocity_rad_s;

                if self.config.hysteresis_reentry_enabled
                    && (target_below_reentry || rotor_slowed_below_reentry)
                {
                    self.elec_angle = self.bemf.sector_electrical_angle();
                    self.elec_vel = est_vel;
                    self.state = SensorlessState::SineSlowStart;
                    self.state_enter_us = now_us;
                    let uq = self.compute_sine_uq(measured_iq_amps, dt_s);
                    return SensorlessOutput {
                        state: self.state,
                        modulation: FOCModulationType::SpaceVectorPWM,
                        phases_enabled: true,
                        electrical_angle: self.elec_angle,
                        uq,
                        ud: 0.0,
                        sector: self.bemf.sector(),
                        estimated_elec_velocity_rad_s: self.elec_vel,
                    };
                }

                let event = self
                    .bemf
                    .update_sample_with_current(now_us, bemf_sample, i_float_a);
                if let BemfStepEvent::Fault(fault) = event {
                    if self.config.auto_recover_on_desync
                        && libm::fabsf(target_elec_velocity_rad_s) > 0.1
                    {
                        let dir = if target_elec_velocity_rad_s >= 0.0 { 1.0 } else { -1.0 };
                        self.elec_angle = self.bemf.sector_electrical_angle();
                        self.elec_vel = dir * self.config.min_elec_velocity_rad_s;
                        self.state = SensorlessState::SineSlowStart;
                        self.state_enter_us = now_us;
                        let uq = self.compute_sine_uq(measured_iq_amps, dt_s);
                        return SensorlessOutput {
                            state: self.state,
                            modulation: FOCModulationType::SpaceVectorPWM,
                            phases_enabled: true,
                            electrical_angle: self.elec_angle,
                            uq,
                            ud: 0.0,
                            sector: self.bemf.sector(),
                            estimated_elec_velocity_rad_s: self.elec_vel,
                        };
                    }
                    self.state = SensorlessState::Fault(fault);
                    return SensorlessOutput {
                        state: self.state,
                        modulation: FOCModulationType::Trapezoid_120,
                        phases_enabled: false,
                        electrical_angle: self.bemf.sector_electrical_angle(),
                        uq: 0.0,
                        ud: 0.0,
                        sector: self.bemf.sector(),
                        estimated_elec_velocity_rad_s: 0.0,
                    };
                }

                let uq = self.closed_loop_uq_limited(now_us);
                SensorlessOutput {
                    state: self.state,
                    modulation: FOCModulationType::Trapezoid_120,
                    phases_enabled: true,
                    electrical_angle: self.bemf.sector_electrical_angle(),
                    uq,
                    ud: 0.0,
                    sector: self.bemf.sector(),
                    estimated_elec_velocity_rad_s: self.bemf.estimated_electrical_velocity(),
                }
            }
            SensorlessState::Fault(_) => SensorlessOutput {
                state: self.state,
                modulation: FOCModulationType::Trapezoid_120,
                phases_enabled: false,
                electrical_angle: 0.0,
                uq: 0.0,
                ud: 0.0,
                sector: self.bemf.sector(),
                estimated_elec_velocity_rad_s: 0.0,
            },
        }
    }

    fn advance_sine_kinematics(&mut self, target_elec_vel: f32, dt_s: f32) {
        // Active-power damping: a rising u_q (rising input power) slows the
        // I/f ramp, suppressing the classic start-up power surge:
        // omega_damp = -k_d * HPF(u_q).
        let damp_span = 0.5 * libm::fabsf(self.elec_vel);
        let target_elec_vel = target_elec_vel + self.omega_damp.clamp(-damp_span, damp_span);
        let max_delta = self.config.ramp_accel_elec_rad_s2 * dt_s;
        let diff = target_elec_vel - self.elec_vel;
        if libm::fabsf(diff) <= max_delta {
            self.elec_vel = target_elec_vel;
        } else if diff > 0.0 {
            self.elec_vel += max_delta;
        } else {
            self.elec_vel -= max_delta;
        }
        self.elec_angle = normalize_angle(self.elec_angle + self.elec_vel * dt_s);
    }

    fn compute_sine_uq(&mut self, measured_iq_amps: Option<f32>, dt_s: f32) -> f32 {
        let dir = if self.elec_vel >= 0.0 { 1.0 } else { -1.0 };
        let limit = libm::fabsf(self.config.voltage_limit);
        let uq = match self.config.sine_start_mode {
            SineStartMode::VoltageVf => {
                (dir * libm::fabsf(self.config.start_voltage_vf)).clamp(-limit, limit)
            }
            SineStartMode::CurrentIf => {
                // I_q,limit folds back with the live V_bus droop so a sagging
                // 5 V bench rail can never brown out the MCU / SWD link.
                let target_iq =
                    dir * libm::fabsf(self.config.start_current_if).min(self.iq_limit_a);
                match measured_iq_amps {
                    Some(iq) => {
                        let err = target_iq - iq;
                        self.current_integral = (self.current_integral
                            + self.config.current_ki * err * dt_s)
                            .clamp(-limit, limit);
                        let ff = target_iq * self.config.phase_resistance;
                        (ff + self.config.current_kp * err + self.current_integral)
                            .clamp(-limit, limit)
                    }
                    None => (target_iq * self.config.phase_resistance).clamp(-limit, limit),
                }
            }
        };
        self.update_active_power_damping(uq);
        uq
    }

    /// First-order high-pass filter on u_q feeding the active-power damping
    /// term omega_damp = -k_d * HPF(u_q).
    fn update_active_power_damping(&mut self, uq: f32) {
        let alpha = self.config.active_power_damping_alpha.clamp(0.5, 0.999);
        if self.damping_primed {
            self.uq_hpf = alpha * (self.uq_hpf + uq - self.uq_prev);
        } else {
            self.uq_hpf = 0.0;
            self.damping_primed = true;
        }
        self.uq_prev = uq;
        self.omega_damp = -self.config.active_power_damping_kd * self.uq_hpf;
    }

    /// Closed-loop Trapezoid_120 voltage command with the peak-current limit and
    /// the 50 ms bumpless handover blend applied.
    fn closed_loop_uq_limited(&mut self, now_us: u64) -> f32 {
        let limit = self.config.trap_current_limit_a;
        let mut uq = self.closed_loop_uq;
        if limit > 0.0 {
            let over = libm::fabsf(self.i_q) - limit;
            let target_scale = if over > 0.0 {
                (1.0 - self.config.trap_current_kp * over).clamp(0.0, 1.0)
            } else {
                1.0
            };
            self.trap_current_scale += 0.25 * (target_scale - self.trap_current_scale);
            uq *= self.trap_current_scale;
        }
        if let Some(start) = self.handover_blend_start_us {
            let blend = if self.config.handover_blend_us == 0 {
                1.0
            } else {
                (now_us.saturating_sub(start) as f32 / self.config.handover_blend_us as f32)
                    .clamp(0.0, 1.0)
            };
            if blend >= 1.0 {
                self.handover_blend_start_us = None;
            }
            uq = self.handover_uq_from + blend * (uq - self.handover_uq_from);
        }
        uq
    }
}

/// Applies a [`SensorlessOutput`] command universally to any [`BLDCDriver`]
/// (`SpaceVectorPWM` during `Align` / `SineSlowStart` / `Handover` or
/// `Trapezoid_120` with `PhaseState::PHASE_OFF` on the floating phase).
pub fn drive_sensorless_output<D: BLDCDriver>(driver: &mut D, out: &SensorlessOutput) {
    if !out.phases_enabled {
        driver.set_pwm(0.0, 0.0, 0.0);
        driver.set_phase_state(
            PhaseState::PHASE_OFF,
            PhaseState::PHASE_OFF,
            PhaseState::PHASE_OFF,
        );
        return;
    }

    if out.modulation == FOCModulationType::Trapezoid_120 {
        const TRAP_120: [[i8; 3]; 6] = [
            [0, 1, -1],
            [-1, 1, 0],
            [-1, 0, 1],
            [0, -1, 1],
            [1, -1, 0],
            [1, 0, -1],
        ];
        let sec = (out.sector % 6) as usize;
        let row = TRAP_120[sec];
        let center = driver.params().voltage_limit * 0.5;
        let sa = if row[0] == 0 { PhaseState::PHASE_OFF } else { PhaseState::PHASE_ON };
        let sb = if row[1] == 0 { PhaseState::PHASE_OFF } else { PhaseState::PHASE_ON };
        let sc = if row[2] == 0 { PhaseState::PHASE_OFF } else { PhaseState::PHASE_ON };
        driver.set_phase_state(sa, sb, sc);
        let ua = if row[0] == 0 { center } else { row[0] as f32 * out.uq + center };
        let ub = if row[1] == 0 { center } else { row[1] as f32 * out.uq + center };
        let uc = if row[2] == 0 { center } else { row[2] as f32 * out.uq + center };
        driver.set_pwm(ua, ub, uc);
    } else {
        driver.set_phase_state(
            PhaseState::PHASE_ON,
            PhaseState::PHASE_ON,
            PhaseState::PHASE_ON,
        );
        let (ang, mag) = if out.ud != 0.0 {
            (normalize_angle(out.electrical_angle - _PI * 0.5), out.ud)
        } else if out.uq >= 0.0 {
            (out.electrical_angle, out.uq)
        } else {
            (normalize_angle(out.electrical_angle + _PI), -out.uq)
        };
        let (sa, ca) = sincos(ang);
        let ualpha = -sa * mag;
        let ubeta = ca * mag;
        let center = driver.params().voltage_limit * 0.5;
        driver.set_pwm(
            ualpha + center,
            -0.5 * ualpha + _SQRT3_2 * ubeta + center,
            -0.5 * ualpha - _SQRT3_2 * ubeta + center,
        );
    }
}

/// Applies a stationary `(u_alpha, u_beta)` voltage vector universally to any [`BLDCDriver`].
pub fn drive_alpha_beta_voltage<D: BLDCDriver>(driver: &mut D, u_alpha: f32, u_beta: f32) {
    driver.set_phase_state(
        PhaseState::PHASE_ON,
        PhaseState::PHASE_ON,
        PhaseState::PHASE_ON,
    );
    let center = driver.params().voltage_limit * 0.5;
    driver.set_pwm(
        u_alpha + center,
        -0.5 * u_alpha + _SQRT3_2 * u_beta + center,
        -0.5 * u_alpha - _SQRT3_2 * u_beta + center,
    );
}

/// Selectable universal sensorless operating mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorlessMode {
    /// Option A: Sine slow-start -> `Trapezoid_120` BEMF zero-crossing.
    Bemf6Step,
    /// Option B1: Open-loop `I/f` ramp -> Active-Flux Ortega sinusoidal FOC.
    OrtegaFluxFoc,
    /// Option B2: `V0`-synced `HFI_45` + `FI` bias + polarity lock -> Ortega handover.
    HybridHfiFoc,
}

/// Runner-agnostic sensorless commutation state machine shared across all BLDC topologies.
#[derive(Debug, Clone)]
pub struct UniversalSensorless {
    /// Option A BEMF + sine slow-start controller.
    pub bemf_ctrl: SensorlessController,
    /// Option B1 Active-Flux Ortega observer.
    pub ortega: crate::motor::ActiveFluxOrtegaObserver,
    /// Option B2 Hybrid HFI + Ortega observer.
    pub hfi: crate::motor::HybridHfiObserver,
    /// Open-loop electrical angle during `I/f` startup (radians).
    pub ol_angle: f32,
    /// Open-loop electrical angular velocity during `I/f` startup (rad/s).
    pub ol_vel: f32,
    /// Remaining alignment ticks before ramp starts.
    pub align_ticks: u32,
    /// Hold $d$-axis current during `I/f` startup (Amps).
    pub id_if_amps: f32,
    /// Torque $q$-axis current during `I/f` startup (Amps).
    pub iq_if_amps: f32,
    /// Sign mapping mechanical velocity to the drive's electrical-angle
    /// convention (`+1.0` or `-1.0`). A swapped phase pair or inverted
    /// encoder direction makes positive mechanical rotation correspond to a
    /// negative electrical ramp; set this from an alignment measurement.
    pub direction_sign: f32,
    /// Electrical acceleration ramp rate (rad/s^2).
    pub ramp_accel_elec_rad_s2: f32,
    /// $d$-axis current loop integrator state.
    pub id_integ: f32,
    /// $q$-axis current loop integrator state.
    pub iq_integ: f32,
    /// Soft-ramped $q$-axis current command (Amps); slews toward the target
    /// at [`UniversalSensorless::iq_ramp_rate_a_s`] to avoid PI saturation
    /// transients that can trip inverter over-current protection.
    pub iq_cmd_ramped: f32,
    /// $q$-axis command slew rate (A/s) for the `I/f` soft ramp.
    pub iq_ramp_rate_a_s: f32,
    /// Decaying $d$-axis voltage seed (Volts) applied in locked mode for
    /// bumpless handover from stepped/voltage-mode drive; decays to 0.
    pub ud_seed: f32,
    /// Closed-loop velocity PI integrator state.
    pub vel_integ: f32,
    /// `true` once Ortega observer lock has been acquired.
    pub locked: bool,
    /// Last commanded $d$-axis voltage (Volts).
    pub last_ud: f32,
    /// Last commanded $q$-axis voltage (Volts).
    pub last_uq: f32,
    /// Last measured $d$-axis current (Amps).
    pub last_id: f32,
    /// Last measured $q$-axis current (Amps).
    pub last_iq: f32,
    u_ab_applied: (f32, f32),
}

impl UniversalSensorless {
    /// Creates a new [`UniversalSensorless`] with Option A, B1, and B2 configs.
    pub fn new(
        bemf_cfg: SensorlessConfig,
        ortega_cfg: crate::motor::OrtegaConfig,
        hfi_cfg: crate::motor::HfiConfig,
    ) -> Self {
        Self {
            bemf_ctrl: SensorlessController::new(bemf_cfg),
            ortega: crate::motor::ActiveFluxOrtegaObserver::new(ortega_cfg),
            hfi: crate::motor::HybridHfiObserver::new(hfi_cfg),
            ol_angle: 0.0,
            ol_vel: 0.0,
            align_ticks: 0,
            id_if_amps: 0.8,
            iq_if_amps: 1.2,
            direction_sign: 1.0,
            ramp_accel_elec_rad_s2: 8.0,
            id_integ: 0.0,
            iq_integ: 0.0,
            iq_cmd_ramped: 0.0,
            iq_ramp_rate_a_s: 3.0,
            ud_seed: 0.0,
            vel_integ: 0.0,
            locked: false,
            last_ud: 0.0,
            last_uq: 0.0,
            last_id: 0.0,
            last_iq: 0.0,
            u_ab_applied: (0.0, 0.0),
        }
    }

    /// Sets the mechanical-to-electrical velocity direction sign.
    ///
    /// Call after an alignment measurement (e.g. applying an $\alpha$ then a
    /// $\beta$ voltage vector and reading an absolute encoder) so that a
    /// positive mechanical setpoint produces a positive rotor rotation even
    /// when two motor phases are swapped or the encoder reads backwards.
    pub fn set_direction_sign(&mut self, sign: f32) {
        self.direction_sign = if sign >= 0.0 { 1.0 } else { -1.0 };
    }

    /// Resets all sensorless observers and open-loop ramp state.
    pub fn reset(&mut self) {
        use crate::motor::RotorEstimator as _;
        self.ortega.reset(0.0, 0.0);
        self.hfi.reset(0.0, 0.0);
        self.ol_angle = 0.0;
        self.ol_vel = 0.0;
        self.align_ticks = 6000;
        self.id_integ = 0.0;
        self.iq_integ = 0.0;
        self.iq_cmd_ramped = 0.0;
        self.ud_seed = 0.0;
        self.vel_integ = 0.0;
        self.locked = false;
        self.last_ud = 0.0;
        self.last_uq = 0.0;
        self.last_id = 0.0;
        self.last_iq = 0.0;
        self.u_ab_applied = (0.0, 0.0);
    }

    /// Executes one Option A (`Bemf6Step`) tick on any [`BLDCDriver`].
    pub fn step_bemf<D: BLDCDriver>(
        &mut self,
        driver: &mut D,
        now_us: u64,
        target_elec_vel: f32,
        measured_iq_amps: Option<f32>,
        sample: Option<(f32, f32)>,
    ) -> SensorlessOutput {
        let out = self
            .bemf_ctrl
            .step_with_sample(now_us, target_elec_vel, measured_iq_amps, sample);
        drive_sensorless_output(driver, &out);
        out
    }

    /// Executes one Option B1 (`OrtegaFluxFoc`) tick on any [`BLDCDriver`],
    /// ramping open-loop until `lock_confidence > 0.5` before closing on Ortega.
    pub fn step_ortega<D: BLDCDriver>(
        &mut self,
        driver: &mut D,
        target_elec_vel: f32,
        uq_volts: f32,
        i_ab: (f32, f32),
        v_bus: f32,
        dt_s: f32,
    ) -> crate::motor::EstimatorOutput {
        use crate::motor::RotorEstimator as _;
        let accel = 200.0 * dt_s;
        let dv = (target_elec_vel - self.ol_vel).clamp(-accel, accel);
        self.ol_vel += dv;
        self.ol_angle = normalize_angle(self.ol_angle + self.ol_vel * dt_s);

        let (sa, ca) = sincos(self.ol_angle);
        let u_ab = (-sa * uq_volts, ca * uq_volts);
        let est = self.ortega.update(u_ab, i_ab, v_bus, dt_s);
        let ea = if est.lock_confidence > 0.5 {
            est.electrical_angle
        } else {
            self.ol_angle
        };
        let (se, ce) = sincos(ea);
        drive_alpha_beta_voltage(driver, -se * uq_volts, ce * uq_volts);
        est
    }

    /// Executes one Option B1 (`OrtegaFluxFoc`) tick with `id` holding current +
    /// current-regulated `I/f` startup, transitioning bumplessly into Ortega closed-loop.
    pub fn step_ortega_if<D: BLDCDriver>(
        &mut self,
        driver: &mut D,
        target_elec_vel: f32,
        v_phase_max: f32,
        i_ab: (f32, f32),
        v_bus: f32,
        dt_s: f32,
    ) -> crate::motor::EstimatorOutput {
        self.step_ortega_if_impl(
            driver,
            target_elec_vel,
            v_phase_max,
            i_ab,
            v_bus,
            dt_s,
            None,
        )
    }

    /// Like [`step_ortega_if`](Self::step_ortega_if) but feeds the observer the
    /// **measured** terminal voltages `(ph_v, common_v)` instead of the commanded
    /// `u_ab`, making `R_DS(on)`, dead-time, and rail sag invisible to the flux
    /// model (Continuous Voltage-Feedback Ortega).
    pub fn step_ortega_if_measured<D: BLDCDriver>(
        &mut self,
        driver: &mut D,
        target_elec_vel: f32,
        v_phase_max: f32,
        i_ab: (f32, f32),
        v_bus: f32,
        dt_s: f32,
        measured_v: ([f32; 3], f32),
    ) -> crate::motor::EstimatorOutput {
        self.step_ortega_if_impl(
            driver,
            target_elec_vel,
            v_phase_max,
            i_ab,
            v_bus,
            dt_s,
            Some(measured_v),
        )
    }

    fn step_ortega_if_impl<D: BLDCDriver>(
        &mut self,
        driver: &mut D,
        target_elec_vel: f32,
        v_phase_max: f32,
        i_ab: (f32, f32),
        v_bus: f32,
        dt_s: f32,
        measured_v: Option<([f32; 3], f32)>,
    ) -> crate::motor::EstimatorOutput {
        use crate::motor::RotorEstimator as _;
        if self.align_ticks > 0 {
            self.align_ticks -= 1;
            self.ol_vel = 0.0;
        } else {
            // Map the mechanical setpoint into the drive's electrical-angle
            // convention before ramping so swapped phases / reversed encoders
            // still turn the rotor in the commanded direction.
            let target = target_elec_vel * self.direction_sign;
            let accel = self.ramp_accel_elec_rad_s2 * dt_s;
            let dv = (target - self.ol_vel).clamp(-accel, accel);
            self.ol_vel += dv;
            self.ol_angle = normalize_angle(self.ol_angle + self.ol_vel * dt_s);
        }

        self.bemf_ctrl.v_bus = v_bus;
        let est = match measured_v {
            Some((ph_v, common_v)) => {
                self.ortega
                    .update_with_phase_voltages(ph_v, common_v, i_ab, v_bus, dt_s)
            }
            None => self.ortega.update(self.u_ab_applied, i_ab, v_bus, dt_s),
        };

        if self.align_ticks == 0 {
            if !self.locked
                && libm::fabsf(self.ol_vel) >= self.ortega.config().min_lock_elec_vel_rad_s
                && est.lock_confidence > 0.55
                && self.ortega.bemf_gate_ok()
            {
                self.locked = true;
            } else if self.locked && est.lock_confidence < 0.15 {
                self.locked = false;
                self.iq_integ = self.vel_integ;
            }
        } else {
            self.locked = false;
        }

        let (ea, ud_cmd, uq_cmd) = if self.locked {
            let vel_err = self.ol_vel - est.electrical_velocity;
            self.vel_integ =
                (self.vel_integ + 0.03 * vel_err * dt_s).clamp(-v_phase_max, v_phase_max);
            let uq = (0.003 * vel_err + self.vel_integ).clamp(-v_phase_max, v_phase_max);
            self.ol_angle = est.electrical_angle;
            let (se, ce) = sincos(est.electrical_angle);
            self.last_id = ce * i_ab.0 + se * i_ab.1;
            self.last_iq = -se * i_ab.0 + ce * i_ab.1;
            let ud_cmd = self.ud_seed;
            self.ud_seed *= (1.0 - 1.0 * dt_s).max(0.0);
            (est.electrical_angle, ud_cmd, uq)
        } else {
            let (se_ol, ce_ol) = sincos(self.ol_angle);
            let id_meas = ce_ol * i_ab.0 + se_ol * i_ab.1;
            let iq_meas = -se_ol * i_ab.0 + ce_ol * i_ab.1;
            self.last_id = id_meas;
            self.last_iq = iq_meas;

            let id_target = self.id_if_amps;
            // Fold the I/f torque target back on rail droop (knee/cutoff) so a
            // sagging 5 V rail cannot drive the breakaway current into brownout.
            let iq_mag = self.iq_if_amps * self.bemf_ctrl.vbus_derate();
            let iq_target = if self.align_ticks > 0 {
                0.0
            } else if target_elec_vel * self.direction_sign >= 0.0 {
                iq_mag
            } else {
                -iq_mag
            };
            // Soft-ramp the q command to avoid a saturation transient at
            // breakaway (instant step + PI windup can spike phase current
            // into inverter OCP / supply foldback).
            let iq_step = self.iq_ramp_rate_a_s.max(0.1) * dt_s;
            self.iq_cmd_ramped += (iq_target - self.iq_cmd_ramped).clamp(-iq_step, iq_step);

            let id_err = id_target - id_meas;
            let iq_err = self.iq_cmd_ramped - iq_meas;
            self.id_integ =
                (self.id_integ + 10.0 * id_err * dt_s).clamp(-v_phase_max, v_phase_max);
            self.iq_integ =
                (self.iq_integ + 10.0 * iq_err * dt_s).clamp(-v_phase_max, v_phase_max);
            let ud = (0.05 * id_err + self.id_integ).clamp(-v_phase_max, v_phase_max);
            let uq = (0.05 * iq_err + self.iq_integ).clamp(-v_phase_max, v_phase_max);
            self.vel_integ = uq;
            (self.ol_angle, ud, uq)
        };

        self.last_ud = ud_cmd;
        self.last_uq = uq_cmd;
        let (se, ce) = sincos(ea);
        self.u_ab_applied = (ce * ud_cmd - se * uq_cmd, se * ud_cmd + ce * uq_cmd);
        drive_alpha_beta_voltage(driver, self.u_ab_applied.0, self.u_ab_applied.1);
        est
    }

    /// Executes one Option B2 (`HybridHfiFoc`) tick on any [`BLDCDriver`].
    pub fn step_hfi<D: BLDCDriver>(
        &mut self,
        driver: &mut D,
        uq_volts: f32,
        i_ab: (f32, f32),
        v_bus: f32,
        dt_s: f32,
    ) -> crate::motor::EstimatorOutput {
        use crate::motor::RotorEstimator as _;
        let est = self.hfi.update((0.0, 0.0), i_ab, v_bus, dt_s);
        let (se, ce) = sincos(est.electrical_angle);
        let (ud_inj, uq_inj) = est.u_dq_injection;
        let u_q = uq_volts + uq_inj;
        let u_d = ud_inj;
        let u_alpha = ce * u_d - se * u_q;
        let u_beta = se * u_d + ce * u_q;
        drive_alpha_beta_voltage(driver, u_alpha, u_beta);
        est
    }

    /// Hardware-agnostic Option A tick reading directly from any [`BemfSampler`].
    pub fn step_bemf_sampled<D: BLDCDriver, S: crate::traits::adc::BemfSampler>(
        &mut self,
        driver: &mut D,
        sampler: &mut S,
        now_us: u64,
        target_elec_vel: f32,
        measured_iq_amps: Option<f32>,
    ) -> SensorlessOutput {
        sampler.set_floating_phase(self.bemf_ctrl.bemf().floating_phase());
        let sample = sampler
            .poll_bemf_sample()
            .map(|s| (s.phase_v, s.common_v));
        self.step_bemf(driver, now_us, target_elec_vel, measured_iq_amps, sample)
    }

    /// Hardware-agnostic Option B1 tick reading directly from any [`LowSideFocSampler`].
    pub fn step_ortega_sampled<D: BLDCDriver, S: crate::traits::adc::LowSideFocSampler>(
        &mut self,
        driver: &mut D,
        sampler: &S,
        target_elec_vel: f32,
        uq_volts: f32,
        fallback_vbus: f32,
        dt_s: f32,
    ) -> crate::motor::EstimatorOutput {
        let (i_ab, v_bus) = match sampler.poll_foc_sample() {
            Some(s) => (s.i_ab, s.v_bus),
            None => ((0.0, 0.0), fallback_vbus),
        };
        self.step_ortega(driver, target_elec_vel, uq_volts, i_ab, v_bus, dt_s)
    }

    /// Hardware-agnostic Option B2 tick reading directly from any [`LowSideFocSampler`].
    pub fn step_hfi_sampled<D: BLDCDriver, S: crate::traits::adc::LowSideFocSampler>(
        &mut self,
        driver: &mut D,
        sampler: &S,
        uq_volts: f32,
        fallback_vbus: f32,
        dt_s: f32,
    ) -> crate::motor::EstimatorOutput {
        let (i_ab, v_bus) = match sampler.poll_foc_sample() {
            Some(s) => (s.i_ab, s.v_bus),
            None => ((0.0, 0.0), fallback_vbus),
        };
        self.step_hfi(driver, uq_volts, i_ab, v_bus, dt_s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sector_mapping_and_edge_polarity() {
        assert_eq!(sector_floating_phase(0), FloatingPhase::PhaseA);
        assert_eq!(sector_floating_phase(1), FloatingPhase::PhaseC);
        assert_eq!(sector_floating_phase(2), FloatingPhase::PhaseB);
        assert_eq!(sector_floating_phase(3), FloatingPhase::PhaseA);
        assert_eq!(sector_floating_phase(4), FloatingPhase::PhaseC);
        assert_eq!(sector_floating_phase(5), FloatingPhase::PhaseB);

        assert_eq!(sector_expected_edge(0, true), BemfEdge::Falling);
        assert_eq!(sector_expected_edge(1, true), BemfEdge::Rising);
        assert_eq!(sector_expected_edge(0, false), BemfEdge::Rising);
        assert_eq!(sector_expected_edge(1, false), BemfEdge::Falling);
    }

    #[test]
    fn bemf_detector_requires_pre_crossing_arm() {
        // Regression test (2026-12-09 bench): a diff already past threshold
        // when blanking ends must NOT confirm a ZC — that closes a blanking
        // relaxation oscillator independent of the rotor. The detector may
        // only fire after observing the pre-crossing side in this sector.
        let cfg = BemfConfig {
            blanking_fraction: 0.0,
            min_blanking_us: 0,
            filter_samples: 2,
            interval_ema_alpha: 0.5,
            timing_advance_deg: 0.0,
            bemf_timeout_us: 1_000_000,
            max_blind_retries: 6,
            hysteresis_v: 0.02,
            initial_commutation_interval_us: 2_000,
            csa_demag_arming_enabled: false,
            i_zero_thresh_a: 0.15,
        };
        let mut det = BemfZeroCrossDetector::new(cfg);
        det.reset(0, true, 0, 2_000);
        // Sector 0 forward expects Falling: crossed = diff < -0.02.
        // Stuck post-crossing diff from sector start: never arms, never fires.
        for t in (100..=2_000).step_by(100) {
            assert_eq!(det.update_sample_with_current(t, Some((-0.1, 0.0)), None), BemfStepEvent::None);
        }
        assert_eq!(det.zc_count(), 0);
        assert!(!det.zc_armed());

        // Observe pre-crossing side (diff > +0.02) twice -> armed.
        assert_eq!(det.update_sample_with_current(2_100, Some((0.1, 0.0)), None), BemfStepEvent::None);
        assert_eq!(det.update_sample_with_current(2_200, Some((0.1, 0.0)), None), BemfStepEvent::None);
        assert!(det.zc_armed());

        // Now the falling crossing confirms (2 samples) and schedules.
        assert_eq!(det.update_sample_with_current(2_300, Some((-0.1, 0.0)), None), BemfStepEvent::None);
        assert_eq!(det.update_sample_with_current(2_400, Some((-0.1, 0.0)), None), BemfStepEvent::None);
        assert_eq!(det.zc_count(), 1);
    }

    #[test]
    fn bemf_detector_ignores_blanking_noise_and_advances_at_30_deg() {
        let cfg = BemfConfig {
            blanking_fraction: 0.25,
            min_blanking_us: 100,
            filter_samples: 3,
            interval_ema_alpha: 0.5,
            timing_advance_deg: 0.0,
            bemf_timeout_us: 20_000,
            max_blind_retries: 4,
            hysteresis_v: 0.05,
            initial_commutation_interval_us: 1_000,
            csa_demag_arming_enabled: true,
            i_zero_thresh_a: 0.15,
        };
        let mut det = BemfZeroCrossDetector::new(cfg);
        det.reset(0, true, 0, 1_000);

        // Sector 0 expects Falling (phase < common - 0.05).
        // Inject ringing during blanking window (< 250 us): must be ignored.
        for t in (50..=200).step_by(50) {
            assert_eq!(det.update(t, 1.0, 2.0), BemfStepEvent::None);
        }
        assert_eq!(det.zc_count(), 0);

        // Pre-crossing voltage after blanking window.
        assert_eq!(det.update(350, 2.5, 2.0), BemfStepEvent::None);
        assert_eq!(det.update(450, 2.1, 2.0), BemfStepEvent::None);

        // Crosses below common at t = 500, 520, 540 (3 consecutive samples).
        assert_eq!(det.update(500, 1.8, 2.0), BemfStepEvent::None);
        assert_eq!(det.update(520, 1.7, 2.0), BemfStepEvent::None);
        assert_eq!(det.update(540, 1.6, 2.0), BemfStepEvent::None);
        assert_eq!(det.zc_count(), 1);
        assert_eq!(det.sector(), 0);

        // Scheduled commutation should fire ~500 us after ZC (30° of ~1000 us interval).
        assert_eq!(det.update(700, 1.5, 2.0), BemfStepEvent::None);
        let ev = det.update(1_200, 1.5, 2.0);
        assert_eq!(
            ev,
            BemfStepEvent::Commutated {
                new_sector: 1,
                zc_valid: true
            }
        );
    }

    #[test]
    fn bemf_detector_faults_on_stuck_rotor() {
        let cfg = BemfConfig {
            bemf_timeout_us: 1_000,
            max_blind_retries: 2,
            ..Default::default()
        };
        let mut det = BemfZeroCrossDetector::new(cfg);
        det.reset(0, true, 0, 1_000);

        // No zero-crossing ever occurs; 2 blind retries allowed, 3rd timeout faults.
        assert_eq!(
            det.update(1_000, 3.0, 2.0),
            BemfStepEvent::BlindCommutated {
                new_sector: 1,
                retries: 1
            }
        );
        assert_eq!(
            det.update(2_000, 1.0, 2.0),
            BemfStepEvent::BlindCommutated {
                new_sector: 2,
                retries: 2
            }
        );
        assert_eq!(
            det.update(3_000, 3.0, 2.0),
            BemfStepEvent::Fault(BemfFault::StuckOrDesync)
        );
    }

    #[test]
    fn sensorless_controller_vf_and_if_handover_and_reentry() {
        for mode in [SineStartMode::VoltageVf, SineStartMode::CurrentIf] {
            let cfg = SensorlessConfig {
                sine_start_mode: mode,
                align_time_us: 10_000,
                start_voltage_vf: 1.4,
                start_current_if: 1.2,
                phase_resistance: 0.55,
                voltage_limit: 3.0,
                min_elec_velocity_rad_s: 20.0,
                changeover_elec_velocity_rad_s: 120.0,
                reentry_elec_velocity_rad_s: 80.0,
                ramp_accel_elec_rad_s2: 2_000.0,
                hysteresis_reentry_enabled: true,
                ..Default::default()
            };
            let mut ctrl = SensorlessController::new(cfg);

            // Idle -> Align
            let out0 = ctrl.step(0, 200.0, Some(0.0), 0.0, 0.0);
            assert_eq!(out0.state, SensorlessState::Align);
            assert!(out0.phases_enabled);

            // Align -> SineSlowStart
            let out1 = ctrl.step(10_000, 200.0, Some(0.5), 0.0, 0.0);
            assert_eq!(out1.state, SensorlessState::SineSlowStart);
            assert_eq!(out1.modulation, FOCModulationType::SpaceVectorPWM);
            assert!(out1.uq > 0.0 && out1.uq <= cfg.voltage_limit);

            // Ramp up until Handover and then BemfClosedLoop at electrical_angle == 0
            let mut t = 10_000u64;
            let mut reached_closed_loop = false;
            for _ in 0..500 {
                t += 500;
                let out = ctrl.step(t, 200.0, Some(1.0), 2.5, 2.0);
                if out.state == SensorlessState::BemfClosedLoop {
                    assert_eq!(out.modulation, FOCModulationType::Trapezoid_120);
                    assert_eq!(out.sector, 0);
                    assert_eq!(out.electrical_angle, 0.0);
                    reached_closed_loop = true;
                    break;
                }
            }
            assert!(reached_closed_loop, "failed to hand over in mode {:?}", mode);

            // Decelerate below reentry_elec_velocity_rad_s -> back to SineSlowStart
            t += 500;
            let out_reentry = ctrl.step(t, 50.0, Some(0.5), 2.5, 2.0);
            assert_eq!(out_reentry.state, SensorlessState::SineSlowStart);
            assert_eq!(out_reentry.modulation, FOCModulationType::SpaceVectorPWM);
        }
    }

    fn sample_vbus(v_bus: f32, i_q: f32) -> SensorlessSample {
        SensorlessSample {
            i_q,
            i_q_valid: true,
            v_bus,
            ..Default::default()
        }
    }

    #[test]
    fn vbus_droop_foldback_derates_iq_limit() {
        let cfg = SensorlessConfig {
            align_time_us: 1_000,
            start_current_if: 4.0,
            current_kp: 0.0,
            current_ki: 0.0,
            phase_resistance: 1.0,
            voltage_limit: 5.0,
            vbus_knee_v: 4.7,
            vbus_cutoff_v: 4.35,
            ..Default::default()
        };
        let mut ctrl = SensorlessController::new(cfg);

        let healthy = ctrl.step_with_measurement(0, 200.0, sample_vbus(5.0, 0.0));
        assert_eq!(healthy.state, SensorlessState::Align);
        assert!((ctrl.iq_limit_a() - 4.0).abs() < 1e-5);
        assert!((ctrl.vbus_derate() - 1.0).abs() < 1e-6);

        // Half-way between V_knee and V_cutoff -> half the current limit.
        let sag = ctrl.step_with_measurement(1_000, 200.0, sample_vbus(4.525, 0.0));
        assert_eq!(sag.state, SensorlessState::SineSlowStart);
        assert!((ctrl.vbus_derate() - 0.5).abs() < 0.02, "derate={}", ctrl.vbus_derate());
        assert!((ctrl.iq_limit_a() - 2.0).abs() < 0.08, "limit={}", ctrl.iq_limit_a());

        // Below V_cutoff the q-axis current target is fully folded back.
        let brown = ctrl.step_with_measurement(2_000, 200.0, sample_vbus(4.30, 0.0));
        assert_eq!(ctrl.vbus_derate(), 0.0);
        assert_eq!(ctrl.iq_limit_a(), 0.0);
        assert!(brown.uq.abs() < 1e-3, "uq={}", brown.uq);
    }

    #[test]
    fn active_power_damping_slows_ramp_on_uq_step() {
        let cfg = SensorlessConfig {
            align_time_us: 1_000,
            start_current_if: 2.0,
            current_kp: 1.0,
            current_ki: 0.0,
            phase_resistance: 1.0,
            voltage_limit: 5.0,
            active_power_damping_kd: 0.5,
            active_power_damping_alpha: 0.9,
            ramp_accel_elec_rad_s2: 2_000.0,
            ..Default::default()
        };
        let mut ctrl = SensorlessController::new(cfg);
        ctrl.step_with_measurement(0, 200.0, sample_vbus(5.0, 2.0));
        let matched = ctrl.step_with_measurement(1_000, 200.0, sample_vbus(5.0, 2.0));
        assert!((matched.uq - 2.0).abs() < 0.2, "uq={}", matched.uq);
        assert_eq!(ctrl.active_power_damping_rad_s(), 0.0);

        // The measured current collapses -> u_q steps up -> damping kicks in.
        let stepped = ctrl.step_with_measurement(2_000, 200.0, sample_vbus(5.0, -2.0));
        assert!(stepped.uq > matched.uq + 2.0, "uq={}", stepped.uq);
        ctrl.step_with_measurement(3_000, 200.0, sample_vbus(5.0, -2.0));
        assert!(
            ctrl.active_power_damping_rad_s() < -0.5,
            "damp={}",
            ctrl.active_power_damping_rad_s()
        );
    }

    #[test]
    fn csa_zero_current_arms_demag_blanking_immediately() {
        let cfg = BemfConfig {
            blanking_fraction: 0.5,
            min_blanking_us: 1_000,
            filter_samples: 1,
            bemf_timeout_us: 50_000,
            initial_commutation_interval_us: 10_000,
            i_zero_thresh_a: 0.2,
            ..Default::default()
        };
        let mut det = BemfZeroCrossDetector::new(cfg);
        det.reset(0, true, 0, 10_000);

        // Sector 0 forward expects Falling: pre-side is phase above common.
        // Inside the 5 ms blanking window a fixed timer would stay silent,
        // but pre-crossing arming still observes the pre-side samples.
        let _ = det.update_sample_with_current(1_000, Some((3.0, 2.0)), Some(0.9));
        let _ = det.update_sample_with_current(1_100, Some((3.0, 2.0)), Some(0.9));
        assert_eq!(det.zc_count(), 0);
        assert!(det.zc_armed());

        // Freewheel current collapsed -> blanking bypassed, ZC accepted.
        let _ = det.update_sample_with_current(1_200, Some((1.0, 2.0)), Some(0.05));
        assert_eq!(det.zc_count(), 1);
    }

    #[test]
    fn trapezoid_120_closed_loop_current_limit_folds_back_uq() {
        let cfg = SensorlessConfig {
            align_time_us: 1_000,
            start_current_if: 1.0,
            current_kp: 0.0,
            current_ki: 0.0,
            phase_resistance: 0.55,
            voltage_limit: 3.0,
            min_elec_velocity_rad_s: 20.0,
            changeover_elec_velocity_rad_s: 120.0,
            reentry_elec_velocity_rad_s: 80.0,
            ramp_accel_elec_rad_s2: 2_000.0,
            handover_blend_us: 0,
            trap_current_limit_a: 1.0,
            trap_current_kp: 0.5,
            hysteresis_reentry_enabled: false,
            ..Default::default()
        };
        let mut ctrl = SensorlessController::new(cfg);
        let mut t = 0u64;
        let mut entered = None;
        for _ in 0..2_000 {
            t += 100;
            let out = ctrl.step(t, 200.0, Some(0.5), 2.5, 2.0);
            if out.state == SensorlessState::BemfClosedLoop {
                entered = Some(out.uq);
                break;
            }
        }
        let at_handover = entered.expect("never reached BemfClosedLoop");
        assert!(at_handover > 0.0);

        // 5 A through a 1 A limit must fold the 6-step duty back sharply.
        let mut last = at_handover;
        for _ in 0..40 {
            t += 100;
            last = ctrl
                .step_with_measurement(t, 200.0, sample_vbus(12.0, 5.0))
                .uq;
        }
        assert!(last < 0.2 * at_handover, "uq {} -> {}", at_handover, last);
    }

    #[test]
    fn ortega_if_direction_sign_maps_mechanical_setpoint() {
        use crate::traits::driver::{FocDriverParams, FOCDriver};

        struct DummyDriver(FocDriverParams);
        impl FOCDriver for DummyDriver {
            type Error = ();
            fn init(&mut self) -> Result<(), Self::Error> {
                Ok(())
            }
            fn enable(&mut self) {}
            fn disable(&mut self) {}
            fn driver_type(&self) -> crate::traits::driver::DriverType {
                crate::traits::driver::DriverType::BLDC
            }
            fn params(&self) -> &FocDriverParams {
                &self.0
            }
            fn params_mut(&mut self) -> &mut FocDriverParams {
                &mut self.0
            }
        }
        impl BLDCDriver for DummyDriver {
            fn set_pwm(&mut self, _ua: f32, _ub: f32, _uc: f32) {}
            fn set_phase_state(
                &mut self,
                _sa: PhaseState,
                _sb: PhaseState,
                _sc: PhaseState,
            ) {
            }
        }

        let mut sl = UniversalSensorless::new(
            SensorlessConfig::default(),
            crate::motor::OrtegaConfig::default(),
            crate::motor::HfiConfig::default(),
        );
        sl.align_ticks = 0; // skip the alignment phase
        sl.ramp_accel_elec_rad_s2 = 100.0;
        sl.id_if_amps = 0.0;
        sl.iq_if_amps = 0.0; // isolate the ramp from the current loops
        let mut driver = DummyDriver(FocDriverParams::default());

        // Inverted convention: a positive mechanical setpoint must ramp the
        // electrical angle backwards (which turns the rotor forwards).
        sl.set_direction_sign(-1.0);
        for _ in 0..20 {
            sl.step_ortega_if(&mut driver, 10.0, 2.0, (0.0, 0.0), 5.0, 0.001);
        }
        assert!(
            sl.ol_vel < -0.1,
            "inverted sign must ramp negative, got {}",
            sl.ol_vel
        );

        // Normal convention restores a positive ramp.
        sl.set_direction_sign(1.0);
        sl.ol_vel = 0.0;
        for _ in 0..20 {
            sl.step_ortega_if(&mut driver, 10.0, 2.0, (0.0, 0.0), 5.0, 0.001);
        }
        assert!(sl.ol_vel > 0.1, "normal sign must ramp positive");
    }
}
