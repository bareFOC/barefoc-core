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

        if elapsed_us < blanking_us {
            self.consecutive_match_count = 0;
            return BemfStepEvent::None;
        }

        let diff = phase_voltage - common_voltage;
        let hyst = libm::fabsf(self.config.hysteresis_v);
        let crossed = match self.expected_edge() {
            BemfEdge::Falling => diff < -hyst,
            BemfEdge::Rising => diff > hyst,
        };

        if crossed {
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
}

impl SensorlessController {
    /// Creates a new `SensorlessController` in `Idle` state.
    pub fn new(config: SensorlessConfig) -> Self {
        let bemf = BemfZeroCrossDetector::new(config.bemf);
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
                    self.bemf.reset(0, forward, now_us, interval_us);
                    self.closed_loop_uq = uq;
                    self.state = SensorlessState::BemfClosedLoop;
                    self.state_enter_us = now_us;
                    return SensorlessOutput {
                        state: self.state,
                        modulation: FOCModulationType::Trapezoid_120,
                        phases_enabled: true,
                        electrical_angle: 0.0,
                        uq: self.closed_loop_uq,
                        ud: 0.0,
                        sector: 0,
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

                let event = self.bemf.update_sample(now_us, bemf_sample);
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

                SensorlessOutput {
                    state: self.state,
                    modulation: FOCModulationType::Trapezoid_120,
                    phases_enabled: true,
                    electrical_angle: self.bemf.sector_electrical_angle(),
                    uq: self.closed_loop_uq,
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
        match self.config.sine_start_mode {
            SineStartMode::VoltageVf => {
                (dir * libm::fabsf(self.config.start_voltage_vf)).clamp(-limit, limit)
            }
            SineStartMode::CurrentIf => {
                let target_iq = dir * libm::fabsf(self.config.start_current_if);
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
        }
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
}
