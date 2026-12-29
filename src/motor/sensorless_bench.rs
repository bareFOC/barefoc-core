//! # sensorless_bench — `#![no_std]` interactive sensorless diagnostic routines
//!
//! Extracted verbatim from `bareFOC/src/runners/motor_channel.rs` so the 7
//! bench bring-up/commissioning commands (`J`, `Z`, `H`, `F`, `T`, `p`, `A`,
//! `E`) and the armed Ortega telemetry loop live in `barefoc-core` rather than
//! inside a firmware runner macro.
//!
//! Hardware access (ADC initialization, zero-offset calibration, blocking
//! sample acquisition, regular-trigger diagnostics, injected floating-phase
//! muxing, millisecond delays, and formatted logging) is abstracted behind
//! [`SensorlessBenchIo`].

use crate::common::diagnostics::{FlightRec, OrtegaSnap, TraceRec, TraceSnap};
use crate::common::time::Clock;
use crate::math::{normalize_angle, sincos};
use crate::motor::enums::FOCModulationType;
use crate::motor::observer::{EstimatorOutput, RotorEstimator};
use crate::motor::sensorless::{
    drive_alpha_beta_voltage, drive_sensorless_output, sector_expected_edge, sector_floating_phase,
    BemfConfig, BemfEdge, BemfStepEvent, BemfZeroCrossDetector, FloatingPhase, SensorlessOutput,
    SensorlessState, UniversalSensorless,
};
use crate::motor::sensorless_diag::{
    electrical_error_deg, rad_s_to_rpm, wrap_angle_pi, wrap_deg_180, CoastdownEstimator,
};
use crate::traits::driver::{BLDCDriver, PhaseState};
use crate::traits::sensor::Sensor;

/// Generic low-side ADC sample snapshot passed from HAL to bench routines.
#[derive(Clone, Copy, Debug, Default)]
pub struct BenchAdcSample {
    pub i_ab: (f32, f32),
    pub i_abc: (f32, f32, f32),
    pub ph_v: [f32; 3],
    pub ph_float_v: f32,
    pub common_v: f32,
    pub i_float_a: f32,
    pub v_bus: f32,
}

/// Snapshot of timer/ADC hardware-trigger diagnostic counters for command `J`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RegularTriggerDiag {
    pub eos: u32,
    pub eoc: u32,
    pub periods: u32,
    pub mms: u32,
    pub mms2: u32,
    pub oc5m: u32,
    pub ccr5: u32,
    pub arr: u32,
    pub exten: u32,
    pub extsel: u32,
    pub cc5e: u32,
}

/// Hardware/logging abstraction required by the sensorless bench routines.
pub trait SensorlessBenchIo {
    fn adc_init(&mut self);
    fn adc_calibrate(&mut self, samples: u32);
    fn adc_wait_sample(&mut self, timeout_cycles: u32) -> Option<BenchAdcSample>;
    fn diag_regular_trigger(&mut self, periods: u32) -> RegularTriggerDiag;
    fn set_injected_phx(&mut self, phase_idx: u8);
    fn delay_ms(&mut self, ms: u32);
    fn log(&mut self, args: core::fmt::Arguments<'_>);
}

/// Mutable runtime state carried across ticks of the interactive bench loop.
#[derive(Clone, Copy, Debug)]
pub struct BenchRuntimeState {
    pub armed: bool,
    pub dir_sign: f32,
    pub dir_sign_auto: bool,
    pub enc_zero_el: f32,
    pub target_elec_vel: f32,
    pub supply_voltage: f32,
    pub voltage_limit: f32,
    pub tick: u32,
    pub end_tick: u32,
    pub prev_mot_pos: f32,
    pub mot_vel: f32,
    pub enc_prev_us: u32,
    pub wait_misses: u32,
    pub last_i_ab: (f32, f32),
    pub last_i_abc: (f32, f32, f32),
    pub last_bemf: (f32, f32, f32),
    pub last_ph_v: [f32; 3],
    pub last_vbus: f32,
    pub pole_pairs: f32,
}

impl BenchRuntimeState {
    pub const fn new(pole_pairs: f32, supply_voltage: f32, voltage_limit: f32) -> Self {
        Self {
            armed: false,
            dir_sign: 1.0,
            dir_sign_auto: true,
            enc_zero_el: 0.0,
            target_elec_vel: 0.0,
            supply_voltage,
            voltage_limit,
            tick: 0,
            end_tick: 0,
            prev_mot_pos: 0.0,
            mot_vel: 0.0,
            enc_prev_us: 0,
            wait_misses: 0,
            last_i_ab: (0.0, 0.0),
            last_i_abc: (0.0, 0.0, 0.0),
            last_bemf: (0.0, 0.0, 0.0),
            last_ph_v: [0.0; 3],
            last_vbus: supply_voltage,
            pole_pairs,
        }
    }
}

/// Command `J`: OC5 hardware-trigger check + 300 ms DC alpha-vector anchor.
pub fn run_cmd_j<D: BLDCDriver, C: Clock, IO: SensorlessBenchIo>(
    driver: &mut D,
    clock: &C,
    io: &mut IO,
) {
    driver.disable();
    io.adc_init();
    let t = io.diag_regular_trigger(2000);
    io.log(format_args!(
        "[J] trig eos={} eoc={} periods={} mms={} mms2={} oc5m={} cc5e={} ccr5={} arr={} exten={} extsel={}",
        t.eos, t.eoc, t.periods, t.mms, t.mms2, t.oc5m, t.cc5e, t.ccr5, t.arr, t.exten, t.extsel
    ));
    driver.enable();
    io.adc_calibrate(16);
    drive_alpha_beta_voltage(driver, 1.2, 0.0);
    let mut acc = (0.0f32, 0.0f32, 0.0f32);
    let mut n = 0u32;
    let j_start = clock.now_us();
    while clock.now_us().saturating_sub(j_start) < 300_000 {
        if let Some(s) = io.adc_wait_sample(20_000) {
            acc.0 += s.i_abc.0;
            acc.1 += s.i_abc.1;
            acc.2 += s.i_abc.2;
            n += 1;
        }
    }
    driver.disable();
    if n > 0 {
        io.log(format_args!(
            "[J] dc ia={}mA ib={}mA ic={}mA (fw gain 1.0) -- read PSU amps now-ish",
            (acc.0 / n as f32 * 1000.0) as i32,
            (acc.1 / n as f32 * 1000.0) as i32,
            (acc.2 / n as f32 * 1000.0) as i32
        ));
    }
}

/// Command `Z`: two-point DC resistance / dead-time voltage probe.
pub fn run_cmd_z<D: BLDCDriver, IO: SensorlessBenchIo>(
    driver: &mut D,
    sensorless: &mut UniversalSensorless,
    state: &mut BenchRuntimeState,
    io: &mut IO,
) {
    driver.enable();
    driver.set_pwm(0.0, 0.0, 0.0);
    io.adc_init();
    io.adc_calibrate(16);
    sensorless.reset();
    sensorless.align_ticks = 20_000;
    let vmax = (state.voltage_limit * 0.5).min(2.5);
    let mut id_sum = 0.0f32;
    let mut ud_sum = 0.0f32;
    let mut avg_n = 0u32;
    for zi in 0..20_000u32 {
        if let Some(s) = io.adc_wait_sample(20_000) {
            state.last_i_ab = s.i_ab;
        }
        sensorless.step_ortega_if(
            driver,
            0.0,
            vmax,
            state.last_i_ab,
            state.supply_voltage,
            50e-6,
        );
        if zi >= 18_000 {
            id_sum += sensorless.last_id;
            ud_sum += sensorless.last_ud;
            avg_n += 1;
        }
    }
    driver.disable();
    let id_avg = if avg_n > 0 {
        id_sum / avg_n as f32
    } else {
        sensorless.last_id
    };
    let ud_avg = if avg_n > 0 {
        ud_sum / avg_n as f32
    } else {
        sensorless.last_ud
    };
    io.log(format_args!(
        "[Z] id={}mA ud={}mV",
        (id_avg * 1000.0) as i32,
        (ud_avg * 1000.0) as i32
    ));
}

/// Command `H`: all-Hi-Z coast-down flux-linkage (`lambda_m`) probe.
pub fn run_cmd_h<D: BLDCDriver, C: Clock, IO: SensorlessBenchIo>(
    driver: &mut D,
    sensorless: &mut UniversalSensorless,
    state: &mut BenchRuntimeState,
    clock: &C,
    io: &mut IO,
    tgt_elec_vel: f32,
    coast_s: f32,
) {
    driver.enable();
    driver.set_pwm(0.0, 0.0, 0.0);
    io.adc_init();
    io.adc_calibrate(16);
    sensorless.reset();
    let vmax = (state.voltage_limit * 0.5).min(2.5);
    for _ in 0..30_000u32 {
        if let Some(s) = io.adc_wait_sample(20_000) {
            state.last_i_ab = s.i_ab;
        }
        sensorless.step_ortega_if(
            driver,
            tgt_elec_vel,
            vmax,
            state.last_i_ab,
            state.supply_voltage,
            50e-6,
        );
    }
    driver.set_phase_state(
        PhaseState::PHASE_OFF,
        PhaseState::PHASE_OFF,
        PhaseState::PHASE_OFF,
    );
    let n = (coast_s * 20_000.0) as u32;
    let mut coast = CoastdownEstimator::new();
    for _ in 0..n {
        if let Some(s) = io.adc_wait_sample(20_000) {
            let e = s.ph_v[0] - s.common_v;
            coast.observe(e, clock.now_us() as u64);
        }
    }
    driver.disable();
    io.log(format_args!(
        "[H] peak={}mV half_period={}us lambda={}uWb",
        (coast.peak_v * 1000.0) as i32,
        coast.half_period_us,
        coast.lambda_uwb() as i32
    ));
}

/// Command `T`: open-loop 12-step electrical vector sweep reporting encoder angles.
pub fn run_cmd_t<D: BLDCDriver, S: Sensor<C>, C: Clock, IO: SensorlessBenchIo>(
    driver: &mut D,
    encoder: &mut S,
    state: &BenchRuntimeState,
    clock: &C,
    io: &mut IO,
) {
    driver.enable();
    let v = (state.voltage_limit * 0.5).min(1.6);
    for step in 0..13u32 {
        let ea = (step as f32) * (core::f32::consts::TAU / 12.0);
        let (se, ce) = sincos(ea);
        drive_alpha_beta_voltage(driver, ce * v, se * v);
        io.delay_ms(120);
        encoder.update(clock);
        let ang = encoder.get_angle();
        let mdeg = (ang.to_degrees() * 10.0) as i32;
        let mel = normalize_angle(ang * state.pole_pairs).to_degrees() as i32;
        io.log(format_args!(
            "[STEP] ea={} mt_deg={}.{} mt_el={}",
            ea.to_degrees() as i32,
            mdeg / 10,
            (mdeg % 10).abs(),
            mel
        ));
    }
    driver.disable();
}

/// Shared alpha/beta direction-sign alignment pulse with retry against cogging detents.
pub fn measure_dir_sign_with_retry<D: BLDCDriver, S: Sensor<C>, C: Clock, IO: SensorlessBenchIo>(
    driver: &mut D,
    encoder: &mut S,
    clock: &C,
    io: &mut IO,
    mut va: f32,
    va_max: f32,
    pulse_ms: u32,
    attempts: u32,
    default_sign: f32,
) -> (f32, f32, f32, f32, bool) {
    let mut a0 = 0.0f32;
    let mut a1 = 0.0f32;
    let mut da = 0.0f32;
    let mut aligned = false;
    let mut sd = default_sign;
    for _ in 0..attempts {
        drive_alpha_beta_voltage(driver, va, 0.0);
        io.delay_ms(pulse_ms);
        encoder.update(clock);
        a0 = encoder.get_angle();
        drive_alpha_beta_voltage(driver, 0.0, va);
        io.delay_ms(pulse_ms);
        encoder.update(clock);
        a1 = encoder.get_angle();
        da = wrap_angle_pi(a1 - a0);
        if libm::fabsf(da) > 0.03 {
            sd = if da >= 0.0 { 1.0 } else { -1.0 };
            aligned = true;
            break;
        }
        va = (va * 1.4).min(va_max);
    }
    (sd, a0, a1, da, aligned)
}

/// Command `F`: sensored alignment + shadow Ortega observer + closed-loop handover.
#[allow(clippy::too_many_arguments)]
pub fn run_cmd_f<D: BLDCDriver, S: Sensor<C>, C: Clock, IO: SensorlessBenchIo>(
    driver: &mut D,
    encoder: &mut S,
    sensorless: &mut UniversalSensorless,
    state: &BenchRuntimeState,
    flight: &mut FlightRec,
    clock: &C,
    io: &mut IO,
    target_vel: f32,
    dur_s: f32,
) {
    driver.enable();
    let va0 = (state.voltage_limit * 0.5).min(1.6);
    let (sdir, a0, a1, da, aligned) =
        measure_dir_sign_with_retry(driver, encoder, clock, io, va0, 2.2, 400, 3, 1.0);
    if !aligned {
        io.log(format_args!(
            "[SFOC] align weak da={}deg (continuing)",
            da.to_degrees() as i32
        ));
    }
    let zero_el = normalize_angle(a0 * state.pole_pairs * sdir);
    io.log(format_args!(
        "[SFOC] a0={} a1={} da={} sdir={} zero_el={}",
        a0.to_degrees() as i32,
        a1.to_degrees() as i32,
        da.to_degrees() as i32,
        sdir as i32,
        zero_el.to_degrees() as i32
    ));

    io.adc_init();
    io.adc_calibrate(16);
    sensorless.reset();
    let ea0 = normalize_angle(a1 * state.pole_pairs * sdir - zero_el);
    sensorless.ortega.reset(ea0, 0.0);
    flight.begin();
    let mut shadow_i_ab = (0.0f32, 0.0f32);
    let mut shadow_est = sensorless.ortega.diagnostics();
    let mut f_est_out = EstimatorOutput {
        electrical_angle: ea0,
        electrical_velocity: 0.0,
        lock_confidence: 0.0,
        u_dq_injection: (0.0, 0.0),
        fi_id_bias: 0.0,
    };
    let mut f_uq_last = 0.0f32;
    let mut f_ea_last = ea0;

    let mut integ = 0.0f32;
    let mut prev_a = a1;
    let mut f_vel = 0.0f32;
    let mut prev_us = clock.now_us();
    let mut vel_cmd = 0.0f32;
    let ticks = ((dur_s * 1000.0) as u32).max(100);
    let v_max = (state.voltage_limit * 0.5).min(1.8);
    for t in 0..ticks {
        encoder.update(clock);
        let a = encoder.get_angle();
        let d = wrap_angle_pi(a - prev_a);
        prev_a = a;
        let now_us = clock.now_us();
        let dt_s = ((now_us.wrapping_sub(prev_us)) as f32 * 1.0e-6).max(1.0e-4);
        prev_us = now_us;
        f_vel = f_vel * 0.92 + (d / dt_s) * 0.08;
        vel_cmd += (target_vel - vel_cmd).clamp(-30.0 * dt_s, 30.0 * dt_s);
        let err = vel_cmd - f_vel;
        integ = (integ + 0.15 * err * dt_s).clamp(-v_max, v_max);
        let uq = (0.03 * err + integ).clamp(-v_max, v_max);
        let ea = normalize_angle(a * state.pole_pairs * sdir - zero_el);
        let (se, ce) = sincos(ea);
        drive_alpha_beta_voltage(driver, -se * uq, ce * uq);
        let mut est_out = EstimatorOutput {
            electrical_angle: ea,
            electrical_velocity: 0.0,
            lock_confidence: 0.0,
            u_dq_injection: (0.0, 0.0),
            fi_id_bias: 0.0,
        };
        for _ in 0..20u32 {
            if let Some(s) = io.adc_wait_sample(20_000) {
                shadow_i_ab = s.i_ab;
            }
            est_out =
                sensorless
                    .ortega
                    .update((-se * uq, ce * uq), shadow_i_ab, state.supply_voltage, 50e-6);
        }
        shadow_est = sensorless.ortega.diagnostics();
        f_est_out = est_out;
        f_uq_last = uq;
        f_ea_last = ea;
        if t % 200 == 0 {
            let sh_err = wrap_angle_pi(est_out.electrical_angle - ea);
            let est_rpm = rad_s_to_rpm(est_out.electrical_velocity / (state.pole_pairs * sdir));
            let f_rpm = rad_s_to_rpm(f_vel) as i32;
            io.log(format_args!(
                "[SFOC] deg={} rpm={} uq={}mV",
                a.to_degrees() as i32,
                f_rpm,
                (uq * 1000.0) as i32
            ));
            io.log(format_args!(
                "[SHADOW] ea={} est={} err={} conf={} est_rpm={} act={}uWb res={}mV",
                ea.to_degrees() as i32,
                est_out.electrical_angle.to_degrees() as i32,
                sh_err.to_degrees() as i32,
                (est_out.lock_confidence * 100.0) as i32,
                est_rpm as i32,
                (shadow_est.active_flux_magnitude_wb * 1.0e6) as i32,
                (shadow_est.voltage_residual_v * 1000.0) as i32
            ));
            let iq_sh = -se * shadow_i_ab.0 + ce * shadow_i_ab.1;
            let _ = flight.push(OrtegaSnap {
                est_el: est_out.electrical_angle.to_degrees() as i16,
                mt_el: ea.to_degrees() as i16,
                ol_rpm: f_rpm as i16,
                est_rpm: est_rpm as i16,
                mt_rpm: f_rpm as i16,
                iq_ma: (iq_sh * 1000.0) as i16,
                uq_mv: (uq * 1000.0) as i16,
                conf: (est_out.lock_confidence * 100.0) as i16,
                act_mag_uwb: (shadow_est.active_flux_magnitude_wb * 1.0e6) as i16,
                mag_conf: (shadow_est.mag_confidence * 1000.0) as i16,
                vel_conf: (shadow_est.vel_confidence * 1000.0) as i16,
                resid_mv: (shadow_est.voltage_residual_v * 1000.0) as i16,
                est_err: sh_err.to_degrees() as i16,
                vbus_cv: 0,
            });
        }
    }

    sensorless.ol_angle = f_est_out.electrical_angle;
    sensorless.ol_vel = f_est_out.electrical_velocity;
    sensorless.locked = true;
    sensorless.vel_integ = f_uq_last;
    sensorless.iq_integ = f_uq_last;
    sensorless.ud_seed = 0.0;
    sensorless.align_ticks = 0;
    let herr = wrap_angle_pi(f_est_out.electrical_angle - f_ea_last);
    io.log(format_args!(
        "[FHAND] theta={} omega={} uq={}mV conf={} err={} tgt={}",
        f_est_out.electrical_angle.to_degrees() as i32,
        f_est_out.electrical_velocity as i32,
        (f_uq_last * 1000.0) as i32,
        (f_est_out.lock_confidence * 100.0) as i32,
        herr.to_degrees() as i32,
        target_vel as i32
    ));
    let _ = flight.push(OrtegaSnap {
        est_el: f_est_out.electrical_angle.to_degrees() as i16,
        mt_el: f_ea_last.to_degrees() as i16,
        ol_rpm: rad_s_to_rpm(target_vel) as i16,
        est_rpm: rad_s_to_rpm(f_est_out.electrical_velocity / (state.pole_pairs * sdir)) as i16,
        mt_rpm: rad_s_to_rpm(f_vel) as i16,
        iq_ma: 0,
        uq_mv: (f_uq_last * 1000.0) as i16,
        conf: (f_est_out.lock_confidence * 100.0) as i16,
        act_mag_uwb: (shadow_est.active_flux_magnitude_wb * 1.0e6) as i16,
        mag_conf: (shadow_est.mag_confidence * 1000.0) as i16,
        vel_conf: (shadow_est.vel_confidence * 1000.0) as i16,
        resid_mv: (shadow_est.voltage_residual_v * 1000.0) as i16,
        est_err: herr.to_degrees() as i16,
        vbus_cv: 0,
    });

    let vmax_c = (state.voltage_limit * 0.5).min(2.5);
    let mut c_i_ab = shadow_i_ab;
    let mut c_est = f_est_out;
    let mut c_prev_pos = prev_a;
    let mut c_prev_us = clock.now_us();
    for block in 0..4000u32 {
        for _ in 0..20u32 {
            if let Some(s) = io.adc_wait_sample(20_000) {
                c_i_ab = s.i_ab;
            }
            c_est = sensorless.step_ortega_if(
                driver,
                target_vel * state.pole_pairs,
                vmax_c,
                c_i_ab,
                state.supply_voltage,
                50e-6,
            );
        }
        encoder.update(clock);
        let pos_c = encoder.get_angle();
        let now_c = clock.now_us();
        let dt_c = ((now_c.wrapping_sub(c_prev_us)) as f32 * 1.0e-6).max(1.0e-4);
        let dpos_c = wrap_angle_pi(pos_c - c_prev_pos);
        let mt_rpm_c = rad_s_to_rpm(dpos_c / dt_c);
        c_prev_pos = pos_c;
        c_prev_us = now_c;
        if block % 200 == 0 {
            let ea_c = normalize_angle(pos_c * state.pole_pairs * sdir - zero_el);
            let e_err_c = wrap_angle_pi(c_est.electrical_angle - ea_c);
            let diag_c = sensorless.ortega.diagnostics();
            let ol_rpm_c = rad_s_to_rpm((sensorless.ol_vel / state.pole_pairs) * state.dir_sign) as i32;
            let est_rpm_c =
                rad_s_to_rpm((c_est.electrical_velocity / state.pole_pairs) * state.dir_sign) as i32;
            io.log(format_args!(
                "[CLOSED] ol={} est={} mt={} err={} conf={} act={}uWb res={}mV iq={}mA uq={}mV locked={}",
                ol_rpm_c,
                est_rpm_c,
                mt_rpm_c as i32,
                e_err_c.to_degrees() as i32,
                (c_est.lock_confidence * 100.0) as i32,
                (diag_c.active_flux_magnitude_wb * 1.0e6) as i32,
                (diag_c.voltage_residual_v * 1000.0) as i32,
                (sensorless.last_iq * 1000.0) as i32,
                (sensorless.last_uq * 1000.0) as i32,
                sensorless.locked as i32
            ));
            let _ = flight.push(OrtegaSnap {
                est_el: c_est.electrical_angle.to_degrees() as i16,
                mt_el: ea_c.to_degrees() as i16,
                ol_rpm: ol_rpm_c as i16,
                est_rpm: est_rpm_c as i16,
                mt_rpm: mt_rpm_c as i16,
                iq_ma: (sensorless.last_iq * 1000.0) as i16,
                uq_mv: (sensorless.last_uq * 1000.0) as i16,
                conf: (c_est.lock_confidence * 100.0) as i16,
                act_mag_uwb: (diag_c.active_flux_magnitude_wb * 1.0e6) as i16,
                mag_conf: (diag_c.mag_confidence * 1000.0) as i16,
                vel_conf: (diag_c.vel_confidence * 1000.0) as i16,
                resid_mv: (diag_c.voltage_residual_v * 1000.0) as i16,
                est_err: e_err_c.to_degrees() as i16,
                vbus_cv: 0,
            });
        }
    }
    io.log(format_args!(
        "[FHAND] done locked={} conf={}",
        sensorless.locked as i32,
        (c_est.lock_confidence * 100.0) as i32
    ));
    driver.disable();
    io.log(format_args!("[SFOC] done"));
}

/// Command `p`: stepped breakaway with shadow Ortega observer and handover.
#[allow(clippy::too_many_arguments)]
pub fn run_cmd_p<D: BLDCDriver, S: Sensor<C>, C: Clock, IO: SensorlessBenchIo>(
    driver: &mut D,
    encoder: &mut S,
    sensorless: &mut UniversalSensorless,
    state: &BenchRuntimeState,
    flight: &mut FlightRec,
    clock: &C,
    io: &mut IO,
    dwell0_ms: f32,
    dwell1_ms: f32,
    dur_s: f32,
) {
    let dwell0_ms = dwell0_ms.clamp(2.0, 1000.0);
    let dwell1_ms = dwell1_ms.clamp(2.0, 1000.0);
    let dur_s = dur_s.clamp(0.5, 60.0);
    driver.enable();
    io.adc_init();
    io.adc_calibrate(16);
    sensorless.reset();
    flight.begin();
    let v = (state.voltage_limit * 0.5).min(0.6).max(0.2);
    let mut shadow_i = (0.0f32, 0.0f32);
    encoder.update(clock);
    let mut prev_pos = encoder.get_angle();
    let mut prev_us = clock.now_us();
    let t_start_us = prev_us;
    io.log(format_args!(
        "[PSTEP] dwell={}..{}ms dur={}s v={}mV",
        dwell0_ms as i32,
        dwell1_ms as i32,
        dur_s as i32,
        (v * 1000.0) as i32
    ));
    let mut est_out = EstimatorOutput {
        electrical_angle: 0.0,
        electrical_velocity: 0.0,
        lock_confidence: 0.0,
        u_dq_injection: (0.0, 0.0),
        fi_id_bias: 0.0,
    };
    let mut step: u32 = 0;
    loop {
        let elapsed_s = clock.now_us().saturating_sub(t_start_us) as f32 * 1.0e-6;
        if elapsed_s > dur_s || step > 4096 {
            break;
        }
        let frac = (elapsed_s / dur_s).clamp(0.0, 1.0);
        let dwell_cur = dwell0_ms + (dwell1_ms - dwell0_ms) * frac;
        let substeps = ((dwell_cur * 20.0) as u32).max(20);
        let ea = normalize_angle(-(step as f32) * (core::f32::consts::TAU / 12.0));
        let (se, ce) = sincos(ea);
        drive_alpha_beta_voltage(driver, ce * v, se * v);
        est_out.electrical_angle = ea;
        for _ in 0..substeps {
            let mut bemf_feed = None;
            if let Some(s) = io.adc_wait_sample(20_000) {
                shadow_i = s.i_ab;
                bemf_feed = Some((s.ph_float_v, s.common_v, s.i_float_a));
            }
            est_out = sensorless
                .ortega
                .update((ce * v, se * v), shadow_i, state.supply_voltage, 50e-6);
            if sensorless.ortega.config.bemf_svpwm_enabled {
                if let Some((pf, cv, ia)) = bemf_feed {
                    sensorless.ortega.step_bemf(clock.now_us() as u64, pf, cv, ia);
                }
            }
        }
        if step % 8 == 0 {
            encoder.update(clock);
            let pos = encoder.get_angle();
            let now = clock.now_us();
            let dt_s = (now.wrapping_sub(prev_us) as f32 * 1.0e-6).max(1.0e-4);
            let dpos = wrap_angle_pi(pos - prev_pos);
            let mt_rpm = rad_s_to_rpm(dpos / dt_s);
            prev_pos = pos;
            prev_us = now;
            let mt_el = normalize_angle(pos * state.pole_pairs).to_degrees() as i32;
            let est_mech = normalize_angle(state.dir_sign * est_out.electrical_angle).to_degrees() as i32;
            let e_err = wrap_deg_180(est_mech - mt_el);
            let diag = sensorless.ortega.diagnostics();
            let est_rpm =
                rad_s_to_rpm(est_out.electrical_velocity * state.dir_sign / state.pole_pairs);
            let iq_sh = -se * shadow_i.0 + ce * shadow_i.1;
            let elec_vel_cur = (core::f32::consts::TAU / 12.0) / (dwell_cur * 1.0e-3);
            let ol_rpm_t = rad_s_to_rpm(elec_vel_cur / state.pole_pairs) as i32;
            io.log(format_args!(
                "[PSTEP] step={} mt_el={} est_mech={} err={} mt_rpm={} est_rpm={} conf={} act={}uWb res={}mV iq={}mA bsec={} zc={} berr={} gate={}",
                step,
                mt_el,
                est_mech,
                e_err,
                mt_rpm as i32,
                est_rpm as i32,
                (est_out.lock_confidence * 100.0) as i32,
                (diag.active_flux_magnitude_wb * 1.0e6) as i32,
                (diag.voltage_residual_v * 1000.0) as i32,
                (iq_sh * 1000.0) as i32,
                diag.bemf_sector_angle_rad.to_degrees() as i32,
                diag.bemf_zc_count as i32,
                diag.bemf_angle_error_rad.to_degrees() as i32,
                diag.bemf_gate_ok as i32
            ));
            let _ = flight.push(OrtegaSnap {
                est_el: est_out.electrical_angle.to_degrees() as i16,
                mt_el: mt_el as i16,
                ol_rpm: ol_rpm_t as i16,
                est_rpm: est_rpm as i16,
                mt_rpm: mt_rpm as i16,
                iq_ma: (iq_sh * 1000.0) as i16,
                uq_mv: (v * 1000.0) as i16,
                conf: (est_out.lock_confidence * 100.0) as i16,
                act_mag_uwb: (diag.active_flux_magnitude_wb * 1.0e6) as i16,
                mag_conf: (diag.mag_confidence * 1000.0) as i16,
                vel_conf: (diag.vel_confidence * 1000.0) as i16,
                resid_mv: (diag.voltage_residual_v * 1000.0) as i16,
                est_err: e_err as i16,
                vbus_cv: 0,
            });
        }
        step += 1;
    }

    let elec_vel_end = (core::f32::consts::TAU / 12.0) / (dwell1_ms * 1.0e-3);
    let mech_target = elec_vel_end / state.pole_pairs;
    encoder.update(clock);
    let a_now = encoder.get_angle();
    let theta_seed = normalize_angle(a_now * state.pole_pairs * state.dir_sign - state.enc_zero_el);
    let omega_seed = {
        let now_h = clock.now_us();
        let dt_h = (now_h.wrapping_sub(prev_us) as f32 * 1.0e-6).max(1.0e-3);
        let dpos_h = wrap_angle_pi(a_now - prev_pos);
        state.dir_sign * state.pole_pairs * (dpos_h / dt_h)
    };
    let ea_handover = normalize_angle(theta_seed + state.dir_sign * 1.047_197_6);
    let (se_ea, ce_ea) = sincos(ea_handover);
    let (se_est, ce_est) = sincos(theta_seed);
    let ua = ce_ea * v;
    let ub = se_ea * v;
    let uq_equiv = -se_est * ua + ce_est * ub;
    let ud_equiv = ce_est * ua + se_est * ub;
    sensorless.ortega.reset(theta_seed, omega_seed);
    sensorless.ol_angle = theta_seed;
    sensorless.ol_vel = omega_seed;
    sensorless.locked = true;
    sensorless.vel_integ = uq_equiv;
    sensorless.iq_integ = uq_equiv;
    sensorless.ud_seed = ud_equiv;
    sensorless.align_ticks = 0;
    io.log(format_args!(
        "[HANDOVER] theta={} omega={} uq_eq={}mV ud_eq={}mV ea_last={} enc_el={} conf={} mech_tgt={}mrad/s",
        theta_seed.to_degrees() as i32,
        omega_seed as i32,
        (uq_equiv * 1000.0) as i32,
        (ud_equiv * 1000.0) as i32,
        ea_handover.to_degrees() as i32,
        normalize_angle(a_now * state.pole_pairs).to_degrees() as i32,
        (est_out.lock_confidence * 100.0) as i32,
        (mech_target * 1000.0) as i32
    ));
    let _ = flight.push(OrtegaSnap {
        est_el: ea_handover.to_degrees() as i16,
        mt_el: theta_seed.to_degrees() as i16,
        ol_rpm: omega_seed as i16,
        est_rpm: normalize_angle(a_now * state.pole_pairs).to_degrees() as i16,
        mt_rpm: 0,
        iq_ma: (ud_equiv * 1000.0) as i16,
        uq_mv: (uq_equiv * 1000.0) as i16,
        conf: (est_out.lock_confidence * 100.0) as i16,
        act_mag_uwb: 0,
        mag_conf: 0,
        vel_conf: 0,
        resid_mv: 0,
        est_err: 0,
        vbus_cv: 0,
    });
    let vmax = (state.voltage_limit * 0.5).min(2.5);
    let mut c_i_ab = shadow_i;
    for block in 0..4000u32 {
        for _ in 0..20u32 {
            let mut bemf_feed = None;
            if let Some(s) = io.adc_wait_sample(20_000) {
                c_i_ab = s.i_ab;
                bemf_feed = Some((s.ph_float_v, s.common_v, s.i_float_a));
            }
            est_out = sensorless.step_ortega_if(
                driver,
                mech_target * state.pole_pairs,
                vmax,
                c_i_ab,
                state.supply_voltage,
                50e-6,
            );
            if sensorless.ortega.config.bemf_svpwm_enabled {
                if let Some((pf, cv, ia)) = bemf_feed {
                    sensorless.ortega.step_bemf(clock.now_us() as u64, pf, cv, ia);
                }
            }
        }
        if block % 200 == 0 {
            encoder.update(clock);
            let pos = encoder.get_angle();
            let now = clock.now_us();
            let dt_s = (now.wrapping_sub(prev_us) as f32 * 1.0e-6).max(1.0e-4);
            let dpos = wrap_angle_pi(pos - prev_pos);
            let mt_rpm_c = rad_s_to_rpm(dpos / dt_s);
            prev_pos = pos;
            prev_us = now;
            let mt_el_c = normalize_angle(pos * state.pole_pairs).to_degrees() as i32;
            let e_err_c = electrical_error_deg(
                est_out.electrical_angle,
                pos,
                state.pole_pairs,
                state.dir_sign,
            );
            let diag_c = sensorless.ortega.diagnostics();
            let ol_rpm_c =
                rad_s_to_rpm((sensorless.ol_vel / state.pole_pairs) * state.dir_sign) as i32;
            let est_rpm_c =
                rad_s_to_rpm((est_out.electrical_velocity / state.pole_pairs) * state.dir_sign)
                    as i32;
            io.log(format_args!(
                "[CLOSED] ol={} est={} mt={} err={} conf={} act={}uWb res={}mV iq={}mA uq={}mV locked={} bsec={} zc={} berr={} gate={}",
                ol_rpm_c,
                est_rpm_c,
                mt_rpm_c as i32,
                e_err_c,
                (est_out.lock_confidence * 100.0) as i32,
                (diag_c.active_flux_magnitude_wb * 1.0e6) as i32,
                (diag_c.voltage_residual_v * 1000.0) as i32,
                (sensorless.last_iq * 1000.0) as i32,
                (sensorless.last_uq * 1000.0) as i32,
                sensorless.locked as i32,
                diag_c.bemf_sector_angle_rad.to_degrees() as i32,
                diag_c.bemf_zc_count as i32,
                diag_c.bemf_angle_error_rad.to_degrees() as i32,
                diag_c.bemf_gate_ok as i32
            ));
            let _ = flight.push(OrtegaSnap {
                est_el: est_out.electrical_angle.to_degrees() as i16,
                mt_el: mt_el_c as i16,
                ol_rpm: ol_rpm_c as i16,
                est_rpm: est_rpm_c as i16,
                mt_rpm: mt_rpm_c as i16,
                iq_ma: (sensorless.last_iq * 1000.0) as i16,
                uq_mv: (sensorless.last_uq * 1000.0) as i16,
                conf: (est_out.lock_confidence * 100.0) as i16,
                act_mag_uwb: (diag_c.active_flux_magnitude_wb * 1.0e6) as i16,
                mag_conf: (diag_c.mag_confidence * 1000.0) as i16,
                vel_conf: (diag_c.vel_confidence * 1000.0) as i16,
                resid_mv: (diag_c.voltage_residual_v * 1000.0) as i16,
                est_err: e_err_c as i16,
                vbus_cv: 0,
            });
        }
    }
    io.log(format_args!(
        "[CLOSED] done locked={} conf={}",
        sensorless.locked as i32,
        (est_out.lock_confidence * 100.0) as i32
    ));
    driver.disable();
    io.log(format_args!("[PSTEP] done"));
}

/// Command `A`: AM32-style stepped breakaway → open-loop trap ramp → BEMF ZC loop.
#[allow(clippy::too_many_arguments)]
pub fn run_cmd_a<D: BLDCDriver, S: Sensor<C>, C: Clock, IO: SensorlessBenchIo>(
    driver: &mut D,
    encoder: &mut S,
    state: &BenchRuntimeState,
    trace_rec: &mut TraceRec,
    clock: &C,
    io: &mut IO,
    vel_mech: f32,
    dur_s: f32,
) {
    let dur_s = dur_s.clamp(2.0, 120.0);
    trace_rec.begin();
    driver.enable();
    io.adc_init();
    io.adc_calibrate(16);
    let va0 = (state.voltage_limit * 0.5).min(0.8);
    let (sdir, _, _, da, _) =
        measure_dir_sign_with_retry(driver, encoder, clock, io, va0, 1.6, 250, 3, -1.0);
    io.log(format_args!(
        "[AM32] dir_sign={} da={}deg",
        sdir as i32,
        da.to_degrees() as i32
    ));

    let target_elec = sdir * vel_mech * state.pole_pairs;
    let dir_step = if target_elec >= 0.0 { 1.0f32 } else { -1.0f32 };
    let t_start = clock.now_us();
    let ramp_s = (dur_s * 0.75).clamp(4.0, 20.0);
    let v_step = (state.voltage_limit * 0.5).min(0.6).max(0.2);
    let mut ea_last = 0.0f32;
    let mut step_i = 0u32;
    loop {
        let now_us = clock.now_us();
        let elapsed = now_us.saturating_sub(t_start) as f32 * 1.0e-6;
        if elapsed >= ramp_s {
            break;
        }
        let frac = (elapsed / ramp_s).clamp(0.0, 1.0);
        let dwell_ms = 120.0 + (10.0 - 120.0) * frac;
        let ea = normalize_angle(dir_step * (step_i as f32) * core::f32::consts::FRAC_PI_6);
        ea_last = ea;
        let (se, ce) = sincos(ea);
        drive_alpha_beta_voltage(driver, ce * v_step, se * v_step);
        let substeps = ((dwell_ms * 20.0) as u32).max(20);
        for _ in 0..substeps {
            let _ = io.adc_wait_sample(20_000);
        }
        if step_i % 32 == 0 {
            encoder.update(clock);
            let ph = io.adc_wait_sample(20_000).map(|s| s.ph_v).unwrap_or([0.0; 3]);
            io.log(format_args!(
                "[AM32] step ea={}deg mt={}deg dwell={}ms ph={}mV,{}mV,{}mV",
                ea.to_degrees() as i32,
                encoder.get_angle().to_degrees() as i32,
                dwell_ms as i32,
                (ph[0] * 1000.0) as i32,
                (ph[1] * 1000.0) as i32,
                (ph[2] * 1000.0) as i32
            ));
        }
        step_i += 1;
    }

    let mut det_cfg = BemfConfig::default();
    det_cfg.timing_advance_deg = 25.0;
    det_cfg.hysteresis_v = 0.003;
    det_cfg.bemf_timeout_us = 80_000;
    det_cfg.filter_samples = 10;
    det_cfg.blanking_fraction = 0.5;
    det_cfg.csa_demag_arming_enabled = false;
    let mut det = BemfZeroCrossDetector::new(det_cfg);
    let sector0 = (((ea_last / core::f32::consts::FRAC_PI_3) + 0.5) as i32).rem_euclid(6) as u8;
    let oo_start = clock.now_us();
    det.reset(sector0, dir_step > 0.0, oo_start as u64, 20_000);
    let oo_dur = (dur_s * 0.35).clamp(3.0, 15.0);
    let mut oo_count: i32 = sector0 as i32;
    let mut oo_interval_us: u64 = 20_000;
    let mut oo_next_us: u64 = oo_start as u64 + oo_interval_us;
    let mut frac_oo = 0.0f32;
    encoder.update(clock);
    let mut oo_last_enc_pos = encoder.get_angle();
    let mut oo_last_enc_us: u32 = clock.now_us();
    let mut oo_rotor_sum = 0.0f32;
    let mut oo_prev_zc = 0u32;
    let mut trace_n = 0u32;
    let mut trace_tick = 0u32;
    let mut trace_prev_zc = 0u32;
    let mut skip_bemf = false;
    let mut oo_anchor_pos = oo_last_enc_pos;
    let mut oo_anchor_count: i32 = oo_count;
    loop {
        let now_us = clock.now_us();
        let el = now_us.saturating_sub(oo_start) as f32 * 1.0e-6;
        if el >= oo_dur * 2.0 || frac_oo >= 1.0 {
            break;
        }
        if now_us.saturating_sub(oo_last_enc_us) >= 1_000 {
            encoder.update(clock);
            let pos = encoder.get_angle();
            let dpos = wrap_angle_pi(pos - oo_last_enc_pos);
            oo_rotor_sum += dpos * state.pole_pairs * dir_step * sdir;
            oo_last_enc_pos = pos;
            oo_last_enc_us = now_us;
        }
        let gate_open = oo_rotor_sum > 0.8 * core::f32::consts::FRAC_PI_3;
        let timed_out = now_us as u64 >= oo_next_us + 30_000;
        if now_us as u64 >= oo_next_us && (gate_open || timed_out) {
            oo_count += if dir_step > 0.0 { 1 } else { -1 };
            oo_rotor_sum = 0.0;
            oo_interval_us = (20_000.0 + (2_200.0 - 20_000.0) * frac_oo) as u64;
            oo_next_us = now_us as u64 + oo_interval_us;
            if (oo_count - oo_anchor_count).abs() >= 10 {
                encoder.update(clock);
                let pos = encoder.get_angle();
                let dpos = wrap_angle_pi(pos - oo_anchor_pos);
                let rotor_elec_delta = dpos * state.pole_pairs * dir_step * sdir;
                let field_delta = 10.0 * core::f32::consts::FRAC_PI_3;
                if rotor_elec_delta > 0.6 * field_delta {
                    frac_oo = (frac_oo + 0.05).clamp(0.0, 1.0);
                }
                io.log(format_args!(
                    "[AM32] oo frac={} field={} rotor_delta={} det_sec={} zc={} zc_d={}",
                    frac_oo,
                    (core::f32::consts::FRAC_PI_3 / (oo_interval_us as f32 * 1.0e-6)) as i32,
                    rotor_elec_delta as i32,
                    det.sector(),
                    det.zc_count(),
                    det.zc_count().saturating_sub(oo_prev_zc)
                ));
                oo_prev_zc = det.zc_count();
                oo_anchor_pos = pos;
                oo_anchor_count = oo_count;
            }
        }
        let oo_sector = oo_count.rem_euclid(6);
        let out = SensorlessOutput {
            state: SensorlessState::BemfClosedLoop,
            modulation: FOCModulationType::Trapezoid_120,
            phases_enabled: true,
            electrical_angle: (oo_sector as f32) * core::f32::consts::FRAC_PI_3,
            uq: 1.2 * dir_step,
            ud: 0.0,
            sector: oo_sector as u8,
            estimated_elec_velocity_rad_s: dir_step
                * (core::f32::consts::FRAC_PI_3 / (oo_interval_us as f32 * 1.0e-6)),
        };
        drive_sensorless_output(driver, &out);
        let fi = [0usize, 2, 1, 0, 2, 1][(oo_sector % 6) as usize];
        io.set_injected_phx(fi as u8);
        if let Some(s) = io.adc_wait_sample(20_000) {
            let common_v = s.common_v;
            let now_u = clock.now_us();
            let _ = det.update_sample_with_current(
                now_u as u64,
                Some((s.ph_v[fi], common_v)),
                Some(s.i_float_a),
            );
            trace_tick += 1;
            if frac_oo > 0.9 && trace_n < 64 && trace_tick % 15 == 0 {
                let fired = det.zc_count() > trace_prev_zc;
                trace_prev_zc = det.zc_count();
                let exp_rising = matches!(
                    sector_expected_edge(oo_sector as u8, dir_step > 0.0),
                    BemfEdge::Rising
                );
                let mt_el = normalize_angle(oo_last_enc_pos * state.pole_pairs);
                io.log(format_args!(
                    "[TRACE] n={} fsec={} phf={} cm={} df={} df2={} expR={} arm={} fired={} mt_el={}",
                    trace_n,
                    oo_sector,
                    (s.ph_float_v * 1000.0) as i32,
                    (s.common_v * 1000.0) as i32,
                    ((s.ph_float_v - s.common_v) * 1000.0) as i32,
                    ((s.ph_float_v - common_v) * 1000.0) as i32,
                    exp_rising as i32,
                    det.zc_armed() as i32,
                    fired as i32,
                    mt_el.to_degrees() as i32
                ));
                let _ = trace_rec.push(TraceSnap {
                    fsec: oo_sector as i16,
                    phf_mv: (s.ph_float_v * 1000.0) as i16,
                    cm_mv: (common_v * 1000.0) as i16,
                    df_mv: ((s.ph_float_v - s.common_v) * 1000.0) as i16,
                    df2_mv: ((s.ph_float_v - common_v) * 1000.0) as i16,
                    exp_r: exp_rising as i16,
                    arm: det.zc_armed() as i16,
                    fired: fired as i16,
                    mt_el_deg: mt_el.to_degrees() as i16,
                });
                trace_n += 1;
                if trace_n >= 64 {
                    skip_bemf = true;
                }
            }
        }
        if skip_bemf {
            break;
        }
    }

    det_cfg.bemf_timeout_us = (oo_interval_us as u32 * 7).max(25_000);
    let field_sector = oo_count.rem_euclid(6);
    let shadow_int = det.commutation_interval_us() as i32;
    let det_zc_at_handover = det.zc_count();
    let mut det = BemfZeroCrossDetector::new(det_cfg);
    det.reset(
        field_sector as u8,
        dir_step > 0.0,
        clock.now_us() as u64,
        oo_interval_us as u32,
    );
    let sec_off = (det.sector() as i32 - field_sector).rem_euclid(6);
    io.log(format_args!(
        "[AM32] open-loop done count={} field_sec={} det_sec={} off={} interval={}us shadow_zc={} shadow_int={}us -> BEMF loop tgt={}",
        oo_count,
        field_sector,
        det.sector(),
        sec_off,
        oo_interval_us,
        det_zc_at_handover,
        shadow_int,
        target_elec as i32
    ));
    if skip_bemf {
        io.log(format_args!(
            "[AM32] trace complete; stopping before BEMF loop"
        ));
    } else {
        let mut uq_pi = 1.2 * dir_step;
        let mut tick_a = 0u32;
        let mut enc_prev_us_a: u32 = 0;
        let mut enc_prev_pos_a = 0.0f32;
        let mut mt_vel_a = 0.0f32;
        let mut faulted = false;
        let mut n_ok = 0u32;
        let mut n_blind = 0u32;
        let mut last_common_a;
        let mut last_ph_float_a;
        loop {
            let now_us = clock.now_us();
            if now_us.saturating_sub(t_start) as f32 * 1.0e-6 > dur_s {
                break;
            }
            let phys_sector = (det.sector() as i32 - sec_off).rem_euclid(6) as u8;
            let fi_aim = match sector_floating_phase(phys_sector) {
                FloatingPhase::PhaseA => 0u8,
                FloatingPhase::PhaseB => 1u8,
                _ => 2u8,
            };
            io.set_injected_phx(fi_aim);
            if let Some(s) = io.adc_wait_sample(20_000) {
                last_ph_float_a = s.ph_float_v;
                let fi = fi_aim as usize;
                let common_v = s.common_v;
                last_common_a = common_v;
                match det.update_sample_with_current(
                    now_us as u64,
                    Some((s.ph_v[fi], common_v)),
                    Some(s.i_float_a),
                ) {
                    BemfStepEvent::Commutated { zc_valid: true, .. } => n_ok += 1,
                    BemfStepEvent::BlindCommutated { .. } => n_blind += 1,
                    BemfStepEvent::Fault(_) => {
                        faulted = true;
                        break;
                    }
                    _ => {}
                }
                let est_vel = det.estimated_electrical_velocity();
                let est_clamped = est_vel.clamp(
                    f32::min(0.0, target_elec * 1.3),
                    f32::max(0.0, target_elec * 1.3),
                );
                let verr = target_elec - est_clamped;
                uq_pi = (uq_pi + 0.0005 * verr * 50e-6).clamp(-2.5, 2.5);
                let uq_cmd = (0.0003 * verr + uq_pi).clamp(-2.5, 2.5);
                let out = SensorlessOutput {
                    state: SensorlessState::BemfClosedLoop,
                    modulation: FOCModulationType::Trapezoid_120,
                    phases_enabled: true,
                    electrical_angle: (phys_sector as f32) * core::f32::consts::FRAC_PI_3,
                    uq: uq_cmd,
                    ud: 0.0,
                    sector: phys_sector,
                    estimated_elec_velocity_rad_s: est_vel,
                };
                drive_sensorless_output(driver, &out);
                if now_us.saturating_sub(enc_prev_us_a) >= 1_000 {
                    encoder.update(clock);
                    let pos = encoder.get_angle();
                    if enc_prev_us_a != 0 {
                        let dt_s = now_us.wrapping_sub(enc_prev_us_a) as f32 * 1.0e-6;
                        let dpos = wrap_angle_pi(pos - enc_prev_pos_a);
                        mt_vel_a = mt_vel_a * 0.8 + (dpos / dt_s) * 0.2;
                    }
                    enc_prev_us_a = now_us;
                    enc_prev_pos_a = pos;
                }
                tick_a += 1;
                if tick_a % 2000 == 0 || tick_a == 100 {
                    encoder.update(clock);
                    let pos = encoder.get_angle();
                    if enc_prev_us_a != 0 && now_us > enc_prev_us_a {
                        let dt_s = now_us.wrapping_sub(enc_prev_us_a) as f32 * 1.0e-6;
                        let dpos = wrap_angle_pi(pos - enc_prev_pos_a);
                        mt_vel_a = mt_vel_a * 0.92 + (dpos / dt_s) * 0.08;
                    }
                    enc_prev_us_a = now_us;
                    enc_prev_pos_a = pos;
                    let mt_el = normalize_angle(pos * state.pole_pairs);
                    let e_err = wrap_angle_pi((sdir * out.electrical_angle) - mt_el);
                    io.log(format_args!(
                        "[AM32] sec={} west={} mt_rpm={} err={} uq={}mV zc={} ok={} blind={} ph={}cm={}df={}",
                        out.sector,
                        est_vel as i32,
                        rad_s_to_rpm(mt_vel_a) as i32,
                        e_err.to_degrees() as i32,
                        (out.uq * 1000.0) as i32,
                        det.zc_count(),
                        n_ok,
                        n_blind,
                        (last_ph_float_a * 1000.0) as i32,
                        (last_common_a * 1000.0) as i32,
                        ((last_ph_float_a - last_common_a) * 1000.0) as i32
                    ));
                }
            }
        }
        if faulted {
            io.log(format_args!(
                "[AM32] BEMF desync fault ticks={} zc={} interval={}us sec={}",
                tick_a,
                det.zc_count(),
                det.commutation_interval_us() as i32,
                det.sector()
            ));
        }
    }
    driver.disable();
    io.log(format_args!("[AM32] done"));
}

/// Command `E`: arm/update timed Ortega sensorless run.
#[allow(clippy::too_many_arguments)]
pub fn arm_cmd_e<D: BLDCDriver, S: Sensor<C>, C: Clock, IO: SensorlessBenchIo>(
    driver: &mut D,
    encoder: &mut S,
    sensorless: &mut UniversalSensorless,
    state: &mut BenchRuntimeState,
    flight: &mut FlightRec,
    clock: &C,
    io: &mut IO,
    vel_mech: f32,
    dur_s: f32,
) {
    state.end_tick = if dur_s > 0.0 {
        state.tick.saturating_add((dur_s * 1000.0) as u32)
    } else {
        0
    };
    if !state.armed {
        driver.enable();
        driver.set_pwm(0.0, 0.0, 0.0);
        io.adc_init();
        io.adc_calibrate(16);
        if state.dir_sign_auto {
            let va = (state.voltage_limit * 0.5).min(0.8);
            let (sd, _, _, da, _) =
                measure_dir_sign_with_retry(driver, encoder, clock, io, va, va, 250, 1, 1.0);
            state.dir_sign = sd;
            sensorless.set_direction_sign(state.dir_sign);
            io.log(format_args!(
                "[CMD] dir_sign={} da={}deg",
                state.dir_sign as i32,
                da.to_degrees() as i32
            ));
        }
        sensorless.reset();
        sensorless.align_ticks = 40_000;
        state.wait_misses = 0;
        state.enc_prev_us = 0;
        flight.begin();
        state.armed = true;
    }
    state.target_elec_vel = vel_mech * state.pole_pairs;
    encoder.update(clock);
    io.log(format_args!(
        "[CMD] E target={}mrad/s dur={}ms mt_deg={}",
        (vel_mech * 1000.0) as i32,
        (dur_s * 1000.0) as i32,
        encoder.get_angle().to_degrees() as i32
    ));
}

/// One 1 kHz supervisor step of the armed Ortega sensorless loop (20 × 20 kHz substeps).
pub fn step_armed_ortega<D: BLDCDriver, S: Sensor<C>, C: Clock, IO: SensorlessBenchIo>(
    driver: &mut D,
    encoder: &mut S,
    sensorless: &mut UniversalSensorless,
    state: &mut BenchRuntimeState,
    flight: &mut FlightRec,
    clock: &C,
    io: &mut IO,
) {
    if state.end_tick != 0 && state.tick >= state.end_tick {
        state.armed = false;
        driver.disable();
        encoder.update(clock);
        io.log(format_args!(
            "[ORTEGA] timed run done | mt_deg={}",
            encoder.get_angle().to_degrees() as i32
        ));
        return;
    }

    let v_phase_max = (state.voltage_limit * 0.5).min(2.50);
    let mut last_est = EstimatorOutput {
        electrical_angle: 0.0,
        electrical_velocity: 0.0,
        lock_confidence: 0.0,
        u_dq_injection: (0.0, 0.0),
        fi_id_bias: 0.0,
    };
    if state.tick % 10 == 0 {
        encoder.update(clock);
        let now_us = clock.now_us();
        let pos = encoder.get_angle();
        if state.enc_prev_us != 0 && now_us > state.enc_prev_us {
            let dt_s = (now_us - state.enc_prev_us) as f32 * 1.0e-6;
            let dpos = wrap_angle_pi(pos - state.prev_mot_pos);
            state.mot_vel = state.mot_vel * 0.92 + (dpos / dt_s) * 0.08;
        }
        state.enc_prev_us = now_us;
        state.prev_mot_pos = pos;
    }
    for _ in 0..20u32 {
        if let Some(s) = io.adc_wait_sample(20_000) {
            state.last_i_ab = s.i_ab;
            state.last_i_abc = s.i_abc;
            state.last_bemf = (s.ph_float_v, s.common_v, s.i_float_a);
            state.last_ph_v = s.ph_v;
            state.last_vbus = s.v_bus;
        } else {
            state.wait_misses += 1;
        }
        let _ = state.last_ph_v;
        last_est = sensorless.step_ortega_if(
            driver,
            state.target_elec_vel,
            v_phase_max,
            state.last_i_ab,
            state.supply_voltage,
            50e-6,
        );
        if sensorless.ortega.config().bemf_svpwm_enabled {
            sensorless.ortega.step_bemf(
                clock.now_us() as u64,
                state.last_bemf.0,
                state.last_bemf.1,
                state.last_bemf.2,
            );
        }
    }

    if state.tick % 200 == 0 {
        let mot_pos = state.prev_mot_pos;
        let mt_el_deg = normalize_angle(mot_pos * state.pole_pairs).to_degrees() as i32;
        let est_el_deg = normalize_angle(last_est.electrical_angle).to_degrees() as i32;
        let ol_rpm_i =
            rad_s_to_rpm((sensorless.ol_vel / state.pole_pairs) * state.dir_sign) as i32;
        let est_rpm_i =
            rad_s_to_rpm((last_est.electrical_velocity / state.pole_pairs) * state.dir_sign) as i32;
        let mt_rpm_i = rad_s_to_rpm(state.mot_vel) as i32;
        let iq_ma_i = (sensorless.last_iq * 1000.0) as i32;
        let uq_mv_i = (sensorless.last_uq * 1000.0) as i32;
        let conf_i = (last_est.lock_confidence * 100.0) as i32;
        let diag = sensorless.ortega.diagnostics();
        let act_mag_uwb_i = (diag.active_flux_magnitude_wb * 1.0e6) as i32;
        let mag_conf_i = (diag.mag_confidence * 1000.0) as i32;
        let vel_conf_i = (diag.vel_confidence * 1000.0) as i32;
        let resid_mv_i = (diag.voltage_residual_v * 1000.0) as i32;
        let est_err_deg = electrical_error_deg(
            last_est.electrical_angle,
            mot_pos,
            state.pole_pairs,
            state.dir_sign,
        );
        let _ = flight.push(OrtegaSnap {
            est_el: est_el_deg as i16,
            mt_el: mt_el_deg as i16,
            ol_rpm: ol_rpm_i as i16,
            est_rpm: est_rpm_i as i16,
            mt_rpm: mt_rpm_i as i16,
            iq_ma: iq_ma_i as i16,
            uq_mv: uq_mv_i as i16,
            conf: conf_i as i16,
            act_mag_uwb: act_mag_uwb_i as i16,
            mag_conf: mag_conf_i as i16,
            vel_conf: vel_conf_i as i16,
            resid_mv: resid_mv_i as i16,
            est_err: est_err_deg as i16,
            vbus_cv: (state.last_vbus * 100.0) as i16,
        });
        io.log(format_args!(
            "[ORTEGA] est_el={} mt_el={} | ol_rpm={} est_rpm={} mt_rpm={} | i=({},{},{})mA id={} iq={} uq={}mV conf={} | act={}uWb mag={} vel={} res={}mV | bemf_sec={} zc={} err={} gate={} | est_err={} miss={} vbus={}mV",
            est_el_deg,
            mt_el_deg,
            ol_rpm_i,
            est_rpm_i,
            mt_rpm_i,
            (state.last_i_abc.0 * 1000.0) as i32,
            (state.last_i_abc.1 * 1000.0) as i32,
            (state.last_i_abc.2 * 1000.0) as i32,
            (sensorless.last_id * 1000.0) as i32,
            iq_ma_i,
            uq_mv_i,
            conf_i,
            act_mag_uwb_i,
            mag_conf_i,
            vel_conf_i,
            resid_mv_i,
            diag.bemf_sector_angle_rad.to_degrees() as i32,
            diag.bemf_zc_count as i32,
            diag.bemf_angle_error_rad.to_degrees() as i32,
            diag.bemf_gate_ok as i32,
            est_err_deg,
            state.wait_misses as i32,
            (state.last_vbus * 1000.0) as i32
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::time::mock::MockClock;
    use crate::traits::driver::{FOCDriver, FocDriverParams};
    use crate::traits::sensor::SensorBase;

    struct MockDriver {
        enabled: bool,
        params: FocDriverParams,
    }
    impl FOCDriver for MockDriver {
        type Error = ();
        fn driver_type(&self) -> crate::traits::driver::DriverType {
            crate::traits::driver::DriverType::BLDC
        }
        fn init(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
        fn enable(&mut self) {
            self.enabled = true;
        }
        fn disable(&mut self) {
            self.enabled = false;
        }
        fn params(&self) -> &FocDriverParams {
            &self.params
        }
        fn params_mut(&mut self) -> &mut FocDriverParams {
            &mut self.params
        }
    }
    impl BLDCDriver for MockDriver {
        fn set_pwm(&mut self, _a: f32, _b: f32, _c: f32) {}
        fn set_phase_state(&mut self, _a: PhaseState, _b: PhaseState, _c: PhaseState) {}
    }

    struct MockSensor {
        base: SensorBase,
        angle: f32,
    }
    impl Sensor<MockClock> for MockSensor {
        fn base(&self) -> &SensorBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut SensorBase {
            &mut self.base
        }
        fn get_sensor_angle(&self) -> f32 {
            self.angle
        }
    }

    struct MockIo {
        logs: usize,
        samples: usize,
    }
    impl SensorlessBenchIo for MockIo {
        fn adc_init(&mut self) {}
        fn adc_calibrate(&mut self, _samples: u32) {}
        fn adc_wait_sample(&mut self, _timeout_cycles: u32) -> Option<BenchAdcSample> {
            self.samples += 1;
            Some(BenchAdcSample::default())
        }
        fn diag_regular_trigger(&mut self, periods: u32) -> RegularTriggerDiag {
            RegularTriggerDiag {
                eos: periods,
                eoc: periods,
                periods,
                ..Default::default()
            }
        }
        fn set_injected_phx(&mut self, _phase_idx: u8) {}
        fn delay_ms(&mut self, _ms: u32) {}
        fn log(&mut self, _args: core::fmt::Arguments<'_>) {
            self.logs += 1;
        }
    }

    #[test]
    fn arm_and_expire_cmd_e_disarms_cleanly() {
        let mut drv = MockDriver {
            enabled: false,
            params: FocDriverParams::default(),
        };
        let mut enc = MockSensor {
            base: SensorBase::default(),
            angle: 0.25,
        };
        let mut sl = UniversalSensorless::new(
            crate::motor::SensorlessConfig::default(),
            crate::motor::OrtegaConfig::default(),
            crate::motor::HfiConfig::default(),
        );
        let mut st = BenchRuntimeState::new(7.0, 5.0, 1.5);
        st.dir_sign_auto = false;
        let mut flight = FlightRec {
            magic: 0,
            count: 0,
            entries: [OrtegaSnap::default(); 64],
        };
        let clock = MockClock::new();
        let mut io = MockIo {
            logs: 0,
            samples: 0,
        };

        arm_cmd_e(&mut drv, &mut enc, &mut sl, &mut st, &mut flight, &clock, &mut io, 10.0, 0.05);
        assert!(st.armed);
        assert!(drv.enabled);
        assert_eq!(st.end_tick, 50);

        st.tick = 50;
        step_armed_ortega(&mut drv, &mut enc, &mut sl, &mut st, &mut flight, &clock, &mut io);
        assert!(!st.armed);
        assert!(!drv.enabled);
        assert!(io.logs >= 2);
    }
}
