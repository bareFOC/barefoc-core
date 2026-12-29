//! # diagnostics — fixed-size `.uninit`-safe sensorless flight/trace recorders
//!
//! Compact `#[repr(C)]` ring buffers designed to survive soft resets in `.uninit`
//! SRAM so post-run diagnostics can be dumped over RTT or read via SWD without
//! allocating heap memory.

/// Magic tag marking a valid [`FlightRec`] buffer (`"ORTG"`).
pub const FLIGHT_REC_MAGIC: u32 = 0x4F52_5447;

/// Magic tag marking a valid [`TraceRec`] buffer (`"TRAC"`).
pub const TRACE_REC_MAGIC: u32 = 0x5452_4143;

/// Default sample capacity for [`FlightRec`] and [`TraceRec`].
pub const DIAG_REC_CAPACITY: usize = 64;

/// One sensorless observer flight-recorder snapshot.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OrtegaSnap {
    pub est_el: i16,
    pub mt_el: i16,
    pub ol_rpm: i16,
    pub est_rpm: i16,
    pub mt_rpm: i16,
    pub iq_ma: i16,
    pub uq_mv: i16,
    pub conf: i16,
    pub act_mag_uwb: i16,
    pub mag_conf: i16,
    pub vel_conf: i16,
    pub resid_mv: i16,
    pub est_err: i16,
    pub vbus_cv: i16,
}

/// Fixed-size sensorless flight recorder laid out for `.uninit` SRAM persistence.
#[repr(C)]
pub struct FlightRec {
    pub magic: u32,
    pub count: u32,
    pub entries: [OrtegaSnap; DIAG_REC_CAPACITY],
}

impl FlightRec {
    /// Return the valid recorded entry slice if `magic` and `count` are consistent.
    #[inline]
    pub fn valid_entries(&self) -> Option<&[OrtegaSnap]> {
        if self.magic == FLIGHT_REC_MAGIC
            && self.count > 0
            && (self.count as usize) <= DIAG_REC_CAPACITY
        {
            Some(&self.entries[..self.count as usize])
        } else {
            None
        }
    }

    /// Initialize the recorder for a fresh capture session.
    #[inline]
    pub fn begin(&mut self) {
        self.magic = FLIGHT_REC_MAGIC;
        self.count = 0;
    }

    /// Append one snapshot if capacity remains, returning `true` when stored.
    #[inline]
    pub fn push(&mut self, snap: OrtegaSnap) -> bool {
        let idx = self.count as usize;
        if idx < DIAG_REC_CAPACITY {
            self.entries[idx] = snap;
            self.count += 1;
            true
        } else {
            false
        }
    }

    /// Clear the recorder magic tag after dumping.
    #[inline]
    pub fn clear(&mut self) {
        self.magic = 0;
        self.count = 0;
    }
}

/// One open-loop BEMF zero-crossing trace snapshot.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TraceSnap {
    pub fsec: i16,
    pub phf_mv: i16,
    pub cm_mv: i16,
    pub df_mv: i16,
    pub df2_mv: i16,
    pub exp_r: i16,
    pub arm: i16,
    pub fired: i16,
    pub mt_el_deg: i16,
}

/// Fixed-size BEMF trace recorder laid out for `.uninit` SRAM persistence.
#[repr(C)]
pub struct TraceRec {
    pub magic: u32,
    pub count: u32,
    pub entries: [TraceSnap; DIAG_REC_CAPACITY],
}

impl TraceRec {
    /// Return the valid recorded entry slice if `magic` and `count` are consistent.
    #[inline]
    pub fn valid_entries(&self) -> Option<&[TraceSnap]> {
        if self.magic == TRACE_REC_MAGIC
            && self.count > 0
            && (self.count as usize) <= DIAG_REC_CAPACITY
        {
            Some(&self.entries[..self.count as usize])
        } else {
            None
        }
    }

    /// Initialize the recorder for a fresh capture session.
    #[inline]
    pub fn begin(&mut self) {
        self.magic = TRACE_REC_MAGIC;
        self.count = 0;
    }

    /// Append one snapshot if capacity remains, returning `true` when stored.
    #[inline]
    pub fn push(&mut self, snap: TraceSnap) -> bool {
        let idx = self.count as usize;
        if idx < DIAG_REC_CAPACITY {
            self.entries[idx] = snap;
            self.count += 1;
            true
        } else {
            false
        }
    }

    /// Clear the recorder magic tag after dumping.
    #[inline]
    pub fn clear(&mut self) {
        self.magic = 0;
        self.count = 0;
    }
}

/// Raw HIL telemetry snapshot published once per control tick into the control table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RawHilTelemetry {
    /// Microsecond timestamp at publish time.
    pub sample_ts_us: u32,
    /// Control-loop duration in microseconds, saturated to `u16::MAX`.
    pub sample_loop_us: u16,
    /// Unfiltered raw sensor angle (rad), or `0.0` when no sensor is bound.
    pub raw_sensor_angle: f32,
    /// Phase A current (A), or `NaN` when no current-sense backend is active.
    pub phase_current_a: f32,
    /// Phase B current (A), or `NaN` when unavailable.
    pub phase_current_b: f32,
    /// Phase C current (A), or `NaN` when unavailable.
    pub phase_current_c: f32,
}

impl RawHilTelemetry {
    /// Pack a tick's raw HIL telemetry snapshot with wrap-safe loop timing and
    /// `NaN` phase-current fallback when no current sense is available.
    #[inline]
    pub fn pack(
        loop_start_us: u32,
        sample_ts_us: u32,
        raw_sensor_angle: f32,
        phase_currents: Option<(f32, f32, f32)>,
    ) -> Self {
        let sample_loop_us = sample_ts_us
            .wrapping_sub(loop_start_us)
            .min(u16::MAX as u32) as u16;
        let (phase_current_a, phase_current_b, phase_current_c) =
            phase_currents.unwrap_or((f32::NAN, f32::NAN, f32::NAN));
        Self {
            sample_ts_us,
            sample_loop_us,
            raw_sensor_angle,
            phase_current_a,
            phase_current_b,
            phase_current_c,
        }
    }
}

/// Communication heartbeat, warning LED, and telemetry log cadence derived
/// once per control loop tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CommLedStatus {
    /// Whether host bus traffic was seen within the heartbeat timeout window.
    pub connected: bool,
    /// Whether a warning condition (missing sensor or control-table error) is active.
    pub has_warning: bool,
    /// Control-loop ticks between status log lines (`100` armed, `500` idle).
    pub log_interval: u32,
}

/// Evaluate communication heartbeat connection state, warning LED state, and
/// status log decimation interval with wrap-safe millisecond arithmetic.
#[inline]
pub const fn evaluate_comm_led_status(
    host_seen: bool,
    last_ms: u32,
    now_ms: u32,
    timeout_ms: u32,
    sensor_detected: bool,
    ct_err: u16,
    any_enabled: bool,
) -> CommLedStatus {
    let connected = host_seen && now_ms.wrapping_sub(last_ms) < timeout_ms;
    let has_warning = !sensor_detected || ct_err != 0;
    let log_interval = if any_enabled { 100 } else { 500 };
    CommLedStatus {
        connected,
        has_warning,
        log_interval,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_flight_rec_validation_and_clear() {
        let mut rec = FlightRec {
            magic: FLIGHT_REC_MAGIC,
            count: 2,
            entries: [OrtegaSnap::default(); DIAG_REC_CAPACITY],
        };
        assert_eq!(rec.valid_entries().map(|e| e.len()), Some(2));
        rec.count = (DIAG_REC_CAPACITY as u32) + 1;
        assert!(rec.valid_entries().is_none());
        rec.count = 1;
        rec.clear();
        assert!(rec.valid_entries().is_none());
    }

    #[test]
    fn test_trace_rec_validation_and_clear() {
        let mut rec = TraceRec {
            magic: TRACE_REC_MAGIC,
            count: 3,
            entries: [TraceSnap::default(); DIAG_REC_CAPACITY],
        };
        assert_eq!(rec.valid_entries().map(|e| e.len()), Some(3));
        rec.clear();
        assert!(rec.valid_entries().is_none());
    }

    #[test]
    fn test_recorders_begin_push_and_bound() {
        let mut flight = FlightRec {
            magic: 0,
            count: 99,
            entries: [OrtegaSnap::default(); DIAG_REC_CAPACITY],
        };
        flight.begin();
        for i in 0..DIAG_REC_CAPACITY {
            assert!(flight.push(OrtegaSnap {
                est_el: i as i16,
                ..OrtegaSnap::default()
            }));
        }
        assert!(!flight.push(OrtegaSnap::default()));
        assert_eq!(flight.count as usize, DIAG_REC_CAPACITY);
        assert_eq!(flight.valid_entries().unwrap()[DIAG_REC_CAPACITY - 1].est_el, 63);

        let mut trace = TraceRec {
            magic: 0,
            count: 99,
            entries: [TraceSnap::default(); DIAG_REC_CAPACITY],
        };
        trace.begin();
        assert!(trace.push(TraceSnap {
            fsec: 7,
            ..TraceSnap::default()
        }));
        assert_eq!(trace.valid_entries().unwrap()[0].fsec, 7);
    }

    #[test]
    fn test_raw_hil_telemetry_pack_wrap_and_nan() {
        let snap = RawHilTelemetry::pack(u32::MAX - 99, 100, 1.25, Some((0.1, -0.2, 0.3)));
        assert_eq!(snap.sample_ts_us, 100);
        assert_eq!(snap.sample_loop_us, 200);
        assert_eq!(snap.raw_sensor_angle, 1.25);
        assert_eq!(
            (snap.phase_current_a, snap.phase_current_b, snap.phase_current_c),
            (0.1, -0.2, 0.3)
        );

        let sat = RawHilTelemetry::pack(0, 100_000, 0.0, None);
        assert_eq!(sat.sample_loop_us, u16::MAX);
        assert!(sat.phase_current_a.is_nan());
        assert!(sat.phase_current_b.is_nan());
        assert!(sat.phase_current_c.is_nan());
    }

    #[test]
    fn test_evaluate_comm_led_status_wrap_and_warnings() {
        let s = evaluate_comm_led_status(true, u32::MAX - 500, 499, 1500, true, 0, true);
        assert_eq!(
            s,
            CommLedStatus {
                connected: true,
                has_warning: false,
                log_interval: 100,
            }
        );

        let expired = evaluate_comm_led_status(true, 100, 1600, 1500, true, 0, false);
        assert!(!expired.connected);
        assert!(!expired.has_warning);
        assert_eq!(expired.log_interval, 500);

        let unseen = evaluate_comm_led_status(false, 100, 200, 1500, false, 0, false);
        assert!(!unseen.connected);
        assert!(unseen.has_warning);

        let err = evaluate_comm_led_status(true, 100, 200, 1500, true, 0x04, true);
        assert!(err.connected);
        assert!(err.has_warning);
        assert_eq!(err.log_interval, 100);
    }
}
