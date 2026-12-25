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
}
