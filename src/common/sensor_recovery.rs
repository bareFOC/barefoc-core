//! # sensor_recovery — shared async/sync sensor timeout & recovery policy
//!
//! Hardware-agnostic consecutive-error debounce tracker used by firmware
//! runners to decide when to invoke bus-level recovery.

/// Default bound for one async sensor sample (500 µs leaves margin for a
/// 6-byte I2C burst at 400 kHz while still bounding a wedged bus).
pub const SENSOR_READ_TIMEOUT_US: u64 = 500;

/// Consecutive failures required before active bus recovery is triggered.
pub const SENSOR_RECOVER_THRESHOLD: u8 = 3;

/// Tracks consecutive sensor read failures and signals when bus recovery is due.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SensorErrorTracker {
    consecutive_errors: u8,
    threshold: u8,
}

impl SensorErrorTracker {
    /// Create a tracker with a custom recovery threshold.
    #[inline]
    pub const fn new(threshold: u8) -> Self {
        Self {
            consecutive_errors: 0,
            threshold: if threshold == 0 { 1 } else { threshold },
        }
    }

    /// Create a tracker using [`SENSOR_RECOVER_THRESHOLD`].
    #[inline]
    pub const fn default_threshold() -> Self {
        Self::new(SENSOR_RECOVER_THRESHOLD)
    }

    /// Record a successful sample, clearing the error counter.
    #[inline]
    pub fn record_ok(&mut self) {
        self.consecutive_errors = 0;
    }

    /// Record a failed/timed-out sample, returning `true` when the recovery
    /// threshold has been reached.
    #[inline]
    pub fn record_err(&mut self) -> bool {
        self.consecutive_errors = self.consecutive_errors.saturating_add(1);
        self.consecutive_errors >= self.threshold
    }

    /// Current consecutive error count.
    #[inline]
    pub const fn consecutive_errors(&self) -> u8 {
        self.consecutive_errors
    }

    /// Reset the counter after successful bus recovery.
    #[inline]
    pub fn reset(&mut self) {
        self.consecutive_errors = 0;
    }
}

impl Default for SensorErrorTracker {
    fn default() -> Self {
        Self::default_threshold()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_tracker_triggers_at_threshold_and_resets() {
        let mut t = SensorErrorTracker::default_threshold();
        assert!(!t.record_err());
        assert!(!t.record_err());
        assert!(t.record_err());
        assert_eq!(t.consecutive_errors(), SENSOR_RECOVER_THRESHOLD);
        t.reset();
        assert_eq!(t.consecutive_errors(), 0);
        assert!(!t.record_err());
        t.record_ok();
        assert_eq!(t.consecutive_errors(), 0);
    }
}
