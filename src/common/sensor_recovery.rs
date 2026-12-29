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

/// Rate-limited, slot-staggered brownout/fault recovery trigger (~1 Hz on a
/// 1 kHz loop, staggered by `slot_idx * 32` ticks).
///
/// Fires when consecutive bus errors reach [`SENSOR_RECOVER_THRESHOLD`] or
/// when a 3D magnetic sensor reports an exact-zero field norm (typical of a
/// brownout POR into standby where reads succeed with zero conversions).
#[inline]
pub const fn should_recover_sensor_slot(
    consecutive_errors: u8,
    mag_norm: f32,
    loop_count: u32,
    slot_idx: usize,
) -> bool {
    let fault = consecutive_errors >= SENSOR_RECOVER_THRESHOLD || mag_norm == 0.0;
    fault && (loop_count.wrapping_add((slot_idx as u32) * 32) & 0x3FF) == 0
}

/// Action returned by [`evaluate_sensor_recovery`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorRecoveryAction {
    /// No bus/sensor recovery required this tick.
    None,
    /// Recover the bus and re-apply cached sensor configuration.
    RecoverBusAndReconfig,
}

/// Map a slot recovery trigger into an explicit recovery action.
#[inline]
pub const fn evaluate_sensor_recovery(should_recover: bool) -> SensorRecoveryAction {
    if should_recover {
        SensorRecoveryAction::RecoverBusAndReconfig
    } else {
        SensorRecoveryAction::None
    }
}

/// Filter a 3D magnetic field sample before feeding it into 2-DOF angle
/// unwrapping.
///
/// Rejects saturated norms (`>= 160.0`) and degenerate identical-axis reads
/// where `|x - y| < 1e-3 && |y - z| < 1e-3`.
#[inline]
pub fn should_accept_2dof_mag_sample(
    norm: f32,
    _prev_xyz: [f32; 4],
    new_xyz: [f32; 4],
) -> bool {
    let same_xyz = libm::fabsf(new_xyz[0] - new_xyz[1]) < 1e-3
        && libm::fabsf(new_xyz[1] - new_xyz[2]) < 1e-3;
    norm < 160.0 && !same_xyz
}

/// Tracks unwrapped 2-DOF joint angles and finite-difference velocities over
/// wrapping microsecond timestamps.
#[derive(Clone, Copy, Debug, Default)]
pub struct TwoDofVelocityTracker {
    /// Latest unwrapped 2-DOF angles (rad).
    pub angles: [f32; 2],
    /// Latest filtered/finite-difference velocities (rad/s).
    pub velocities: [f32; 2],
    last_ts_us: Option<u32>,
}

impl TwoDofVelocityTracker {
    /// Create a zeroed tracker.
    pub const fn new() -> Self {
        Self {
            angles: [0.0; 2],
            velocities: [0.0; 2],
            last_ts_us: None,
        }
    }

    /// Update stored angles and recompute velocities when `100 µs < dt < 0.5 s`.
    pub fn update(&mut self, unwrapped: [f32; 2], now_us: u32) {
        if let Some(prev_us) = self.last_ts_us {
            let dt = now_us.wrapping_sub(prev_us) as f32 * 1e-6;
            if dt > 1e-4 && dt < 0.5 {
                self.velocities = [
                    (unwrapped[0] - self.angles[0]) / dt,
                    (unwrapped[1] - self.angles[1]) / dt,
                ];
            }
        }
        self.last_ts_us = Some(now_us);
        self.angles = unwrapped;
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

    #[test]
    fn test_should_recover_sensor_slot_staggers_and_gates_on_fault() {
        assert!(!should_recover_sensor_slot(0, 12.0, 0, 0));
        assert!(should_recover_sensor_slot(3, 12.0, 0, 0));
        assert!(should_recover_sensor_slot(0, 0.0, 0, 0));
        assert!(!should_recover_sensor_slot(3, 0.0, 0, 1));
        assert!(should_recover_sensor_slot(3, 0.0, 1024 - 32, 1));
    }

    #[test]
    fn test_two_dof_velocity_tracker_computes_rate_and_handles_wrap() {
        let mut tr = TwoDofVelocityTracker::new();
        tr.update([0.0, 0.0], u32::MAX - 500);
        tr.update([0.01, -0.02], 499); // dt = 1000 µs = 1 ms
        assert!((tr.velocities[0] - 10.0).abs() < 0.05);
        assert!((tr.velocities[1] + 20.0).abs() < 0.05);
    }

    #[test]
    fn test_evaluate_sensor_recovery_and_mag_filter() {
        assert_eq!(evaluate_sensor_recovery(false), SensorRecoveryAction::None);
        assert_eq!(
            evaluate_sensor_recovery(true),
            SensorRecoveryAction::RecoverBusAndReconfig
        );

        let prev = [0.0; 4];
        assert!(should_accept_2dof_mag_sample(45.0, prev, [10.0, 20.0, 30.0, 45.0]));
        assert!(!should_accept_2dof_mag_sample(160.0, prev, [10.0, 20.0, 30.0, 160.0]));
        assert!(!should_accept_2dof_mag_sample(20.0, prev, [5.0, 5.0, 5.0, 20.0]));
        assert!(!should_accept_2dof_mag_sample(0.0, prev, [0.0, 0.0, 0.0, 0.0]));
    }
}
