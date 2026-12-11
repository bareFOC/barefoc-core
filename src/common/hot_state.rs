//! Lock-free hot-path state with a per-motor sequence lock.
//!
//! BareFOC extension (no upstream SimpleFOC equivalent). The FOC hot path
//! needs to exchange setpoints and telemetry with interrupt-context readers
//! (register bridge, comms) **without** entering a global critical section
//! that masks PWM/ADC/I3C interrupts.
//!
//! Single-word fields are plain [`AtomicU32`] (f32 stored as bits) and
//! [`AtomicBool`]. Multi-field snapshots use a seqlock: the writer bumps an
//! odd/even generation counter around the stores, and the reader retries if
//! the generation changed (or is odd) while it was copying. A seqlock is
//! chosen over per-field atomics because the fields belong to one physical
//! sample: a reader must never observe a new position with an old velocity.
//! It is also wait-free for writers (no reader can block the control loop).
//!
//! Slow configuration stays in the caller's mutex (`ThreadModeRawMutex` for
//! same-executor state, or a priority-masked mutex where an interrupt shares
//! it); only the hot sample is stored here.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

/// One coherent per-motor hot sample.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HotSnapshot {
    /// Commanded shaft/joint position (rad).
    pub goal_position: f32,
    /// Measured position (rad).
    pub present_position: f32,
    /// Measured velocity (rad/s).
    pub present_velocity: f32,
    /// Measured current (A).
    pub present_current: f32,
    /// Torque/PWM output enabled.
    pub torque_enable: bool,
}

/// Lock-free per-motor hot state with seqlock-protected snapshots.
pub struct HotState<const N: usize> {
    seq: [AtomicU32; N],
    goal_position: [AtomicU32; N],
    present_position: [AtomicU32; N],
    present_velocity: [AtomicU32; N],
    present_current: [AtomicU32; N],
    torque_enable: [AtomicBool; N],
}

impl<const N: usize> HotState<N> {
    /// Create a zeroed hot state.
    pub const fn new() -> Self {
        Self {
            seq: [const { AtomicU32::new(0) }; N],
            goal_position: [const { AtomicU32::new(0) }; N],
            present_position: [const { AtomicU32::new(0) }; N],
            present_velocity: [const { AtomicU32::new(0) }; N],
            present_current: [const { AtomicU32::new(0) }; N],
            torque_enable: [const { AtomicBool::new(false) }; N],
        }
    }

    /// Publish a coherent sample for motor `i` (wait-free writer).
    pub fn publish(&self, i: usize, sample: HotSnapshot) {
        self.seq[i].fetch_add(1, Ordering::Release); // odd: write in progress
        self.goal_position[i].store(sample.goal_position.to_bits(), Ordering::Relaxed);
        self.present_position[i].store(sample.present_position.to_bits(), Ordering::Relaxed);
        self.present_velocity[i].store(sample.present_velocity.to_bits(), Ordering::Relaxed);
        self.present_current[i].store(sample.present_current.to_bits(), Ordering::Relaxed);
        self.torque_enable[i].store(sample.torque_enable, Ordering::Relaxed);
        self.seq[i].fetch_add(1, Ordering::Release); // even: write complete
    }

    /// Try to read a coherent sample; `None` if a write is in progress or
    /// was observed mid-copy (caller should retry).
    fn try_snapshot(&self, i: usize) -> Option<HotSnapshot> {
        let seq1 = self.seq[i].load(Ordering::Acquire);
        if seq1 & 1 != 0 {
            return None;
        }
        let sample = HotSnapshot {
            goal_position: f32::from_bits(self.goal_position[i].load(Ordering::Relaxed)),
            present_position: f32::from_bits(self.present_position[i].load(Ordering::Relaxed)),
            present_velocity: f32::from_bits(self.present_velocity[i].load(Ordering::Relaxed)),
            present_current: f32::from_bits(self.present_current[i].load(Ordering::Relaxed)),
            torque_enable: self.torque_enable[i].load(Ordering::Relaxed),
        };
        core::sync::atomic::fence(Ordering::Acquire);
        if self.seq[i].load(Ordering::Relaxed) == seq1 {
            Some(sample)
        } else {
            None
        }
    }

    /// Read a coherent sample, retrying across concurrent writers.
    pub fn snapshot(&self, i: usize) -> HotSnapshot {
        loop {
            if let Some(sample) = self.try_snapshot(i) {
                return sample;
            }
            core::hint::spin_loop();
        }
    }

    /// Store the commanded position for motor `i`.
    pub fn set_goal_position(&self, i: usize, rad: f32) {
        self.goal_position[i].store(rad.to_bits(), Ordering::Release);
    }

    /// Load the commanded position for motor `i`.
    pub fn goal_position(&self, i: usize) -> f32 {
        f32::from_bits(self.goal_position[i].load(Ordering::Acquire))
    }

    /// Store the enable flag for motor `i`.
    pub fn set_torque_enable(&self, i: usize, enabled: bool) {
        self.torque_enable[i].store(enabled, Ordering::Release);
    }

    /// Load the enable flag for motor `i`.
    pub fn torque_enable(&self, i: usize) -> bool {
        self.torque_enable[i].load(Ordering::Acquire)
    }
}

impl<const N: usize> Default for HotState<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn publish_then_snapshot_roundtrips() {
        let hot: HotState<2> = HotState::new();
        let sample = HotSnapshot {
            goal_position: 1.5,
            present_position: 1.25,
            present_velocity: -3.0,
            present_current: 0.75,
            torque_enable: true,
        };
        hot.publish(0, sample);
        assert_eq!(hot.snapshot(0), sample);
        // Untouched motor stays at its zero value.
        assert_eq!(hot.snapshot(1), HotSnapshot::default());

        hot.set_goal_position(0, -2.0);
        assert_eq!(hot.goal_position(0), -2.0);
        hot.set_torque_enable(0, false);
        assert!(!hot.torque_enable(0));
    }

    #[test]
    fn seqlock_rejects_torn_snapshot() {
        let hot: HotState<1> = HotState::new();
        // Simulate a writer mid-update: odd generation with mixed fields.
        hot.seq[0].store(1, Ordering::Release);
        hot.present_position[0].store(9.0f32.to_bits(), Ordering::Relaxed);
        hot.present_velocity[0].store(1.0f32.to_bits(), Ordering::Relaxed);
        assert!(hot.try_snapshot(0).is_none(), "odd sequence must retry");

        // Completing the generation makes the sample observable again.
        hot.seq[0].store(2, Ordering::Release);
        let snap = hot.try_snapshot(0).expect("even sequence is readable");
        assert_eq!(snap.present_position, 9.0);
        assert_eq!(snap.present_velocity, 1.0);
    }
}
