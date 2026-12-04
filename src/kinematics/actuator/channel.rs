//! # actuator::channel — generic motor-channel multiplexer
//!
//! Extracted from `bareFOC/src/runners/motor_channel.rs` so board runners and
//! library consumers share one channel multiplexer.
//!
//! Upstream reference:
//! [`FOCMotor.cpp`](source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp)
//! and [`BLDCMotor.cpp`](source/Arduino-FOC/src/BLDCMotor.cpp).

use crate::common::time::Clock;

use super::motor::MotorControl;

/// One motor channel backed by a concrete topology driver.
///
/// `D` is the DC motor type (`()` when the board has no DC slot) and `F` the
/// FOC motor type (`()` when the board has no BLDC/stepper slot).
pub enum MotorChannel<D = (), F = ()> {
    /// DC / H-bridge channel (1 kHz supervisor tier).
    Dc(D),
    /// BLDC 3-PWM / 6-PWM (or stepper) channel (high-rate FOC tier).
    Foc(F),
}

impl<C: Clock, D: MotorControl<C>, F: MotorControl<C>> MotorControl<C> for MotorChannel<D, F> {
    fn shaft_angle(&self) -> f32 {
        match self {
            Self::Dc(m) => m.shaft_angle(),
            Self::Foc(m) => m.shaft_angle(),
        }
    }

    fn shaft_velocity(&mut self) -> f32 {
        match self {
            Self::Dc(m) => m.shaft_velocity(),
            Self::Foc(m) => m.shaft_velocity(),
        }
    }

    fn velocity_limit(&self) -> f32 {
        match self {
            Self::Dc(m) => m.velocity_limit(),
            Self::Foc(m) => m.velocity_limit(),
        }
    }

    fn move_motor(&mut self, target: f32, clock: &C) {
        match self {
            Self::Dc(m) => m.move_motor(target, clock),
            Self::Foc(m) => m.move_motor(target, clock),
        }
    }

    fn loop_foc(&mut self, clock: &C) {
        match self {
            Self::Dc(m) => m.loop_foc(clock),
            Self::Foc(m) => m.loop_foc(clock),
        }
    }
}

/// No-op channel used for the unused half of a single-topology `MotorChannel`.
impl<C: Clock> MotorControl<C> for () {
    fn shaft_angle(&self) -> f32 {
        0.0
    }

    fn shaft_velocity(&mut self) -> f32 {
        0.0
    }

    fn velocity_limit(&self) -> f32 {
        0.0
    }

    fn move_motor(&mut self, _target: f32, _clock: &C) {}

    fn loop_foc(&mut self, _clock: &C) {}
}

/// Forwarding implementation so actuators can accept mutable motor references
/// without a board-local newtype.
impl<C: Clock, M: MotorControl<C> + ?Sized> MotorControl<C> for &mut M {
    fn shaft_angle(&self) -> f32 {
        (**self).shaft_angle()
    }

    fn shaft_velocity(&mut self) -> f32 {
        (**self).shaft_velocity()
    }

    fn velocity_limit(&self) -> f32 {
        (**self).velocity_limit()
    }

    fn move_motor(&mut self, target: f32, clock: &C) {
        (**self).move_motor(target, clock)
    }

    fn loop_foc(&mut self, clock: &C) {
        (**self).loop_foc(clock)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::time::mock::MockClock;

    #[derive(Default)]
    struct MockMotor {
        moves: u32,
        loops: u32,
    }

    impl MotorControl<MockClock> for MockMotor {
        fn shaft_angle(&self) -> f32 {
            1.5
        }

        fn shaft_velocity(&mut self) -> f32 {
            2.5
        }

        fn velocity_limit(&self) -> f32 {
            3.5
        }

        fn move_motor(&mut self, _target: f32, _clock: &MockClock) {
            self.moves += 1;
        }

        fn loop_foc(&mut self, _clock: &MockClock) {
            self.loops += 1;
        }
    }

    #[test]
    fn no_op_channel_is_zero() {
        let mut channel = ();
        let clock = MockClock::new();
        assert_eq!(<() as MotorControl<MockClock>>::shaft_angle(&channel), 0.0);
        assert_eq!(
            <() as MotorControl<MockClock>>::shaft_velocity(&mut channel),
            0.0
        );
        assert_eq!(
            <() as MotorControl<MockClock>>::velocity_limit(&channel),
            0.0
        );
        <() as MotorControl<MockClock>>::move_motor(&mut channel, 1.0, &clock);
        <() as MotorControl<MockClock>>::loop_foc(&mut channel, &clock);
    }

    #[test]
    fn mutable_reference_forwards_calls() {
        let mut motor = MockMotor::default();
        let clock = MockClock::new();
        {
            let channel = &mut motor;
            channel.move_motor(1.0, &clock);
            channel.loop_foc(&clock);
            assert_eq!(channel.shaft_angle(), 1.5);
            assert_eq!(channel.shaft_velocity(), 2.5);
            assert_eq!(channel.velocity_limit(), 3.5);
        }
        assert_eq!(motor.moves, 1);
        assert_eq!(motor.loops, 1);
    }

    #[test]
    fn motor_channel_dispatches_to_active_half() {
        let clock = MockClock::new();
        let mut dc = MotorChannel::<MockMotor, ()>::Dc(MockMotor::default());
        dc.move_motor(1.0, &clock);
        dc.loop_foc(&clock);
        match dc {
            MotorChannel::Dc(m) => {
                assert_eq!(m.moves, 1);
                assert_eq!(m.loops, 1);
            }
            MotorChannel::Foc(_) => panic!("wrong channel variant"),
        }

        let mut foc = MotorChannel::<(), MockMotor>::Foc(MockMotor::default());
        foc.move_motor(1.0, &clock);
        foc.loop_foc(&clock);
        match foc {
            MotorChannel::Foc(m) => {
                assert_eq!(m.moves, 1);
                assert_eq!(m.loops, 1);
            }
            MotorChannel::Dc(_) => panic!("wrong channel variant"),
        }
    }
}
