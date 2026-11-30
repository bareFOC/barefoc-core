//! # actuator::joint_1dof — 1-DOF single-loop joint controller
//!
//! Drives a single motor through a 1-DOF [`Transmission<1, 1>`] without requiring
//! an external output-side encoder. Joint targets are mapped via inverse kinematics
//! (`transmission.inverse`) and joint feedback is derived from the motor rotor
//! encoder via forward kinematics (`transmission.forward`).

use crate::common::time::Clock;
use crate::kinematics::actuator::motor::MotorControl;
use crate::kinematics::transmission::Transmission;

/// 1-DOF single-loop robotic joint controller (no output encoder required).
pub struct Joint1DOF<M, T> {
    /// Inner motor controller implementing [`MotorControl`].
    pub motor: M,
    /// 1-DOF transmission mapping rotor to joint coordinates.
    pub transmission: T,
    /// Target joint angle in radians.
    pub target_joint_angle: f32,
    /// Last sampled joint angle in radians (computed via forward kinematics).
    pub current_joint_angle: f32,
    /// Last commanded motor target (angle or velocity depending on motor control mode).
    pub last_motor_target: f32,
}

impl<M, T> Joint1DOF<M, T> {
    /// Create a new 1-DOF single-loop joint controller.
    pub fn new(motor: M, transmission: T) -> Self {
        Self {
            motor,
            transmission,
            target_joint_angle: 0.0,
            current_joint_angle: 0.0,
            last_motor_target: 0.0,
        }
    }

    /// Return the last sampled joint angle in radians.
    #[inline]
    pub fn get_joint_angle(&self) -> f32 {
        self.current_joint_angle
    }
}

impl<M, T> Joint1DOF<M, T>
where
    T: Transmission<1, 1>,
{
    /// Compute and dispatch the motor target for `target_joint_angle`, and refresh
    /// `current_joint_angle` from `motor.shaft_angle()` via `transmission.forward`.
    pub fn step_joint<C: Clock>(&mut self, target_joint_angle: f32, clock: &C) -> f32
    where
        M: MotorControl<C>,
    {
        self.target_joint_angle = target_joint_angle;
        let mot_target = self.transmission.inverse(&[target_joint_angle])[0];
        self.last_motor_target = mot_target;
        self.motor.move_motor(mot_target, clock);
        self.current_joint_angle = self.transmission.forward(&[self.motor.shaft_angle()])[0];
        mot_target
    }

    /// Execute the high-speed inner FOC commutation loop.
    #[inline]
    pub fn step_foc<C: Clock>(&mut self, clock: &C)
    where
        M: MotorControl<C>,
    {
        self.motor.loop_foc(clock);
    }

    /// Combined step helper: maps `target_joint_angle` to the motor and runs `loop_foc`.
    #[inline]
    pub fn step<C: Clock>(&mut self, target_joint_angle: f32, clock: &C)
    where
        M: MotorControl<C>,
    {
        self.step_joint(target_joint_angle, clock);
        self.step_foc(clock);
    }

    /// Compute current joint angle in radians directly from `motor.shaft_angle()`.
    #[inline]
    pub fn joint_angle<C: Clock>(&self) -> f32
    where
        M: MotorControl<C>,
    {
        self.transmission.forward(&[self.motor.shaft_angle()])[0]
    }

    /// Compute current joint velocity in rad/s from `motor.shaft_velocity()` via the transmission Jacobian.
    #[inline]
    pub fn get_joint_velocity<C: Clock>(&mut self) -> f32
    where
        M: MotorControl<C>,
    {
        let mot_angle = self.motor.shaft_angle();
        let mot_vel = self.motor.shaft_velocity();
        self.transmission.forward_velocity(&[mot_angle], &[mot_vel])[0]
    }
}
