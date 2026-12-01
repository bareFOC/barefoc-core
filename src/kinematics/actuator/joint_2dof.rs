//! # actuator::joint_2dof — 2-DOF single-loop coupled joint controller
//!
//! Coordinates two motors through a 2-DOF [`Transmission<2, 2>`] (such as
//! [`CoupledDifferential`](crate::kinematics::transmission::CoupledDifferential)
//! for 2-DOF gimbals or differential wrists) without requiring an external 2D
//! output-side encoder.

use crate::common::time::Clock;
use crate::kinematics::actuator::motor::MotorControl;
use crate::kinematics::transmission::{BoundaryLut2D, Transmission};

/// 2-DOF single-loop coupled joint controller (no output encoder required).
pub struct Joint2DOF<M1, M2, T> {
    /// Motor 1 (e.g. differential left / pitch motor).
    pub motor1: M1,
    /// Motor 2 (e.g. differential right / roll motor).
    pub motor2: M2,
    /// 2-DOF coupled transmission mechanism.
    pub transmission: T,
    /// Polar star-domain workspace boundary LUT.
    pub boundary: BoundaryLut2D<16>,
    /// Target joint angles $[\alpha, \beta]$ in radians (clamped by `boundary`).
    pub target_joint_angles: [f32; 2],
    /// Last sampled joint angles $[\alpha, \beta]$ in radians (computed via forward kinematics).
    pub current_joint_angles: [f32; 2],
    /// Last commanded motor targets $[m_1, m_2]$.
    pub last_motor_targets: [f32; 2],
}

impl<M1, M2, T> Joint2DOF<M1, M2, T> {
    /// Create a new 2-DOF single-loop coupled joint controller.
    pub fn new(motor1: M1, motor2: M2, transmission: T) -> Self {
        Self {
            motor1,
            motor2,
            transmission,
            boundary: BoundaryLut2D::disabled(),
            target_joint_angles: [0.0, 0.0],
            current_joint_angles: [0.0, 0.0],
            last_motor_targets: [0.0, 0.0],
        }
    }

    /// Attach a polar workspace boundary LUT.
    pub fn with_boundary(mut self, boundary: BoundaryLut2D<16>) -> Self {
        self.boundary = boundary;
        self
    }

    /// Return the last sampled joint angles $[\alpha, \beta]$ in radians.
    #[inline]
    pub fn get_joint_angles(&self) -> [f32; 2] {
        self.current_joint_angles
    }
}

impl<M1, M2, T> Joint2DOF<M1, M2, T>
where
    T: Transmission<2, 2>,
{
    /// Map `target_joint_angles` $[\alpha, \beta]$ through `transmission.inverse`,
    /// command both motors, and refresh `current_joint_angles` via `transmission.forward`.
    pub fn step_joint<C: Clock>(&mut self, target_joint_angles: [f32; 2], clock: &C) -> [f32; 2]
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
    {
        let clamped = self.boundary.clamp(target_joint_angles);
        self.target_joint_angles = clamped;
        let mot_targets = self.transmission.inverse(&clamped);
        self.last_motor_targets = mot_targets;
        self.motor1.move_motor(mot_targets[0], clock);
        self.motor2.move_motor(mot_targets[1], clock);
        self.current_joint_angles = self
            .transmission
            .forward(&[self.motor1.shaft_angle(), self.motor2.shaft_angle()]);
        mot_targets
    }

    /// Execute the inner FOC commutation loops for both motors.
    #[inline]
    pub fn step_foc<C: Clock>(&mut self, clock: &C)
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
    {
        self.motor1.loop_foc(clock);
        self.motor2.loop_foc(clock);
    }

    /// Combined step helper: maps `target_joint_angles` to both motors and runs `loop_foc`.
    #[inline]
    pub fn step<C: Clock>(&mut self, target_joint_angles: [f32; 2], clock: &C)
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
    {
        self.step_joint(target_joint_angles, clock);
        self.step_foc(clock);
    }

    /// Compute current joint angles $[\alpha, \beta]$ directly from motor shaft angles.
    #[inline]
    pub fn joint_angles<C: Clock>(&self) -> [f32; 2]
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
    {
        self.transmission
            .forward(&[self.motor1.shaft_angle(), self.motor2.shaft_angle()])
    }

    /// Compute current joint velocities $[\dot{\alpha}, \dot{\beta}]$ from motor shaft velocities.
    #[inline]
    pub fn get_joint_velocities<C: Clock>(&mut self) -> [f32; 2]
    where
        M1: MotorControl<C>,
        M2: MotorControl<C>,
    {
        let mot_angles = [self.motor1.shaft_angle(), self.motor2.shaft_angle()];
        let mot_vels = [self.motor1.shaft_velocity(), self.motor2.shaft_velocity()];
        self.transmission.forward_velocity(&mot_angles, &mot_vels)
    }
}
