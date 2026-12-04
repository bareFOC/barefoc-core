//! # actuator — single-loop joints and cascaded dual-loop actuators
//!
//! Provides both:
//! - **Single-loop joints** ([`Joint1DOF`], [`Joint2DOF`]) that map joint targets through
//!   a [`Transmission`](crate::kinematics::transmission::Transmission) without requiring an
//!   external output-side encoder (ideal for gimbals, differential wrists, and geared joints
//!   with motor-rotor encoders only).
//! - **Cascaded dual-loop actuators** ([`Actuator1DOF`] / [`DualLoop1DOF`],
//!   [`Actuator2DOF`] / [`DualLoop2DOF`]) that bridge high-speed inner motor FOC commutation
//!   with medium-speed outer joint position control via an output encoder and Jacobian gain
//!   scheduling.

pub mod actuator_1dof;
#[cfg(feature = "kinematics-2dof")]
pub mod actuator_2dof;
pub mod channel;
pub mod joint_1dof;
#[cfg(feature = "kinematics-2dof")]
pub mod joint_2dof;
pub mod motor;

pub use actuator_1dof::Actuator1DOF;
#[cfg(feature = "kinematics-2dof")]
pub use actuator_2dof::Actuator2DOF;
pub use channel::MotorChannel;
pub use joint_1dof::Joint1DOF;
#[cfg(feature = "kinematics-2dof")]
pub use joint_2dof::Joint2DOF;
pub use motor::MotorControl;

/// Alias for [`Actuator1DOF`] emphasizing its cascaded dual-loop (output-sensor) role.
pub type DualLoop1DOF<M, T, SOut, C> = Actuator1DOF<M, T, SOut, C>;

/// Alias for [`Actuator2DOF`] emphasizing its cascaded dual-loop (2D output-sensor) role.
#[cfg(feature = "kinematics-2dof")]
pub type DualLoop2DOF<M1, M2, T, S2D, C> = Actuator2DOF<M1, M2, T, S2D, C>;
