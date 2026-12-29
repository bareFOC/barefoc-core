//! # motor — motor control abstractions
//!
//! This module collects the shared motor control code: a
//! [`base::MotorConfig`] struct that owns the configuration
//! block (pole pairs, voltage limits, PID controllers, …),
//! the [`base::FOCMotor`] trait that carries the
//! sensor-/driver-aware algorithms (`init_foc`, `loop_foc`,
//! `move_motor`, `characterise_motor`, …), the four upstream
//! enums ([`enums::MotionControlType`],
//! [`enums::TorqueControlType`],
//! [`enums::FOCModulationType`],
//! [`enums::FOCMotorStatus`]), and the three concrete motor
//! structs ([`bldc::BLDCMotor`], [`stepper::StepperMotor`],
//! [`hybrid_stepper::HybridStepperMotor`]).
//!
//! See `PORTING_STATUS.md` Core Library table for the
//! per-file status of this module.

pub mod base;
pub mod bldc;
pub mod calibration;
pub mod commissioning;
pub mod dc;
pub mod enums;
pub mod hybrid_stepper;
pub mod observer;
pub mod sensorless;
pub mod sensorless_bench;
pub mod sensorless_diag;
pub mod stepper;

pub use commissioning::{
    fit_axis_inductance, fit_didt, run_didt_sweep, CommissioningMotor, CommissioningResult,
    DiDtFit, DiDtPoint, MotorProfile, SweepConfig, MAX_AXIS_POINTS, MAX_SWEEP_POINTS,
};
pub use calibration::{
    evaluate_saliency_gate, CalibrationError, CalibrationStateMachine, CalibrationStep,
    MotorCharacterization, RecommendedSensorlessMode, SaliencyGateResult,
};
pub use enums::MotorStatus;
pub use observer::{
    ActiveFluxOrtegaObserver, BemfZeroCrossEstimator, EstimatorOutput, HfiConfig, HfiMode,
    HfiStage, HybridHfiObserver, OrtegaConfig, RotorEstimator,
};
pub use sensorless::{
    drive_alpha_beta_voltage, drive_sensorless_output, sector_expected_edge, sector_floating_phase,
    BemfConfig, BemfEdge, BemfFault, BemfStepEvent, BemfZeroCrossDetector, FloatingPhase,
    SensorlessConfig, SensorlessController, SensorlessMode, SensorlessOutput, SensorlessState,
    SineStartMode, UniversalSensorless,
};
pub use sensorless_diag::{
    electrical_error_deg, rad_s_to_rpm, wrap_angle_pi, wrap_deg_180, CoastdownEstimator,
    RAD_S_TO_RPM,
};
