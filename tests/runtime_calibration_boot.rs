//! Integration test covering the full ALIGN -> commit -> cold boot hydration lifecycle.

use barefoc_core::control_table::ControlTable;
use barefoc_core::motor::base::FOCMotor;
use barefoc_core::motor::bldc::BLDCMotor;
use barefoc_core::motor::enums::FOCMotorStatus;
use barefoc_core::math::PhaseCurrent;
use barefoc_core::traits::current_sense::{CurrentSense, CurrentSenseBase};
use barefoc_core::traits::driver::{BLDCDriver, DriverType, FOCDriver, FocDriverParams, PhaseState};
use barefoc_core::traits::sensor::{Direction, Sensor, SensorBase};
use barefoc_core::traits::storage::ConfigStorage;
use barefoc_core::common::time::Clock;

struct TestClock;
impl Clock for TestClock {
    fn now_us(&self) -> u32 {
        0
    }
}

struct TestSensor {
    base: SensorBase,
    angle: f32,
}
impl TestSensor {
    fn new(angle: f32) -> Self {
        Self {
            base: SensorBase::default(),
            angle,
        }
    }
}
impl Sensor<TestClock> for TestSensor {
    fn base(&self) -> &SensorBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut SensorBase {
        &mut self.base
    }
    fn get_sensor_angle(&self) -> f32 {
        self.angle
    }
}

struct TestDriver {
    params: FocDriverParams,
}
impl TestDriver {
    fn new() -> Self {
        let mut params = FocDriverParams::default();
        params.initialized = true;
        params.voltage_limit = 12.0;
        params.voltage_power_supply = 12.0;
        Self { params }
    }
}
impl FOCDriver for TestDriver {
    type Error = ();
    fn params(&self) -> &FocDriverParams {
        &self.params
    }
    fn params_mut(&mut self) -> &mut FocDriverParams {
        &mut self.params
    }
    fn driver_type(&self) -> DriverType {
        DriverType::BLDC
    }
    fn init(&mut self) -> Result<(), ()> {
        Ok(())
    }
    fn enable(&mut self) {}
    fn disable(&mut self) {}
}
impl BLDCDriver for TestDriver {
    fn set_pwm(&mut self, _ua: f32, _ub: f32, _uc: f32) {}
    fn set_phase_state(&mut self, _sa: PhaseState, _sb: PhaseState, _sc: PhaseState) {}
}

struct DummyCurrentSense(CurrentSenseBase);
impl CurrentSense for DummyCurrentSense {
    type Error = ();
    fn base(&self) -> &CurrentSenseBase {
        &self.0
    }
    fn base_mut(&mut self) -> &mut CurrentSenseBase {
        &mut self.0
    }
    fn init(&mut self) -> Result<(), ()> {
        Ok(())
    }
    fn get_phase_currents(&mut self) -> PhaseCurrent {
        PhaseCurrent::default()
    }
}

struct SimulatedFlash {
    eeprom_data: [u8; 224],
    has_data: bool,
}

impl SimulatedFlash {
    fn new() -> Self {
        Self {
            eeprom_data: [0u8; 224],
            has_data: false,
        }
    }
}

impl ConfigStorage for SimulatedFlash {
    type Error = ();

    fn load_config(&mut self, table: &mut ControlTable) -> Result<(), Self::Error> {
        if self.has_data {
            table.eeprom_bytes_mut().copy_from_slice(&self.eeprom_data);
        }
        Ok(())
    }

    fn save_config(&mut self, table: &ControlTable) -> Result<(), Self::Error> {
        self.eeprom_data.copy_from_slice(table.eeprom_bytes());
        self.has_data = true;
        Ok(())
    }

    fn factory_reset(&mut self, table: &mut ControlTable) -> Result<(), Self::Error> {
        table.load_factory_defaults();
        self.has_data = false;
        Ok(())
    }
}

type TestMotor<'c> = BLDCMotor<'c, TestSensor, TestDriver, DummyCurrentSense, TestClock>;

#[test]
fn test_full_align_commit_cold_boot_lifecycle() {
    let clock = TestClock;
    let mut flash = SimulatedFlash::new();

    // -----------------------------------------------------------------------
    // Stage 1: Cold Boot with Uncalibrated Control Table (Safe Disarm)
    // -----------------------------------------------------------------------
    let mut table_boot1 = ControlTable::new();
    flash.load_config(&mut table_boot1).unwrap();

    let mut motor1: TestMotor = BLDCMotor::new(7, 0.5, 120.0, 0.001, 0.001, &clock);
    motor1.link_driver(TestDriver::new());
    let mut sns1 = TestSensor::new(1.0);
    sns1.init(&clock);
    motor1.link_sensor(sns1);

    // Hydrate motor from uncalibrated table
    motor1.hydrate_from_control_table(&table_boot1, 0);
    assert!(!motor1.config.calibrated);
    assert!(motor1.config.zero_electric_angle.is_nan());
    assert_eq!(motor1.config.sensor_direction, Direction::UNKNOWN);

    // Cold boot init must safely disarm without moving rotor
    let init_res1 = motor1.init_foc(&clock);
    assert_eq!(init_res1, 0);
    assert_eq!(motor1.config.motor_status, FOCMotorStatus::DisarmedSafe);
    assert_eq!(motor1.config.enabled, 0);

    // -----------------------------------------------------------------------
    // Stage 2: Runtime ALIGN and Commit to Flash
    // -----------------------------------------------------------------------
    let align_res = motor1.align_and_commit(&mut table_boot1, 0, Some(&mut flash));
    assert_eq!(align_res, 1);
    assert!(motor1.config.calibrated);
    assert_eq!(motor1.config.motor_status, FOCMotorStatus::Ready);
    assert_eq!(motor1.config.enabled, 1);
    assert!(flash.has_data);

    let saved_zero = table_boot1.motor_zero_electric_angle(0);
    let saved_dir = table_boot1.motor_sensor_direction(0);
    assert!(!saved_zero.is_nan());
    assert_ne!(saved_dir, 0);

    // -----------------------------------------------------------------------
    // Stage 3: Set Mechanical Origin
    // -----------------------------------------------------------------------
    motor1.set_origin_and_commit(&mut table_boot1, 0, Some(&mut flash));
    let saved_origin = table_boot1.motor_homing_offset(0);
    assert_eq!(table_boot1.homing_offset(), saved_origin);

    // -----------------------------------------------------------------------
    // Stage 4: Second Cold Boot (Power Cycle Simulation) -> Silent Fast Boot
    // -----------------------------------------------------------------------
    let mut table_boot2 = ControlTable::new();
    flash.load_config(&mut table_boot2).unwrap();

    let mut motor2: TestMotor = BLDCMotor::new(7, 0.5, 120.0, 0.001, 0.001, &clock);
    motor2.link_driver(TestDriver::new());
    let mut sns2 = TestSensor::new(1.0);
    sns2.init(&clock);
    motor2.link_sensor(sns2);

    motor2.hydrate_from_control_table(&table_boot2, 0);
    assert!(motor2.config.calibrated);
    assert!((motor2.config.zero_electric_angle - saved_zero).abs() < 1e-6);
    assert_eq!(motor2.config.sensor_direction as i8, if saved_dir == 1 { 1 } else { -1 });
    assert!((motor2.config.homing_offset - saved_origin).abs() < 1e-6);

    // init_foc must execute silent fast boot
    let init_res2 = motor2.init_foc(&clock);
    assert_eq!(init_res2, 1);
    assert_eq!(motor2.config.motor_status, FOCMotorStatus::Ready);
    assert_eq!(motor2.config.enabled, 1);
}
