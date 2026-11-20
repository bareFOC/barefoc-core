//! Declarative application macros and runtime transport bridges for BareFOC.

use crate::control_table::{
    ControlTable, REG_KP_VELOCITY, REG_SAVE_CONFIG_CMD, REG_VEL_P_GAIN,
};
use crate::motor::base::FOCMotor;
use crate::traits::bootloader::BootloaderHandoff;
use crate::traits::current_sense::CurrentSense;
use crate::traits::driver::FOCDriver;
use crate::traits::sensor::Sensor;
use crate::traits::storage::ConfigStorage;
use crate::common::time::Clock;

/// Unified transport bridge that routes register reads and writes across all
/// active communication transports (MultiBus, Fibre, Commander, RTT) to the
/// single, shared 256-byte [`ControlTable`].
pub struct UnifiedTransportBridge<'a> {
    table: &'a mut ControlTable,
}

impl<'a> UnifiedTransportBridge<'a> {
    /// Create a new transport bridge attached to a mutable [`ControlTable`].
    pub fn new(table: &'a mut ControlTable) -> Self {
        Self { table }
    }

    /// Access the underlying [`ControlTable`].
    pub fn table(&self) -> &ControlTable {
        self.table
    }

    /// Mutable access to the underlying [`ControlTable`].
    pub fn table_mut(&mut self) -> &mut ControlTable {
        self.table
    }

    /// Write a 4-byte float into a table register with cross-register mapping.
    pub fn write_register_f32(&mut self, offset: usize, value: f32) {
        match offset {
            REG_KP_VELOCITY | REG_VEL_P_GAIN => {
                self.table.set_vel_p_gain(value);
            }
            _ => {
                self.table.write_f32(offset, value);
            }
        }
    }

    /// Read a 4-byte float from a table register.
    pub fn read_register_f32(&self, offset: usize) -> f32 {
        match offset {
            REG_KP_VELOCITY => self.table.vel_p_gain(),
            _ => self.table.read_f32(offset),
        }
    }

    /// Write a 1-byte unsigned integer into a table register.
    pub fn write_register_u8(&mut self, offset: usize, value: u8) {
        self.table.write_u8(offset, value);
    }

    /// Read a 1-byte unsigned integer from a table register.
    pub fn read_register_u8(&self, offset: usize) -> u8 {
        self.table.read_u8(offset)
    }

    /// Synchronize real-time telemetry from motor states into the volatile RAM area of the table.
    pub fn update_telemetry(
        &mut self,
        position: f32,
        velocity: f32,
        current: f32,
        voltage: f32,
        bus_voltage: f32,
        temperature: f32,
    ) {
        self.table.set_present_temperature(temperature);
        self.table.set_present_position(position);
        self.table.set_present_velocity(velocity);
        self.table.set_present_current(current);
        self.table.set_present_voltage(voltage);
        self.table.set_present_bus_voltage(bus_voltage);
    }

    /// Synchronize runtime target setpoints from the table into the motor configuration.
    pub fn sync_motor_parameters<M, S, D, CS, C>(&self, motor: &mut M)
    where
        M: FOCMotor<S, D, CS, C>,
        S: Sensor<C>,
        D: FOCDriver,
        CS: CurrentSense,
        C: Clock,
    {
        let kp_vel = self.table.vel_p_gain();
        if kp_vel > 0.0 {
            motor.cfg_mut().PID_velocity.set_p(kp_vel);
        }
        let vel_lim = self.table.velocity_limit();
        if vel_lim > 0.0 {
            motor.cfg_mut().velocity_limit = vel_lim;
        }
        let volt_lim = self.table.voltage_limit();
        if volt_lim > 0.0 {
            motor.cfg_mut().voltage_limit = volt_lim;
        }
        let enable = self.table.torque_enable();
        if enable && motor.cfg().enabled == 0 {
            motor.enable();
        } else if !enable && motor.cfg().enabled != 0 {
            motor.disable();
        }
    }

    /// Process commands and hooks (Flash commit, bootloader handoff, calibration).
    pub fn process_commands<ST: ConfigStorage, B: BootloaderHandoff>(
        &mut self,
        storage: Option<&mut ST>,
        bootloader: Option<&mut B>,
    ) {
        if self.table.read_u8(REG_SAVE_CONFIG_CMD) == 0x55 {
            self.table.write_u8(REG_SAVE_CONFIG_CMD, 0);
            if let Some(st) = storage {
                let _ = st.save_config(self.table);
            }
        }
        if self.table.check_and_clear_reboot_bootloader() {
            if let Some(bl) = bootloader {
                bl.enter_bootloader();
            }
        }
    }
}

/// Declarative macro that configures a BareFOC application with peripheral definitions,
/// Universal Control Table instance, FOC execution tasks, and transport routing bridges.
#[macro_export]
macro_rules! barefoc_app {
    (
        $( $key:ident : $val:tt ),* $(,)?
    ) => {
        pub struct BareFocAppInstance {
            pub control_table: $crate::control_table::ControlTable,
        }

        impl BareFocAppInstance {
            pub fn new() -> Self {
                Self {
                    control_table: $crate::control_table::ControlTable::new(),
                }
            }

            pub fn make_bridge<'a>(&'a mut self) -> $crate::UnifiedTransportBridge<'a> {
                $crate::UnifiedTransportBridge::new(&mut self.control_table)
            }
        }
    };
}
