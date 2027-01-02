use super::*;


    #[test]
    fn test_control_table_size_and_partitions() {
        let table = ControlTable::new();
        assert_eq!(table.as_bytes().len(), 512);
        assert_eq!(table.eeprom_bytes().len(), 224);
        assert_eq!(table.ram_bytes().len(), 288);
        assert_eq!(CONTROL_TABLE_SIZE, 0x200);
        assert_eq!(EEPROM_AREA_SIZE + RAM_AREA_SIZE, CONTROL_TABLE_SIZE);
    }

    #[test]
    fn test_board_identity_accessors() {
        let mut table = ControlTable::new();
        // Hardware UID
        let uid = [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C];
        table.set_hardware_uid(&uid);
        assert_eq!(table.hardware_uid(), &uid);

        // Board node id
        assert_eq!(table.board_node_id(), 0x40);
        table.set_board_node_id(0x42);
        assert_eq!(table.board_node_id(), 0x42);
        assert_eq!(table.node_id(), 0x42);

        // Board name
        table.set_board_name("wrist_node");
        assert_eq!(table.board_name(), "wrist_node");
        // Test null padding and truncation beyond 15 bytes
        table.set_board_name("a_very_long_board_name_exceeding_15");
        assert_eq!(table.board_name().len(), 15);
        assert_eq!(table.board_name(), &"a_very_long_board_name_exceeding_15"[..15]);
    }

    #[test]
    fn test_joint_identity_accessors_and_bounds() {
        let mut table = ControlTable::new();
        // Defaults
        assert_eq!(table.joint_addr(0), 0);
        assert_eq!(table.joint_addr(1), 1);
        assert_eq!(table.joint_addr(2), 2);
        assert_eq!(table.joint_addr(3), 3);
        assert_eq!(table.joint_name(0), "");

        // Set joint addr and bounds clamping to 0-127
        table.set_joint_addr(0, 5);
        assert_eq!(table.joint_addr(0), 5);
        table.set_joint_addr(1, 200); // Exceeds 127
        assert_eq!(table.joint_addr(1), 127);

        // Joint naming and null padding
        table.set_joint_name(0, "wrist_pitch");
        assert_eq!(table.joint_name(0), "wrist_pitch");
        table.set_joint_name(1, "wrist_yaw");
        assert_eq!(table.joint_name(1), "wrist_yaw");

        // Out of bounds joint index
        assert_eq!(table.joint_addr(4), 0);
        assert_eq!(table.joint_name(4), "");
        table.set_joint_addr(4, 10); // No-op
        table.set_joint_name(4, "invalid"); // No-op
    }

    #[test]
    fn test_control_table_factory_defaults_identity() {
        let mut table = ControlTable::empty();
        table.set_board_name("custom");
        table.set_joint_addr(0, 50);
        table.set_joint_name(0, "test_joint");
        table.load_factory_defaults();
        assert_eq!(table.board_node_id(), 0x40);
        assert_eq!(table.board_name(), "");
        assert_eq!(table.joint_addr(0), 0);
        assert_eq!(table.joint_addr(1), 1);
        assert_eq!(table.joint_addr(2), 2);
        assert_eq!(table.joint_addr(3), 3);
        assert_eq!(table.joint_name(0), "");
    }

    #[test]
    fn test_flash_persistence_eeprom_roundtrip() {
        let mut table = ControlTable::new();
        let uid = [0xAA, 0xBB, 0xCC, 0xDD, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
        table.set_hardware_uid(&uid);
        table.set_board_name("wrist_node");
        table.set_joint_addr(0, 5);
        table.set_joint_name(0, "wrist_pitch");
        table.set_joint_addr(1, 6);
        table.set_joint_name(1, "wrist_yaw");

        let saved_eeprom = *table.eeprom_bytes();

        let mut restored = ControlTable::empty();
        restored.eeprom_bytes_mut().copy_from_slice(&saved_eeprom);

        assert_eq!(table.hardware_uid(), &uid);
        assert_eq!(restored.board_name(), "wrist_node");
        assert_eq!(restored.joint_addr(0), 5);
        assert_eq!(restored.joint_addr(1), 6);
        // Full joint names are stored in a dedicated sidecar array so they never
        // collide with EEPROM sensor/calibration registers in `eeprom_bytes()`.
        assert_eq!(table.joint_name(0), "wrist_pitch");
        assert_eq!(table.joint_name(1), "wrist_yaw");
        assert_eq!(restored.joint_name(0), "");
        assert_eq!(restored.joint_name(1), "");
    }

    #[test]
    fn test_joint_and_board_names_do_not_overlap_sensor_or_calib_regs() {
        let mut table = ControlTable::new();
        // Seed every register that previously collided with REG_JOINT0..3_NAME.
        table.write_f32(REG_CALIBRATION_VOLTAGE, 3.25);
        table.write_u8(REG_CALIBRATION_VALID, 1);
        table.write_u8(REG_SENSOR0_ANGLE_PLANE, 2);
        table.write_u8(REG_SENSOR1_ANGLE_PLANE, 1);
        table.write_u8(REG_SENSOR2_ANGLE_PLANE, 2);
        table.write_u8(REG_SENSOR3_ANGLE_PLANE, 1);
        table.write_u8(REG_SENSOR0_MAG_RANGE, 0x00);
        table.write_u8(REG_SENSOR1_MAG_RANGE, 0x01);
        table.write_u8(REG_SENSOR2_MAG_RANGE, 0x02);
        table.write_u8(REG_SENSOR3_MAG_RANGE, 0x03);
        table.set_sensor_bus_addr(0, 0x35);
        table.set_sensor_bus_addr(1, 0x22);
        table.set_sensor_bus_addr(2, 0x78);
        table.set_sensor_bus_addr(3, 0x11);
        table.write_f32(REG_KP_VELOCITY, 1.75);
        table.write_u8(REG_SENSOR_READ_MODE, 1);
        table.write_u32(REG_SENSOR_BUS_FREQ_HZ, 100_000);
        table.write_u8(REG_SENSOR_RANGE, 1);
        table.write_u8(REG_SENSOR_AVERAGING, 3);
        table.write_u8(REG_SENSOR_CRC_ENABLE, 1);
        table.write_u8(REG_SENSOR_TEMPCO, 2);

        // Snapshot the entire 224-byte EEPROM before writing names.
        let before = *table.eeprom_bytes();

        // Write maximum-length names into board_name and all 4 joint slots.
        table.set_board_name("BoardName123456");
        for i in 0..4 {
            table.set_joint_name(i, "0123456789ABCDE");
        }

        // Verify all 4 joint names and board name read back intact.
        assert_eq!(table.board_name(), "BoardName123456");
        for i in 0..4 {
            assert_eq!(table.joint_name(i), "0123456789ABCDE");
        }

        // Verify ZERO byte in EEPROM changed outside REG_BOARD_NAME (0x11..0x20).
        let after = *table.eeprom_bytes();
        assert_eq!(&after[..REG_BOARD_NAME], &before[..REG_BOARD_NAME]);
        assert_eq!(&after[REG_BOARD_NAME + 15..], &before[REG_BOARD_NAME + 15..]);

        // Verify every individual sensor & control register is untouched.
        assert_eq!(table.read_f32(REG_CALIBRATION_VOLTAGE), 3.25);
        assert_eq!(table.read_u8(REG_CALIBRATION_VALID), 1);
        assert_eq!(table.read_u8(REG_SENSOR0_ANGLE_PLANE), 2);
        assert_eq!(table.read_u8(REG_SENSOR1_ANGLE_PLANE), 1);
        assert_eq!(table.read_u8(REG_SENSOR2_ANGLE_PLANE), 2);
        assert_eq!(table.read_u8(REG_SENSOR3_ANGLE_PLANE), 1);
        assert_eq!(table.read_u8(REG_SENSOR0_MAG_RANGE), 0x00);
        assert_eq!(table.read_u8(REG_SENSOR1_MAG_RANGE), 0x01);
        assert_eq!(table.read_u8(REG_SENSOR2_MAG_RANGE), 0x02);
        assert_eq!(table.read_u8(REG_SENSOR3_MAG_RANGE), 0x03);
        assert_eq!(table.sensor_bus_addr(0), 0x35);
        assert_eq!(table.sensor_bus_addr(1), 0x22);
        assert_eq!(table.sensor_bus_addr(2), 0x78);
        assert_eq!(table.sensor_bus_addr(3), 0x11);
        assert_eq!(table.read_f32(REG_KP_VELOCITY), 1.75);
        assert_eq!(table.read_u8(REG_SENSOR_READ_MODE), 1);
        assert_eq!(table.read_u32(REG_SENSOR_BUS_FREQ_HZ), 100_000);
        assert_eq!(table.read_u8(REG_SENSOR_RANGE), 1);
        assert_eq!(table.read_u8(REG_SENSOR_AVERAGING), 3);
        assert_eq!(table.read_u8(REG_SENSOR_CRC_ENABLE), 1);
        assert_eq!(table.read_u8(REG_SENSOR_TEMPCO), 2);
    }

    #[test]
    fn test_sensor_mag_range_roundtrip_and_erased_default() {
        let mut table = ControlTable::new();
        // Factory default is 0x03 (XY=High, Z=High) for all slots.
        for slot in 0..4 {
            assert_eq!(table.sensor_mag_range(slot), 0x03);
        }
        // Round-trip every valid 2-bit combination and verify reserved bits are masked.
        table.set_sensor_mag_range(0, 0x00);
        table.set_sensor_mag_range(1, 0x01);
        table.set_sensor_mag_range(2, 0x02);
        table.set_sensor_mag_range(3, 0xFC | 0x02);
        assert_eq!(table.sensor_mag_range(0), 0x00);
        assert_eq!(table.sensor_mag_range(1), 0x01);
        assert_eq!(table.sensor_mag_range(2), 0x02);
        assert_eq!(table.sensor_mag_range(3), 0x02);
        assert_eq!(table.read_u8(REG_SENSOR3_MAG_RANGE), 0x02);

        // Erased flash (0xFF) masks to 0x03 (High/High).
        table.write_u8(REG_SENSOR0_MAG_RANGE, 0xFF);
        assert_eq!(table.sensor_mag_range(0), 0x03);
        assert_eq!(table.sensor_mag_range(4), 0x03);
    }

    #[test]
    fn test_disable_mode_roundtrip_and_erased_default() {
        use barefoc_registers::{
            DISABLE_MODE_BRAKE, DISABLE_MODE_COAST, REG_MOTOR0_DISABLE_MODE,
            REG_MOTOR3_DISABLE_MODE,
        };
        let mut table = ControlTable::new();
        // Factory default is 0 (Coast) for all motor slots.
        for slot in 0..4 {
            assert_eq!(table.disable_mode(slot), DISABLE_MODE_COAST);
        }
        // Round-trip valid values and clamp invalid values to Coast (0).
        table.set_disable_mode(0, DISABLE_MODE_BRAKE);
        table.set_disable_mode(1, DISABLE_MODE_COAST);
        table.set_disable_mode(2, 0x02);
        table.set_disable_mode(3, 0xFF);
        assert_eq!(table.disable_mode(0), DISABLE_MODE_BRAKE);
        assert_eq!(table.disable_mode(1), DISABLE_MODE_COAST);
        assert_eq!(table.disable_mode(2), DISABLE_MODE_COAST);
        assert_eq!(table.disable_mode(3), DISABLE_MODE_COAST);
        assert_eq!(table.read_u8(REG_MOTOR0_DISABLE_MODE), DISABLE_MODE_BRAKE);
        assert_eq!(table.read_u8(REG_MOTOR3_DISABLE_MODE), DISABLE_MODE_COAST);

        // Erased flash (0xFF) safely reads back as Coast (0).
        table.write_u8(REG_MOTOR0_DISABLE_MODE, 0xFF);
        assert_eq!(table.disable_mode(0), DISABLE_MODE_COAST);
        assert_eq!(table.disable_mode(4), DISABLE_MODE_COAST);
    }

    #[test]
    fn test_default_values_and_mode_switching() {
        let mut table = ControlTable::new();
        assert_eq!(table.node_id(), 0x40);
        assert_eq!(table.operating_mode(), OperatingMode::Position);

        // Switch mode at runtime
        table.set_operating_mode(OperatingMode::MultiTurnPosition);
        assert_eq!(table.operating_mode(), OperatingMode::MultiTurnPosition);
        assert_eq!(table.read_u8(REG_OPERATING_MODE), 3);

        // 0xE2 is reserved; 0xE3 defaults to all-independent 1-DOF joints.
        assert_eq!(table.read_u8(0xE2), 0);
        assert_eq!(table.coupling_mask(), 0x00);
    }

    #[test]
    fn test_serialization_roundtrip() {
        let mut table = ControlTable::new();
        table.write_f32(REG_GOAL_POSITION, 1.2345);
        table.write_f32(REG_GOAL_VELOCITY, -10.5);
        table.write_u16(REG_HARDWARE_ERROR_STATUS, 0x1234);

        assert_eq!(table.read_f32(REG_GOAL_POSITION), 1.2345);
        assert_eq!(table.read_f32(REG_GOAL_VELOCITY), -10.5);
        assert_eq!(table.hardware_error_status(), 0x1234);
    }

    #[test]
    fn test_limits_clamping() {
        let mut table = ControlTable::new();
        table.write_f32(REG_MIN_POSITION_LIMIT, -1.0);
        table.write_f32(REG_MAX_POSITION_LIMIT, 2.0);
        table.write_f32(REG_VELOCITY_LIMIT, 10.0);

        // Within limits
        table.set_goal_position(0.5);
        table.enforce_limits();
        assert_eq!(table.goal_position(), 0.5);

        // Exceed max pos
        table.set_goal_position(3.0);
        table.enforce_limits();
        assert_eq!(table.goal_position(), 2.0);
        assert_ne!(table.hardware_error_status() & error_flags::POSITION_LIMIT, 0);

        // Exceed min pos
        table.set_goal_position(-2.5);
        table.enforce_limits();
        assert_eq!(table.goal_position(), -1.0);

        // Velocity clamping
        table.set_goal_velocity(25.0);
        table.enforce_limits();
        assert_eq!(table.goal_velocity(), 10.0);
        assert_ne!(table.hardware_error_status() & error_flags::VELOCITY_LIMIT, 0);
    }

    #[test]
    fn test_error_evaluation_trips() {
        let mut table = ControlTable::new();
        table.set_torque_enable(true);
        assert!(table.torque_enable());

        // Nominal operating condition
        table.evaluate_errors(0.5, 5.0, 45.0);
        assert_eq!(table.hardware_error_status(), 0);
        assert!(table.torque_enable());

        // Overcurrent trip
        table.evaluate_errors(2.0, 5.0, 45.0); // Limit is 1.5A
        assert_ne!(table.hardware_error_status() & error_flags::OVERCURRENT, 0);
        assert!(!table.torque_enable()); // Must disarm into Coast mode

        // Overheating trip
        table.set_torque_enable(true);
        table.evaluate_errors(0.5, 5.0, 80.0); // Limit is 75C
        assert_ne!(table.hardware_error_status() & error_flags::OVERHEAT, 0);
        assert!(!table.torque_enable());

        // Undervoltage flag
        table.evaluate_errors(0.5, 2.5, 45.0); // Min bus is 3.0V
        assert_ne!(table.hardware_error_status() & error_flags::UNDERVOLTAGE, 0);
    }

    #[test]
    fn test_motor_bank_factory_defaults() {
        let table = ControlTable::new();
        for i in 0..4 {
            assert!(table.motor_zero_electric_angle(i).is_nan());
            assert_eq!(table.motor_sensor_direction(i), 0);
            assert_eq!(table.motor_pole_pairs(i), 0);
            assert_eq!(table.motor_phase_resistance(i), 0.0);
            assert_eq!(table.motor_phase_inductance(i), 0.0);
            assert_eq!(table.motor_kv_rating(i), 0.0);
            assert_eq!(table.motor_sensor_type(i), 0);
            assert_eq!(table.motor_voltage_align(i), 0.0);
            assert_eq!(table.motor_homing_offset(i), 0.0);
            assert_eq!(table.motor_current_offset_a(i), 0.0);
        }
    }

    #[test]
    fn test_motor_bank_accessors_and_bounds() {
        let mut table = ControlTable::new();

        // Write unique values to Motor 0..3 within 32-byte slot
        for i in 0..4 {
            let pp = (7 + i) as u16;
            let r = 0.5 + (i as f32) * 0.2;
            let l = 0.0001 * ((i + 1) as f32);
            let kv = 1000.0 + (i as f32) * 200.0;
            let zero = 1.0 + (i as f32) * 0.5;
            let dir = if i % 2 == 0 { 1 } else { 255 };
            let st = (i + 1) as u8;
            let va = 3.0 + (i as f32) * 0.5;
            let ho = -0.5 + (i as f32) * 0.1;
            let ca = 0.01 * ((i + 1) as f32);

            table.set_motor_pole_pairs(i, pp);
            table.set_motor_phase_resistance(i, r);
            table.set_motor_phase_inductance(i, l);
            table.set_motor_kv_rating(i, kv);
            table.set_motor_zero_electric_angle(i, zero);
            table.set_motor_sensor_direction(i, dir);
            table.set_motor_sensor_type(i, st);
            table.set_motor_voltage_align(i, va);
            table.set_motor_homing_offset(i, ho);
            table.set_motor_current_offset_a(i, ca);
        }

        // Verify values and check slot isolation
        for i in 0..4 {
            let pp = (7 + i) as u16;
            let r = 0.5 + (i as f32) * 0.2;
            let l = 0.0001 * ((i + 1) as f32);
            let kv = 1000.0 + (i as f32) * 200.0;
            let zero = 1.0 + (i as f32) * 0.5;
            let dir = if i % 2 == 0 { 1 } else { 255 };
            let st = (i + 1) as u8;
            let va = 3.0 + (i as f32) * 0.5;
            let ho = -0.5 + (i as f32) * 0.1;
            let ca = 0.01 * ((i + 1) as f32);

            assert_eq!(table.motor_pole_pairs(i), pp);
            assert!((table.motor_phase_resistance(i) - r).abs() < 1e-6);
            assert!((table.motor_phase_inductance(i) - l).abs() < 1e-7);
            assert!((table.motor_kv_rating(i) - kv).abs() < 1e-4);
            assert!((table.motor_zero_electric_angle(i) - zero).abs() < 1e-6);
            assert_eq!(table.motor_sensor_direction(i), dir);
            assert_eq!(table.motor_sensor_type(i), st);
            assert!((table.motor_voltage_align(i) - va).abs() < 1e-6);
            assert!((table.motor_homing_offset(i) - ho).abs() < 1e-6);
            assert!((table.motor_current_offset_a(i) - ca).abs() < 1e-6);
        }

        // Out of bounds checking (index 4 and 5)
        assert_eq!(table.motor_pole_pairs(4), 0);
        assert_eq!(table.motor_phase_resistance(4), 0.0);
        assert_eq!(table.motor_phase_inductance(4), 0.0);
        assert_eq!(table.motor_kv_rating(4), 0.0);
        assert!(table.motor_zero_electric_angle(4).is_nan());
        assert_eq!(table.motor_sensor_direction(4), 0);
        assert_eq!(table.motor_sensor_type(4), 0);
        assert_eq!(table.motor_voltage_align(4), 0.0);
        assert_eq!(table.motor_homing_offset(4), 0.0);
        assert_eq!(table.motor_current_offset_a(4), 0.0);
        assert_eq!(table.motor_current_offset_b(4), 0.0);

        // Out of bounds set is a safe no-op
        table.set_motor_pole_pairs(4, 99);
        table.set_motor_phase_resistance(4, 99.0);
        table.set_motor_zero_electric_angle(4, 99.0);
        table.set_motor_sensor_direction(4, 99);
        assert_eq!(table.motor_pole_pairs(4), 0);
    }

    #[test]
    fn test_motor_bank_nan_serialization() {
        let mut table = ControlTable::new();

        // Starts as NaN
        assert!(table.motor_zero_electric_angle(0).is_nan());

        // Set concrete value
        table.set_motor_zero_electric_angle(0, 2.5);
        assert_eq!(table.motor_zero_electric_angle(0), 2.5);

        // Reset back to NaN
        table.set_motor_zero_electric_angle(0, f32::NAN);
        assert!(table.motor_zero_electric_angle(0).is_nan());
    }

    #[test]
    fn test_motor_bank_eeprom_persistence_roundtrip() {
        let mut table = ControlTable::new();
        table.set_motor_pole_pairs(0, 14);
        table.set_motor_phase_resistance(0, 0.35);
        table.set_motor_zero_electric_angle(0, 1.57079);
        table.set_motor_sensor_direction(0, 1);
        table.set_motor_sensor_type(0, 2);

        table.set_motor_pole_pairs(3, 7);
        table.set_motor_phase_resistance(3, 1.2);
        table.set_motor_zero_electric_angle(3, -2.1);
        table.set_motor_sensor_direction(3, 255);

        let saved = *table.eeprom_bytes();

        let mut restored = ControlTable::empty();
        restored.eeprom_bytes_mut().copy_from_slice(&saved);

        assert_eq!(restored.motor_pole_pairs(0), 14);
        assert!((restored.motor_phase_resistance(0) - 0.35).abs() < 1e-6);
        assert!((restored.motor_zero_electric_angle(0) - 1.57079).abs() < 1e-5);
        assert_eq!(restored.motor_sensor_direction(0), 1);
        assert_eq!(restored.motor_sensor_type(0), 2);

        assert_eq!(restored.motor_pole_pairs(3), 7);
        assert!((restored.motor_phase_resistance(3) - 1.2).abs() < 1e-6);
        assert!((restored.motor_zero_electric_angle(3) - -2.1).abs() < 1e-5);
        assert_eq!(restored.motor_sensor_direction(3), 255);
    }

    #[test]
    fn test_universal_control_table_extensions_and_bootloader_tokens() {
        // 1. Verify register offset assignments
        assert_eq!(REG_NODE_ID, 0x06);
        assert_eq!(NODE_ID, 0x06);
        assert_eq!(ControlTable::NODE_ID, 0x06);

        assert_eq!(REG_CMD_REBOOT_BOOTLOADER, 0x0B);
        assert_eq!(ControlTable::CMD_REBOOT_BOOTLOADER, 0x0B);

        assert_eq!(REG_CMD_RUN_CALIBRATION, 0x0C);
        assert_eq!(ControlTable::CMD_RUN_CALIBRATION, 0x0C);

        assert_eq!(REG_CALIBRATION_VOLTAGE, 0x24);
        assert_eq!(ControlTable::CALIBRATION_VOLTAGE, 0x24);

        assert_eq!(REG_CALIBRATION_VALID, 0x28);
        assert_eq!(ControlTable::CALIBRATION_VALID, 0x28);

        assert_eq!(REG_KP_VELOCITY, 0x48);
        assert_eq!(ControlTable::KP_VELOCITY, 0x48);

        // 2. Default values
        let mut table = ControlTable::new();
        assert_eq!(table.node_id(), 0x40);
        assert_eq!(table.read_u8(REG_NODE_ID), 0x40);
        assert_eq!(table.calibration_voltage(), 1.5);
        assert!(!table.is_calibration_valid());
        assert!(!table.is_reboot_bootloader_requested());
        assert!(!table.is_calibration_requested());

        // 3. Node ID modification
        table.set_node_id(0x28);
        assert_eq!(table.node_id(), 0x28);
        assert_eq!(table.read_u8(REG_NODE_ID), 0x28);

        // 4. Remote bootloader invocation via Register 0x0B
        table.write_u8(REG_CMD_REBOOT_BOOTLOADER, CMD_BOOTLOADER_REBOOT);
        assert!(table.is_reboot_bootloader_requested());
        assert!(table.check_and_clear_reboot_bootloader());
        assert!(!table.is_reboot_bootloader_requested());
        assert_eq!(table.read_u8(REG_CMD_REBOOT_BOOTLOADER), 0);

        // 5. Cross-reset RAM mailbox token
        assert_eq!(CROSS_RESET_MAILBOX_TOKEN, 0x5984_E3FA_6CA1_589B);
        assert_eq!(BAREBOOT_MAILBOX_TOKEN, 0x5984_E3FA_6CA1_589B);
        let mut mailbox_buf = [0u64; 2];
        let mailbox_ptr = mailbox_buf.as_mut_ptr() as usize;
        unsafe {
            set_ram_mailbox_token(mailbox_ptr);
        }
        assert_eq!(mailbox_buf[0], 0x5984_E3FA_6CA1_589B);

        // 6. Calibration commands and voltage clamps
        table.request_calibration();
        assert!(table.is_calibration_requested());
        assert!(table.check_and_clear_calibration_request());
        assert!(!table.is_calibration_requested());

        table.set_calibration_voltage(2.2);
        assert!((table.calibration_voltage() - 2.2).abs() < 1e-6);
        assert!((table.read_f32(REG_CALIBRATION_VOLTAGE) - 2.2).abs() < 1e-6);

        table.set_calibration_valid(true);
        assert!(table.is_calibration_valid());
        assert_eq!(table.read_u8(REG_CALIBRATION_VALID), 1);

        // 7. Velocity gain direct update at 0x48
        table.set_vel_p_gain(4.25);
        assert!((table.vel_p_gain() - 4.25).abs() < 1e-6);
        assert!((table.read_f32(REG_KP_VELOCITY) - 4.25).abs() < 1e-6);
        assert!((table.read_f32(REG_VEL_P_GAIN) - 4.25).abs() < 1e-6);

        // 8. Offset bounds clamping
        assert_eq!(table.read_u8(CONTROL_TABLE_SIZE + 10), 0);
        table.write_u8(CONTROL_TABLE_SIZE + 10, 0xFF); // Safe out of bounds write
    }

    #[test]
    fn test_thermal_register_offsets_and_aliases() {
        // Legacy aliases preserve the canonical offsets.
        assert_eq!(REG_PRESENT_TEMP_MOSFET, 0x142);
        assert_eq!(REG_PRESENT_TEMP_MOSFET, REG_PRESENT_TEMPERATURE);
        assert_eq!(REG_TEMP_LIMIT_MOSFET, 0x100);
        assert_eq!(REG_TEMP_LIMIT_MOSFET, REG_TEMPERATURE_LIMIT);

        // New zones occupy the previously unallocated RAM tail.
        assert_eq!(REG_PRESENT_TEMP_MCU, 0x16A);
        assert_eq!(REG_PRESENT_TEMP_MOTOR, 0x16E);
        assert_eq!(REG_TEMP_LIMIT_MCU, 0x172);
        assert_eq!(REG_TEMP_LIMIT_MOTOR, 0x176);
        assert_eq!(REG_THERMAL_RESERVED_START, 0x17A);
        assert_eq!(REG_THERMAL_RESERVED_END, 0x17F);
        assert!(REG_TEMP_LIMIT_MOTOR + 4 <= CONTROL_TABLE_SIZE);
        assert_eq!(REG_TEMP_LIMIT_MOTOR + 4, REG_THERMAL_RESERVED_START);

        // Zone metadata maps to the same offsets and error bits.
        assert_eq!(ThermalZone::MOSFET.present_register(), 0x142);
        assert_eq!(ThermalZone::MCU.present_register(), 0x16A);
        assert_eq!(ThermalZone::MOTOR.present_register(), 0x16E);
        assert_eq!(ThermalZone::MOSFET.limit_register(), 0x100);
        assert_eq!(ThermalZone::MCU.limit_register(), 0x172);
        assert_eq!(ThermalZone::MOTOR.limit_register(), 0x176);
        assert_eq!(error_flags::OVERHEAT_MOSFET, 1 << 8);
        assert_eq!(error_flags::OVERHEAT_MOTOR, 1 << 9);
        assert_eq!(error_flags::OVERHEAT_MCU, 1 << 10);
        assert_eq!(ThermalZone::MOSFET.error_flag(), error_flags::OVERHEAT_MOSFET);
        assert_eq!(ThermalZone::MCU.error_flag(), error_flags::OVERHEAT_MCU);
        assert_eq!(ThermalZone::MOTOR.error_flag(), error_flags::OVERHEAT_MOTOR);
    }

    #[test]
    fn test_thermal_nan_defaults_aliases_and_independent_limits() {
        let mut table = ControlTable::new();

        // Unequipped zones report NAN; the legacy u16 channel defaults to 0.
        assert!(table.present_temp_mcu().is_nan());
        assert!(table.present_temp_motor().is_nan());
        assert_eq!(table.present_temp_mosfet(), 0.0);
        assert_eq!(table.present_temp_mosfet(), table.present_temperature());
        assert_eq!(table.temp_limit_mosfet(), table.temperature_limit());

        // Legacy write is visible through the MOSFET alias.
        table.write_u16(REG_PRESENT_TEMPERATURE, 42);
        assert_eq!(table.present_temp_mosfet(), 42.0);
        table.set_present_temp_mosfet(55.9);
        assert_eq!(table.read_u16(REG_PRESENT_TEMPERATURE), 55);

        // New zones are independent f32 registers.
        table.set_present_temp_mcu(61.25);
        table.set_present_temp_motor(48.75);
        assert_eq!(table.present_temp_mcu(), 61.25);
        assert_eq!(table.present_temp_motor(), 48.75);
        assert_eq!(table.present_temp_mosfet(), 55.0);

        // MCU limit writes do not disturb the legacy or motor limit.
        table.set_temp_limit_mcu(85.0);
        assert_eq!(table.temp_limit_mcu(), 85.0);
        assert_eq!(table.temp_limit_mosfet(), 75.0);
        assert_eq!(table.temp_limit_motor(), 75.0);
        table.set_temp_limit_motor(90.0);
        assert_eq!(table.read_f32(REG_TEMPERATURE_LIMIT), 75.0);
        assert_eq!(table.temp_limit_motor(), 90.0);
    }

    #[test]
    fn test_each_thermal_zone_trips_independently() {
        for (zone, hot, flag) in [
            (ThermalZone::MOSFET, 80.0, error_flags::OVERHEAT_MOSFET),
            (ThermalZone::MCU, 80.0, error_flags::OVERHEAT_MCU),
            (ThermalZone::MOTOR, 80.0, error_flags::OVERHEAT_MOTOR),
        ] {
            let mut table = ControlTable::new();
            table.set_torque_enable(true);
            let readings = match zone {
                ThermalZone::MOSFET => ThermalReadings {
                    mosfet: hot,
                    ..ThermalReadings::unequipped()
                },
                ThermalZone::MCU => ThermalReadings {
                    mcu: hot,
                    ..ThermalReadings::unequipped()
                },
                ThermalZone::MOTOR => ThermalReadings {
                    motor: hot,
                    ..ThermalReadings::unequipped()
                },
            };

            table.evaluate_errors_zones(0.5, 5.0, readings);

            assert_ne!(table.hardware_error_status() & flag, 0);
            assert_ne!(table.hardware_error_status() & error_flags::OVERHEAT, 0);
            assert!(!table.torque_enable());

            // Other zones stay clear.
            for other in [ThermalZone::MOSFET, ThermalZone::MCU, ThermalZone::MOTOR] {
                if other != zone {
                    assert_eq!(table.hardware_error_status() & other.error_flag(), 0);
                }
            }
        }
    }

    #[test]
    fn test_multiple_zones_and_nan_samples() {
        let mut table = ControlTable::new();
        table.set_torque_enable(true);
        table.evaluate_errors_zones(
            0.5,
            5.0,
            ThermalReadings {
                mosfet: 80.0,
                mcu: 95.0,
                motor: f32::NAN,
            },
        );
        let status = table.hardware_error_status();
        assert_ne!(status & error_flags::OVERHEAT_MOSFET, 0);
        assert_ne!(status & error_flags::OVERHEAT_MCU, 0);
        assert_eq!(status & error_flags::OVERHEAT_MOTOR, 0);
        assert_ne!(status & error_flags::OVERHEAT, 0);
        assert!(!table.torque_enable());

        // All zones unequipped (NAN) must not trip any flag.
        let mut cold = ControlTable::new();
        cold.set_torque_enable(true);
        cold.evaluate_errors_zones(0.5, 5.0, ThermalReadings::unequipped());
        assert_eq!(cold.hardware_error_status(), 0);
        assert!(cold.torque_enable());
    }

    #[test]
    fn test_legacy_evaluate_errors_wrapper_treats_temp_as_mosfet() {
        let mut table = ControlTable::new();
        table.set_torque_enable(true);
        table.evaluate_errors(0.5, 5.0, 80.0);

        let status = table.hardware_error_status();
        assert_ne!(status & error_flags::OVERHEAT, 0);
        assert_ne!(status & error_flags::OVERHEAT_MOSFET, 0);
        assert_eq!(status & error_flags::OVERHEAT_MCU, 0);
        assert_eq!(status & error_flags::OVERHEAT_MOTOR, 0);
        assert!(!table.torque_enable());

        // The legacy overcurrent and bus-voltage checks remain intact.
        let mut table = ControlTable::new();
        table.evaluate_errors(2.0, 2.5, 45.0);
        let status = table.hardware_error_status();
        assert_ne!(status & error_flags::OVERCURRENT, 0);
        assert_ne!(status & error_flags::UNDERVOLTAGE, 0);
        assert_eq!(status & error_flags::OVERHEAT, 0);
    }

    // -----------------------------------------------------------------------
    // extended-telemetry-controls tests (tasks 1.1, 1.2, 2.1, 2.2, 3.1..3.4)
    // -----------------------------------------------------------------------

    #[test]
    fn test_extended_register_offsets_widths_and_alignment() {
        // Canonical allocation from design.md Decision 2.
        let expected: &[(usize, usize)] = &[
            (REG_HARDWARE_CAPABILITIES, 0x1F8),
            (REG_PRESENT_BUS_CURRENT, 0x180),
            (REG_PRESENT_BUS_POWER, 0x184),
            (REG_ACCUMULATED_ENERGY, 0x188),
            (REG_FOC_IQ_MEASURED, 0x18C),
            (REG_FOC_ID_MEASURED, 0x190),
            (REG_MODULATION_INDEX, 0x194),
            (REG_BRAKE_CHOPPER_DUTY, 0x198),
            (REG_PRESENT_TORQUE, 0x19C),
            (REG_PRESENT_ACCELERATION, 0x1A0),
            (REG_TRACKING_ERROR, 0x1A4),
            (REG_GEAR_DEFLECTION, 0x1A8),
            (REG_GOAL_TORQUE_FF, 0x1AC),
            (REG_IMPEDANCE_KP, 0x1B0),
            (REG_IMPEDANCE_KD, 0x1B4),
            (REG_MAG_FIELD_MAGNITUDE, 0x1B8),
            (REG_MAG_STATUS_FLAGS, 0x1BC),
            (REG_SENSOR_CRC_ERRORS, 0x1BE),
            (REG_WATCHDOG_TIMEOUT_MS, 0x1C0),
            (REG_WATCHDOG_TIME_LEFT_MS, 0x1C2),
            (REG_TRAJECTORY_STATUS, 0x1C4),
            (REG_IN_POSITION_BAND, 0x1C8),
            (REG_POSITION_DEADBAND, 0x1CC),
            (REG_LOOP_TIME_US, 0x1D0),
            (REG_MAX_LOOP_JITTER_US, 0x1D2),
            (REG_CPU_LOAD_PCT, 0x1D4),
            (REG_HARDWARE_ERROR_STATUS_EXT, 0x1D8),
            (REG_TOTAL_OPERATING_HOURS, 0x1DC),
            (REG_TOTAL_REVOLUTIONS, 0x1E0),
            (REG_FAULT_HISTORY, 0x1E8),
            (REG_FAULT_HISTORY_END, 0x1F8),
        ];
        for &(actual, want) in expected {
            assert_eq!(actual, want);
        }

        // Every new register fits inside the expanded table.
        assert!(REG_FAULT_HISTORY_END <= CONTROL_TABLE_SIZE);
        assert_eq!(REG_FAULT_HISTORY_END - REG_FAULT_HISTORY, 16);
        assert_eq!(FAULT_HISTORY_SLOTS * FAULT_RECORD_SIZE, 16);

        // 32/64-bit channels are naturally aligned.
        for off in [
            REG_HARDWARE_CAPABILITIES,
            REG_PRESENT_BUS_CURRENT,
            REG_PRESENT_BUS_POWER,
            REG_ACCUMULATED_ENERGY,
            REG_FOC_IQ_MEASURED,
            REG_FOC_ID_MEASURED,
            REG_MODULATION_INDEX,
            REG_PRESENT_TORQUE,
            REG_PRESENT_ACCELERATION,
            REG_TRACKING_ERROR,
            REG_GEAR_DEFLECTION,
            REG_GOAL_TORQUE_FF,
            REG_IMPEDANCE_KP,
            REG_IMPEDANCE_KD,
            REG_MAG_FIELD_MAGNITUDE,
            REG_IN_POSITION_BAND,
            REG_POSITION_DEADBAND,
            REG_HARDWARE_ERROR_STATUS_EXT,
            REG_TOTAL_OPERATING_HOURS,
        ] {
            assert_eq!(off % 4, 0, "register 0x{off:03X} must be 32-bit aligned");
        }
        assert_eq!(REG_TOTAL_REVOLUTIONS % 8, 0, "f64 channel must be 64-bit aligned");
        for off in [
            REG_SENSOR_CRC_ERRORS,
            REG_WATCHDOG_TIMEOUT_MS,
            REG_WATCHDOG_TIME_LEFT_MS,
            REG_LOOP_TIME_US,
            REG_MAX_LOOP_JITTER_US,
        ] {
            assert_eq!(off % 2, 0, "u16 channel 0x{off:03X} must be 16-bit aligned");
        }

        // Reserved gaps stay reserved.
        assert_eq!(REG_THERMAL_RESERVED_START, 0x17A);
        assert_eq!(REG_THERMAL_RESERVED_END, 0x17F);
    }

    #[test]
    fn test_legacy_offsets_stable_after_expansion() {
        // Every legacy offset, including change 1's thermal registers, is intact.
        assert_eq!(REG_MODEL_NUMBER, 0x00);
        assert_eq!(REG_HARDWARE_UID, 0x304);
        assert_eq!(REG_BOARD_NODE_ID, 0x10);
        assert_eq!(REG_BOARD_NAME, 0x11);
        assert_eq!(REG_LED, 0x120);
        assert_eq!(REG_STATUS_RETURN_LEVEL, 0x121);
        assert_eq!(REG_REBOOT_CMD, 0x122);
        assert_eq!(REG_SAVE_CONFIG_CMD, 0x123);
        assert_eq!(REG_PROFILE_VELOCITY, 0x124);
        assert_eq!(REG_PROFILE_ACCELERATION, 0x128);
        assert_eq!(REG_TORQUE_ENABLE, 0x12C);
        assert_eq!(REG_OPERATING_MODE, 0x12D);
        assert_eq!(REG_GOAL_POSITION, 0x130);
        assert_eq!(REG_GOAL_VELOCITY, 0x134);
        assert_eq!(REG_GOAL_CURRENT, 0x138);
        assert_eq!(REG_GOAL_VOLTAGE, 0x13C);
        assert_eq!(REG_HARDWARE_ERROR_STATUS, 0x140);
        assert_eq!(REG_PRESENT_TEMPERATURE, 0x142);
        assert_eq!(REG_PRESENT_POSITION, 0x144);
        assert_eq!(REG_PRESENT_BUS_VOLTAGE, 0x154);
        assert_eq!(REG_MULTI_TURN_REVOLUTIONS, 0x162);
        assert_eq!(REG_MULTI_TURN_ANGLE, 0x166);
        assert_eq!(REG_PRESENT_TEMP_MCU, 0x16A);
        assert_eq!(REG_PRESENT_TEMP_MOTOR, 0x16E);
        assert_eq!(REG_TEMP_LIMIT_MCU, 0x172);
        assert_eq!(REG_TEMP_LIMIT_MOTOR, 0x176);

        // Writing a new telemetry register must not disturb a legacy neighbour.
        let mut table = ControlTable::new();
        table.write_f32(REG_PRESENT_BUS_VOLTAGE, 12.0);
        table.write_f32(REG_PRESENT_TEMP_MCU, 44.0);
        table.set_present_bus_current(1.25);
        assert_eq!(table.read_f32(REG_PRESENT_BUS_VOLTAGE), 12.0);
        assert_eq!(table.present_temp_mcu(), 44.0);
    }

    #[test]
    fn test_unequipped_channels_default_nan_or_zero() {
        let table = ControlTable::new();
        for value in [
            table.present_bus_current(),
            table.present_bus_power(),
            table.accumulated_energy(),
            table.foc_iq_measured(),
            table.foc_id_measured(),
            table.modulation_index(),
            table.present_torque(),
            table.present_acceleration(),
            table.tracking_error(),
            table.gear_deflection(),
            table.goal_torque_ff(),
            table.impedance_kp(),
            table.impedance_kd(),
            table.mag_field_magnitude(),
            table.in_position_band(),
            table.position_deadband(),
            table.total_operating_hours(),
        ] {
            assert!(value.is_nan(), "float channel must default to NAN");
        }
        assert!(table.total_revolutions().is_nan());
        assert_eq!(table.brake_chopper_duty(), 0);
        assert_eq!(table.mag_status_flags(), 0);
        assert_eq!(table.sensor_crc_errors(), 0);
        assert_eq!(table.watchdog_timeout_ms(), 0);
        assert_eq!(table.watchdog_time_left_ms(), 0);
        assert_eq!(table.trajectory_status(), 0);
        assert_eq!(table.loop_time_us(), 0);
        assert_eq!(table.max_loop_jitter_us(), 0);
        assert_eq!(table.cpu_load_pct(), 0);
        assert_eq!(table.hardware_error_status_ext(), 0);
        assert_eq!(table.hardware_capabilities(), 0);
        for i in 0..FAULT_HISTORY_SLOTS {
            assert_eq!(table.fault_record(i), Some(FaultRecord { code: 0, zone: 0, timestamp_ms: 0 }));
        }
    }

    #[test]
    fn test_capability_bitmask_bits_and_firmware_publish() {
        let bits = [
            capabilities::CURRENT_SENSE,
            capabilities::DUAL_ENCODER,
            capabilities::TEMPERATURE,
            capabilities::BRAKE_CHOPPER,
            capabilities::MAGNETIC_DIAGNOSTICS,
            capabilities::POWER_TELEMETRY,
            capabilities::WATCHDOG,
            capabilities::RTOS_PROFILING,
        ];
        assert_eq!(capabilities::CURRENT_SENSE, 1 << 0);
        assert_eq!(capabilities::DUAL_ENCODER, 1 << 1);
        assert_eq!(capabilities::TEMPERATURE, 1 << 2);
        assert_eq!(capabilities::BRAKE_CHOPPER, 1 << 3);
        assert_eq!(capabilities::MAGNETIC_DIAGNOSTICS, 1 << 4);

        let mut table = ControlTable::new();
        let mut mask = 0u32;
        for bit in bits {
            mask |= bit;
            table.set_hardware_capabilities(mask);
            assert!(table.has_capability(bit));
        }
        assert_eq!(table.hardware_capabilities(), mask);
        assert_eq!(table.read_u32(REG_HARDWARE_CAPABILITIES), mask);
        // Unequipped bit stays clear.
        assert!(!table.has_capability(1 << 31));

        // RO access is a profile concern (bus writes rejected); the accessor
        // still permits firmware publication via set_hardware_capabilities.
        table.set_hardware_capabilities(0);
        assert_eq!(table.hardware_capabilities(), 0);
    }

    #[test]
    fn test_capability_mask_does_not_overlap_board_name() {
        const BOARD_NAME_END: usize = REG_BOARD_NAME + 15; // 0x11..0x1F
        assert_eq!(BOARD_NAME_END, 0x20);
        assert!(
            REG_HARDWARE_CAPABILITIES >= BOARD_NAME_END,
            "capability mask at 0x{:03X} overlaps BoardName 0x{:02X}..0x{:02X}",
            REG_HARDWARE_CAPABILITIES,
            REG_BOARD_NAME,
            BOARD_NAME_END - 1
        );
        assert_eq!(REG_HARDWARE_CAPABILITIES, 0x1F8);
        assert_eq!(REG_HARDWARE_CAPABILITIES % 4, 0);
        assert_eq!(REG_HARDWARE_CAPABILITIES + 4, CONTROL_TABLE_SIZE - 4);
        assert!(
            REG_HARDWARE_CAPABILITIES >= REG_FAULT_HISTORY_END,
            "capability mask must not overlap the fault-history FIFO"
        );

        let mut table = ControlTable::new();
        let mask = capabilities::DUAL_ENCODER
            | capabilities::TEMPERATURE
            | capabilities::POWER_TELEMETRY;
        table.set_hardware_capabilities(mask);
        let before = table.hardware_capabilities();

        // A full-length (15-byte) board name must leave the mask intact.
        table.set_board_name("a_very_long_board_name_exceeding_15");
        assert_eq!(table.board_name().len(), 15);
        assert_eq!(table.hardware_capabilities(), before);
        assert_eq!(table.read_u32(REG_HARDWARE_CAPABILITIES), mask);
    }

    #[test]
    fn test_extended_error_flags_do_not_disturb_legacy_word() {
        assert_eq!(error_flags_ext::STALL_DETECTED, 1 << 16);
        assert_eq!(error_flags_ext::BUS_WATCHDOG, 1 << 17);
        assert_eq!(error_flags_ext::SENSOR_LOSS, 1 << 18);
        assert_eq!(error_flags_ext::MAGNET_FAULT, 1 << 19);
        assert_eq!(error_flags_ext::PHASE_OPEN, 1 << 20);

        let mut table = ControlTable::new();
        table.set_hardware_error_status(0x07FF); // all legacy bits 0..10
        table.set_error_flag_ext(error_flags_ext::STALL_DETECTED);
        assert_eq!(table.read_u16(REG_HARDWARE_ERROR_STATUS), 0x07FF);
        assert_eq!(table.hardware_error_status_ext(), 1 << 16);

        for flag in [
            error_flags_ext::BUS_WATCHDOG,
            error_flags_ext::SENSOR_LOSS,
            error_flags_ext::MAGNET_FAULT,
            error_flags_ext::PHASE_OPEN,
        ] {
            table.set_error_flag_ext(flag);
            assert_eq!(table.hardware_error_status_ext() & flag, flag);
        }
        assert_eq!(table.hardware_error_status(), 0x07FF);
        assert_eq!(table.read_u16(REG_HARDWARE_ERROR_STATUS), 0x07FF);

        table.clear_error_flag_ext(error_flags_ext::STALL_DETECTED);
        assert_eq!(table.hardware_error_status_ext() & error_flags_ext::STALL_DETECTED, 0);
        assert_eq!(table.hardware_error_status(), 0x07FF);
    }

    #[test]
    fn test_power_energy_accessors_and_accumulation() {
        let mut table = ControlTable::new();
        table.set_present_bus_current(1.5);
        table.set_present_bus_power(7.5);
        table.set_foc_iq_measured(1.2);
        table.set_foc_id_measured(-0.3);
        table.set_modulation_index(0.8);
        table.set_brake_chopper_duty(180);
        assert_eq!(table.present_bus_current(), 1.5);
        assert_eq!(table.present_bus_power(), 7.5);
        assert_eq!(table.foc_iq_measured(), 1.2);
        assert_eq!(table.foc_id_measured(), -0.3);
        assert_eq!(table.modulation_index(), 0.8);
        assert_eq!(table.brake_chopper_duty(), 180);
        assert_eq!(table.read_f32(REG_PRESENT_BUS_CURRENT), 1.5);
        assert_eq!(table.read_u8(REG_BRAKE_CHOPPER_DUTY), 180);

        // 100 W for 36 s == 1 W·h. First sample starts from the NAN sentinel.
        table.accumulate_energy(100.0, 36.0);
        assert!((table.accumulated_energy() - 1.0).abs() < 1e-6);
        table.accumulate_energy(0.0, 10.0);
        assert!((table.accumulated_energy() - 1.0).abs() < 1e-6);

        // Regeneration cannot drive the odometer negative.
        let mut regen = ControlTable::new();
        regen.accumulate_energy(-50.0, 36.0);
        assert_eq!(regen.accumulated_energy(), 0.0);
    }

    #[test]
    fn test_dynamics_impedance_accessors() {
        let mut table = ControlTable::new();
        table.set_present_torque(0.25);
        table.set_present_acceleration(12.5);
        table.set_tracking_error(-0.01);
        table.set_gear_deflection(0.003);
        table.set_goal_torque_ff(0.4);
        table.set_impedance_kp(3.0);
        table.set_impedance_kd(0.15);
        assert_eq!(table.present_torque(), 0.25);
        assert_eq!(table.present_acceleration(), 12.5);
        assert_eq!(table.tracking_error(), -0.01);
        assert_eq!(table.gear_deflection(), 0.003);
        assert_eq!(table.goal_torque_ff(), 0.4);
        assert_eq!(table.impedance_kp(), 3.0);
        assert_eq!(table.impedance_kd(), 0.15);
        assert_eq!(table.read_f32(REG_GEAR_DEFLECTION), 0.003);
        assert_eq!(table.read_f32(REG_GOAL_TORQUE_FF), 0.4);
    }

    #[test]
    fn test_sensor_diagnostics_and_magnet_fault() {
        let mut table = ControlTable::new();
        table.set_mag_field_magnitude(42.5);
        table.set_mag_status_flags(0x01);
        table.record_crc_error();
        table.record_crc_error();
        assert_eq!(table.mag_field_magnitude(), 42.5);
        assert_eq!(table.mag_status_flags(), 0x01);
        assert_eq!(table.sensor_crc_errors(), 2);

        table.set_magnet_fault(0x80);
        assert_eq!(table.mag_status_flags(), 0x81);
        assert_eq!(table.hardware_error_status_ext() & error_flags_ext::MAGNET_FAULT,
                   error_flags_ext::MAGNET_FAULT);

        // Counter saturates at u16::MAX.
        table.set_sensor_crc_errors(u16::MAX);
        table.record_crc_error();
        assert_eq!(table.sensor_crc_errors(), u16::MAX);
    }

    #[test]
    fn test_watchdog_expiry_disarms_torque() {
        let mut table = ControlTable::new();
        table.set_torque_enable(true);
        table.set_watchdog_timeout_ms(100);
        table.feed_watchdog();
        assert_eq!(table.watchdog_time_left_ms(), 100);
        assert!(!table.tick_watchdog(40));
        assert_eq!(table.watchdog_time_left_ms(), 60);
        assert!(table.torque_enable());

        assert!(table.tick_watchdog(60));
        assert_eq!(table.watchdog_time_left_ms(), 0);
        assert!(!table.torque_enable());
        assert_eq!(table.hardware_error_status_ext() & error_flags_ext::BUS_WATCHDOG,
                   error_flags_ext::BUS_WATCHDOG);

        // Legacy 16-bit status is untouched by the watchdog.
        assert_eq!(table.hardware_error_status(), 0);

        // Disabled watchdog (timeout 0) never expires.
        let mut disabled = ControlTable::new();
        disabled.set_torque_enable(true);
        assert!(!disabled.tick_watchdog(5000));
        assert!(disabled.torque_enable());
    }

    #[test]
    fn test_trajectory_band_and_profiling() {
        let mut table = ControlTable::new();
        table.set_trajectory_status(3);
        table.set_position_deadband(0.05);
        table.update_tracking(1.0, 0.97, -1.0);
        assert_eq!(table.trajectory_status(), 3);
        assert!((table.tracking_error() - 0.03).abs() < 1e-6);
        assert_eq!(table.in_position_band(), 1.0);
        table.update_tracking(1.0, 0.5, -1.0);
        assert_eq!(table.in_position_band(), 0.0);

        table.set_loop_time_us(45);
        table.set_max_loop_jitter_us(7);
        table.set_cpu_load_pct(250);
        assert_eq!(table.loop_time_us(), 45);
        assert_eq!(table.max_loop_jitter_us(), 7);
        assert_eq!(table.cpu_load_pct(), 100);
        assert_eq!(table.read_u16(REG_LOOP_TIME_US), 45);
        assert_eq!(table.read_u16(REG_MAX_LOOP_JITTER_US), 7);
    }

    #[test]
    fn test_fault_history_wraparound_and_bounds() {
        let mut table = ControlTable::new();
        for i in 0..FAULT_HISTORY_SLOTS {
            table.push_fault_record(FaultRecord {
                code: (i + 1) as u8,
                zone: 0x10,
                timestamp_ms: (100 * (i + 1)) as u16,
            });
        }
        assert_eq!(table.fault_history_head(), 0);
        for i in 0..FAULT_HISTORY_SLOTS {
            let rec = table.fault_record(i).unwrap();
            assert_eq!(rec.code, (i + 1) as u8);
            assert_eq!(rec.timestamp_ms, (100 * (i + 1)) as u16);
        }

        let before = *table.as_bytes();
        table.push_fault_record(FaultRecord { code: 99, zone: 0x20, timestamp_ms: 500 });
        assert_eq!(table.fault_record(0).unwrap().code, 99);
        assert_eq!(table.fault_record(1).unwrap().code, 2);
        assert_eq!(table.fault_record(3).unwrap().code, 4);

        // No byte outside the 16-byte FIFO window moved.
        for i in 0..CONTROL_TABLE_SIZE {
            if !(REG_FAULT_HISTORY..REG_FAULT_HISTORY_END).contains(&i) {
                assert_eq!(table.as_bytes()[i], before[i], "byte 0x{i:03X} outside FIFO moved");
            }
        }
        // FIFO bytes beyond the four records (0x1F8..0x1FF) also unchanged.
        for i in REG_FAULT_HISTORY_END..CONTROL_TABLE_SIZE {
            assert_eq!(table.as_bytes()[i], before[i]);
        }

        assert_eq!(table.fault_record(FAULT_HISTORY_SLOTS), None);
        assert_eq!(FaultRecord::from_bytes([7, 8, 0x34, 0x12]).timestamp_ms, 0x1234);
        assert_eq!(FaultRecord { code: 7, zone: 8, timestamp_ms: 0x1234 }.to_bytes(), [7, 8, 0x34, 0x12]);
    }

    #[test]
    fn test_total_hours_and_revolutions_f64_odometer() {
        let mut table = ControlTable::new();
        table.accumulate_operating_hours(3600.0);
        assert!((table.total_operating_hours() - 1.0).abs() < 1e-6);
        table.accumulate_revolutions(1234.5);
        assert!((table.total_revolutions() - 1234.5).abs() < 1e-9);
        table.accumulate_revolutions(-234.5);
        assert!((table.total_revolutions() - 1000.0).abs() < 1e-9);
        assert_eq!(table.read_f64(REG_TOTAL_REVOLUTIONS), 1000.0);

        // Out-of-range f64 access is a safe zero/no-op.
        table.write_f64(CONTROL_TABLE_SIZE, 1.0);
        assert_eq!(table.read_f64(CONTROL_TABLE_SIZE), 0.0);
    }

    #[test]
    fn test_sensor_bus_and_config_eeprom_persistence() {
        let mut table = ControlTable::new();
        assert_eq!(table.sensor_bus_freq_hz(), 400_000);
        assert_eq!(table.sensor_range(), 1);
        assert_eq!(table.sensor_averaging(), 0);
        assert!(!table.sensor_crc_enable());

        table.set_sensor_bus_freq_hz(400_000);
        table.set_sensor_range(0);
        table.set_sensor_averaging(3);
        table.set_sensor_crc_enable(true);
        table.set_sensor_tempco(1);
        table.set_sensor_read_mode(1);
        table.set_sensor_gain_channel(2);
        table.set_sensor_gain(0xA5);
        table.set_sensor_offset_1(-12);
        table.set_sensor_offset_2(18);

        let saved_eeprom = *table.eeprom_bytes();
        let mut restored = ControlTable::new();
        restored.eeprom_bytes_mut().copy_from_slice(&saved_eeprom);

        assert_eq!(restored.sensor_bus_freq_hz(), 400_000);
        assert_eq!(restored.sensor_range(), 0);
        assert_eq!(restored.sensor_averaging(), 3);
        assert!(restored.sensor_crc_enable());
        assert_eq!(restored.sensor_tempco(), 1);
        assert_eq!(restored.sensor_read_mode(), 1);
        assert_eq!(restored.sensor_gain_channel(), 2);
        assert_eq!(restored.sensor_gain(), 0xA5);
        assert_eq!(restored.sensor_offset_1(), -12);
        assert_eq!(restored.sensor_offset_2(), 18);
    }

    #[test]
    fn test_coupling_mask_register_roundtrip_and_clamping() {
        let mut table = ControlTable::new();
        assert_eq!(REG_COUPLING_MASK, 0xE3);
        assert_eq!(table.coupling_mask(), 0x00);

        for mask in [0x01u8, 0x02, 0x03, 0x04, 0x08, 0x10, 0x14, 0x20, 0x28] {
            table.set_coupling_mask(mask);
            assert_eq!(table.coupling_mask(), mask);
            assert_eq!(table.read_u8(REG_COUPLING_MASK), mask);
        }

        // Overlapping pairs are cleared in priority order.
        table.set_coupling_mask(0x05);
        assert_eq!(table.coupling_mask(), 0x01);
        table.set_coupling_mask(0x06);
        assert_eq!(table.coupling_mask(), 0x02);
        table.set_coupling_mask(0x07);
        assert_eq!(table.coupling_mask(), 0x03);
        table.set_coupling_mask(0x09);
        assert_eq!(table.coupling_mask(), 0x01);
        table.set_coupling_mask(0x30);
        assert_eq!(table.coupling_mask(), 0x10);
        // Bits outside 0x3F are ignored.
        table.set_coupling_mask(0xC0);
        assert_eq!(table.coupling_mask(), 0x00);
    }

    #[test]
    fn test_reserved_0xe2_untouched_by_coupling_writes() {
        let mut table = ControlTable::new();
        assert_eq!(table.read_u8(0xE2), 0);

        table.set_coupling_mask(0x03);
        assert_eq!(table.read_u8(0xE2), 0);
        assert_eq!(table.read_u8(REG_COUPLING_MASK), 0x03);

        table.load_factory_defaults();
        assert_eq!(table.read_u8(0xE2), 0);
        assert_eq!(table.coupling_mask(), 0x00);
    }

    #[test]
    fn test_per_slot_sensor_type_and_bus_addr_eeprom_persistence() {
        let mut table = ControlTable::new();
        table.set_sensor_type(0, SensorType::Tmag5273);
        table.set_sensor_bus_addr(0, 0x35);
        table.set_sensor_type(1, SensorType::Mt6701);
        table.set_sensor_bus_addr(1, 1);
        table.set_sensor_type(2, SensorType::As5048a);
        table.set_sensor_bus_addr(2, 2);
        table.set_sensor_type(3, SensorType::As5600);
        table.set_sensor_bus_addr(3, 0x36);

        let eeprom_snapshot = *table.eeprom_bytes();
        let mut restored = ControlTable::new();
        restored.eeprom_bytes_mut().copy_from_slice(&eeprom_snapshot);

        assert_eq!(restored.sensor_type(0), SensorType::Tmag5273);
        assert_eq!(restored.sensor_bus_addr(0), 0x35);
        assert_eq!(restored.sensor_type(1), SensorType::Mt6701);
        assert_eq!(restored.sensor_bus_addr(1), 1);
        assert_eq!(restored.sensor_type(2), SensorType::As5048a);
        assert_eq!(restored.sensor_bus_addr(2), 2);
        assert_eq!(restored.sensor_type(3), SensorType::As5600);
        assert_eq!(restored.sensor_bus_addr(3), 0x36);
    }

    #[test]
    fn test_on_demand_scan_sensors_command_and_results_preserve_assignments() {
        let mut table = ControlTable::new();
        table.set_sensor_type(0, SensorType::None);
        table.set_sensor_bus_addr(0, 0);

        assert!(!table.is_scan_sensors_requested());
        table.request_scan_sensors();
        assert!(table.is_scan_sensors_requested());
        assert!(table.check_and_clear_scan_sensors_request());
        assert!(!table.is_scan_sensors_requested());

        let found = [
            crate::DiscoveredSensor {
                sensor_type: SENSOR_TYPE_TMAG5273,
                bus_addr_or_cs: 0x35,
                max_freq_hz: 1_000_000,
                health_flags: crate::SCAN_FLAG_LIVE,
            },
            crate::DiscoveredSensor {
                sensor_type: SENSOR_TYPE_AS5600,
                bus_addr_or_cs: 0x36,
                max_freq_hz: 400_000,
                health_flags: crate::SCAN_FLAG_ZERO_FIELD,
            },
        ];
        table.set_scan_results(&found);

        assert_eq!(table.scan_sensor_count(), 2);
        assert_eq!(table.scan_sensor(0), Some(found[0]));
        assert_eq!(table.scan_sensor(1), Some(found[1]));
        assert_eq!(table.scan_sensor(2), None);

        // Scan results must NEVER auto-assign motor sensor slots.
        assert_eq!(table.sensor_type(0), SensorType::None);
        assert_eq!(table.sensor_bus_addr(0), 0);
    }

    #[test]
    fn test_sensor_slot_lock_and_supported_mask_enforcement() {
        let mut table = ControlTable::new();

        // Slot 0: locked onboard MT6701
        table.configure_sensor_slot(0, SensorType::Mt6701, SensorType::Mt6701.bit(), false);
        assert!(table.is_sensor_slot_locked(0));
        assert_eq!(table.sensor_type(0), SensorType::Mt6701);
        assert!(!table.set_sensor_type(0, SensorType::Tmag5273));
        assert!(!table.set_sensor_type(0, SensorType::None));
        assert_eq!(table.sensor_type(0), SensorType::Mt6701);
        assert!(!table.set_motor_sensor_type(0, SensorType::As5600 as u8));
        assert_eq!(table.sensor_type(0), SensorType::Mt6701);

        // Slot 1: runtime-configurable I2C connector
        let i2c_mask = SensorType::default_mask_for_protocol("i2c");
        table.configure_sensor_slot(1, SensorType::Tmag5273, i2c_mask, true);
        assert!(!table.is_sensor_slot_locked(1));
        assert_eq!(table.sensor_type(1), SensorType::Tmag5273);
        assert!(table.set_sensor_type(1, SensorType::As5600));
        assert_eq!(table.sensor_type(1), SensorType::As5600);
        // SPI sensor rejected on I2C slot
        assert!(!table.set_sensor_type(1, SensorType::Mt6701));
        assert_eq!(table.sensor_type(1), SensorType::As5600);
        // Clearing to None allowed on unlocked slot
        assert!(table.set_sensor_type(1, SensorType::None));
        assert_eq!(table.sensor_type(1), SensorType::None);
    }

    #[test]
    fn test_apply_config_bumps_generation_and_clears_trigger() {
        let mut table = ControlTable::new();
        assert_eq!(table.config_generation(), 0);
        assert_eq!(table.poll_apply_config(), None);

        table.request_apply_config();
        assert_eq!(table.poll_apply_config(), Some(Ok(1)));
        assert_eq!(table.config_generation(), 1);
        assert_eq!(table.read_u8(REG_CMD_APPLY_CONFIG), 0);
        // Trigger consumed: second poll is a no-op.
        assert_eq!(table.poll_apply_config(), None);
        assert_eq!(table.config_generation(), 1);
    }

    #[test]
    fn test_apply_config_candidate_commits_atomically() {
        let mut table = ControlTable::new();
        let mut candidate = table;
        candidate.write_f32(REG_VELOCITY_LIMIT, 7.5);
        assert!(candidate.set_sensor_type(0, SensorType::Tmag5273));

        assert_eq!(table.apply_config_candidate(&candidate), Ok(1));
        assert_eq!(table.config_generation(), 1);
        assert_eq!(table.read_f32(REG_VELOCITY_LIMIT), 7.5);
        assert_eq!(table.sensor_type(0), SensorType::Tmag5273);
    }

    #[test]
    fn test_apply_config_candidate_reject_leaves_table_untouched() {
        let mut table = ControlTable::new();
        table.configure_sensor_slot(0, SensorType::Mt6701, SensorType::Mt6701.bit(), false);
        let before_bytes = *table.as_bytes();
        let before_masks: [u16; 4] = core::array::from_fn(|s| table.sensor_supported_mask(s));

        // Reject path 1: candidate violates the slot supported_mask.
        let mut bad_mask = table;
        bad_mask.configure_sensor_slot(
            1,
            SensorType::Tmag5273,
            SensorType::default_mask_for_protocol("i2c"),
            true,
        );
        bad_mask.write_u8(REG_SENSOR1_TYPE, SensorType::Mt6701 as u8);
        assert!(matches!(
            table.apply_config_candidate(&bad_mask),
            Err(ApplyConfigError::UnsupportedSensorType { slot: 1, .. })
        ));
        assert_eq!(*table.as_bytes(), before_bytes);
        assert_eq!(
            core::array::from_fn(|s| table.sensor_supported_mask(s)),
            before_masks
        );
        assert_eq!(table.config_generation(), 0);

        // Reject path 2: candidate changes a locked slot's sensor.
        let mut bad_lock = table;
        bad_lock.configure_sensor_slot(0, SensorType::As5600, SensorType::As5600.bit(), false);
        assert_eq!(
            table.apply_config_candidate(&bad_lock),
            Err(ApplyConfigError::LockedSensorSlot { slot: 0 })
        );
        assert_eq!(*table.as_bytes(), before_bytes);

        // Reject path 3: inverted position limits.
        let mut bad_limits = table;
        bad_limits.write_f32(REG_MIN_POSITION_LIMIT, 2.0);
        bad_limits.write_f32(REG_MAX_POSITION_LIMIT, -2.0);
        assert_eq!(
            table.apply_config_candidate(&bad_limits),
            Err(ApplyConfigError::InvalidPositionLimits)
        );
        assert_eq!(*table.as_bytes(), before_bytes);

        // Reject path 4: out-of-range PWM frequency.
        let mut bad_pwm = table;
        bad_pwm.write_u32(REG_PWM_FREQUENCY_HZ, 5);
        assert_eq!(
            table.apply_config_candidate(&bad_pwm),
            Err(ApplyConfigError::InvalidPwmFrequency { value: 5 })
        );
        assert_eq!(*table.as_bytes(), before_bytes);
        assert_eq!(table.config_generation(), 0);
    }

    #[test]
    fn test_motor_type_lock_mask_and_budget() {
        // drv8311h-like slot 0 (3 HB, BLDC|DC, runtime configurable) and a
        // locked tmc2209-like slot 1 (indexed, Stepper only).
        let mut table = ControlTable::new();
        table.configure_driver_slot(
            0,
            MotorType::Bldc,
            MotorType::Bldc.bit() | MotorType::Dc.bit(),
            true,
            3,
        );
        table.configure_driver_slot(1, MotorType::Stepper, MotorType::Stepper.bit(), false, 0);
        assert_eq!(table.motor_type(0), MotorType::Bldc);
        assert_eq!(table.motor_type(1), MotorType::Stepper);
        assert!(table.is_driver_slot_locked(1));
        assert!(!table.is_driver_slot_locked(0));
        assert_eq!(
            table.driver_capable_motor_mask(1),
            (MotorType::Stepper.bit(), false)
        );

        // Runtime switch BLDC -> DC on the 3-HB stage succeeds.
        assert!(table.set_motor_type(0, MotorType::Dc));
        assert_eq!(table.motor_type(0), MotorType::Dc);
        // Stepper is outside slot 0's mask (and claims 4 > 3 HB): rejected.
        assert!(!table.set_motor_type(0, MotorType::Stepper));
        assert_eq!(table.motor_type(0), MotorType::Dc);
        // Locked slot rejects any change but accepts its locked type.
        assert!(!table.set_motor_type(1, MotorType::Bldc));
        assert!(!table.set_motor_type(1, MotorType::None));
        assert!(table.set_motor_type(1, MotorType::Stepper));
        assert_eq!(table.motor_type(1), MotorType::Stepper);
        // Out-of-range slot.
        assert!(!table.set_motor_type(4, MotorType::Dc));
    }

    #[test]
    fn test_motor_type_half_bridge_budget() {
        // Two 3-HB drivers: total budget 6. BLDC(3) + BLDC(3) fits;
        // a third BLDC claim would overcommit.
        let mut table = ControlTable::new();
        for slot in 0..2 {
            table.configure_driver_slot(
                slot,
                MotorType::None,
                MotorType::Bldc.bit() | MotorType::Dc.bit(),
                true,
                3,
            );
        }
        table.configure_driver_slot(2, MotorType::None, 0, true, 0);
        table.configure_driver_slot(3, MotorType::None, 0, true, 0);
        assert!(table.set_motor_type(0, MotorType::Bldc));
        assert!(table.set_motor_type(1, MotorType::Bldc));
        assert_eq!(table.claimed_half_bridges(), 6);
        assert_eq!(table.total_half_bridge_count(), 6);
        assert!(table.validate_config().is_ok());

        // Write the raw byte past the API: transactional validation must
        // reject via the per-slot mask (slot 2 has mask 0), leaving the
        // generation untouched.
        let mut candidate = table;
        candidate.write_u8(REG_MOTOR2_TYPE, MotorType::Bldc as u8);
        assert!(matches!(
            table.apply_config_candidate(&candidate),
            Err(ApplyConfigError::UnsupportedMotorType { slot: 2, .. })
        ));
        assert_eq!(table.config_generation(), 0);
        assert_eq!(table.motor_type(2), MotorType::None);

        // Budget overcommit on half-bridge-backed slots: candidate claims
        // BLDC+BLDC+DC = 8 > 6 while each slot is individually in-mask.
        let mut table2 = ControlTable::new();
        for slot in 0..3 {
            table2.configure_driver_slot(
                slot,
                MotorType::None,
                MotorType::Bldc.bit() | MotorType::Dc.bit(),
                true,
                3,
            );
        }
        table2.configure_driver_slot(3, MotorType::None, 0, true, 0);
        // Total budget here is 9 (3 slots x 3 HB) so shrink via counts:
        table2.set_driver_half_bridge_count(2, 2);
        let mut over = table2;
        over.write_u8(REG_MOTOR0_TYPE, MotorType::Bldc as u8);
        over.write_u8(REG_MOTOR1_TYPE, MotorType::Bldc as u8);
        over.write_u8(REG_MOTOR2_TYPE, MotorType::Dc as u8);
        // claimed 3+3+2=8, total 3+3+2=8 → fits; bump slot0 raw to Stepper
        // is out-of-mask, so instead verify the exact-fit boundary applies.
        assert_eq!(over.apply_config(), Ok(1));
        let mut over2 = over;
        over2.set_driver_half_bridge_count(2, 1);
        over2.write_u8(REG_MOTOR2_TYPE, MotorType::Bldc as u8);
        assert!(matches!(
            over2.validate_config(),
            Err(ApplyConfigError::MotorClaimExceedsDriver { slot: 2, .. })
        ));
    }

    #[test]
    fn test_motor_type_transactional_locked_reject() {
        let mut table = ControlTable::new();
        table.configure_driver_slot(0, MotorType::Stepper, MotorType::Stepper.bit(), false, 0);
        table.configure_driver_slot(
            1,
            MotorType::Bldc,
            MotorType::Bldc.bit() | MotorType::Dc.bit(),
            true,
            3,
        );
        let before = *table.as_bytes();

        // Candidate flips the locked slot's type (and relabels it unlocked
        // to try to slip past): must reject as LockedMotorSlot via the
        // committed lock state, generation unchanged, bytes untouched.
        let mut candidate = table;
        candidate.configure_driver_slot(
            0,
            MotorType::Bldc,
            MotorType::Bldc.bit() | MotorType::Dc.bit(),
            true,
            3,
        );
        assert_eq!(
            table.apply_config_candidate(&candidate),
            Err(ApplyConfigError::LockedMotorSlot { slot: 0 })
        );
        assert_eq!(*table.as_bytes(), before);
        assert_eq!(table.config_generation(), 0);

        // Unknown motor-type byte rejects in validate.
        let mut bad = table;
        bad.write_u8(REG_MOTOR1_TYPE, 9);
        assert_eq!(
            bad.validate_config(),
            Err(ApplyConfigError::InvalidMotorType { slot: 1, value: 9 })
        );

        // Legal runtime switch BLDC -> DC applies transactionally.
        let mut good = table;
        good.write_u8(REG_MOTOR1_TYPE, MotorType::Dc as u8);
        assert_eq!(table.apply_config_candidate(&good), Ok(1));
        assert_eq!(table.motor_type(1), MotorType::Dc);
        assert_eq!(table.config_generation(), 1);
    }

    #[test]
    fn test_adrc_factory_defaults_and_accessors() {
        let mut table = ControlTable::new();
        // Factory defaults: every joint PID + valid staged ADRC tuning.
        for slot in 0..4 {
            assert_eq!(table.outer_controller_mode(slot), OuterControllerMode::Pid);
            assert_eq!(table.outer_controller_mode_raw(slot), OUTER_CONTROLLER_PID);
            assert_eq!(
                table.adrc_params(slot),
                (
                    DEFAULT_ADRC_OMEGA_C,
                    DEFAULT_ADRC_OMEGA_O,
                    DEFAULT_ADRC_B0,
                    DEFAULT_ADRC_LIMIT
                )
            );
        }
        assert!(table.validate_config().is_ok());

        // Round-trip staging on one joint; others untouched.
        assert!(table.set_outer_controller_mode(2, OuterControllerMode::Adrc));
        assert!(table.set_adrc_params(2, 25.0, 100.0, 4.0, 12.5));
        assert_eq!(table.outer_controller_mode(2), OuterControllerMode::Adrc);
        assert_eq!(table.adrc_params(2), (25.0, 100.0, 4.0, 12.5));
        assert_eq!(table.adrc_b0(1), DEFAULT_ADRC_B0);

        // Out-of-range slots are inert.
        assert!(!table.set_adrc_params(4, 1.0, 1.0, 1.0, 1.0));
        assert!(!table.set_outer_controller_mode(4, OuterControllerMode::Adrc));
        assert_eq!(table.adrc_omega_c(4), 0.0);
        assert_eq!(table.outer_controller_mode(4), OuterControllerMode::Pid);

        // empty() zero-init: Pid everywhere (known discriminant), gains
        // zeroed but inert until a joint selects ADRC → validates.
        let empty = ControlTable::empty();
        assert!(empty.validate_config().is_ok());
    }

    #[test]
    fn test_adrc_transactional_validation_rejects_candidate() {
        let mut table = ControlTable::new();

        // Valid ADRC selection applies and bumps generation exactly once.
        let mut candidate = table;
        assert!(candidate.set_outer_controller_mode(1, OuterControllerMode::Adrc));
        assert!(candidate.set_adrc_params(1, 20.0, 90.0, 2.0, 10.0));
        assert_eq!(table.apply_config_candidate(&candidate), Ok(1));
        assert_eq!(table.outer_controller_mode(1), OuterControllerMode::Adrc);
        assert_eq!(table.adrc_params(1), (20.0, 90.0, 2.0, 10.0));
        assert_eq!(table.config_generation(), 1);

        // Each invalid ω/b0/limit shape rejects with generation unchanged.
        for (oc, oo, b0, lim) in [
            (0.0, 90.0, 2.0, 10.0),
            (20.0, -1.0, 2.0, 10.0),
            (20.0, 90.0, 0.0, 10.0),
            (20.0, 90.0, f32::NAN, 10.0),
            (20.0, 90.0, 2.0, -1.0),
            (20.0, f32::INFINITY, 2.0, 10.0),
        ] {
            let mut bad = table;
            assert!(bad.set_adrc_params(1, oc, oo, b0, lim));
            assert_eq!(
                table.apply_config_candidate(&bad),
                Err(ApplyConfigError::InvalidAdrcParams { slot: 1 }),
                "oc={oc} oo={oo} b0={b0} lim={lim} must reject"
            );
            assert_eq!(table.config_generation(), 1, "rejection must not bump generation");
            assert_eq!(table.adrc_params(1), (20.0, 90.0, 2.0, 10.0));
        }

        // Unknown mode byte rejects as InvalidOuterControllerMode.
        let mut bad_mode = table;
        assert!(bad_mode.set_outer_controller_mode_raw(3, 7));
        assert_eq!(
            table.apply_config_candidate(&bad_mode),
            Err(ApplyConfigError::InvalidOuterControllerMode { slot: 3, value: 7 })
        );
        assert_eq!(table.config_generation(), 1);

        // Stale invalid gains on a PID joint are inert (not gated).
        let mut pid_stale = table;
        assert!(pid_stale.set_adrc_params(0, 0.0, 0.0, 0.0, 0.0));
        assert_eq!(pid_stale.validate_config(), Ok(()));
    }

    #[test]
    fn test_apply_config_reject_consumes_trigger_without_config_change() {
        let mut table = ControlTable::new();
        table.write_f32(REG_MIN_POSITION_LIMIT, 2.0);
        table.write_f32(REG_MAX_POSITION_LIMIT, -2.0);
        let before_bytes = *table.as_bytes();

        table.request_apply_config();
        let mut staged = before_bytes;
        assert_eq!(
            table.poll_apply_config(),
            Some(Err(ApplyConfigError::InvalidPositionLimits))
        );
        // Only the trigger byte was consumed; config + generation intact.
        staged[REG_CMD_APPLY_CONFIG] = 0;
        assert_eq!(*table.as_bytes(), staged);
        assert_eq!(table.config_generation(), 0);
        assert_eq!(table.poll_apply_config(), None);
    }

    #[test]
    fn test_raw_hil_telemetry_round_trip_and_present_position_untouched() {
        // automated-hil-test-harness: set_raw_telemetry publishes one tick
        // of diagnostics without altering PresentPosition or config.
        let mut table = ControlTable::new();
        table.set_present_position(1.25);
        let gen = table.config_generation();

        // Defaults: unequipped phase currents are NAN, raw angle 0.0.
        assert!(table.phase_current_a().is_nan());
        assert!(table.phase_current_b().is_nan());
        assert!(table.phase_current_c().is_nan());
        assert_eq!(table.raw_sensor_angle(), 0.0);
        assert_eq!(table.sample_timestamp_us(), 0);
        assert_eq!(table.sample_loop_time_us(), 0);

        table.set_raw_telemetry(123_456, 87, 2.5, 0.4, -0.2, 0.1);
        assert_eq!(table.sample_timestamp_us(), 123_456);
        assert_eq!(table.sample_loop_time_us(), 87);
        // Mirrored into the legacy in-table LoopTimeUs (0x1D0).
        assert_eq!(table.loop_time_us(), 87);
        assert_eq!(table.raw_sensor_angle(), 2.5);
        assert_eq!(table.phase_current_a(), 0.4);
        assert_eq!(table.phase_current_b(), -0.2);
        assert_eq!(table.phase_current_c(), 0.1);
        // PresentPosition and transactional apply are untouched.
        assert_eq!(table.present_position(), 1.25);
        assert_eq!(table.config_generation(), gen);
        assert_eq!(table.validate_config(), Ok(()));

        // Burst encoding: 24 bytes LE at the extended block, padding zero.
        let bytes = table.hil_telemetry_bytes();
        assert_eq!(bytes.len(), HIL_TELEMETRY_LEN);
        assert_eq!(u32::from_le_bytes(bytes[0..4].try_into().unwrap()), 123_456);
        assert_eq!(u16::from_le_bytes(bytes[4..6].try_into().unwrap()), 87);
        assert_eq!(&bytes[6..8], &[0, 0]);
        assert_eq!(f32::from_le_bytes(bytes[8..12].try_into().unwrap()), 2.5);
        assert_eq!(f32::from_le_bytes(bytes[12..16].try_into().unwrap()), 0.4);
        assert_eq!(f32::from_le_bytes(bytes[20..24].try_into().unwrap()), 0.1);
        assert_eq!(REG_SAMPLE_TIMESTAMP_US, REG_HIL_TELEMETRY_BASE);
        assert!(REG_HIL_TELEMETRY_END <= CONTROL_TABLE_EXTENDED_SIZE);

        // Legacy setter mirrors back into the extended field.
        table.set_loop_time_us(42);
        assert_eq!(table.sample_loop_time_us(), 42);
        assert_eq!(table.loop_time_us(), 42);

        // Factory reset restores unequipped defaults.
        table.load_factory_defaults();
        assert!(table.phase_current_a().is_nan());
        assert_eq!(table.raw_sensor_angle(), 0.0);
        assert_eq!(table.sample_timestamp_us(), 0);
    }

    #[test]
    fn test_is_valid_node_id_bounds() {
        assert!(!crate::is_valid_node_id(0x00));
        assert!(!crate::is_valid_node_id(0x07));
        assert!(crate::is_valid_node_id(0x08));
        assert!(crate::is_valid_node_id(0x23));
        assert!(crate::is_valid_node_id(0x77));
        assert!(!crate::is_valid_node_id(0x78));
        assert!(!crate::is_valid_node_id(0xFF));
    }

    #[test]
    fn test_resolve_2dof_pair_and_split_pair_mut() {
        assert_eq!(resolve_2dof_pair(0x01, 2, None), Some((0, 1)));
        assert_eq!(resolve_2dof_pair(0x01, 2, Some(1)), Some((0, 1)));
        assert_eq!(resolve_2dof_pair(0x03, 4, Some(2)), Some((2, 3)));
        assert_eq!(resolve_2dof_pair(0x02, 2, None), None);
        assert_eq!(resolve_2dof_pair(0x00, 4, None), None);

        let mut arr = [10, 20, 30, 40];
        let (a, b) = split_pair_mut(&mut arr, 2, 0);
        *a += 1;
        *b += 2;
        assert_eq!(arr, [12, 20, 31, 40]);
    }

    #[test]
    fn test_aux_telemetry_block_layout_and_bursts() {
        use crate::sensors::aux::{AuxCapability, AuxEvent, AuxSensorStatus, ImuSample, MagSample};

        // Offset alignment checks (`0x2C0..0x304`).
        assert_eq!(REG_AUX_TELEMETRY_BASE, 0x2C0);
        assert_eq!(REG_AUX_CAPABILITY_MASK, 0x2C0);
        assert_eq!(REG_AUX_IMU_BASE, 0x2C4);
        assert_eq!(REG_IMU_STATUS, 0x2C4);
        assert_eq!(REG_IMU_EVENTS, 0x2C6);
        assert_eq!(REG_IMU_TIMESTAMP_US, 0x2C8);
        assert_eq!(REG_IMU_SEQ, 0x2CC);
        assert_eq!(REG_IMU_ACCEL_X, 0x2D0);
        assert_eq!(REG_IMU_ACCEL_Y, 0x2D4);
        assert_eq!(REG_IMU_ACCEL_Z, 0x2D8);
        assert_eq!(REG_IMU_GYRO_X, 0x2DC);
        assert_eq!(REG_IMU_GYRO_Y, 0x2E0);
        assert_eq!(REG_IMU_GYRO_Z, 0x2E4);
        assert_eq!(REG_IMU_TEMP_C, 0x2E8);
        assert_eq!(REG_AUX_IMU_END, 0x2EC);
        assert_eq!(AUX_IMU_TELEMETRY_LEN, 40);

        assert_eq!(REG_AUX_MAG_BASE, 0x2EC);
        assert_eq!(REG_MAG_STATUS, 0x2EC);
        assert_eq!(REG_MAG_TIMESTAMP_US, 0x2F0);
        assert_eq!(REG_MAG_SEQ, 0x2F4);
        assert_eq!(REG_MAG_X, 0x2F8);
        assert_eq!(REG_MAG_Y, 0x2FC);
        assert_eq!(REG_MAG_Z, 0x300);
        assert_eq!(REG_AUX_MAG_END, 0x304);
        assert_eq!(AUX_MAG_TELEMETRY_LEN, 24);
        assert_eq!(REG_AUX_TELEMETRY_END, 0x304);

        let mut table = ControlTable::default();

        // Accel-only sensor (e.g. STK8328): GYRO3 & TEMP zeroed when capability bits clear.
        table.set_aux_capability_mask(AuxCapability::ACCEL3.bits());
        let accel_only = ImuSample {
            status: AuxSensorStatus::READY | AuxSensorStatus::DATA_VALID,
            events: AuxEvent::SINGLE_TAP.bits(),
            timestamp_us: 1000,
            seq: 1,
            accel_mps2: [1.0, -2.0, 9.81],
            gyro_rads: [9.9, 8.8, 7.7],
            temp_c: 42.5,
        };
        table.set_imu_sample(&accel_only);
        assert_eq!(table.imu_gyro(), [0.0; 3]);
        assert_eq!(table.imu_temp_c(), 0.0);
        assert_eq!(table.imu_events(), AuxEvent::SINGLE_TAP.bits());

        // W1C clears only the requested bit.
        table.set_imu_events(AuxEvent::SINGLE_TAP.bits() | AuxEvent::DOUBLE_TAP.bits());
        table.clear_imu_events(AuxEvent::SINGLE_TAP.bits());
        assert_eq!(table.imu_events(), AuxEvent::DOUBLE_TAP.bits());

        // Full 6-axis IMU (e.g. LSM6DSV) round-trip burst check.
        table.set_aux_capability_mask(
            (AuxCapability::ACCEL3 | AuxCapability::GYRO3 | AuxCapability::TEMP | AuxCapability::TAP)
                .bits(),
        );
        let full_imu = ImuSample {
            status: AuxSensorStatus::READY | AuxSensorStatus::DATA_VALID,
            events: AuxEvent::SINGLE_TAP.bits(),
            timestamp_us: 55_667,
            seq: 42,
            accel_mps2: [0.5, -1.25, 9.80665],
            gyro_rads: [0.1, -0.2, 0.3],
            temp_c: 31.25,
        };
        table.set_imu_sample(&full_imu);
        let imu_bytes = table.aux_imu_telemetry_bytes();
        assert_eq!(imu_bytes.len(), 40);
        assert_eq!(
            u16::from_le_bytes(imu_bytes[0..2].try_into().unwrap()),
            (AuxSensorStatus::READY | AuxSensorStatus::DATA_VALID).bits()
        );
        assert_eq!(
            u16::from_le_bytes(imu_bytes[2..4].try_into().unwrap()),
            (AuxEvent::SINGLE_TAP | AuxEvent::DOUBLE_TAP).bits()
        );
        assert_eq!(u32::from_le_bytes(imu_bytes[4..8].try_into().unwrap()), 55_667);
        assert_eq!(u32::from_le_bytes(imu_bytes[8..12].try_into().unwrap()), 42);
        assert_eq!(f32::from_le_bytes(imu_bytes[12..16].try_into().unwrap()), 0.5);
        assert_eq!(f32::from_le_bytes(imu_bytes[16..20].try_into().unwrap()), -1.25);
        assert_eq!(f32::from_le_bytes(imu_bytes[20..24].try_into().unwrap()), 9.80665);
        assert_eq!(f32::from_le_bytes(imu_bytes[24..28].try_into().unwrap()), 0.1);
        assert_eq!(f32::from_le_bytes(imu_bytes[28..32].try_into().unwrap()), -0.2);
        assert_eq!(f32::from_le_bytes(imu_bytes[32..36].try_into().unwrap()), 0.3);
        assert_eq!(f32::from_le_bytes(imu_bytes[36..40].try_into().unwrap()), 31.25);

        // 24-byte Mag burst round-trip check.
        let mag = MagSample {
            status: AuxSensorStatus::READY | AuxSensorStatus::DATA_VALID,
            timestamp_us: 77_889,
            seq: 9,
            mag_ut: [25.0, -12.5, 40.75],
        };
        table.set_mag_sample(&mag);
        let mag_bytes = table.aux_mag_telemetry_bytes();
        assert_eq!(mag_bytes.len(), 24);
        assert_eq!(
            u16::from_le_bytes(mag_bytes[0..2].try_into().unwrap()),
            (AuxSensorStatus::READY | AuxSensorStatus::DATA_VALID).bits()
        );
        assert_eq!(&mag_bytes[2..4], &[0, 0]);
        assert_eq!(u32::from_le_bytes(mag_bytes[4..8].try_into().unwrap()), 77_889);
        assert_eq!(u32::from_le_bytes(mag_bytes[8..12].try_into().unwrap()), 9);
        assert_eq!(f32::from_le_bytes(mag_bytes[12..16].try_into().unwrap()), 25.0);
        assert_eq!(f32::from_le_bytes(mag_bytes[16..20].try_into().unwrap()), -12.5);
        assert_eq!(f32::from_le_bytes(mag_bytes[20..24].try_into().unwrap()), 40.75);

        // Factory reset clears aux telemetry.
        table.load_factory_defaults();
        assert_eq!(table.aux_capability_mask(), 0);
        assert_eq!(table.imu_seq(), 0);
        assert_eq!(table.imu_events(), 0);
        assert_eq!(table.mag_seq(), 0);
    }

    #[test]
    fn test_no_control_table_overlaps() {
        let disjoint = |a: (usize, usize), b: (usize, usize)| a.1 <= b.0 || b.1 <= a.0;

        // 1. REG_HARDWARE_UID must not overlap REG_NODE_ID or REG_CMD_*
        let uid_span = (REG_HARDWARE_UID, REG_HARDWARE_UID + 12);
        for (name, span) in [
            ("REG_NODE_ID", (REG_NODE_ID, REG_NODE_ID + 1)),
            ("REG_CMD_REBOOT_BOOTLOADER", (REG_CMD_REBOOT_BOOTLOADER, REG_CMD_REBOOT_BOOTLOADER + 1)),
            ("REG_CMD_RUN_CALIBRATION", (REG_CMD_RUN_CALIBRATION, REG_CMD_RUN_CALIBRATION + 1)),
            ("REG_CMD_SCAN_SENSORS", (REG_CMD_SCAN_SENSORS, REG_CMD_SCAN_SENSORS + 1)),
        ] {
            assert!(disjoint(uid_span, span), "REG_HARDWARE_UID {uid_span:?} overlaps {name} {span:?}");
        }

        // Runtime isolation: writing hardware_uid must leave node_id and cmd bytes intact.
        let mut table = ControlTable::new();
        table.set_node_id(0x33);
        table.write_u8(REG_CMD_REBOOT_BOOTLOADER, 0x11);
        table.write_u8(REG_CMD_RUN_CALIBRATION, 0x22);
        table.write_u8(REG_CMD_SCAN_SENSORS, 0x33);
        table.set_hardware_uid(&[0xDE; 12]);
        assert_eq!(table.read_u8(REG_NODE_ID), 0x33);
        assert_eq!(table.read_u8(REG_CMD_REBOOT_BOOTLOADER), 0x11);
        assert_eq!(table.read_u8(REG_CMD_RUN_CALIBRATION), 0x22);
        assert_eq!(table.read_u8(REG_CMD_SCAN_SENSORS), 0x33);
        assert_eq!(table.hardware_uid(), &[0xDE; 12]);

        // 2. Motor phase B current offsets must not overlap any 32-byte motor slot.
        for slot in 0..4 {
            let off_b = reg_motor_current_offset_b(slot).unwrap();
            let b_span = (off_b, off_b + 4);
            for other in 0..4 {
                let m_base = MOTOR_BANK_START + other * MOTOR_SLOT_SIZE;
                let m_span = (m_base, m_base + MOTOR_SLOT_SIZE);
                assert!(
                    disjoint(b_span, m_span),
                    "motor {slot} current_offset_b {b_span:?} overlaps motor slot {other} {m_span:?}"
                );
            }
        }
        // Runtime isolation: writing motor_current_offset_b(i) must not clobber motor i+1.
        for i in 0..3 {
            table.set_motor_pole_pairs(i + 1, 7);
            table.set_motor_phase_resistance(i + 1, 0.55);
            table.set_motor_current_offset_b(i, 1.234);
            assert_eq!(table.motor_pole_pairs(i + 1), 7);
            assert!((table.motor_phase_resistance(i + 1) - 0.55).abs() < 1e-6);
            assert!((table.motor_current_offset_b(i) - 1.234).abs() < 1e-6);
        }

        // 3. REG_CALIB_CMD must not fall inside any motor slot (especially REG_MOTOR2_BASE).
        let calib_span = (REG_CALIB_CMD, REG_CALIB_CMD + 1);
        for slot in 0..4 {
            let m_base = MOTOR_BANK_START + slot * MOTOR_SLOT_SIZE;
            assert!(
                disjoint(calib_span, (m_base, m_base + MOTOR_SLOT_SIZE)),
                "REG_CALIB_CMD {calib_span:?} overlaps motor slot {slot}"
            );
        }
        assert!(disjoint(calib_span, (REG_MOTOR3_TYPE, REG_MOTOR3_TYPE + 1)));
        assert!(disjoint(calib_span, (REG_HARDWARE_ERROR_STATUS_EXT, REG_HARDWARE_ERROR_STATUS_EXT + 4)));

        // 4. All PID gains must be pairwise disjoint and 4-byte aligned.
        let pid_gains = [
            ("POS_P", REG_POS_P_GAIN),
            ("POS_I", REG_POS_I_GAIN),
            ("POS_D", REG_POS_D_GAIN),
            ("VEL_P", REG_VEL_P_GAIN),
            ("VEL_I", REG_VEL_I_GAIN),
            ("VEL_D", REG_VEL_D_GAIN),
            ("CUR_P", REG_CURRENT_P_GAIN),
            ("CUR_I", REG_CURRENT_I_GAIN),
            ("CUR_D", REG_CURRENT_D_GAIN),
        ];
        for (i, &(na, oa)) in pid_gains.iter().enumerate() {
            assert_eq!(oa % 4, 0, "{na} at 0x{oa:03X} must be 4-byte aligned");
            for &(nb, ob) in pid_gains.iter().skip(i + 1) {
                assert!(disjoint((oa, oa + 4), (ob, ob + 4)), "{na} overlaps {nb}");
            }
        }
        // Runtime isolation: every gain retains its own distinct written value.
        for (idx, &(_, off)) in pid_gains.iter().enumerate() {
            table.write_f32(off, (idx + 1) as f32 * 1.25);
        }
        for (idx, &(name, off)) in pid_gains.iter().enumerate() {
            assert!(
                (table.read_f32(off) - (idx + 1) as f32 * 1.25).abs() < 1e-6,
                "{name} did not retain its value"
            );
        }

        // 5. REG_JOINT_TARGET_BASE (MAX_JOINTS * 4) must not overlap temps or scan slots.
        let jt_end = REG_JOINT_TARGET_BASE + (MAX_JOINTS as usize) * 4;
        let jt_span = (REG_JOINT_TARGET_BASE, jt_end);
        for (name, span) in [
            ("REG_PRESENT_TEMP_MCU", (REG_PRESENT_TEMP_MCU, REG_PRESENT_TEMP_MCU + 4)),
            ("REG_PRESENT_TEMP_MOTOR", (REG_PRESENT_TEMP_MOTOR, REG_PRESENT_TEMP_MOTOR + 4)),
            ("REG_TEMP_LIMIT_MCU", (REG_TEMP_LIMIT_MCU, REG_TEMP_LIMIT_MCU + 4)),
            ("REG_TEMP_LIMIT_MOTOR", (REG_TEMP_LIMIT_MOTOR, REG_TEMP_LIMIT_MOTOR + 4)),
            ("REG_SCAN_SENSOR0", (REG_SCAN_SENSOR0, REG_SCAN_SENSOR0 + SCAN_SENSOR_RECORD_SIZE)),
        ] {
            assert!(disjoint(jt_span, span), "REG_JOINT_TARGET_BASE {jt_span:?} overlaps {name} {span:?}");
        }

        // 6. All relocated extended-space blocks must fit inside CONTROL_TABLE_EXTENDED_SIZE
        //    and be pairwise disjoint with each other and with aux telemetry (0x2C0..0x304).
        let blocks = [
            ("HIL", (REG_HIL_TELEMETRY_BASE, REG_HIL_TELEMETRY_END)),
            ("AUX", (REG_AUX_TELEMETRY_BASE, REG_AUX_TELEMETRY_END)),
            ("UID", uid_span),
            ("OFFSET_B", (REG_MOTOR_CURRENT_OFFSET_B_BASE, REG_MOTOR_CURRENT_OFFSET_B_BASE + 16)),
            ("VEL_D", (REG_VEL_D_GAIN, REG_VEL_D_GAIN + 4)),
            ("CUR_P", (REG_CURRENT_P_GAIN, REG_CURRENT_P_GAIN + 4)),
            ("CUR_I", (REG_CURRENT_I_GAIN, REG_CURRENT_I_GAIN + 4)),
            ("CUR_D", (REG_CURRENT_D_GAIN, REG_CURRENT_D_GAIN + 4)),
            ("JOINT_TARGET", jt_span),
        ];
        for (i, &(na, sa)) in blocks.iter().enumerate() {
            assert!(sa.1 <= CONTROL_TABLE_EXTENDED_SIZE, "{na} {sa:?} exceeds CONTROL_TABLE_EXTENDED_SIZE");
            for &(nb, sb) in blocks.iter().skip(i + 1) {
                assert!(disjoint(sa, sb), "{na} {sa:?} overlaps {nb} {sb:?}");
            }
        }
    }
