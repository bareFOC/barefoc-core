//! # traits::platform — top-level board-level service bundle
//!
//! [`FocPlatform`] mirrors `bareBoot::BootPlatform`: it groups the board-level
//! associated types a `bareFOC` runner needs (clock, watchdog, persistence,
//! bootloader handoff, UID, trig acceleration, host bus) so runners can be
//! written generically over `P: FocPlatform` without importing
//! `barefoc_stm32`, `barefoc_rp`, or any other chip-specific crate.
//!
//! Topology-specific peripherals (BLDC / DC drivers, sensors, BEMF samplers)
//! are intentionally **not** bundled here: they vary per runner and stay as
//! generic parameters on each runner (see `design.md` decision 4).
//!
//! Contract source:
//! - `bareBoot/crates/bareboot-core/src/hal.rs` (`BootPlatform`) — the model.
//! - `openspec/changes/hal-portability-traits/specs/.../spec.md` (Requirement:
//!   Top-Level `FocPlatform` Bundle Trait).
//! - `reports/hal_portability_audit.md` §2.2 / §3.
//!
//! This module is `#![no_std]`, allocation-free, and contains no `unsafe`.

use crate::common::time::Clock;
use crate::math::cordic::CordicTrig;
use crate::traits::{BlobStorage, BootloaderHandoff, ConfigStorage, HardwareUid, Watchdog};

/// Composite board-level service bundle driving `bareFOC` runners.
///
/// Each associated type is a concrete HAL implementation of a core trait. The
/// runner borrows them through the accessors below. `Bus` is intentionally
/// unconstrained: the canonical `MultiBusTarget` trait lives in
/// `barefoc-multibus` (which depends on this crate), so runners add the
/// `P::Bus: MultiBusTarget` bound themselves — keeping this crate transport-free.
pub trait FocPlatform: Sized {
    /// Monotonic microsecond clock used by the FOC loop.
    type Clock: Clock;
    /// Independent watchdog / boot-loop guard controller.
    type Watchdog: Watchdog;
    /// Persistence for the `ControlTable` EEPROM area.
    type ConfigStorage: ConfigStorage;
    /// Persistence for variable-length kinematics / calibration blobs.
    type BlobStorage: BlobStorage;
    /// BareBoot handoff controller (may be a no-op on platforms without BareBoot).
    type Bootloader: BootloaderHandoff;
    /// Factory-programmed 12-byte hardware unique ID.
    type Uid: HardwareUid;
    /// Trigonometric backend (software `libm` or hardware CORDIC).
    type Trig: CordicTrig;
    /// Host bus target transport (constrained to `MultiBusTarget` by runners).
    type Bus;

    /// Optional bus-voltage ADC channel (stationary-frame supply measurement).
    type VbusAdc;
    /// Optional board temperature sensor (thermal protection path).
    type TempSensor;

    /// Borrow the clock.
    fn clock(&self) -> &Self::Clock;
    /// Mutably borrow the clock (for platforms with settable state).
    fn clock_mut(&mut self) -> &mut Self::Clock;

    /// Borrow the watchdog.
    fn watchdog(&self) -> &Self::Watchdog;
    /// Mutably borrow the watchdog (to feed it / clear the boot guard).
    fn watchdog_mut(&mut self) -> &mut Self::Watchdog;

    /// Borrow the configuration storage.
    fn config_storage(&self) -> &Self::ConfigStorage;
    /// Mutably borrow the configuration storage.
    fn config_storage_mut(&mut self) -> &mut Self::ConfigStorage;

    /// Borrow the blob storage.
    fn blob_storage(&self) -> &Self::BlobStorage;
    /// Mutably borrow the blob storage.
    fn blob_storage_mut(&mut self) -> &mut Self::BlobStorage;

    /// Borrow the bootloader handoff controller.
    fn bootloader(&self) -> &Self::Bootloader;
    /// Mutably borrow the bootloader handoff controller.
    fn bootloader_mut(&mut self) -> &mut Self::Bootloader;

    /// Borrow the hardware UID.
    fn uid(&self) -> &Self::Uid;

    /// Mutably borrow the trig backend.
    fn trig_mut(&mut self) -> &mut Self::Trig;

    /// Mutably borrow the host bus target.
    fn bus_mut(&mut self) -> &mut Self::Bus;

    /// Borrow the optional bus-voltage ADC channel.
    fn vbus_adc(&self) -> Option<&Self::VbusAdc> {
        None
    }

    /// Borrow the optional temperature sensor.
    fn temp_sensor(&self) -> Option<&Self::TempSensor> {
        None
    }

    /// Decompose the platform into its board-level parts for move-based
    /// runner construction, mirroring `BootPlatform::into_parts`.
    fn into_parts(
        self,
    ) -> (
        Self::Clock,
        Self::Watchdog,
        Self::ConfigStorage,
        Self::BlobStorage,
        Self::Bootloader,
        Self::Uid,
        Self::Trig,
        Self::Bus,
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::time::Clock;
    use crate::traits::{BlobStorage, ConfigStorage};

    #[derive(Default)]
    struct TestClock;
    impl Clock for TestClock {
        fn now_us(&self) -> u32 {
            42
        }
    }

    struct TestWatchdog;
    impl Watchdog for TestWatchdog {
        fn init(&mut self, _timeout_ms: u32) {}
        fn feed(&mut self) {}
        fn clear_boot_guard(&mut self) {}
    }

    struct NoBoot;
    impl BootloaderHandoff for NoBoot {
        fn enter_bootloader(&mut self) -> ! {
            loop {}
        }
    }

    struct TestUid;
    impl HardwareUid for TestUid {
        fn uid_bytes(&self) -> [u8; crate::traits::MAX_UID_BYTES] {
            [0xAB; 12]
        }
        fn uid_len(&self) -> usize {
            12
        }
    }

    struct TestConfigStorage;
    impl ConfigStorage for TestConfigStorage {
        type Error = ();
        fn load_config(&mut self, _table: &mut crate::ControlTable) -> Result<(), Self::Error> {
            Ok(())
        }
        fn save_config(&mut self, _table: &crate::ControlTable) -> Result<(), Self::Error> {
            Ok(())
        }
        fn factory_reset(&mut self, _table: &mut crate::ControlTable) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    struct TestBlobStorage;
    impl BlobStorage for TestBlobStorage {
        type Error = ();
        fn load_blob(&mut self, _key: u8, _buf: &mut [u8]) -> Result<usize, Self::Error> {
            Ok(0)
        }
        fn save_blob(&mut self, _key: u8, _data: &[u8]) -> Result<(), Self::Error> {
            Ok(())
        }
        fn erase_blob(&mut self, _key: u8) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    struct TestPlatform {
        clock: TestClock,
        wdg: TestWatchdog,
        config: TestConfigStorage,
        blobs: TestBlobStorage,
        boot: NoBoot,
        uid: TestUid,
        trig: crate::math::cordic::SoftwareCordic,
        bus: u8,
    }

    impl FocPlatform for TestPlatform {
        type Clock = TestClock;
        type Watchdog = TestWatchdog;
        type ConfigStorage = TestConfigStorage;
        type BlobStorage = TestBlobStorage;
        type Bootloader = NoBoot;
        type Uid = TestUid;
        type Trig = crate::math::cordic::SoftwareCordic;
        type Bus = u8;
        type VbusAdc = ();
        type TempSensor = ();

        fn clock(&self) -> &Self::Clock {
            &self.clock
        }
        fn clock_mut(&mut self) -> &mut Self::Clock {
            &mut self.clock
        }
        fn watchdog(&self) -> &Self::Watchdog {
            &self.wdg
        }
        fn watchdog_mut(&mut self) -> &mut Self::Watchdog {
            &mut self.wdg
        }
        fn config_storage(&self) -> &Self::ConfigStorage {
            &self.config
        }
        fn config_storage_mut(&mut self) -> &mut Self::ConfigStorage {
            &mut self.config
        }
        fn blob_storage(&self) -> &Self::BlobStorage {
            &self.blobs
        }
        fn blob_storage_mut(&mut self) -> &mut Self::BlobStorage {
            &mut self.blobs
        }
        fn bootloader(&self) -> &Self::Bootloader {
            &self.boot
        }
        fn bootloader_mut(&mut self) -> &mut Self::Bootloader {
            &mut self.boot
        }
        fn uid(&self) -> &Self::Uid {
            &self.uid
        }
        fn trig_mut(&mut self) -> &mut Self::Trig {
            &mut self.trig
        }
        fn bus_mut(&mut self) -> &mut Self::Bus {
            &mut self.bus
        }
        fn into_parts(
            self,
        ) -> (
            Self::Clock,
            Self::Watchdog,
            Self::ConfigStorage,
            Self::BlobStorage,
            Self::Bootloader,
            Self::Uid,
            Self::Trig,
            Self::Bus,
        ) {
            (
                self.clock,
                self.wdg,
                self.config,
                self.blobs,
                self.boot,
                self.uid,
                self.trig,
                self.bus,
            )
        }
    }

    #[test]
    fn platform_provides_board_level_services() {
        let mut p = TestPlatform {
            clock: TestClock,
            wdg: TestWatchdog,
            config: TestConfigStorage,
            blobs: TestBlobStorage,
            boot: NoBoot,
            uid: TestUid,
            trig: crate::math::cordic::SoftwareCordic,
            bus: 7,
        };
        assert_eq!(p.clock().now_us(), 42);
        p.watchdog_mut().feed();
        assert_eq!(*p.bus_mut(), 7);
        assert_eq!(p.uid().uid_len(), 12);
        assert!(p.vbus_adc().is_none());
        assert!(p.temp_sensor().is_none());
        let (_c, _w, _cs, _bs, _b, _u, _t, bus) = p.into_parts();
        assert_eq!(bus, 7);
    }
}
