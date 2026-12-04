//! BareBoot bootloader-presence abstraction for application firmware.
//!
//! The trait is intentionally minimal: it carries no MMIO and no bus logic.
//! The platform (HAL) supplies a [`crate::boot::BootTarget`] describing its
//! bootloader flash slot, application slot and SRAM bounds; the default method
//! delegates the vector-table check to the dependency-free `boot` core.
//!
//! Source contract: `bareBoot/docs/handsfree-app-updates.md` section 4.1.
//!
//! This module is gated behind the `boot` Cargo feature.

/// Supplies the BareBoot memory contract for the current MCU / board.
///
/// Implementors only report a layout. Trigger decoding, cookie writing and
/// system reset stay in the HAL / application so this crate remains portable.
#[cfg(feature = "boot")]
pub trait BootTargetProvider {
    /// Flash / SRAM layout used to locate the bootloader and its mailbox.
    fn boot_target(&self) -> crate::boot::BootTarget;

    /// Whether a Katapult/BareBoot-compatible bootloader appears to be present.
    ///
    /// Delegates to [`crate::boot::BootTarget::is_present`], which checks the
    /// initial SP and reset vector as specified in doc section 4.1.
    fn is_bareboot_present(&self) -> bool {
        self.boot_target().is_present()
    }

    /// Record the active communication bus metadata for the BareBoot handoff.
    ///
    /// `bus_type` follows the `SoftResetMailbox` encoding (0 = unspecified,
    /// 1 = I2C, 2 = I3C, 3 = CAN, 4 = UART); `node_id` is the dynamic address
    /// assigned by the host. The default is a no-op so platforms without a
    /// dynamic-address bus need not override it.
    ///
    /// Contract source: `barefoc-hal/barefoc-stm32/src/bootloader.rs`
    /// (`set_active_dynamic_node_id`, `set_active_bus_type`) and
    /// `reports/hal_portability_audit.md` §2.2 / §3.4.
    fn set_active_bus(&mut self, _bus_type: u8, _node_id: u8) {}
}

/// Disarms motor PWM bridges into high-impedance Coast mode and initiates
/// the BareBoot / Katapult bootloader hand-off sequence across system reset.
///
/// Prior to triggering reset, implementors must:
/// 1. Disarm all active motor PWM channels into high-impedance Coast mode.
/// 2. Pull gate driver enable/sleep lines (`DRV_SLEEP`) low.
/// 3. Write `SoftResetMailbox` (containing active node ID and CRC32) and the
///    `REQUEST_BOOTLOADER` cookie (`0x5984E3FA6CA1589B`) into uninitialized SRAM.
/// 4. Flush the CPU data cache (D-Cache) and execute a Data Synchronization Barrier (`dsb()`).
/// 5. Execute system reset via `SCB::sys_reset()`.
pub trait BootloaderHandoff {
    /// Perform safety disarm and enter the bootloader. Never returns.
    fn enter_bootloader(&mut self) -> !;

    /// Record the active communication bus metadata before resetting into
    /// BareBoot, so the bootloader can answer host queries on the same bus.
    ///
    /// `bus_type` follows the `SoftResetMailbox` encoding (0 = unspecified,
    /// 1 = I2C, 2 = I3C, 3 = CAN, 4 = UART); `node_id` is the dynamic address
    /// assigned by the host. The default is a no-op so existing implementations
    /// remain source-compatible; HALs with dynamic-address buses override it.
    ///
    /// Contract source: `barefoc-hal/barefoc-stm32/src/bootloader.rs`
    /// (`set_active_dynamic_node_id`, `set_active_bus_type`) and
    /// `reports/hal_portability_audit.md` §2.2 / §3.4.
    fn set_active_bus(&mut self, _bus_type: u8, _node_id: u8) {}
}

