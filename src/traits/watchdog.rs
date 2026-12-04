//! # traits::watchdog — hardware-agnostic watchdog and boot guard
//!
//! Abstracts the MCU-independent contract used by `bareFOC` runners to keep
//! an independent watchdog timer serviced and to disarm the BareBoot
//! boot-loop guard after a healthy application startup.
//!
//! The STM32 implementation lives in `barefoc-stm32::bootloader` and wraps
//! `feed_iwdg()` (IWDG reload) and `clear_boot_loop_guard()`; other HALs
//! (`barefoc-rp`, `barefoc-py32`, `barefoc-esp32`, `barefoc-ch32`) can
//! implement the same trait for their native watchdog peripherals without
//! changing any runner code.
//!
//! Contract source: `reports/hal_portability_audit.md` §2.2 and §3.1, and
//! `barefoc-hal/barefoc-stm32/src/bootloader.rs` (`feed_iwdg`,
//! `clear_boot_loop_guard`). Follows `PORTING_GUIDELINES.md` §1
//! "Pattern 1: C++ Virtual Dispatch → Rust Generics": a monomorphized
//! trait with no dynamic allocation and no `unsafe` in this crate.

/// Hardware-agnostic watchdog feeding and boot-loop guard control.
///
/// Implementors are expected to be zero-sized or to hold only a handle to
/// the platform watchdog peripheral. All methods take `&mut self` so that
/// stateful implementations (e.g. a software watchdog with a cached
/// timeout) can update it without interior mutability.
pub trait Watchdog {
    /// Initialise the watchdog with a timeout in milliseconds.
    ///
    /// On STM32 this configures the IWDG prescaler / reload register; on
    /// platforms without an independent watchdog the implementation may be
    /// a no-op. Implementations must be idempotent.
    fn init(&mut self, timeout_ms: u32);

    /// Reload / "kick" the watchdog so the MCU is not reset.
    ///
    /// Called from the runner's main control and communications loops. Must
    /// be safe to call at any frequency; superfluous feeds are harmless.
    fn feed(&mut self);

    /// Clear the BareBoot boot-loop attempt counter after a healthy startup.
    ///
    /// This signals to the bootloader that the application booted without
    /// fault, so the next reset does not fall back to bootloader mode.
    /// Implementations that do not use a boot-loop guard may leave this as
    /// a no-op.
    fn clear_boot_guard(&mut self);
}

/// No-op [`Watchdog`] used by host tests and platforms without a watchdog.
#[derive(Debug, Default, Clone, Copy)]
pub struct NoopWatchdog;

impl Watchdog for NoopWatchdog {
    fn init(&mut self, _timeout_ms: u32) {}
    fn feed(&mut self) {}
    fn clear_boot_guard(&mut self) {}
}

/// Blanket implementation for mutable references, mirroring the pattern
/// used by [`crate::traits::HardwareUid`].
impl<T: Watchdog + ?Sized> Watchdog for &mut T {
    fn init(&mut self, timeout_ms: u32) {
        (**self).init(timeout_ms);
    }
    fn feed(&mut self) {
        (**self).feed();
    }
    fn clear_boot_guard(&mut self) {
        (**self).clear_boot_guard();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::Cell;

    #[derive(Default)]
    struct CountingWatchdog {
        inits: Cell<u32>,
        feeds: Cell<u32>,
        cleared: Cell<u32>,
    }

    impl Watchdog for CountingWatchdog {
        fn init(&mut self, _timeout_ms: u32) {
            self.inits.set(self.inits.get() + 1);
        }
        fn feed(&mut self) {
            self.feeds.set(self.feeds.get() + 1);
        }
        fn clear_boot_guard(&mut self) {
            self.cleared.set(self.cleared.get() + 1);
        }
    }

    #[test]
    fn noop_watchdog_methods_are_callable() {
        let mut w = NoopWatchdog;
        w.init(100);
        w.feed();
        w.clear_boot_guard();
    }

    #[test]
    fn counting_watchdog_tracks_calls() {
        let mut w = CountingWatchdog::default();
        w.init(50);
        w.feed();
        w.feed();
        w.clear_boot_guard();
        assert_eq!(w.inits.get(), 1);
        assert_eq!(w.feeds.get(), 2);
        assert_eq!(w.cleared.get(), 1);
    }

    #[test]
    fn mutable_reference_dispatch_delegates() {
        let mut w = CountingWatchdog::default();
        {
            let r = &mut w;
            r.init(10);
            r.feed();
            r.clear_boot_guard();
        }
        assert_eq!(w.inits.get(), 1);
        assert_eq!(w.feeds.get(), 1);
        assert_eq!(w.cleared.get(), 1);
    }
}
