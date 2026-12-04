//! Non-volatile configuration persistence traits.
//!
//! Provides the [`ConfigStorage`] interface to load and commit the EEPROM
//! portion (`0x00..0x60`) of the [`ControlTable`] to on-chip Flash memory
//! across power cycles, plus the [`BlobStorage`] interface for variable-length
//! board-specific records (kinematics LUTs, calibration tables).
//!
//! Contract source: `reports/hal_portability_audit.md` §2.2 and §3.3;
//! `barefoc-hal/barefoc-stm32/src/stm32h5/flash_storage.rs`
//! (`KinematicsFlashConfig`, `H5FlashStorage`) and
//! `barefoc-hal/barefoc-rp/src/flash.rs` (`RpConfigStorage`).

use crate::control_table::ControlTable;

/// Abstract interface for persisting Control Table parameters to non-volatile storage.
pub trait ConfigStorage {
    /// Storage error type returned on failure.
    type Error;

    /// Load persisted configuration from non-volatile storage into `table`.
    ///
    /// If valid configuration data is found, populates the EEPROM area (`0x00..0x60`).
    /// If no valid configuration exists or CRC verification fails, restores factory
    /// defaults and sets bit 7 (`FLASH_CORRUPT`) of `HardwareErrorStatus`.
    fn load_config(&mut self, table: &mut ControlTable) -> Result<(), Self::Error>;

    /// Commit the EEPROM area of `table` to non-volatile storage.
    fn save_config(&mut self, table: &ControlTable) -> Result<(), Self::Error>;

    /// Erase stored configuration and restore `table` to factory defaults.
    fn factory_reset(&mut self, table: &mut ControlTable) -> Result<(), Self::Error>;
}

/// Abstract interface for variable-length, keyed binary records in
/// non-volatile storage.
///
/// Complements [`ConfigStorage`]: where `ConfigStorage` is tailored to the
/// fixed-size `ControlTable` EEPROM area, `BlobStorage` covers opaque
/// board-specific records such as kinematics LUTs (`KinematicsFlashConfig`)
/// and multi-motor calibration payloads. No fixed sector offsets leak into
/// the runner — each implementation maps a logical `key` onto its own Flash
/// layout.
///
/// Implementations must be `#![no_std]` and allocation-free. Callers provide
/// the destination / source buffers so no heap is required.
pub trait BlobStorage {
    /// Storage error type returned on failure.
    type Error;

    /// Load the blob identified by `key` into `buf`.
    ///
    /// Returns `Ok(count)` with the number of bytes written on success. If
    /// `buf` is too small, implementations must return an error rather than
    /// truncating. A missing blob is reported as an error so callers can
    /// fall back to defaults explicitly.
    fn load_blob(&mut self, key: u8, buf: &mut [u8]) -> Result<usize, Self::Error>;

    /// Persist `data` as the blob identified by `key`.
    ///
    /// Implementations are responsible for wear leveling and CRC protection
    /// where the underlying medium supports it. Replacing an existing blob
    /// with the same key must be atomic from the caller's perspective.
    fn save_blob(&mut self, key: u8, data: &[u8]) -> Result<(), Self::Error>;

    /// Erase the blob identified by `key`.
    ///
    /// Erasing a key that does not exist must be treated as success so the
    /// operation is idempotent.
    fn erase_blob(&mut self, key: u8) -> Result<(), Self::Error>;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct MemoryBlobStorage {
        blob: Option<(u8, [u8; 8])>,
        len: usize,
    }

    impl BlobStorage for MemoryBlobStorage {
        type Error = ();

        fn load_blob(&mut self, key: u8, buf: &mut [u8]) -> Result<usize, Self::Error> {
            let (stored_key, stored) = self.blob.as_ref().ok_or(())?;
            if *stored_key != key || buf.len() < self.len {
                return Err(());
            }
            buf[..self.len].copy_from_slice(&stored[..self.len]);
            Ok(self.len)
        }

        fn save_blob(&mut self, key: u8, data: &[u8]) -> Result<(), Self::Error> {
            if data.len() > 8 {
                return Err(());
            }
            let mut stored = [0u8; 8];
            stored[..data.len()].copy_from_slice(data);
            self.blob = Some((key, stored));
            self.len = data.len();
            Ok(())
        }

        fn erase_blob(&mut self, _key: u8) -> Result<(), Self::Error> {
            self.blob = None;
            self.len = 0;
            Ok(())
        }
    }

    #[test]
    fn blob_storage_roundtrip() {
        let mut storage = MemoryBlobStorage::default();
        storage.save_blob(3, b"kin-lut").unwrap();
        let mut buf = [0u8; 16];
        let n = storage.load_blob(3, &mut buf).unwrap();
        assert_eq!(n, 7);
        assert_eq!(&buf[..n], b"kin-lut");
    }

    #[test]
    fn blob_storage_wrong_key_or_small_buffer_is_error() {
        let mut storage = MemoryBlobStorage::default();
        storage.save_blob(1, b"abc").unwrap();
        assert_eq!(storage.load_blob(2, &mut [0u8; 8]), Err(()));
        assert_eq!(storage.load_blob(1, &mut [0u8; 2]), Err(()));
    }

    #[test]
    fn blob_storage_erase_is_idempotent() {
        let mut storage = MemoryBlobStorage::default();
        storage.erase_blob(1).unwrap();
        storage.erase_blob(1).unwrap();
        assert_eq!(storage.load_blob(1, &mut [0u8; 8]), Err(()));
    }
}
