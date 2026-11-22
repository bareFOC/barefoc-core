//! # Hardware unique identifier trait
//!
//! Provides an abstraction for querying factory-programmed electronic serial
//! numbers (silicon UIDs) across different microcontroller architectures.
//!
//! The trait provides a fixed maximum 12-byte raw UID array (`MAX_UID_BYTES = 12`)
//! where shorter hardware IDs (such as 48-bit MAC addresses or 64-bit chip IDs)
//! have trailing bytes zero-padded. It also provides a zero-heap stack-based
//! canonical ASCII hexadecimal string formatter (`CANONICAL_HEX_LEN = 24`).

/// Maximum size in bytes of a hardware unique identifier (96 bits = 12 bytes).
pub const MAX_UID_BYTES: usize = 12;

/// Length in bytes of the canonical uppercase hexadecimal representation (24 characters).
pub const CANONICAL_HEX_LEN: usize = 24;

/// Hardware unique identifier trait for silicon electronic serial numbers.
///
/// Implementations provide access to factory-programmed hardware serial numbers
/// without dynamic memory allocation.
pub trait HardwareUid {
    /// Return the raw hardware UID bytes, with any unused trailing bytes zero-padded
    /// up to [`MAX_UID_BYTES`].
    fn uid_bytes(&self) -> [u8; MAX_UID_BYTES];

    /// Return the actual number of valid bytes in the hardware UID
    /// (e.g. 6 for ESP32 MAC, 8 for RP2040/RP2350, 12 for STM32/CH32).
    fn uid_len(&self) -> usize;

    /// Format the valid UID bytes as uppercase canonical ASCII hexadecimal characters ('0'-'9', 'A'-'F').
    ///
    /// Writes into caller-provided stack buffer `out` and returns the number of ASCII bytes written
    /// (`2 * uid_len()`).
    fn format_hex(&self, out: &mut [u8; CANONICAL_HEX_LEN]) -> usize {
        const HEX_CHARS: &[u8; 16] = b"0123456789ABCDEF";
        let bytes = self.uid_bytes();
        let len = self.uid_len().min(MAX_UID_BYTES);
        for i in 0..len {
            let b = bytes[i];
            out[2 * i] = HEX_CHARS[(b >> 4) as usize];
            out[2 * i + 1] = HEX_CHARS[(b & 0x0F) as usize];
        }
        2 * len
    }

    /// Derive 6-byte Katapult CAN UUID using FastHash64 with Katapult seed `0xA16231A7`.
    ///
    /// Returns the lower 6 bytes of the 64-bit hash in little-endian order, matching
    /// Katapult CAN discovery (`flashtool.py -u <uuid>`).
    fn katapult_uuid(&self) -> [u8; 6] {
        let raw = self.uid_bytes();
        let len = self.uid_len().min(MAX_UID_BYTES);
        let hash = crate::math::fasthash::fasthash64(
            &raw[..len],
            crate::math::fasthash::KATAPULT_SEED,
        );
        let le = hash.to_le_bytes();
        [le[0], le[1], le[2], le[3], le[4], le[5]]
    }

    /// Derive 48-bit MIPI I3C Provisional ID.
    ///
    /// Format according to MIPI I3C Specification v1.0/v1.1 (bits [47:0]):
    /// - Bits [47:33] (15 bits): MIPI Manufacturer ID (`vendor_id & 0x7FFF`)
    /// - Bit [32] (1 bit): Provisioned ID Type Selector (0 = Vendor Fixed)
    /// - Bits [31:16] (16 bits): Part ID / Model ID (`model_id`)
    /// - Bits [15:12] (4 bits): Instance ID (`instance_id & 0x0F`)
    /// - Bits [11:0] (12 bits): Lower silicon UID bits (`(raw[1] & 0x0F) << 8 | raw[0]`)
    fn i3c_provisional_id(&self, vendor_id: u16, model_id: u16, instance_id: u8) -> [u8; 6] {
        let raw = self.uid_bytes();
        let b0 = ((vendor_id >> 7) & 0xFF) as u8;
        // Bit 32 is 0 (vendor fixed).
        let b1 = ((vendor_id & 0x7F) << 1) as u8;
        let b2 = (model_id >> 8) as u8;
        let b3 = (model_id & 0xFF) as u8;
        let b4 = ((instance_id & 0x0F) << 4) | (raw[1] & 0x0F);
        let b5 = raw[0];
        [b0, b1, b2, b3, b4, b5]
    }

    /// Derive a deterministic bus node ID (such as an I2C or CAN node address)
    /// within `[range_start, range_start + count)`.
    ///
    /// If `count == 0`, returns `range_start`.
    fn derive_bus_node_id(&self, range_start: u8, count: u8) -> u8 {
        if count == 0 {
            return range_start;
        }
        let raw = self.uid_bytes();
        let len = self.uid_len().min(MAX_UID_BYTES);
        let hash = crate::math::fasthash::fasthash64(
            &raw[..len],
            crate::math::fasthash::KATAPULT_SEED,
        );
        range_start + (hash % (count as u64)) as u8
    }
}

impl<T: HardwareUid + ?Sized> HardwareUid for &T {
    fn uid_bytes(&self) -> [u8; MAX_UID_BYTES] {
        (**self).uid_bytes()
    }

    fn uid_len(&self) -> usize {
        (**self).uid_len()
    }

    fn format_hex(&self, out: &mut [u8; CANONICAL_HEX_LEN]) -> usize {
        (**self).format_hex(out)
    }

    fn katapult_uuid(&self) -> [u8; 6] {
        (**self).katapult_uuid()
    }

    fn i3c_provisional_id(&self, vendor_id: u16, model_id: u16, instance_id: u8) -> [u8; 6] {
        (**self).i3c_provisional_id(vendor_id, model_id, instance_id)
    }

    fn derive_bus_node_id(&self, range_start: u8, count: u8) -> u8 {
        (**self).derive_bus_node_id(range_start, count)
    }
}

/// A static, pre-buffered hardware unique identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StaticUid {
    bytes: [u8; MAX_UID_BYTES],
    len: usize,
}

impl StaticUid {
    /// Create a new `StaticUid` from a slice of bytes.
    ///
    /// Copies up to [`MAX_UID_BYTES`] bytes and zero-pads any remaining trailing bytes.
    pub const fn from_slice(slice: &[u8]) -> Self {
        let mut bytes = [0u8; MAX_UID_BYTES];
        let len = if slice.len() > MAX_UID_BYTES {
            MAX_UID_BYTES
        } else {
            slice.len()
        };
        let mut i = 0;
        while i < len {
            bytes[i] = slice[i];
            i += 1;
        }
        Self { bytes, len }
    }

    /// Create a new `StaticUid` from a 12-byte raw array (e.g. STM32 / CH32 96-bit UID).
    pub const fn from_raw_12(bytes: [u8; 12]) -> Self {
        Self { bytes, len: 12 }
    }

    /// Create a new `StaticUid` from an 8-byte array (e.g. RP2040/RP2350 64-bit UID), zero-padding to 12 bytes.
    pub const fn from_raw_8(b: [u8; 8]) -> Self {
        Self {
            bytes: [b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], 0, 0, 0, 0],
            len: 8,
        }
    }

    /// Create a new `StaticUid` from a 6-byte array (e.g. MAC address), zero-padding to 12 bytes.
    pub const fn from_raw_6(b: [u8; 6]) -> Self {
        Self {
            bytes: [b[0], b[1], b[2], b[3], b[4], b[5], 0, 0, 0, 0, 0, 0],
            len: 6,
        }
    }
}

impl HardwareUid for StaticUid {
    fn uid_bytes(&self) -> [u8; MAX_UID_BYTES] {
        self.bytes
    }

    fn uid_len(&self) -> usize {
        self.len
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Mock12ByteUid;
    impl HardwareUid for Mock12ByteUid {
        fn uid_bytes(&self) -> [u8; MAX_UID_BYTES] {
            [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF, 0x10, 0x20, 0x30, 0x40]
        }
        fn uid_len(&self) -> usize {
            12
        }
    }

    struct Mock8ByteUid;
    impl HardwareUid for Mock8ByteUid {
        fn uid_bytes(&self) -> [u8; MAX_UID_BYTES] {
            [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x11, 0x22, 0, 0, 0, 0]
        }
        fn uid_len(&self) -> usize {
            8
        }
    }

    struct Mock6ByteUid;
    impl HardwareUid for Mock6ByteUid {
        fn uid_bytes(&self) -> [u8; MAX_UID_BYTES] {
            [0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0, 0, 0, 0, 0, 0]
        }
        fn uid_len(&self) -> usize {
            6
        }
    }

    #[test]
    fn test_mock_12_byte_formatting() {
        let uid = Mock12ByteUid;
        assert_eq!(uid.uid_len(), 12);
        let raw = uid.uid_bytes();
        assert_eq!(raw.len(), MAX_UID_BYTES);

        let mut hex_buf = [0u8; CANONICAL_HEX_LEN];
        let written = uid.format_hex(&mut hex_buf);
        assert_eq!(written, 24);
        assert_eq!(&hex_buf, b"0123456789ABCDEF10203040");
    }

    #[test]
    fn test_mock_8_byte_formatting_and_zero_padding() {
        let uid = Mock8ByteUid;
        assert_eq!(uid.uid_len(), 8);
        let raw = uid.uid_bytes();
        // Verify trailing bytes are zero padded
        assert_eq!(&raw[8..12], &[0, 0, 0, 0]);

        let mut hex_buf = [0u8; CANONICAL_HEX_LEN];
        let written = uid.format_hex(&mut hex_buf);
        assert_eq!(written, 16);
        assert_eq!(&hex_buf[..written], b"AABBCCDDEEFF1122");
    }

    #[test]
    fn test_mock_6_byte_formatting_and_zero_padding() {
        let uid = Mock6ByteUid;
        assert_eq!(uid.uid_len(), 6);
        let raw = uid.uid_bytes();
        // Verify trailing bytes are zero padded
        assert_eq!(&raw[6..12], &[0, 0, 0, 0, 0, 0]);

        let mut hex_buf = [0u8; CANONICAL_HEX_LEN];
        let written = uid.format_hex(&mut hex_buf);
        assert_eq!(written, 12);
        assert_eq!(&hex_buf[..written], b"123456789ABC");
    }

    #[test]
    fn test_static_uid_constructors() {
        let s12 = StaticUid::from_raw_12([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]);
        assert_eq!(s12.uid_len(), 12);
        assert_eq!(s12.uid_bytes()[11], 12);

        let s8 = StaticUid::from_raw_8([0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8]);
        assert_eq!(s8.uid_len(), 8);
        assert_eq!(&s8.uid_bytes()[8..12], &[0, 0, 0, 0]);

        let s6 = StaticUid::from_raw_6([0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE]);
        assert_eq!(s6.uid_len(), 6);
        assert_eq!(&s6.uid_bytes()[6..12], &[0, 0, 0, 0, 0, 0]);
        let mut buf = [0u8; CANONICAL_HEX_LEN];
        let written = s6.format_hex(&mut buf);
        assert_eq!(written, 12);
        assert_eq!(&buf[..written], b"DEADBEEFCAFE");

        let slice_uid = StaticUid::from_slice(&[0x11, 0x22]);
        assert_eq!(slice_uid.uid_len(), 2);
        assert_eq!(&slice_uid.uid_bytes()[..2], &[0x11, 0x22]);
        assert_eq!(&slice_uid.uid_bytes()[2..], &[0; 10]);
    }

    #[test]
    fn test_reference_dispatch() {
        let uid = StaticUid::from_raw_6([0x01, 0x23, 0x45, 0x67, 0x89, 0xAB]);
        let r: &dyn HardwareUid = &uid;
        assert_eq!(r.uid_len(), 6);
        let mut buf = [0u8; CANONICAL_HEX_LEN];
        let written = r.format_hex(&mut buf);
        assert_eq!(written, 12);
        assert_eq!(&buf[..written], b"0123456789AB");
    }

    #[test]
    fn test_katapult_uuid_derivation() {
        let uid = Mock12ByteUid;
        let uuid = uid.katapult_uuid();
        assert_eq!(uuid, [0x5E, 0x54, 0x8D, 0xF1, 0x33, 0x1B]);

        // Verify dispatch via reference
        let r: &dyn HardwareUid = &uid;
        assert_eq!(r.katapult_uuid(), [0x5E, 0x54, 0x8D, 0xF1, 0x33, 0x1B]);
    }

    #[test]
    fn test_i3c_provisional_id_derivation() {
        let uid = Mock12ByteUid;
        let pid = uid.i3c_provisional_id(0x0114, 0x0001, 0x02);
        assert_eq!(pid, [0x02, 0x28, 0x00, 0x01, 0x23, 0x01]);

        // Verify dispatch via reference
        let r: &dyn HardwareUid = &uid;
        assert_eq!(r.i3c_provisional_id(0x0114, 0x0001, 0x02), [0x02, 0x28, 0x00, 0x01, 0x23, 0x01]);
    }

    #[test]
    fn test_derive_bus_node_id() {
        let uid = Mock12ByteUid;
        let id = uid.derive_bus_node_id(0x10, 97);
        assert!((0x10..0x10 + 97).contains(&id));

        // Test degenerate count == 0
        assert_eq!(uid.derive_bus_node_id(0x20, 0), 0x20);

        // Verify dispatch via reference
        let r: &dyn HardwareUid = &uid;
        assert_eq!(r.derive_bus_node_id(0x10, 97), id);
    }
}
