//! # fasthash — FastHash64 implementation
//!
//! Provides a zero-allocation, `#![no_std]` implementation of Zilong Tan's
//! FastHash64 compression algorithm matching Katapult CAN discovery.
//!
//! Upstream reference: Zilong Tan (2012) and Katapult `src/generic/canserial.c`.

/// Default FastHash seed used by Katapult CAN flashtool (`0xA16231A7`).
pub const KATAPULT_SEED: u64 = 0xA162_31A7;

/// 64-bit mixer function from Zilong Tan's FastHash.
#[inline]
const fn mix(mut h: u64) -> u64 {
    h ^= h >> 23;
    h = h.wrapping_mul(0x2127_599B_F432_5C37);
    h ^= h >> 47;
    h
}

/// Compute 64-bit FastHash over a byte slice with the given seed.
///
/// Operates on 8-byte little-endian words, folding trailing bytes into a final
/// mixed accumulator. Compatible with upstream Katapult discovery UUID derivation.
pub const fn fasthash64(buf: &[u8], seed: u64) -> u64 {
    const M: u64 = 0x8803_55F2_1E6D_1965;
    let len = buf.len();
    let mut h = seed ^ (len as u64).wrapping_mul(M);

    let chunks_len = len / 8;
    let mut i = 0;
    while i < chunks_len {
        let offset = i * 8;
        let v = u64::from_le_bytes([
            buf[offset],
            buf[offset + 1],
            buf[offset + 2],
            buf[offset + 3],
            buf[offset + 4],
            buf[offset + 5],
            buf[offset + 6],
            buf[offset + 7],
        ]);
        h ^= mix(v);
        h = h.wrapping_mul(M);
        i += 1;
    }

    let rem_len = len & 7;
    if rem_len > 0 {
        let rem_offset = chunks_len * 8;
        let mut v = 0u64;
        let mut j = 0;
        while j < rem_len {
            v |= (buf[rem_offset + j] as u64) << (j * 8);
            j += 1;
        }
        h ^= mix(v);
        h = h.wrapping_mul(M);
    }

    mix(h)
}

/// Compute 32-bit FastHash by converting 64-bit hash to Fermat residue.
pub const fn fasthash32(buf: &[u8], seed: u32) -> u32 {
    let h = fasthash64(buf, seed as u64);
    h.wrapping_sub(h >> 32) as u32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_fasthash64_known_katapult_vectors() {
        // UID 0123456789ABCDEF10203040 (12 bytes)
        let uid1 = [
            0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF, 0x10, 0x20, 0x30, 0x40,
        ];
        let h1 = fasthash64(&uid1, KATAPULT_SEED);
        assert_eq!(h1, 0xF90A_1B33_F18D_545E);

        let le_bytes = h1.to_le_bytes();
        let expected_uuid = [0x5E, 0x54, 0x8D, 0xF1, 0x33, 0x1B];
        assert_eq!(&le_bytes[..6], &expected_uuid);
    }

    #[test]
    fn test_fasthash64_empty_buffer() {
        let empty: [u8; 0] = [];
        let h = fasthash64(&empty, 0);
        let expected = mix(0);
        assert_eq!(h, expected);
    }

    #[test]
    fn test_fasthash64_exact_8_bytes() {
        let b = [1, 2, 3, 4, 5, 6, 7, 8];
        let h = fasthash64(&b, 0x1234_5678);
        assert_ne!(h, 0);
    }

    #[test]
    fn test_fasthash32_returns_fermat_residue() {
        let buf = b"hello";
        let h64 = fasthash64(buf, 42);
        let expected = (h64.wrapping_sub(h64 >> 32)) as u32;
        assert_eq!(fasthash32(buf, 42), expected);
    }
}
