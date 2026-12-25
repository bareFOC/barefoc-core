//! # discovery — Generic multi-sensor bus discovery primitives
//!
//! Provides board- and driver-agnostic I²C/SPI discovery types and
//! frequency-stepping bus scan helpers for on-demand sensor probing.

/// Standard probing I²C bus frequencies in Hz (50 kHz, 100 kHz, 400 kHz, 1 MHz).
pub const STANDARD_I2C_FREQUENCIES_HZ: [u32; 4] = [50_000, 100_000, 400_000, 1_000_000];

/// Standard 7-bit I²C sensor scan address range (`0x08..=0x78`).
///
/// Extends one address beyond the generic `0x77` ceiling so TI TMAG5273 C1/C2
/// magnetic sensors (factory 7-bit address `0x78`) are always discovered.
/// Represented as a [`core::ops::RangeInclusive`] so it consumes zero `.rodata`
/// bytes on flash-constrained targets.
pub const STANDARD_SENSOR_SCAN_ADDRS: core::ops::RangeInclusive<u8> = 0x08..=0x78;

/// Maximum number of discovered sensors stored in a single scan pass.
pub const MAX_DISCOVERED_SENSORS: usize = 4;

/// A sensor detected during an on-demand bus scan.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DiscoveredSensor {
    /// Canonical [`barefoc_registers::SensorType`] discriminant (`u8`).
    pub sensor_type: u8,
    /// 7-bit I²C address or SPI chip-select slot index.
    pub bus_addr_or_cs: u8,
    /// Highest reliable bus frequency in Hz observed during probing.
    pub max_freq_hz: u32,
}

impl DiscoveredSensor {
    /// Return an empty/unassigned [`DiscoveredSensor`] record.
    #[inline]
    pub const fn empty() -> Self {
        Self {
            sensor_type: 0,
            bus_addr_or_cs: 0,
            max_freq_hz: 0,
        }
    }

    /// Pack this record into the 3-byte compact `ControlTable` slot format
    /// (`[sensor_type, bus_addr_or_cs, freq_code]`).
    #[inline]
    pub const fn to_compact_bytes(&self) -> [u8; 3] {
        [
            self.sensor_type,
            self.bus_addr_or_cs,
            barefoc_registers::encode_scan_freq_hz(self.max_freq_hz),
        ]
    }

    /// Unpack a 3-byte compact `ControlTable` slot record into a [`DiscoveredSensor`].
    #[inline]
    pub const fn from_compact_bytes(bytes: [u8; 3]) -> Self {
        Self {
            sensor_type: bytes[0],
            bus_addr_or_cs: bytes[1],
            max_freq_hz: barefoc_registers::decode_scan_freq_hz(bytes[2]),
        }
    }

    /// Pack this record into a 32-bit word (`[sensor_type, bus_addr_or_cs, max_freq_khz_lo, max_freq_khz_hi]`).
    #[inline]
    pub const fn pack_u32(&self) -> u32 {
        let khz = self.max_freq_hz / 1000;
        let khz_u16 = if khz > u16::MAX as u32 {
            u16::MAX
        } else {
            khz as u16
        };
        ((khz_u16 as u32) << 16) | ((self.bus_addr_or_cs as u32) << 8) | (self.sensor_type as u32)
    }

    /// Unpack a 32-bit packed scan word into a [`DiscoveredSensor`].
    #[inline]
    pub const fn unpack_u32(raw: u32) -> Self {
        Self {
            sensor_type: (raw & 0xFF) as u8,
            bus_addr_or_cs: ((raw >> 8) & 0xFF) as u8,
            max_freq_hz: ((raw >> 16) & 0xFFFF) * 1000,
        }
    }
}

#[inline]
fn record_discovered(
    out: &mut [DiscoveredSensor],
    count: &mut usize,
    sensor_type: u8,
    addr: u8,
    freq: u32,
) {
    if let Some(existing) = out[..*count]
        .iter_mut()
        .find(|s| s.sensor_type == sensor_type && s.bus_addr_or_cs == addr)
    {
        if freq > existing.max_freq_hz {
            existing.max_freq_hz = freq;
        }
    } else if *count < out.len() {
        out[*count] = DiscoveredSensor {
            sensor_type,
            bus_addr_or_cs: addr,
            max_freq_hz: freq,
        };
        *count += 1;
    }
}

/// Scan an I²C bus across `frequencies` and `addresses`, invoking `probe(i2c, addr)`
/// to identify supported sensors.
///
/// For each `(sensor_type, addr)` detected, records or updates its entry in `out`
/// with the highest frequency at which `probe` succeeded. Returns the number of
/// distinct sensors written to `out`.
pub fn scan_i2c_bus<I2C, FSetFreq, FProbe>(
    i2c: &mut I2C,
    frequencies: &[u32],
    addresses: &[u8],
    mut set_frequency: FSetFreq,
    mut probe: FProbe,
    out: &mut [DiscoveredSensor],
) -> usize
where
    FSetFreq: FnMut(u32),
    FProbe: FnMut(&mut I2C, u8) -> Option<u8>,
{
    let mut count = 0usize;
    for &freq in frequencies {
        set_frequency(freq);
        for &addr in addresses {
            if let Some(sensor_type) = probe(i2c, addr) {
                record_discovered(out, &mut count, sensor_type, addr, freq);
            }
        }
    }
    count
}

/// Scan an I²C bus across `frequencies` and the inclusive address range
/// `start_addr..=end_addr_inclusive` without storing an address table in `.rodata`.
pub fn scan_i2c_range<I2C, FSetFreq, FProbe>(
    i2c: &mut I2C,
    frequencies: &[u32],
    start_addr: u8,
    end_addr_inclusive: u8,
    mut set_frequency: FSetFreq,
    mut probe: FProbe,
    out: &mut [DiscoveredSensor],
) -> usize
where
    FSetFreq: FnMut(u32),
    FProbe: FnMut(&mut I2C, u8) -> Option<u8>,
{
    let mut count = 0usize;
    for &freq in frequencies {
        set_frequency(freq);
        for addr in start_addr..=end_addr_inclusive {
            if let Some(sensor_type) = probe(i2c, addr) {
                record_discovered(out, &mut count, sensor_type, addr, freq);
            }
        }
    }
    count
}

/// Scan an I²C bus across [`STANDARD_I2C_FREQUENCIES_HZ`] (`50 kHz`, `100 kHz`,
/// `400 kHz`, `1 MHz`) and [`STANDARD_SENSOR_SCAN_ADDRS`] (`0x08..=0x78`).
pub fn scan_i2c_all<I2C, FSetFreq, FProbe>(
    i2c: &mut I2C,
    set_frequency: FSetFreq,
    probe: FProbe,
    out: &mut [DiscoveredSensor],
) -> usize
where
    FSetFreq: FnMut(u32),
    FProbe: FnMut(&mut I2C, u8) -> Option<u8>,
{
    scan_i2c_range(
        i2c,
        &STANDARD_I2C_FREQUENCIES_HZ,
        *STANDARD_SENSOR_SCAN_ADDRS.start(),
        *STANDARD_SENSOR_SCAN_ADDRS.end(),
        set_frequency,
        probe,
        out,
    )
}

/// Scan an I²C bus across [`STANDARD_I2C_FREQUENCIES_HZ`] (`50 kHz`, `100 kHz`,
/// `400 kHz`, `1 MHz`) for `addresses`.
pub fn scan_i2c_standard<I2C, FSetFreq, FProbe>(
    i2c: &mut I2C,
    addresses: &[u8],
    set_frequency: FSetFreq,
    probe: FProbe,
    out: &mut [DiscoveredSensor],
) -> usize
where
    FSetFreq: FnMut(u32),
    FProbe: FnMut(&mut I2C, u8) -> Option<u8>,
{
    scan_i2c_bus(
        i2c,
        &STANDARD_I2C_FREQUENCIES_HZ,
        addresses,
        set_frequency,
        probe,
        out,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use barefoc_registers::{SENSOR_TYPE_AS5600, SENSOR_TYPE_TMAG5273};

    struct MockBus<'a> {
        current_freq: &'a core::cell::Cell<u32>,
    }

    #[test]
    fn test_scan_i2c_standard_multi_sensor_highest_reliable_freq() {
        let freq_cell = core::cell::Cell::new(0u32);
        let mut bus = MockBus {
            current_freq: &freq_cell,
        };
        let addrs = [0x35u8, 0x36u8, 0x22u8];
        let mut out = [DiscoveredSensor::empty(); MAX_DISCOVERED_SENSORS];
        let mut freqs_seen = [0u32; 4];
        let mut idx = 0;

        let count = scan_i2c_standard(
            &mut bus,
            &addrs,
            |f| {
                freq_cell.set(f);
                if idx < freqs_seen.len() {
                    freqs_seen[idx] = f;
                    idx += 1;
                }
            },
            |b, addr| match addr {
                // TMAG5273 at 0x35 works up to 1 MHz
                0x35 => Some(SENSOR_TYPE_TMAG5273),
                // AS5600 at 0x36 works up to 400 kHz, fails at 1 MHz
                0x36 if b.current_freq.get() <= 400_000 => Some(SENSOR_TYPE_AS5600),
                _ => None,
            },
            &mut out,
        );

        assert_eq!(freqs_seen, STANDARD_I2C_FREQUENCIES_HZ);
        assert_eq!(count, 2);
        assert_eq!(
            out[0],
            DiscoveredSensor {
                sensor_type: SENSOR_TYPE_TMAG5273,
                bus_addr_or_cs: 0x35,
                max_freq_hz: 1_000_000,
            }
        );
        assert_eq!(
            out[1],
            DiscoveredSensor {
                sensor_type: SENSOR_TYPE_AS5600,
                bus_addr_or_cs: 0x36,
                max_freq_hz: 400_000,
            }
        );
    }

    #[test]
    fn test_discovered_sensor_packing_roundtrip() {
        let s = DiscoveredSensor {
            sensor_type: SENSOR_TYPE_AS5600,
            bus_addr_or_cs: 0x36,
            max_freq_hz: 400_000,
        };
        assert_eq!(DiscoveredSensor::from_compact_bytes(s.to_compact_bytes()), s);
        assert_eq!(DiscoveredSensor::unpack_u32(s.pack_u32()), s);
    }

    #[test]
    fn test_standard_sensor_scan_addrs_includes_tmag_variants() {
        assert_eq!(*STANDARD_SENSOR_SCAN_ADDRS.start(), 0x08);
        assert_eq!(*STANDARD_SENSOR_SCAN_ADDRS.end(), 0x78);
        for addr in [0x35u8, 0x22, 0x78, 0x44] {
            assert!(
                STANDARD_SENSOR_SCAN_ADDRS.contains(&addr),
                "missing TMAG5273 address {addr:#04x}"
            );
        }
    }

    #[test]
    fn test_scan_i2c_all_discovers_tmag_b_and_c() {
        let freq_cell = core::cell::Cell::new(0u32);
        let mut bus = MockBus {
            current_freq: &freq_cell,
        };
        let mut out = [DiscoveredSensor::empty(); MAX_DISCOVERED_SENSORS];
        let count = scan_i2c_all(
            &mut bus,
            |f| freq_cell.set(f),
            |_b, addr| match addr {
                0x22 | 0x78 => Some(SENSOR_TYPE_TMAG5273),
                _ => None,
            },
            &mut out,
        );
        assert_eq!(count, 2);
        assert_eq!(
            out[0],
            DiscoveredSensor {
                sensor_type: SENSOR_TYPE_TMAG5273,
                bus_addr_or_cs: 0x22,
                max_freq_hz: 1_000_000,
            }
        );
        assert_eq!(
            out[1],
            DiscoveredSensor {
                sensor_type: SENSOR_TYPE_TMAG5273,
                bus_addr_or_cs: 0x78,
                max_freq_hz: 1_000_000,
            }
        );
    }
}
