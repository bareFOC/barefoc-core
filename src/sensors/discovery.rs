//! # discovery — Generic multi-sensor bus discovery primitives
//!
//! Provides board- and driver-agnostic I²C/SPI discovery types and
//! frequency-stepping bus scan helpers for on-demand sensor probing.

pub use barefoc_registers::{
    SCAN_FLAG_LIVE, SCAN_FLAG_MASK, SCAN_FLAG_SHIFT, SCAN_FLAG_UNRESPONSIVE, SCAN_FLAG_ZERO_FIELD,
    SCAN_FREQ_CODE_MASK,
};

/// Returns `true` when motor `motor_idx` needs its sensor instance rebuilt
/// because either its assigned slot changed or that slot's type/address changed.
#[inline]
pub fn motor_needs_sensor_rebind(
    motor_idx: usize,
    old_map: &[u8; 4],
    new_map: &[u8; 4],
    old_types: &[u8; 4],
    new_types: &[u8; 4],
    old_addrs: &[u8; 4],
    new_addrs: &[u8; 4],
) -> bool {
    let idx = motor_idx.min(3);
    let old_slot = old_map[idx] as usize;
    let new_slot = new_map[idx] as usize;
    let slot_changed = old_slot != new_slot;
    let slot_cfg_changed =
        new_slot < 4 && (new_types[new_slot] != old_types[new_slot] || new_addrs[new_slot] != old_addrs[new_slot]);
    slot_changed || slot_cfg_changed
}

/// Snapshot of runtime sensor slot bindings for hot-rebind change detection.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SensorBindingSnapshot {
    /// Per-slot `SensorType` discriminant (`u8`).
    pub types: [u8; 4],
    /// Per-slot 7-bit I²C address or SPI chip-select index.
    pub addrs: [u8; 4],
    /// Per-motor assigned sensor slot index.
    pub map: [u8; 4],
}

impl SensorBindingSnapshot {
    /// Returns `true` when any slot type, address, or motor→sensor mapping differs.
    #[inline]
    pub fn changed(&self, other: &Self) -> bool {
        self != other
    }

    /// Returns `true` when motor `motor_idx` needs its sensor instance rebuilt
    /// relative to `prev`.
    #[inline]
    pub fn motor_needs_rebind(&self, prev: &Self, motor_idx: usize) -> bool {
        motor_needs_sensor_rebind(
            motor_idx,
            &prev.map,
            &self.map,
            &prev.types,
            &self.types,
            &prev.addrs,
            &self.addrs,
        )
    }

    /// Return the assigned sensor slot if it is within `0..n_sensors`.
    #[inline]
    pub fn valid_slot(&self, motor_idx: usize, n_sensors: usize) -> Option<usize> {
        let slot = self.map[motor_idx.min(3)] as usize;
        if slot < n_sensors {
            Some(slot)
        } else {
            None
        }
    }
}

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
    /// 2-bit health flag (`SCAN_FLAG_LIVE`, `SCAN_FLAG_ZERO_FIELD`, `SCAN_FLAG_UNRESPONSIVE`).
    pub health_flags: u8,
}

impl DiscoveredSensor {
    /// Return an empty/unassigned [`DiscoveredSensor`] record.
    #[inline]
    pub const fn empty() -> Self {
        Self {
            sensor_type: 0,
            bus_addr_or_cs: 0,
            max_freq_hz: 0,
            health_flags: SCAN_FLAG_LIVE,
        }
    }

    /// Pack this record into the 3-byte compact `ControlTable` slot format
    /// (`[sensor_type, bus_addr_or_cs, freq_and_flags]`).
    #[inline]
    pub const fn to_compact_bytes(&self) -> [u8; 3] {
        [
            self.sensor_type,
            self.bus_addr_or_cs,
            barefoc_registers::pack_scan_byte2(self.max_freq_hz, self.health_flags),
        ]
    }

    /// Unpack a 3-byte compact `ControlTable` slot record into a [`DiscoveredSensor`].
    #[inline]
    pub const fn from_compact_bytes(bytes: [u8; 3]) -> Self {
        let (max_freq_hz, health_flags) = barefoc_registers::unpack_scan_byte2(bytes[2]);
        Self {
            sensor_type: bytes[0],
            bus_addr_or_cs: bytes[1],
            max_freq_hz,
            health_flags,
        }
    }

    /// Pack this record into a 32-bit word (`[sensor_type, bus_addr_or_cs, khz_lo, khz_hi|flags]`).
    ///
    /// Bits `16..=29` hold `max_freq_khz` (14 bits, up to 16,383 kHz) and bits `30..=31` hold
    /// `health_flags` (`SCAN_FLAG_*`).
    #[inline]
    pub const fn pack_u32(&self) -> u32 {
        let khz = self.max_freq_hz / 1000;
        let khz_u14 = if khz > 0x3FFF { 0x3FFF } else { khz };
        let flags = (self.health_flags as u32 & 0x03) << 30;
        flags | (khz_u14 << 16) | ((self.bus_addr_or_cs as u32) << 8) | (self.sensor_type as u32)
    }

    /// Unpack a 32-bit packed scan word into a [`DiscoveredSensor`].
    #[inline]
    pub const fn unpack_u32(raw: u32) -> Self {
        Self {
            sensor_type: (raw & 0xFF) as u8,
            bus_addr_or_cs: ((raw >> 8) & 0xFF) as u8,
            max_freq_hz: ((raw >> 16) & 0x3FFF) * 1000,
            health_flags: ((raw >> 30) & 0x03) as u8,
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
    health_flags: u8,
) {
    if let Some(existing) = out[..*count]
        .iter_mut()
        .find(|s| s.sensor_type == sensor_type && s.bus_addr_or_cs == addr)
    {
        let promote = match (existing.health_flags, health_flags) {
            (SCAN_FLAG_LIVE, SCAN_FLAG_LIVE) => freq > existing.max_freq_hz,
            (_, SCAN_FLAG_LIVE) => true,
            (SCAN_FLAG_LIVE, _) => false,
            _ => freq > existing.max_freq_hz,
        };
        if promote {
            existing.max_freq_hz = freq;
            existing.health_flags = health_flags;
        }
    } else if *count < out.len() {
        out[*count] = DiscoveredSensor {
            sensor_type,
            bus_addr_or_cs: addr,
            max_freq_hz: freq,
            health_flags,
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
                record_discovered(out, &mut count, sensor_type, addr, freq, SCAN_FLAG_LIVE);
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
    set_frequency: FSetFreq,
    mut probe: FProbe,
    out: &mut [DiscoveredSensor],
) -> usize
where
    FSetFreq: FnMut(u32),
    FProbe: FnMut(&mut I2C, u8) -> Option<u8>,
{
    scan_i2c_range_with_health(
        i2c,
        frequencies,
        start_addr,
        end_addr_inclusive,
        set_frequency,
        |bus, addr| probe(bus, addr).map(|ty| (ty, SCAN_FLAG_LIVE)),
        out,
    )
}

/// Scan an I²C bus across `frequencies` and the inclusive address range
/// `start_addr..=end_addr_inclusive`, recording `(sensor_type, health_flags)` per sensor.
pub fn scan_i2c_range_with_health<I2C, FSetFreq, FProbe>(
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
    FProbe: FnMut(&mut I2C, u8) -> Option<(u8, u8)>,
{
    let mut count = 0usize;
    for &freq in frequencies {
        set_frequency(freq);
        for addr in start_addr..=end_addr_inclusive {
            if let Some((sensor_type, health_flags)) = probe(i2c, addr) {
                record_discovered(out, &mut count, sensor_type, addr, freq, health_flags);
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

/// Scan an I²C bus across [`STANDARD_I2C_FREQUENCIES_HZ`] and [`STANDARD_SENSOR_SCAN_ADDRS`],
/// recording `(sensor_type, health_flags)` returned by `probe`.
pub fn scan_i2c_all_with_health<I2C, FSetFreq, FProbe>(
    i2c: &mut I2C,
    set_frequency: FSetFreq,
    probe: FProbe,
    out: &mut [DiscoveredSensor],
) -> usize
where
    FSetFreq: FnMut(u32),
    FProbe: FnMut(&mut I2C, u8) -> Option<(u8, u8)>,
{
    scan_i2c_range_with_health(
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

/// Dispatch an on-demand I²C bus scan when motors are disarmed and a scan was requested.
///
/// Runs [`scan_i2c_all_with_health`], restores the bus frequency to `restore_freq_hz`
/// (defaulting to `400_000` Hz if `0`), and returns `Some((found, count))`.
/// Returns `None` if motors are armed or no scan was requested.
pub fn dispatch_on_demand_scan<I2C, FSetFreq, FProbe>(
    i2c: &mut I2C,
    any_armed: bool,
    scan_requested: bool,
    restore_freq_hz: u32,
    mut set_frequency: FSetFreq,
    probe: FProbe,
) -> Option<([DiscoveredSensor; MAX_DISCOVERED_SENSORS], usize)>
where
    FSetFreq: FnMut(u32),
    FProbe: FnMut(&mut I2C, u8) -> Option<(u8, u8)>,
{
    if any_armed || !scan_requested {
        return None;
    }
    let mut found = [DiscoveredSensor::empty(); MAX_DISCOVERED_SENSORS];
    let count = scan_i2c_all_with_health(i2c, &mut set_frequency, probe, &mut found);
    let restore = if restore_freq_hz > 0 {
        restore_freq_hz
    } else {
        400_000
    };
    set_frequency(restore);
    Some((found, count))
}

/// Resolve the sensor-proxy status code for DMA-mode buses where blocking
/// passthrough transactions are unsupported.
#[inline]
pub const fn resolve_sensor_proxy_dma_status(any_armed: bool) -> u8 {
    if any_armed {
        crate::sensors::proxy::SENSOR_PROXY_STATUS_MOTORS_ARMED
    } else {
        crate::sensors::proxy::SENSOR_PROXY_STATUS_UNSUPPORTED_BUS
    }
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
                health_flags: SCAN_FLAG_LIVE,
            }
        );
        assert_eq!(
            out[1],
            DiscoveredSensor {
                sensor_type: SENSOR_TYPE_AS5600,
                bus_addr_or_cs: 0x36,
                max_freq_hz: 400_000,
                health_flags: SCAN_FLAG_LIVE,
            }
        );
    }

    #[test]
    fn test_discovered_sensor_packing_roundtrip() {
        for flag in [SCAN_FLAG_LIVE, SCAN_FLAG_ZERO_FIELD, SCAN_FLAG_UNRESPONSIVE] {
            let s = DiscoveredSensor {
                sensor_type: SENSOR_TYPE_AS5600,
                bus_addr_or_cs: 0x36,
                max_freq_hz: 400_000,
                health_flags: flag,
            };
            let compact = s.to_compact_bytes();
            assert_eq!(compact[0], SENSOR_TYPE_AS5600);
            assert_eq!(compact[1], 0x36);
            assert_eq!(DiscoveredSensor::from_compact_bytes(compact), s);
            assert_eq!(DiscoveredSensor::unpack_u32(s.pack_u32()), s);
        }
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
                health_flags: SCAN_FLAG_LIVE,
            }
        );
        assert_eq!(
            out[1],
            DiscoveredSensor {
                sensor_type: SENSOR_TYPE_TMAG5273,
                bus_addr_or_cs: 0x78,
                max_freq_hz: 1_000_000,
                health_flags: SCAN_FLAG_LIVE,
            }
        );
    }

    #[test]
    fn test_scan_i2c_all_with_health_preserves_flags() {
        let freq_cell = core::cell::Cell::new(0u32);
        let mut bus = MockBus {
            current_freq: &freq_cell,
        };
        let mut out = [DiscoveredSensor::empty(); MAX_DISCOVERED_SENSORS];
        let count = scan_i2c_all_with_health(
            &mut bus,
            |f| freq_cell.set(f),
            |b, addr| match addr {
                0x35 => Some((SENSOR_TYPE_TMAG5273, SCAN_FLAG_LIVE)),
                0x22 => Some((SENSOR_TYPE_TMAG5273, SCAN_FLAG_ZERO_FIELD)),
                0x78 if b.current_freq.get() <= 400_000 => {
                    Some((SENSOR_TYPE_TMAG5273, SCAN_FLAG_UNRESPONSIVE))
                }
                _ => None,
            },
            &mut out,
        );
        assert_eq!(count, 3);
        assert_eq!(out[0].bus_addr_or_cs, 0x22);
        assert_eq!(out[0].health_flags, SCAN_FLAG_ZERO_FIELD);
        assert_eq!(out[1].bus_addr_or_cs, 0x35);
        assert_eq!(out[1].health_flags, SCAN_FLAG_LIVE);
        assert_eq!(out[2].bus_addr_or_cs, 0x78);
        assert_eq!(out[2].max_freq_hz, 400_000);
        assert_eq!(out[2].health_flags, SCAN_FLAG_UNRESPONSIVE);
    }

    #[test]
    fn sensor_binding_snapshot_detects_changes_and_rebind() {
        let a = SensorBindingSnapshot {
            types: [1, 2, 0, 0],
            addrs: [0x22, 0x35, 0, 0],
            map: [0, 1, 2, 3],
        };
        assert!(!a.changed(&a));
        assert!(!a.motor_needs_rebind(&a, 0));
        let mut b = a;
        b.addrs[1] = 0x78;
        assert!(b.changed(&a));
        assert!(!b.motor_needs_rebind(&a, 0));
        assert!(b.motor_needs_rebind(&a, 1));
        assert_eq!(b.valid_slot(1, 2), Some(1));
        assert_eq!(b.valid_slot(2, 2), None);
    }

    #[test]
    fn dispatch_on_demand_scan_gates_and_restores_freq() {
        let freq = core::cell::Cell::new(0u32);
        let mut bus = MockBus {
            current_freq: &freq,
        };
        assert!(dispatch_on_demand_scan(
            &mut bus,
            true,
            true,
            250_000,
            |f| freq.set(f),
            |_b, _a| Some((SENSOR_TYPE_TMAG5273, SCAN_FLAG_LIVE)),
        )
        .is_none());
        assert!(dispatch_on_demand_scan(
            &mut bus,
            false,
            false,
            250_000,
            |f| freq.set(f),
            |_b, _a| Some((SENSOR_TYPE_TMAG5273, SCAN_FLAG_LIVE)),
        )
        .is_none());

        let (found, count) = dispatch_on_demand_scan(
            &mut bus,
            false,
            true,
            0, // defaults to 400 kHz restore
            |f| freq.set(f),
            |_b, addr| (addr == 0x35).then_some((SENSOR_TYPE_TMAG5273, SCAN_FLAG_LIVE)),
        )
        .expect("scan should run when disarmed and requested");
        assert_eq!(count, 1);
        assert_eq!(found[0].bus_addr_or_cs, 0x35);
        assert_eq!(freq.get(), 400_000);

        assert_eq!(
            resolve_sensor_proxy_dma_status(true),
            crate::sensors::proxy::SENSOR_PROXY_STATUS_MOTORS_ARMED
        );
        assert_eq!(
            resolve_sensor_proxy_dma_status(false),
            crate::sensors::proxy::SENSOR_PROXY_STATUS_UNSUPPORTED_BUS
        );
    }
}
