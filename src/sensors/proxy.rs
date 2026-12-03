//! # Unified Multi-Bus Sensor Passthrough Proxy
//!
//! Provides the protocol constants, request/status types, and a board-agnostic
//! [`execute_sensor_proxy`] dispatcher for 1-shot `I2C`, `SPI/SSI`, and `UART`
//! sensor transactions gated by motor-arming safety.

/// Maximum payload length (in bytes) for a single passthrough transaction.
pub const SENSOR_PROXY_MAX_LEN: usize = 16;

/// Passthrough bus identifier: I2C (`0`).
pub const SENSOR_PROXY_BUS_I2C: u8 = 0;
/// Passthrough bus identifier: SPI / SSI (`1`).
pub const SENSOR_PROXY_BUS_SPI: u8 = 1;
/// Passthrough bus identifier: UART (`2`).
pub const SENSOR_PROXY_BUS_UART: u8 = 2;

/// Passthrough command: idle / no-op (`0`).
pub const SENSOR_PROXY_CMD_NONE: u8 = 0;
/// Passthrough command: write-then-read (I2C) or full-duplex (SPI/UART) transfer (`1`).
pub const SENSOR_PROXY_CMD_TRANSFER: u8 = 1;
/// Passthrough command: write-only transaction (`2`).
pub const SENSOR_PROXY_CMD_WRITE: u8 = 2;
/// Passthrough command: read-only transaction (`3`).
pub const SENSOR_PROXY_CMD_READ: u8 = 3;

/// Passthrough status: completed without error (`0`).
pub const SENSOR_PROXY_STATUS_OK: u8 = 0;
/// Passthrough status: transaction in progress (`1`).
pub const SENSOR_PROXY_STATUS_BUSY: u8 = 1;
/// Passthrough status: bus error or NACK (`2`).
pub const SENSOR_PROXY_STATUS_BUS_ERR: u8 = 2;
/// Passthrough status: requested bus is not configured on this board (`3`).
pub const SENSOR_PROXY_STATUS_UNSUPPORTED_BUS: u8 = 3;
/// Passthrough status: rejected because at least one motor is armed (`4`).
pub const SENSOR_PROXY_STATUS_MOTORS_ARMED: u8 = 4;

/// Typed passthrough bus selector.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorProxyBus {
    /// I2C master bus (`0`).
    I2c = SENSOR_PROXY_BUS_I2C,
    /// SPI / SSI master bus (`1`).
    Spi = SENSOR_PROXY_BUS_SPI,
    /// UART bus (`2`).
    Uart = SENSOR_PROXY_BUS_UART,
}

impl TryFrom<u8> for SensorProxyBus {
    type Error = ();

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            SENSOR_PROXY_BUS_I2C => Ok(Self::I2c),
            SENSOR_PROXY_BUS_SPI => Ok(Self::Spi),
            SENSOR_PROXY_BUS_UART => Ok(Self::Uart),
            _ => Err(()),
        }
    }
}

/// Typed passthrough command code.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorProxyCmd {
    /// No command / idle (`0`).
    None = SENSOR_PROXY_CMD_NONE,
    /// Write-then-read or full-duplex transfer (`1`).
    Transfer = SENSOR_PROXY_CMD_TRANSFER,
    /// Write-only (`2`).
    Write = SENSOR_PROXY_CMD_WRITE,
    /// Read-only (`3`).
    Read = SENSOR_PROXY_CMD_READ,
}

impl TryFrom<u8> for SensorProxyCmd {
    type Error = ();

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            SENSOR_PROXY_CMD_NONE => Ok(Self::None),
            SENSOR_PROXY_CMD_TRANSFER => Ok(Self::Transfer),
            SENSOR_PROXY_CMD_WRITE => Ok(Self::Write),
            SENSOR_PROXY_CMD_READ => Ok(Self::Read),
            _ => Err(()),
        }
    }
}

/// Typed passthrough completion/error status.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorProxyStatus {
    /// Completed successfully (`0`).
    Ok = SENSOR_PROXY_STATUS_OK,
    /// Busy executing (`1`).
    Busy = SENSOR_PROXY_STATUS_BUSY,
    /// Bus error / NACK (`2`).
    BusErr = SENSOR_PROXY_STATUS_BUS_ERR,
    /// Bus peripheral not configured (`3`).
    UnsupportedBus = SENSOR_PROXY_STATUS_UNSUPPORTED_BUS,
    /// Rejected because motors are armed (`4`).
    MotorsArmed = SENSOR_PROXY_STATUS_MOTORS_ARMED,
}

/// Latched parameters for a 1-shot sensor bus passthrough transaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SensorProxyRequest {
    /// Target bus (`0 = I2C`, `1 = SPI/SSI`, `2 = UART`).
    pub bus: u8,
    /// Target address (7-bit I2C addr, SPI CS slot `0..3`, or UART channel).
    pub target: u8,
    /// Number of TX bytes to send (`0..=16`).
    pub tx_len: u8,
    /// Number of RX bytes to read (`0..=16`).
    pub rx_len: u8,
    /// Command (`1 = transfer`, `2 = write`, `3 = read`).
    pub cmd: u8,
    /// Shared TX/RX payload buffer.
    pub data: [u8; SENSOR_PROXY_MAX_LEN],
}

/// Board-level backend for executing 1-shot sensor bus passthrough operations.
///
/// Unimplemented buses return `Err(SENSOR_PROXY_STATUS_UNSUPPORTED_BUS)` by default.
pub trait SensorProxyBackend {
    /// Execute an I2C write-then-read (`write_read`) transaction.
    fn i2c_transfer(&mut self, _addr: u8, _tx: &[u8], _rx: &mut [u8]) -> Result<(), u8> {
        Err(SENSOR_PROXY_STATUS_UNSUPPORTED_BUS)
    }

    /// Execute an I2C write-only transaction.
    fn i2c_write(&mut self, _addr: u8, _tx: &[u8]) -> Result<(), u8> {
        Err(SENSOR_PROXY_STATUS_UNSUPPORTED_BUS)
    }

    /// Execute an I2C read-only transaction.
    fn i2c_read(&mut self, _addr: u8, _rx: &mut [u8]) -> Result<(), u8> {
        Err(SENSOR_PROXY_STATUS_UNSUPPORTED_BUS)
    }

    /// Execute an SPI/SSI transfer on chip-select slot `cs`.
    fn spi_transfer(&mut self, _cs: u8, _tx: &[u8], _rx: &mut [u8]) -> Result<(), u8> {
        Err(SENSOR_PROXY_STATUS_UNSUPPORTED_BUS)
    }

    /// Execute an SPI/SSI write-only transaction on chip-select slot `cs`.
    fn spi_write(&mut self, _cs: u8, _tx: &[u8]) -> Result<(), u8> {
        Err(SENSOR_PROXY_STATUS_UNSUPPORTED_BUS)
    }

    /// Execute an SPI/SSI read-only transaction on chip-select slot `cs`.
    fn spi_read(&mut self, _cs: u8, _rx: &mut [u8]) -> Result<(), u8> {
        Err(SENSOR_PROXY_STATUS_UNSUPPORTED_BUS)
    }

    /// Execute a UART write-then-read transaction on channel `ch`.
    fn uart_transfer(&mut self, _ch: u8, _tx: &[u8], _rx: &mut [u8]) -> Result<(), u8> {
        Err(SENSOR_PROXY_STATUS_UNSUPPORTED_BUS)
    }

    /// Execute a UART write-only transaction on channel `ch`.
    fn uart_write(&mut self, _ch: u8, _tx: &[u8]) -> Result<(), u8> {
        Err(SENSOR_PROXY_STATUS_UNSUPPORTED_BUS)
    }

    /// Execute a UART read-only transaction on channel `ch`.
    fn uart_read(&mut self, _ch: u8, _rx: &mut [u8]) -> Result<(), u8> {
        Err(SENSOR_PROXY_STATUS_UNSUPPORTED_BUS)
    }
}

/// Blanket implementation for any `embedded_hal::i2c::I2c` bus (I2C-only boards).
impl<I2C: embedded_hal::i2c::I2c> SensorProxyBackend for I2C {
    fn i2c_transfer(&mut self, addr: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), u8> {
        self.write_read(addr, tx, rx)
            .map_err(|_| SENSOR_PROXY_STATUS_BUS_ERR)
    }

    fn i2c_write(&mut self, addr: u8, tx: &[u8]) -> Result<(), u8> {
        self.write(addr, tx)
            .map_err(|_| SENSOR_PROXY_STATUS_BUS_ERR)
    }

    fn i2c_read(&mut self, addr: u8, rx: &mut [u8]) -> Result<(), u8> {
        self.read(addr, rx)
            .map_err(|_| SENSOR_PROXY_STATUS_BUS_ERR)
    }
}

/// Execute a [`SensorProxyRequest`] against `backend`, enforcing the armed-motor safety gate.
///
/// Returns `(status, rx_buffer)`. When `any_motor_armed` is `true`, no bus I/O is
/// performed and [`SENSOR_PROXY_STATUS_MOTORS_ARMED`] is returned immediately.
pub fn execute_sensor_proxy<B: SensorProxyBackend>(
    backend: &mut B,
    req: &SensorProxyRequest,
    any_motor_armed: bool,
) -> (u8, [u8; SENSOR_PROXY_MAX_LEN]) {
    if any_motor_armed {
        return (SENSOR_PROXY_STATUS_MOTORS_ARMED, req.data);
    }

    let Ok(cmd) = SensorProxyCmd::try_from(req.cmd) else {
        return (SENSOR_PROXY_STATUS_OK, req.data);
    };
    if cmd == SensorProxyCmd::None {
        return (SENSOR_PROXY_STATUS_OK, req.data);
    }

    let Ok(bus) = SensorProxyBus::try_from(req.bus) else {
        return (SENSOR_PROXY_STATUS_UNSUPPORTED_BUS, req.data);
    };

    let tx_len = (req.tx_len as usize).min(SENSOR_PROXY_MAX_LEN);
    let rx_len = (req.rx_len as usize).min(SENSOR_PROXY_MAX_LEN);
    let tx = &req.data[..tx_len];
    let mut out = [0u8; SENSOR_PROXY_MAX_LEN];
    let rx = &mut out[..rx_len];

    let res = match (bus, cmd) {
        (SensorProxyBus::I2c, SensorProxyCmd::Transfer) => backend.i2c_transfer(req.target, tx, rx),
        (SensorProxyBus::I2c, SensorProxyCmd::Write) => backend.i2c_write(req.target, tx),
        (SensorProxyBus::I2c, SensorProxyCmd::Read) => backend.i2c_read(req.target, rx),
        (SensorProxyBus::Spi, SensorProxyCmd::Transfer) => backend.spi_transfer(req.target, tx, rx),
        (SensorProxyBus::Spi, SensorProxyCmd::Write) => backend.spi_write(req.target, tx),
        (SensorProxyBus::Spi, SensorProxyCmd::Read) => backend.spi_read(req.target, rx),
        (SensorProxyBus::Uart, SensorProxyCmd::Transfer) => {
            backend.uart_transfer(req.target, tx, rx)
        }
        (SensorProxyBus::Uart, SensorProxyCmd::Write) => backend.uart_write(req.target, tx),
        (SensorProxyBus::Uart, SensorProxyCmd::Read) => backend.uart_read(req.target, rx),
        (_, SensorProxyCmd::None) => Ok(()),
    };

    match res {
        Ok(()) => (SENSOR_PROXY_STATUS_OK, out),
        Err(status) => (status, out),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MockI2c {
        expected_addr: u8,
        expected_tx: [u8; 16],
        expected_tx_len: usize,
        reply: [u8; 16],
        reply_len: usize,
        fail: bool,
        calls: usize,
    }

    impl Default for MockI2c {
        fn default() -> Self {
            Self {
                expected_addr: 0,
                expected_tx: [0; 16],
                expected_tx_len: 0,
                reply: [0; 16],
                reply_len: 0,
                fail: false,
                calls: 0,
            }
        }
    }

    #[derive(Debug)]
    struct MockErr;
    impl embedded_hal::i2c::Error for MockErr {
        fn kind(&self) -> embedded_hal::i2c::ErrorKind {
            embedded_hal::i2c::ErrorKind::Other
        }
    }
    impl embedded_hal::i2c::ErrorType for MockI2c {
        type Error = MockErr;
    }
    impl embedded_hal::i2c::I2c for MockI2c {
        fn transaction(
            &mut self,
            address: u8,
            operations: &mut [embedded_hal::i2c::Operation<'_>],
        ) -> Result<(), Self::Error> {
            self.calls += 1;
            if self.fail {
                return Err(MockErr);
            }
            assert_eq!(address, self.expected_addr);
            for op in operations {
                match op {
                    embedded_hal::i2c::Operation::Write(buf) => {
                        assert_eq!(*buf, &self.expected_tx[..self.expected_tx_len]);
                    }
                    embedded_hal::i2c::Operation::Read(buf) => {
                        let n = buf.len().min(self.reply_len);
                        buf[..n].copy_from_slice(&self.reply[..n]);
                    }
                }
            }
            Ok(())
        }
    }

    #[test]
    fn armed_motor_rejects_without_bus_io() {
        let mut i2c = MockI2c::default();
        let req = SensorProxyRequest {
            bus: SENSOR_PROXY_BUS_I2C,
            target: 0x35,
            tx_len: 1,
            rx_len: 2,
            cmd: SENSOR_PROXY_CMD_TRANSFER,
            data: [0x0E; SENSOR_PROXY_MAX_LEN],
        };
        let (status, _) = execute_sensor_proxy(&mut i2c, &req, true);
        assert_eq!(status, SENSOR_PROXY_STATUS_MOTORS_ARMED);
        assert_eq!(i2c.calls, 0);
    }

    #[test]
    fn i2c_transfer_write_read_succeeds() {
        let mut i2c = MockI2c {
            expected_addr: 0x35,
            expected_tx: {
                let mut a = [0; 16];
                a[0] = 0x0E;
                a
            },
            expected_tx_len: 1,
            reply: {
                let mut a = [0; 16];
                a[0] = 0x49;
                a[1] = 0x54;
                a
            },
            reply_len: 2,
            ..Default::default()
        };
        let mut data = [0u8; SENSOR_PROXY_MAX_LEN];
        data[0] = 0x0E;
        let req = SensorProxyRequest {
            bus: SENSOR_PROXY_BUS_I2C,
            target: 0x35,
            tx_len: 1,
            rx_len: 2,
            cmd: SENSOR_PROXY_CMD_TRANSFER,
            data,
        };
        let (status, rx) = execute_sensor_proxy(&mut i2c, &req, false);
        assert_eq!(status, SENSOR_PROXY_STATUS_OK);
        assert_eq!(&rx[..2], &[0x49, 0x54]);
        assert_eq!(i2c.calls, 1);
    }

    #[test]
    fn i2c_write_and_read_commands() {
        let mut i2c = MockI2c {
            expected_addr: 0x35,
            expected_tx: {
                let mut a = [0; 16];
                a[0] = 0x01;
                a[1] = 0x02;
                a
            },
            expected_tx_len: 2,
            reply: {
                let mut a = [0; 16];
                a[0] = 0xAA;
                a[1] = 0xBB;
                a[2] = 0xCC;
                a
            },
            reply_len: 3,
            ..Default::default()
        };

        let mut data = [0u8; SENSOR_PROXY_MAX_LEN];
        data[0] = 0x01;
        data[1] = 0x02;
        let write_req = SensorProxyRequest {
            bus: SENSOR_PROXY_BUS_I2C,
            target: 0x35,
            tx_len: 2,
            rx_len: 0,
            cmd: SENSOR_PROXY_CMD_WRITE,
            data,
        };
        let (s1, _) = execute_sensor_proxy(&mut i2c, &write_req, false);
        assert_eq!(s1, SENSOR_PROXY_STATUS_OK);

        let read_req = SensorProxyRequest {
            bus: SENSOR_PROXY_BUS_I2C,
            target: 0x35,
            tx_len: 0,
            rx_len: 3,
            cmd: SENSOR_PROXY_CMD_READ,
            data: [0u8; SENSOR_PROXY_MAX_LEN],
        };
        let (s2, rx) = execute_sensor_proxy(&mut i2c, &read_req, false);
        assert_eq!(s2, SENSOR_PROXY_STATUS_OK);
        assert_eq!(&rx[..3], &[0xAA, 0xBB, 0xCC]);
        assert_eq!(i2c.calls, 2);
    }

    #[test]
    fn i2c_nak_returns_bus_err() {
        let mut i2c = MockI2c {
            fail: true,
            ..Default::default()
        };
        let req = SensorProxyRequest {
            bus: SENSOR_PROXY_BUS_I2C,
            target: 0x35,
            tx_len: 0,
            rx_len: 1,
            cmd: SENSOR_PROXY_CMD_READ,
            data: [0u8; SENSOR_PROXY_MAX_LEN],
        };
        let (status, _) = execute_sensor_proxy(&mut i2c, &req, false);
        assert_eq!(status, SENSOR_PROXY_STATUS_BUS_ERR);
    }

    #[test]
    fn unsupported_bus_returns_status_3() {
        let mut i2c = MockI2c::default();
        let req = SensorProxyRequest {
            bus: SENSOR_PROXY_BUS_SPI,
            target: 0,
            tx_len: 2,
            rx_len: 2,
            cmd: SENSOR_PROXY_CMD_TRANSFER,
            data: [0u8; SENSOR_PROXY_MAX_LEN],
        };
        let (status, _) = execute_sensor_proxy(&mut i2c, &req, false);
        assert_eq!(status, SENSOR_PROXY_STATUS_UNSUPPORTED_BUS);
        assert_eq!(i2c.calls, 0);
    }
}
