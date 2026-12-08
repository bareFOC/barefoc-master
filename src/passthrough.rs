//! Versioned PC ↔ flight-controller bus-passthrough protocol (host side).
//!
//! This module adds a symmetric framed protocol that tunnels the existing
//! [`Transport`] operations (`write`, `read`, `send_packet`) through a flight
//! controller to downstream I2C / UART / CAN buses, or to the flight
//! controller's own local control table.
//!
//! # Wire format
//!
//! ```text
//! [0xA5][version][opcode][bus][node][hi][lo][len][payload ...][crc16]
//!    0     1        2      3    4    5   6    7      8..8+len   +2
//! ```
//!
//! - `version` is [`PROTOCOL_VERSION`] (`0x01`).
//! - Request opcodes are the `OP_*` constants; a response echoes
//!   [`response_opcode`]`(opcode)` (MSB set).
//! - In a request `[hi, lo]` is the big-endian 16-bit register pointer. In a
//!   response `hi` is the typed [`StatusCode`] and `lo` is a sub-status /
//!   reserved flag byte. Raw transfers (protocol v1.1) instead use
//!   [`Frame::raw_write`] / [`Frame::raw_read`] with
//!   [`OP_RAW_WRITE`] / [`OP_RAW_READ`].
//! - Payload bytes use the control table's little-endian encoding; the maximum
//!   payload is [`PT_MAX_PAYLOAD`] (128 bytes), so the largest frame is
//!   [`MAX_FRAME_LEN`] (138 bytes).
//! - `crc16` is CRC-16/CCITT-FALSE (poly `0x1021`, init `0xFFFF`, no
//!   reflection, final XOR `0x0000`) over bytes `0..8+len`, appended
//!   **little-endian**.
//!
//! The codec and device server live in the neutral `bareboot-passthrough`
//! crate (`bareBoot/crates/bareboot-passthrough`); this module re-exports them
//! so `barefoc-master` keeps a single source of truth for the wire format.
//!
//! Upstream: `barefoc-master/src/transport.rs` (`Transport`, framed stream),
//! `barefoc-master/src/sync.rs` (CRC helpers, broadcast disarm),
//! `barefoc-comms/barefoc-multibus/src/servo_protocol.rs` (register framing).
//! There is no C++ equivalent: this is a BareFOC-native protocol introduced by
//! the `bus-passthrough` OpenSpec change.

pub use bareboot_passthrough::{
    bus_kind, crc16_ccitt, decode_frame, encode_frame, response_opcode, BusAccess, BusKind,
    DeviceInfo, Frame, FrameError, LocalControlTable, PassthroughFramer, PassthroughServer,
    ScanMask, StatusCode, BUS_BROADCAST_ALL, BUS_CAN_BASE, BUS_CAN_LAST, BUS_CAP_CAN,
    BUS_CAP_I2C, BUS_CAP_LOCAL, BUS_CAP_UART, BUS_I2C_BASE, BUS_I2C_LAST, BUS_LOCAL,
    BUS_UART_BASE, BUS_UART_LAST, DEFAULT_WATCHDOG_MS, DEVICE_INFO_LEN, LOCAL_REG_CAPABILITIES,
    LOCAL_REG_ERROR_FLAGS, LOCAL_REG_FIRMWARE_VERSION, LOCAL_REG_MODE_STATE,
    LOCAL_REG_TEMPERATURE, LOCAL_REG_WATCHDOG_TIMEOUT_MS, MAX_FRAME_LEN, OP_EMERGENCY_STOP,
    OP_ENTER, OP_EXIT, OP_GET_INFO, OP_KEEPALIVE, OP_PING, OP_RAW_READ, OP_RAW_WRITE, OP_READ,
    OP_SCAN_BUS, OP_SYNC_WRITE, OP_WRITE, PROTOCOL_VERSION, PT_CRC_LEN, PT_HEADER_LEN,
    PT_MAX_PAYLOAD, PT_OVERHEAD, PT_SYNC, RESP_EMERGENCY_STOP, RESP_ENTER, RESP_EXIT,
    RESP_GET_INFO, RESP_KEEPALIVE, RESP_PING, RESP_RAW_READ, RESP_RAW_WRITE, RESP_READ,
    RESP_SCAN_BUS, RESP_SYNC_WRITE, RESP_WRITE, RESPONSE_FLAG, SCAN_MASK_LEN,
};

use crate::registers::{BROADCAST_ID, REG_TORQUE_ENABLE};
use crate::transport::{Transport, TransportError};

/// Map a device status code into the host [`TransportError`] space.
///
/// `BusNak` becomes `NoAcknowledge`, `BusTimeout` becomes `Timeout`, and all
/// protocol/safety statuses become `Protocol` with a stable static message.
fn map_status<E>(status: StatusCode) -> Result<(), TransportError<E>> {
    match status {
        StatusCode::Ok => Ok(()),
        StatusCode::BusNak => Err(TransportError::NoAcknowledge),
        StatusCode::BusTimeout => Err(TransportError::Timeout),
        other => Err(TransportError::Protocol(other.description())),
    }
}

/// Host-side adapter implementing [`Transport`] over a framed passthrough
/// link to a flight controller.
///
/// Replacing an `I2cTransport` with this type is the only change needed for
/// [`crate::ControlTableClient`], [`crate::BusScanner`] and
/// [`crate::SyncGroup`] to operate over passthrough.
///
/// Upstream: `barefoc-master/src/transport.rs` (`StreamTransport`); protocol
/// introduced by the `bus-passthrough` OpenSpec change.
pub struct PassthroughTransport<IO> {
    io: IO,
    bus: u8,
    entered: bool,
}

impl<IO> PassthroughTransport<IO> {
    /// Wrap a byte stream; frames target I2C bus `0` by default.
    pub const fn new(io: IO) -> Self {
        Self {
            io,
            bus: BUS_I2C_BASE,
            entered: false,
        }
    }

    /// Wrap a byte stream with an explicit default bus ID.
    pub const fn with_bus(io: IO, bus: u8) -> Self {
        Self {
            io,
            bus,
            entered: false,
        }
    }

    /// Borrow the underlying stream.
    pub const fn io(&self) -> &IO {
        &self.io
    }

    /// Mutably borrow the underlying stream.
    pub fn io_mut(&mut self) -> &mut IO {
        &mut self.io
    }

    /// Consume the adapter and return the stream.
    pub fn into_inner(self) -> IO {
        self.io
    }

    /// Default bus ID used by [`Transport::read`] / [`Transport::write`].
    pub const fn bus(&self) -> u8 {
        self.bus
    }

    /// Change the default downstream bus ID.
    pub fn set_bus(&mut self, bus: u8) {
        self.bus = bus;
    }

    /// Whether [`Self::enter_passthrough`] completed successfully on this link.
    pub const fn is_entered(&self) -> bool {
        self.entered
    }
}

impl<IO> PassthroughTransport<IO>
where
    IO: embedded_io::ErrorType + embedded_io::Read + embedded_io::Write,
{
    /// Exchange one request frame for a response frame.
    ///
    /// `response` receives up to its length of response payload bytes. The
    /// returned tuple is the typed status and sub-status flags.
    fn exchange(
        &mut self,
        opcode: u8,
        bus: u8,
        node: u8,
        reg: u16,
        payload: &[u8],
        response: Option<&mut [u8]>,
    ) -> Result<(StatusCode, u8), TransportError<IO::Error>> {
        let mut tx = [0u8; MAX_FRAME_LEN];
        let len = encode_frame(&Frame::request(opcode, bus, node, reg, payload), &mut tx).map_err(
            |e| {
                TransportError::Protocol(match e {
                    FrameError::PayloadTooLarge => "passthrough payload exceeds MTU",
                    FrameError::BufferTooSmall => "passthrough frame buffer too small",
                    _ => "passthrough frame encoding error",
                })
            },
        )?;
        self.io
            .write_all(&tx[..len])
            .map_err(TransportError::Bus)?;

        let mut rx = [0u8; MAX_FRAME_LEN];
        self.read_exact_io(&mut rx[..PT_HEADER_LEN])?;
        let payload_len = rx[7] as usize;
        if payload_len > PT_MAX_PAYLOAD {
            return Err(TransportError::Protocol(
                "passthrough response exceeds MTU",
            ));
        }
        let total = PT_OVERHEAD + payload_len;
        self.read_exact_io(&mut rx[PT_HEADER_LEN..total])?;
        let frame = decode_frame(&rx[..total]).map_err(|e| {
            TransportError::Protocol(match e {
                FrameError::InvalidCrc => "passthrough response CRC mismatch",
                FrameError::UnsupportedVersion(_) => "passthrough response version mismatch",
                _ => "passthrough malformed response",
            })
        })?;
        if frame.opcode != response_opcode(opcode) {
            return Err(TransportError::Protocol(
                "passthrough response opcode mismatch",
            ));
        }
        if let Some(out) = response {
            if out.len() < frame.payload.len() {
                return Err(TransportError::BufferTooSmall);
            }
            out[..frame.payload.len()].copy_from_slice(frame.payload);
        }
        Ok((frame.status(), frame.flags()))
    }

    fn read_exact_io(&mut self, buf: &mut [u8]) -> Result<(), TransportError<IO::Error>> {
        self.io.read_exact(buf).map_err(|e| match e {
            embedded_io::ReadExactError::Other(err) => TransportError::Bus(err),
            embedded_io::ReadExactError::UnexpectedEof => {
                TransportError::Protocol("passthrough link closed while reading frame")
            }
        })
    }

    /// Send `OP_PING` to `node` on the default bus.
    pub fn ping(&mut self, node: u8) -> Result<(), TransportError<IO::Error>> {
        let (status, _) = self.exchange(OP_PING, self.bus, node, 0, &[], None)?;
        map_status(status)?;
        Ok(())
    }

    /// Enter passthrough mode; the device refuses while any node is armed.
    pub fn enter_passthrough(&mut self) -> Result<(), TransportError<IO::Error>> {
        let (status, _) = self.exchange(
            OP_ENTER,
            BUS_BROADCAST_ALL,
            BROADCAST_ID,
            0,
            &[],
            None,
        )?;
        map_status(status)?;
        self.entered = true;
        Ok(())
    }

    /// Exit passthrough mode; the device disarms every downstream bus.
    pub fn exit_passthrough(&mut self) -> Result<(), TransportError<IO::Error>> {
        let result = self.exchange(
            OP_EXIT,
            BUS_BROADCAST_ALL,
            BROADCAST_ID,
            0,
            &[],
            None,
        );
        self.entered = false;
        let (status, _) = result?;
        map_status(status)?;
        Ok(())
    }

    /// Refresh the device watchdog without touching a downstream bus.
    pub fn keepalive(&mut self) -> Result<(), TransportError<IO::Error>> {
        let (status, _) = self.exchange(OP_KEEPALIVE, self.bus, 0, 0, &[], None)?;
        map_status(status)?;
        Ok(())
    }

    /// Emergency stop: leave passthrough and broadcast `REG_TORQUE_ENABLE = 0`.
    pub fn emergency_stop(&mut self) -> Result<(), TransportError<IO::Error>> {
        let result = self.exchange(
            OP_EMERGENCY_STOP,
            BUS_BROADCAST_ALL,
            BROADCAST_ID,
            REG_TORQUE_ENABLE,
            &[],
            None,
        );
        self.entered = false;
        let (status, _) = result?;
        map_status(status)?;
        Ok(())
    }

    /// Query device capabilities and version.
    pub fn get_info(&mut self) -> Result<DeviceInfo, TransportError<IO::Error>> {
        let mut payload = [0u8; DEVICE_INFO_LEN];
        let (status, _) = self.exchange(
            OP_GET_INFO,
            BUS_LOCAL,
            0,
            0,
            &[],
            Some(&mut payload),
        )?;
        map_status(status)?;
        DeviceInfo::decode(&payload)
            .map_err(|_| TransportError::Protocol("passthrough GET_INFO payload length"))
    }

    /// Single-round-trip I2C address discovery on `bus`.
    pub fn scan_bus_fast(&mut self, bus: u8) -> Result<ScanMask, TransportError<IO::Error>> {
        let mut payload = [0u8; SCAN_MASK_LEN];
        let (status, _) = self.exchange(OP_SCAN_BUS, bus, 0, 0, &[], Some(&mut payload))?;
        map_status(status)?;
        ScanMask::decode(&payload)
            .map_err(|_| TransportError::Protocol("passthrough SCAN_BUS payload length"))
    }

}

impl<IO> Transport for PassthroughTransport<IO>
where
    IO: embedded_io::ErrorType + embedded_io::Read + embedded_io::Write,
{
    // A single stream supplies both directions, so one error type covers both.
    type Error = IO::Error;

    fn write(&mut self, node: u8, reg: u16, bytes: &[u8]) -> Result<(), TransportError<Self::Error>> {
        let bus = self.bus;
        let (status, _) = self.exchange(OP_WRITE, bus, node, reg, bytes, None)?;
        map_status(status)?;
        Ok(())
    }

    fn read(&mut self, node: u8, reg: u16, out: &mut [u8]) -> Result<(), TransportError<Self::Error>> {
        if out.len() > PT_MAX_PAYLOAD {
            return Err(TransportError::BufferTooSmall);
        }
        let bus = self.bus;
        let (status, _) = self.exchange(OP_READ, bus, node, reg, &[], Some(out))?;
        map_status(status)?;
        Ok(())
    }

    fn send_packet(&mut self, packet: &[u8]) -> Result<(), TransportError<Self::Error>> {
        if packet.len() > PT_MAX_PAYLOAD {
            return Err(TransportError::BufferTooSmall);
        }
        let bus = self.bus;
        let (status, _) = self.exchange(
            OP_SYNC_WRITE,
            bus,
            BROADCAST_ID,
            REG_TORQUE_ENABLE,
            packet,
            None,
        )?;
        map_status(status)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::client::ControlTableClient;
    use crate::registers::{
        REG_FIRMWARE_VERSION, REG_HARDWARE_UID, REG_MODEL_NUMBER, REG_PRESENT_POSITION,
    };
    use crate::scanner::BusScanner;
    use crate::sync::SyncGroup;

    #[test]
    fn crc16_ccitt_matches_reference_vector() {
        assert_eq!(crc16_ccitt(b"123456789"), 0x29B1);
        assert_eq!(crc16_ccitt(b""), 0xFFFF);
    }

    #[test]
    fn frame_round_trip_and_exact_bytes() {
        let payload = 1.5f32.to_le_bytes();
        let frame = Frame::request(OP_WRITE, BUS_I2C_BASE, 0x40, 0x0130, &payload);
        let mut buf = [0u8; MAX_FRAME_LEN];
        let len = encode_frame(&frame, &mut buf).unwrap();
        assert_eq!(len, PT_OVERHEAD + 4);
        assert_eq!(buf[0], PT_SYNC);
        assert_eq!(buf[1], PROTOCOL_VERSION);
        assert_eq!(buf[2], OP_WRITE);
        assert_eq!(buf[3], BUS_I2C_BASE);
        assert_eq!(buf[4], 0x40);
        assert_eq!(&buf[5..7], &[0x01, 0x30]);
        assert_eq!(buf[7], 4);
        assert_eq!(&buf[8..12], &1.5f32.to_le_bytes());
        assert_eq!(
            &buf[12..14],
            &crc16_ccitt(&buf[..12]).to_le_bytes()
        );
        let decoded = decode_frame(&buf[..len]).unwrap();
        assert_eq!(decoded, frame);
        assert_eq!(decoded.register(), 0x0130);
    }

    #[test]
    fn corrupt_and_malformed_frames_are_rejected() {
        let frame = Frame::request(OP_PING, 0, 0, 0, &[]);
        let mut buf = [0u8; MAX_FRAME_LEN];
        let len = encode_frame(&frame, &mut buf).unwrap();
        buf[len - 1] ^= 0xFF;
        assert_eq!(decode_frame(&buf[..len]), Err(FrameError::InvalidCrc));
        buf[len - 1] ^= 0xFF;
        buf[1] = 0x02;
        assert_eq!(
            decode_frame(&buf[..len]),
            Err(FrameError::UnsupportedVersion(2))
        );
        buf[1] = PROTOCOL_VERSION;
        buf[0] = 0x00;
        assert_eq!(decode_frame(&buf[..len]), Err(FrameError::InvalidSync));
        assert_eq!(decode_frame(&buf[..PT_OVERHEAD - 1]), Err(FrameError::ShortFrame));
    }

    #[test]
    fn oversized_payload_is_rejected() {
        let payload = [0u8; PT_MAX_PAYLOAD + 1];
        let frame = Frame::request(OP_WRITE, 0, 1, 0, &payload);
        assert_eq!(
            encode_frame(&frame, &mut [0u8; MAX_FRAME_LEN + 1]),
            Err(FrameError::PayloadTooLarge)
        );
        let mut buf = [0u8; MAX_FRAME_LEN + 2];
        let full = Frame::request(OP_WRITE, 0, 1, 0, &[0u8; PT_MAX_PAYLOAD]);
        let len = encode_frame(&full, &mut buf).unwrap();
        assert_eq!(decode_frame(&buf[..len]).unwrap().payload.len(), PT_MAX_PAYLOAD);
        buf[7] = (PT_MAX_PAYLOAD - 1) as u8;
        assert_eq!(
            decode_frame(&buf[..len]),
            Err(FrameError::LengthMismatch)
        );
    }

    #[test]
    fn status_and_bus_partitions() {
        assert_eq!(StatusCode::from_byte(0x08), StatusCode::InvalidCrc);
        assert_eq!(StatusCode::from_byte(0xFE), StatusCode::ExecutionFault);
        assert_eq!(StatusCode::BusNak.as_byte(), 0x04);
        assert_eq!(response_opcode(OP_SCAN_BUS), RESP_SCAN_BUS);
        assert_eq!(bus_kind(0x00), BusKind::I2c);
        assert_eq!(bus_kind(0x0F), BusKind::I2c);
        assert_eq!(bus_kind(0x10), BusKind::Uart);
        assert_eq!(bus_kind(0x20), BusKind::Can);
        assert_eq!(bus_kind(BUS_LOCAL), BusKind::Local);
        assert_eq!(bus_kind(BUS_BROADCAST_ALL), BusKind::BroadcastAll);
        assert_eq!(bus_kind(0x7F), BusKind::Invalid);
    }

    #[test]
    fn v1_1_raw_frames_round_trip() {
        let write = Frame::raw_write(BUS_I2C_BASE, 0x20, &[0x01]);
        assert_eq!(write.opcode, OP_RAW_WRITE);
        assert_eq!(write.payload, &[0x01]);
        let mut buf = [0u8; MAX_FRAME_LEN];
        let len = encode_frame(&write, &mut buf).unwrap();
        assert_eq!(decode_frame(&buf[..len]).unwrap(), write);

        let read = Frame::raw_read(BUS_I2C_BASE, 0x20, 16);
        assert_eq!(read.opcode, OP_RAW_READ);
        assert_eq!(read.read_len(), 16);
        assert!(read.payload.is_empty());
        let len = encode_frame(&read, &mut buf).unwrap();
        let decoded = decode_frame(&buf[..len]).unwrap();
        assert_eq!(decoded.read_len(), 16);
        assert_eq!(decoded.opcode, OP_RAW_READ);
        assert_eq!(decoded.payload, &[] as &[u8]);
    }

    #[test]
    fn session_expired_maps_to_protocol_error() {
        assert_eq!(StatusCode::SessionExpired.as_byte(), 0x0C);
        assert_eq!(StatusCode::from_byte(0x0C), StatusCode::SessionExpired);
        let err = map_status::<TestIoError>(StatusCode::SessionExpired).unwrap_err();
        assert_eq!(
            err,
            TransportError::Protocol(StatusCode::SessionExpired.description())
        );
    }

    #[test]
    fn get_info_serializes_exact_bytes() {
        let info = DeviceInfo {
            protocol_version: 1,
            supported_buses: BUS_CAP_I2C | BUS_CAP_UART | BUS_CAP_LOCAL,
            max_payload: 128,
            firmware_version: 0x0002_0007,
        };
        let mut buf = [0u8; DEVICE_INFO_LEN];
        assert_eq!(info.encode(&mut buf), Ok(DEVICE_INFO_LEN));
        assert_eq!(buf[0], 1);
        assert_eq!(&buf[1..5], &(0x0Bu32).to_le_bytes());
        assert_eq!(&buf[5..7], &128u16.to_le_bytes());
        assert_eq!(&buf[7..11], &0x0002_0007u32.to_le_bytes());
        assert_eq!(DeviceInfo::decode(&buf), Ok(info));
    }

    #[test]
    fn scan_mask_sets_only_listed_addresses() {
        let mask = ScanMask::from_addresses(&[0x40, 0x41, 0x7F]);
        assert!(mask.contains(0x40));
        assert!(mask.contains(0x41));
        assert!(mask.contains(0x7F));
        assert!(!mask.contains(0x42));
        assert_eq!(mask.bytes[8], 0x03);
        assert_eq!(mask.bytes[15], 0x80);
        assert_eq!(ScanMask::decode(&mask.bytes), Ok(mask));
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct TestIoError;

    impl embedded_io::Error for TestIoError {
        fn kind(&self) -> embedded_io::ErrorKind {
            embedded_io::ErrorKind::Other
        }
    }

    /// In-memory stream that parses frames written by the host and queues the
    /// matching response for the next read, emulating a simple device.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum StatusMode {
        Ok,
        BusNak,
        BusTimeout,
    }

    struct LoopbackIo {
        tx: [u8; 4096],
        tx_len: usize,
        parsed: usize,
        rx: [u8; 4096],
        rx_len: usize,
        rx_pos: usize,
        mask: ScanMask,
        status: StatusMode,
    }

    impl LoopbackIo {
        fn new() -> Self {
            Self {
                tx: [0; 4096],
                tx_len: 0,
                parsed: 0,
                rx: [0; 4096],
                rx_len: 0,
                rx_pos: 0,
                mask: ScanMask::from_addresses(&[0x40, 0x41]),
                status: StatusMode::Ok,
            }
        }

        fn respond(&mut self, frame: Frame<'_>) {
            let status = match self.status {
                StatusMode::Ok => StatusCode::Ok,
                StatusMode::BusNak => StatusCode::BusNak,
                StatusMode::BusTimeout => StatusCode::BusTimeout,
            };
            let mut payload = [0u8; PT_MAX_PAYLOAD];
            let payload_len: usize = match frame.opcode {
                OP_READ => {
                    match frame.register() {
                        REG_MODEL_NUMBER => {
                            let model: u16 = if frame.node == 0x40 || frame.node == 0x41 {
                                0x0503
                            } else {
                                0xFFFF // floating bus: scanner skips it
                            };
                            payload[..2].copy_from_slice(&model.to_le_bytes());
                            2
                        }
                        REG_FIRMWARE_VERSION => {
                            payload[0] = 7;
                            1
                        }
                        REG_HARDWARE_UID => {
                            for (i, byte) in payload[..12].iter_mut().enumerate() {
                                *byte = i as u8;
                            }
                            12
                        }
                        _ => {
                            payload[..4].copy_from_slice(&1.5f32.to_le_bytes());
                            4
                        }
                    }
                }
                OP_SCAN_BUS => {
                    payload[..SCAN_MASK_LEN].copy_from_slice(&self.mask.bytes);
                    SCAN_MASK_LEN
                }
                OP_GET_INFO => {
                    let info = DeviceInfo {
                        protocol_version: PROTOCOL_VERSION,
                        supported_buses: BUS_CAP_I2C | BUS_CAP_UART | BUS_CAP_LOCAL,
                        max_payload: PT_MAX_PAYLOAD as u16,
                        firmware_version: 7,
                    };
                    info.encode(&mut payload).unwrap()
                }
                _ => 0,
            };
            let response = Frame::response(
                frame.opcode,
                frame.bus,
                frame.node,
                status,
                0,
                &payload[..payload_len],
            );
            let mut bytes = [0u8; MAX_FRAME_LEN];
            let len = encode_frame(&response, &mut bytes).unwrap();
            let end = self.rx_len + len;
            self.rx[self.rx_len..end].copy_from_slice(&bytes[..len]);
            self.rx_len = end;
        }

        fn pump(&mut self) {
            while self.parsed + PT_OVERHEAD <= self.tx_len {
                let len_field = self.tx[self.parsed + 7] as usize;
                let total = PT_OVERHEAD + len_field;
                if self.parsed + total > self.tx_len {
                    break;
                }
                let mut frame_bytes = [0u8; MAX_FRAME_LEN];
                frame_bytes[..total]
                    .copy_from_slice(&self.tx[self.parsed..self.parsed + total]);
                if let Ok(frame) = decode_frame(&frame_bytes[..total]) {
                    self.respond(frame);
                }
                self.parsed += total;
            }
        }
    }

    impl embedded_io::ErrorType for LoopbackIo {
        type Error = TestIoError;
    }

    impl embedded_io::Write for LoopbackIo {
        fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
            let n = buf.len().min(self.tx.len() - self.tx_len);
            self.tx[self.tx_len..self.tx_len + n].copy_from_slice(&buf[..n]);
            self.tx_len += n;
            self.pump();
            Ok(n)
        }

        fn flush(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    impl embedded_io::Read for LoopbackIo {
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
            let remaining = self.rx_len - self.rx_pos;
            let n = buf.len().min(remaining);
            buf[..n].copy_from_slice(&self.rx[self.rx_pos..self.rx_pos + n]);
            self.rx_pos += n;
            Ok(n)
        }
    }

    #[test]
    fn typed_client_and_sync_group_work_over_passthrough() {
        let mut transport = PassthroughTransport::new(LoopbackIo::new());
        transport.enter_passthrough().unwrap();
        assert!(transport.is_entered());

        let mut client = ControlTableClient::new(0x40, &mut transport);
        assert_eq!(client.read_u16(REG_MODEL_NUMBER).unwrap(), 0x0503);
        let value = client.read_f32(REG_PRESENT_POSITION).unwrap();
        assert_eq!(value, 1.5);
        client.write_f32(REG_PRESENT_POSITION, 2.0).unwrap();

        let mut uid = [0u8; 12];
        client.read_bytes(REG_HARDWARE_UID, 12, &mut uid).unwrap();
        assert_eq!(uid[11], 11);

        let mut group = SyncGroup::new(client.into_inner());
        group.sync_write_position(&[(1, 0.5), (2, -0.5)]).unwrap();
        let transport = group.into_inner();
        transport.exit_passthrough().unwrap();
        assert!(!transport.is_entered());
    }

    #[test]
    fn scanner_and_host_helpers_work_over_passthrough() {
        let mut transport = PassthroughTransport::new(LoopbackIo::new());
        transport.enter_passthrough().unwrap();
        let mut scanner = BusScanner::new(&mut transport);
        let nodes = scanner.scan_i2c(0x40..=0x42).unwrap();
        assert_eq!(nodes.len(), 2);
        assert_eq!(nodes[0].address, 0x40);
        assert_eq!(nodes[1].address, 0x41);

        let transport = scanner.into_inner();
        let mask = transport.scan_bus_fast(BUS_I2C_BASE).unwrap();
        assert!(mask.contains(0x40) && mask.contains(0x41));
        let info = transport.get_info().unwrap();
        assert_eq!(info.protocol_version, PROTOCOL_VERSION);
        assert_eq!(info.max_payload, PT_MAX_PAYLOAD as u16);
        transport.ping(0x40).unwrap();
        transport.keepalive().unwrap();
        transport.emergency_stop().unwrap();
    }

    #[test]
    fn status_codes_map_to_transport_errors() {
        let mut transport = PassthroughTransport::new(LoopbackIo::new());
        transport.io_mut().status = StatusMode::BusNak;
        let err = ControlTableClient::new(0x40, &mut transport)
            .read_u8(REG_FIRMWARE_VERSION)
            .unwrap_err();
        assert!(matches!(
            err,
            crate::client::ClientError::Transport(TransportError::NoAcknowledge)
        ));
        transport.io_mut().status = StatusMode::BusTimeout;
        let err = ControlTableClient::new(0x40, &mut transport)
            .read_u8(REG_FIRMWARE_VERSION)
            .unwrap_err();
        assert!(matches!(
            err,
            crate::client::ClientError::Transport(TransportError::Timeout)
        ));
        let err = transport.enter_passthrough().unwrap_err();
        assert!(matches!(err, TransportError::Timeout));
    }
}
