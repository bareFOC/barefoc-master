//! Atomic multi-node synchronous dispatch and broadcast failsafe frames.
//!
//! Frames use the Dynamixel v2 layout accepted by the target's
//! `StreamingServoParser` (header `FF FF FD 00`, 16-bit little-endian length,
//! 16-bit little-endian register address, 16-bit CRC).
//!
//! Upstream: `barefoc-comms/barefoc-multibus/src/servo_protocol.rs`
//! (`INST_SYNC_WRITE`, `calc_dxl2_crc`, `StreamingServoParser`),
//! `bareFOC/src/control_table.rs` (`REG_TORQUE_ENABLE`).

use crate::client::ClientError;
use crate::registers::{
    BROADCAST_ID, DXL2_HEADER, INST_ACTION, INST_SYNC_WRITE, INST_WRITE, REG_GOAL_CURRENT,
    REG_GOAL_POSITION, REG_GOAL_VELOCITY, REG_TORQUE_ENABLE,
};
use crate::scanner::MAX_NODES;
use crate::transport::{Transport, TransportError};
use heapless::Vec as HVec;

/// Maximum bytes in one compile-time-bounded dispatch packet.
///
/// Header (8) + address/length (4) + CRC (2) + 32 nodes x 5 bytes = 174 (fits in 256).
pub const MAX_PACKET_LEN: usize = 256;
/// Initial value of the Dynamixel v2 CRC-16 accumulator.
///
/// Upstream: `barefoc-comms/barefoc-multibus/src/servo_protocol.rs` (`calc_dxl2_crc`).
pub const DXL2_CRC_INIT: u16 = 0;

const SYNC_DATA_LEN: u16 = 4; // one little-endian f32 per node

/// Errors produced while packing a dispatch frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SyncError {
    /// No nodes were supplied.
    Empty,
    /// More than [`MAX_NODES`] targets were supplied.
    TooManyNodes,
    /// The caller's output buffer cannot hold the complete frame.
    BufferTooSmall,
    /// A target payload length did not match `data_len` (or `data_len == 0`).
    LengthMismatch,
}

impl<E> From<SyncError> for TransportError<E> {
    fn from(err: SyncError) -> Self {
        match err {
            SyncError::Empty => Self::Protocol("sync group is empty"),
            SyncError::TooManyNodes => Self::Protocol("too many nodes in sync group"),
            SyncError::BufferTooSmall => Self::BufferTooSmall,
            SyncError::LengthMismatch => Self::Protocol("sync write target length mismatch"),
        }
    }
}

impl core::fmt::Display for SyncError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Empty => f.write_str("sync group is empty"),
            Self::TooManyNodes => f.write_str("too many nodes in sync group"),
            Self::BufferTooSmall => f.write_str("sync frame buffer too small"),
            Self::LengthMismatch => f.write_str("sync write target length mismatch"),
        }
    }
}

/// Dynamixel v2 CRC-16 (polynomial `0x8005`, initial value [`DXL2_CRC_INIT`]).
///
/// Upstream: `barefoc-comms/barefoc-multibus/src/servo_protocol.rs` (`calc_dxl2_crc`).
pub fn calc_dxl2_crc(bytes: &[u8]) -> u16 {
    let mut crc = DXL2_CRC_INIT;
    for &byte in bytes {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x8005;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// Pack an `INST_SYNC_WRITE` frame into `out`, returning the used byte count.
///
/// The address header is a little-endian `u16`; each node contributes its id
/// followed by a little-endian `f32` target.
///
/// Upstream: `barefoc-comms/barefoc-multibus/src/servo_protocol.rs` (`INST_SYNC_WRITE`).
pub fn build_sync_write_frame(
    address: u16,
    targets: &[(u8, f32)],
    out: &mut [u8],
) -> Result<usize, SyncError> {
    if targets.is_empty() {
        return Err(SyncError::Empty);
    }
    if targets.len() > MAX_NODES {
        return Err(SyncError::TooManyNodes);
    }
    let needed = 14 + 5 * targets.len();
    if out.len() < needed {
        return Err(SyncError::BufferTooSmall);
    }

    out[..4].copy_from_slice(&DXL2_HEADER);
    out[4] = BROADCAST_ID;
    let packet_len = 7 + 5 * targets.len();
    out[5..7].copy_from_slice(&(packet_len as u16).to_le_bytes());
    out[7] = INST_SYNC_WRITE;
    out[8..10].copy_from_slice(&address.to_le_bytes());
    out[10..12].copy_from_slice(&SYNC_DATA_LEN.to_le_bytes());

    let mut offset = 12;
    for &(node, target) in targets {
        out[offset] = node;
        out[offset + 1..offset + 5].copy_from_slice(&target.to_le_bytes());
        offset += 5;
    }
    let crc = calc_dxl2_crc(&out[..offset]);
    out[offset..offset + 2].copy_from_slice(&crc.to_le_bytes());
    Ok(offset + 2)
}

/// Pack a generic `INST_SYNC_WRITE` frame with arbitrary `data_len` bytes per node.
///
/// Validates that `1..=MAX_NODES` targets are supplied, `data_len > 0`, every
/// target slice has length `data_len`, and `out` is large enough.
///
/// Upstream: `barefoc-comms/barefoc-multibus/src/servo_protocol.rs` (`INST_SYNC_WRITE`).
pub fn build_sync_write_block_frame(
    address: u16,
    data_len: u16,
    targets: &[(u8, &[u8])],
    out: &mut [u8],
) -> Result<usize, SyncError> {
    if targets.is_empty() {
        return Err(SyncError::Empty);
    }
    if targets.len() > MAX_NODES {
        return Err(SyncError::TooManyNodes);
    }
    if data_len == 0 {
        return Err(SyncError::LengthMismatch);
    }
    let dl = data_len as usize;
    for &(_, bytes) in targets {
        if bytes.len() != dl {
            return Err(SyncError::LengthMismatch);
        }
    }
    let per_node = 1 + dl;
    let needed = 14 + per_node * targets.len();
    if out.len() < needed {
        return Err(SyncError::BufferTooSmall);
    }

    out[..4].copy_from_slice(&DXL2_HEADER);
    out[4] = BROADCAST_ID;
    let packet_len = 7 + per_node * targets.len();
    out[5..7].copy_from_slice(&(packet_len as u16).to_le_bytes());
    out[7] = INST_SYNC_WRITE;
    out[8..10].copy_from_slice(&address.to_le_bytes());
    out[10..12].copy_from_slice(&data_len.to_le_bytes());

    let mut offset = 12;
    for &(node, bytes) in targets {
        out[offset] = node;
        out[offset + 1..offset + 1 + dl].copy_from_slice(bytes);
        offset += per_node;
    }
    let crc = calc_dxl2_crc(&out[..offset]);
    out[offset..offset + 2].copy_from_slice(&crc.to_le_bytes());
    Ok(offset + 2)
}

/// Pack a 10-byte Dynamixel v2 `INST_ACTION` (`0x05`) frame for `node`
/// (or [`BROADCAST_ID`] for all nodes).
///
/// Upstream: `barefoc-comms/barefoc-multibus/src/servo_protocol.rs` (`INST_ACTION`).
pub fn build_action_frame(node: u8, out: &mut [u8]) -> Result<usize, SyncError> {
    const NEEDED: usize = 10;
    if out.len() < NEEDED {
        return Err(SyncError::BufferTooSmall);
    }
    out[..4].copy_from_slice(&DXL2_HEADER);
    out[4] = node;
    out[5..7].copy_from_slice(&3u16.to_le_bytes());
    out[7] = INST_ACTION;
    let crc = calc_dxl2_crc(&out[..8]);
    out[8..10].copy_from_slice(&crc.to_le_bytes());
    Ok(NEEDED)
}

/// Pack a broadcast `INST_WRITE` frame that disarms every node by writing
/// `0` to `REG_TORQUE_ENABLE` (`0x12C`).
///
/// Upstream: `bareFOC/src/control_table.rs` (`REG_TORQUE_ENABLE`),
/// `barefoc-comms/barefoc-multibus/src/servo_protocol.rs` (`INST_WRITE`).
pub fn build_emergency_stop_frame(out: &mut [u8]) -> Result<usize, SyncError> {
    const NEEDED: usize = 13;
    if out.len() < NEEDED {
        return Err(SyncError::BufferTooSmall);
    }
    out[..4].copy_from_slice(&DXL2_HEADER);
    out[4] = BROADCAST_ID;
    out[5..7].copy_from_slice(&6u16.to_le_bytes());
    out[7] = INST_WRITE;
    out[8..10].copy_from_slice(&REG_TORQUE_ENABLE.to_le_bytes());
    out[10] = 0; // torque disable
    let crc = calc_dxl2_crc(&out[..11]);
    out[11..13].copy_from_slice(&crc.to_le_bytes());
    Ok(NEEDED)
}

/// Coordinator that batches multi-node setpoints into a single atomic bus
/// frame and dispatches broadcast failsafe frames.
///
/// Upstream: `barefoc-comms/barefoc-multibus/src/servo_protocol.rs`
/// (`parse_sync_write_setpoints` counterpart on the master side).
pub struct SyncGroup<T> {
    transport: T,
}

impl<T> SyncGroup<T> {
    /// Create a sync group that dispatches through `transport`.
    pub const fn new(transport: T) -> Self {
        Self { transport }
    }

    /// Borrow the transport.
    pub fn transport(&self) -> &T {
        &self.transport
    }

    /// Mutably borrow the transport.
    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.transport
    }

    /// Consume the group and return its transport.
    pub fn into_inner(self) -> T {
        self.transport
    }
}

impl<T: Transport> SyncGroup<T> {
    fn dispatch_with<F>(&mut self, build: F) -> Result<(), ClientError<T::Error>>
    where
        F: FnOnce(&mut [u8]) -> Result<usize, SyncError>,
    {
        let mut frame: HVec<u8, MAX_PACKET_LEN> = HVec::new();
        frame
            .resize(MAX_PACKET_LEN, 0)
            .map_err(|_| TransportError::BufferTooSmall)?;
        let len = build(&mut frame).map_err(TransportError::from)?;
        frame.truncate(len);
        self.transport.send_packet(&frame)?;
        Ok(())
    }

    /// Atomically update `REG_GOAL_POSITION` for every `(node_id, target_rad)`.
    ///
    /// Upstream: `bareFOC/src/control_table.rs` (`REG_GOAL_POSITION`).
    pub fn sync_write_position(
        &mut self,
        targets: &[(u8, f32)],
    ) -> Result<(), ClientError<T::Error>> {
        self.dispatch_with(|buf| build_sync_write_frame(REG_GOAL_POSITION, targets, buf))
    }

    /// Atomically update `REG_GOAL_VELOCITY` for every `(node_id, target_rad_s)`.
    ///
    /// Upstream: `bareFOC/src/control_table.rs` (`REG_GOAL_VELOCITY`).
    pub fn sync_write_velocity(
        &mut self,
        targets: &[(u8, f32)],
    ) -> Result<(), ClientError<T::Error>> {
        self.dispatch_with(|buf| build_sync_write_frame(REG_GOAL_VELOCITY, targets, buf))
    }

    /// Atomically update `REG_GOAL_CURRENT` for every `(node_id, target_amps)`.
    ///
    /// Upstream: `bareFOC/src/control_table.rs` (`REG_GOAL_CURRENT`).
    pub fn sync_write_current(
        &mut self,
        targets: &[(u8, f32)],
    ) -> Result<(), ClientError<T::Error>> {
        self.dispatch_with(|buf| build_sync_write_frame(REG_GOAL_CURRENT, targets, buf))
    }

    /// Atomically write an arbitrary uniform block of `data_len` bytes per node
    /// starting at `address`.
    ///
    /// Upstream: `barefoc-comms/barefoc-multibus/src/servo_protocol.rs` (`INST_SYNC_WRITE`).
    pub fn sync_write_block(
        &mut self,
        address: u16,
        data_len: u16,
        targets: &[(u8, &[u8])],
    ) -> Result<(), ClientError<T::Error>> {
        self.dispatch_with(|buf| build_sync_write_block_frame(address, data_len, targets, buf))
    }

    /// Trigger previously queued `INST_REG_WRITE` commands on `node` via
    /// `INST_ACTION` (`0x05`).
    ///
    /// Upstream: `barefoc-comms/barefoc-multibus/src/servo_protocol.rs` (`INST_ACTION`).
    pub fn action(&mut self, node: u8) -> Result<(), ClientError<T::Error>> {
        self.dispatch_with(|buf| build_action_frame(node, buf))
    }

    /// Broadcast `INST_ACTION` (`0x05`) to all nodes simultaneously.
    ///
    /// Upstream: `barefoc-comms/barefoc-multibus/src/servo_protocol.rs` (`INST_ACTION`).
    pub fn action_all(&mut self) -> Result<(), ClientError<T::Error>> {
        self.action(BROADCAST_ID)
    }

    /// Broadcast an emergency disarm: `REG_TORQUE_ENABLE = 0` on all nodes.
    ///
    /// Upstream: `bareFOC/src/control_table.rs` (`REG_TORQUE_ENABLE`).
    pub fn emergency_stop(&mut self) -> Result<(), ClientError<T::Error>> {
        self.dispatch_with(build_emergency_stop_frame)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sync_write_frame_packs_address_and_node_payloads() {
        let targets = [
            (1u8, core::f32::consts::FRAC_PI_2),
            (2, -core::f32::consts::PI),
        ];
        let mut buf = [0u8; MAX_PACKET_LEN];
        let len = build_sync_write_frame(REG_GOAL_POSITION, &targets, &mut buf).unwrap();
        assert_eq!(len, 24);
        assert_eq!(&buf[..4], &DXL2_HEADER);
        assert_eq!(buf[4], BROADCAST_ID);
        // Length = instruction(1) + addr(2) + data_len(2) + 2*5 + CRC(2) = 17.
        assert_eq!(&buf[5..7], &17u16.to_le_bytes());
        assert_eq!(buf[7], INST_SYNC_WRITE);
        assert_eq!(&buf[8..10], &0x0130u16.to_le_bytes());
        assert_eq!(&buf[10..12], &4u16.to_le_bytes());
        assert_eq!(buf[12], 1);
        assert_eq!(
            &buf[13..17],
            &core::f32::consts::FRAC_PI_2.to_le_bytes()
        );
        assert_eq!(buf[17], 2);
        assert_eq!(
            &buf[18..22],
            &(-core::f32::consts::PI).to_le_bytes()
        );
        assert_eq!(
            &buf[22..24],
            &calc_dxl2_crc(&buf[..22]).to_le_bytes()
        );
    }

    #[test]
    fn emergency_stop_frame_disables_torque_on_broadcast() {
        let mut buf = [0u8; MAX_PACKET_LEN];
        let len = build_emergency_stop_frame(&mut buf).unwrap();
        assert_eq!(len, 13);
        assert_eq!(&buf[..4], &DXL2_HEADER);
        assert_eq!(buf[4], BROADCAST_ID);
        assert_eq!(&buf[5..7], &6u16.to_le_bytes());
        assert_eq!(buf[7], INST_WRITE);
        assert_eq!(&buf[8..10], &0x012Cu16.to_le_bytes());
        assert_eq!(buf[10], 0);
        assert_eq!(&buf[11..13], &calc_dxl2_crc(&buf[..11]).to_le_bytes());
    }

    #[test]
    fn frame_builders_reject_invalid_inputs() {
        let mut buf = [0u8; 8];
        assert_eq!(
            build_sync_write_frame(REG_GOAL_POSITION, &[], &mut buf),
            Err(SyncError::Empty)
        );
        let sixteen = [(1u8, 0.0f32); MAX_NODES + 1];
        assert_eq!(
            build_sync_write_frame(REG_GOAL_POSITION, &sixteen, &mut buf),
            Err(SyncError::TooManyNodes)
        );
        assert_eq!(
            build_sync_write_frame(REG_GOAL_POSITION, &[(1, 0.0)], &mut buf),
            Err(SyncError::BufferTooSmall)
        );
        assert_eq!(
            build_emergency_stop_frame(&mut [0u8; 12]),
            Err(SyncError::BufferTooSmall)
        );
    }

    struct RecordingTransport {
        sent: HVec<u8, MAX_PACKET_LEN>,
    }

    impl Transport for RecordingTransport {
        type Error = ();

        fn write(&mut self, _node: u8, _reg: u16, _bytes: &[u8]) -> Result<(), TransportError<()>> {
            Ok(())
        }

        fn read(&mut self, _node: u8, _reg: u16, _out: &mut [u8]) -> Result<(), TransportError<()>> {
            Ok(())
        }

        fn send_packet(&mut self, packet: &[u8]) -> Result<(), TransportError<()>> {
            self.sent.clear();
            self.sent
                .extend_from_slice(packet)
                .map_err(|_| TransportError::BufferTooSmall)
        }
    }

    #[test]
    fn sync_group_dispatches_exact_frames() {
        let mut group = SyncGroup::new(RecordingTransport {
            sent: HVec::new(),
        });
        group.sync_write_position(&[(3, 0.5)]).unwrap();
        let mut expected = [0u8; MAX_PACKET_LEN];
        let len = build_sync_write_frame(REG_GOAL_POSITION, &[(3, 0.5)], &mut expected).unwrap();
        assert_eq!(&group.transport().sent[..], &expected[..len]);

        group.emergency_stop().unwrap();
        let len = build_emergency_stop_frame(&mut expected).unwrap();
        assert_eq!(&group.transport().sent[..], &expected[..len]);

        group.sync_write_velocity(&[(1, 4.0)]).unwrap();
        let len = build_sync_write_frame(REG_GOAL_VELOCITY, &[(1, 4.0)], &mut expected).unwrap();
        assert_eq!(&group.transport().sent[..], &expected[..len]);

        group.sync_write_current(&[(2, -1.5)]).unwrap();
        let len = build_sync_write_frame(REG_GOAL_CURRENT, &[(2, -1.5)], &mut expected).unwrap();
        assert_eq!(&group.transport().sent[..], &expected[..len]);

        let blk_a = [0x11u8, 0x22, 0x33];
        let blk_b = [0x44u8, 0x55, 0x66];
        group
            .sync_write_block(0x0130, 3, &[(1, &blk_a), (2, &blk_b)])
            .unwrap();
        let len = build_sync_write_block_frame(0x0130, 3, &[(1, &blk_a), (2, &blk_b)], &mut expected)
            .unwrap();
        assert_eq!(&group.transport().sent[..], &expected[..len]);

        group.action(5).unwrap();
        let len = build_action_frame(5, &mut expected).unwrap();
        assert_eq!(len, 10);
        assert_eq!(&group.transport().sent[..], &expected[..len]);

        group.action_all().unwrap();
        let len = build_action_frame(BROADCAST_ID, &mut expected).unwrap();
        assert_eq!(&group.transport().sent[..], &expected[..len]);
    }

    #[test]
    fn sync_write_block_validates_lengths_and_supports_32_nodes() {
        let mut buf = [0u8; MAX_PACKET_LEN];
        assert_eq!(
            build_sync_write_block_frame(0x130, 0, &[(1, &[])], &mut buf),
            Err(SyncError::LengthMismatch)
        );
        assert_eq!(
            build_sync_write_block_frame(0x130, 4, &[(1, &[0, 1])], &mut buf),
            Err(SyncError::LengthMismatch)
        );
        let thirty_two = [(1u8, 0.25f32); MAX_NODES];
        let len = build_sync_write_frame(REG_GOAL_POSITION, &thirty_two, &mut buf).unwrap();
        assert_eq!(len, 14 + 5 * 32);
    }
}
