//! Canonical BareFOC control-table register map and protocol constants for the
//! host-side master SDK, re-exported from `barefoc-registers`.

pub use barefoc_registers::bus::*;
pub use barefoc_registers::{
    burst_block_motor, error_flags, BurstBlock, BURST_BLOCK_COMMAND, BURST_BLOCK_LIMITS_GAINS,
    BURST_BLOCK_MOTOR_BANK, BURST_BLOCK_SENSOR_BUS, BURST_BLOCK_SYSTEM, BURST_BLOCK_TELEMETRY,
    CommandBlock, OperatingMode, SensorStatus, BROADCAST_ID, CAP_BRAKE_CHOPPER,
    CAP_CURRENT_SENSE, CAP_DUAL_ENCODER, CAP_MAGNETIC_DIAGNOSTICS, CAP_POWER_TELEMETRY,
    CAP_RTOS_PROFILING, CAP_TEMPERATURE, CAP_WATCHDOG, CMD_APPLY_CONFIG, CMD_SAVE_CONFIG,
    COMMAND_BLOCK_LEN, CONTROL_TABLE_SIZE, DXL2_HEADER, ERR_EXT_BUS_WATCHDOG,
    ERR_EXT_MAGNET_FAULT, ERR_EXT_PHASE_OPEN, ERR_EXT_SENSOR_LOSS, ERR_EXT_STALL_DETECTED,
    INST_ACTION, INST_PING, INST_READ, INST_SYNC_WRITE, INST_WRITE, MAX_JOINTS,
    RUNTIME_PROFILE_BURST_BLOCKS,
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn register_offsets_match_firmware() {
        assert_eq!(REG_MODEL_NUMBER, 0x00);
        assert_eq!(REG_FIRMWARE_VERSION, 0x02);
        assert_eq!(REG_HARDWARE_UID, 0x04);
        assert_eq!(REG_OPERATING_MODE, 0x12D);
        assert_eq!(REG_COUPLING_MASK, 0xE3);
        assert_eq!(REG_TORQUE_ENABLE, 0x12C);
        assert_eq!(REG_COMMAND_BLOCK, 0x12C);
        assert_eq!(COMMAND_BLOCK_LEN, 16);
        assert_eq!(REG_REBOOT_CMD, 0x122);
        assert_eq!(REG_SAVE_CONFIG_CMD, 0x123);
        assert_eq!(REG_PROFILE_VELOCITY, 0x124);
        assert_eq!(REG_GOAL_POSITION, 0x130);
        assert_eq!(REG_GOAL_VELOCITY, 0x134);
        assert_eq!(REG_GOAL_CURRENT, 0x138);
        assert_eq!(REG_GOAL_VOLTAGE, 0x13C);
        assert_eq!(REG_HARDWARE_ERROR_STATUS, 0x140);
        assert_eq!(REG_PRESENT_POSITION, 0x144);
        assert_eq!(REG_PRESENT_VELOCITY, 0x148);
        assert_eq!(REG_PRESENT_CURRENT, 0x14C);
        assert_eq!(CONTROL_TABLE_SIZE, 512);
    }

    #[test]
    fn command_block_packs_16_le_bytes_at_0x12c() {
        let block = CommandBlock {
            torque_enable: true,
            operating_mode: OperatingMode::Position,
            goal_position: 1.5,
            goal_velocity: 20.0,
            goal_current: 2.5,
        };
        let bytes = block.to_bytes();
        assert_eq!(bytes[0], 1);
        assert_eq!(bytes[1], OperatingMode::Position as u8);
        assert_eq!(bytes[2], 0);
        assert_eq!(bytes[3], 0);
        assert_eq!(f32::from_le_bytes(bytes[4..8].try_into().unwrap()), 1.5);
        assert_eq!(f32::from_le_bytes(bytes[8..12].try_into().unwrap()), 20.0);
        assert_eq!(f32::from_le_bytes(bytes[12..16].try_into().unwrap()), 2.5);
    }
}
