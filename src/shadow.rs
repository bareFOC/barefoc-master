//! Opt-in write-cache for [`CommandBlock`] bursts with mandatory watchdog
//! heartbeat refresh.
//!
//! [`ShadowWriter`] deduplicates identical consecutive [`CommandBlock`] writes
//! to reduce bus traffic while guaranteeing that a write is still emitted at
//! least once every `heartbeat_interval_ticks` calls so target watchdogs never
//! starve.

use crate::client::{ClientError, ControlTableClient};
use crate::registers::CommandBlock;
use crate::scanner::MAX_NODES as DEFAULT_MAX_NODES;
use crate::transport::{Transport, TransportError};

/// Opt-in per-node [`CommandBlock`] write cache with mandatory periodic
/// heartbeat refresh.
///
/// Upstream: `bareFOC/src/control_table.rs` (`REG_COMMAND_BLOCK`,
/// `REG_WATCHDOG_TIMEOUT_MS`).
pub struct ShadowWriter<const MAX_NODES: usize = DEFAULT_MAX_NODES> {
    cache: [Option<CommandBlock>; MAX_NODES],
    ticks_since_refresh: [u32; MAX_NODES],
    heartbeat_interval_ticks: u32,
}

impl<const MAX_NODES: usize> ShadowWriter<MAX_NODES> {
    /// Create a new write cache.
    ///
    /// `heartbeat_interval_ticks` is clamped to `>= 1` so watchdog refresh can
    /// never be disabled.
    pub const fn new(heartbeat_interval_ticks: u32) -> Self {
        let interval = if heartbeat_interval_ticks == 0 {
            1
        } else {
            heartbeat_interval_ticks
        };
        Self {
            cache: [None; MAX_NODES],
            ticks_since_refresh: [0; MAX_NODES],
            heartbeat_interval_ticks: interval,
        }
    }

    /// Configured heartbeat refresh interval in ticks (always `>= 1`).
    pub const fn heartbeat_interval_ticks(&self) -> u32 {
        self.heartbeat_interval_ticks
    }

    /// Write `cmd` via `client.write_command_block(cmd)` if the cached command
    /// is empty, differs from `cmd`, or `heartbeat_interval_ticks` skipped
    /// ticks have elapsed.
    ///
    /// Returns `Ok(true)` when a bus write was performed, `Ok(false)` when
    /// skipped, or `Err(e)` if the transport failed (automatically invalidating
    /// `node_idx` so the next call retries).
    pub fn write_if_changed<T: Transport>(
        &mut self,
        node_idx: usize,
        client: &mut ControlTableClient<T>,
        cmd: &CommandBlock,
    ) -> Result<bool, ClientError<T::Error>> {
        if node_idx >= MAX_NODES {
            return Err(TransportError::InvalidAddress(node_idx as u16).into());
        }
        let needs_write = match self.cache[node_idx] {
            None => true,
            Some(cached) => {
                cached != *cmd || self.ticks_since_refresh[node_idx] >= self.heartbeat_interval_ticks
            }
        };
        if !needs_write {
            self.ticks_since_refresh[node_idx] =
                self.ticks_since_refresh[node_idx].saturating_add(1);
            return Ok(false);
        }

        match client.write_command_block(cmd) {
            Ok(()) => {
                self.cache[node_idx] = Some(*cmd);
                self.ticks_since_refresh[node_idx] = 0;
                Ok(true)
            }
            Err(err) => {
                self.cache[node_idx] = None;
                self.ticks_since_refresh[node_idx] = 0;
                Err(err)
            }
        }
    }

    /// Invalidate the cached command for a single node index.
    pub fn invalidate(&mut self, node_idx: usize) {
        if node_idx < MAX_NODES {
            self.cache[node_idx] = None;
            self.ticks_since_refresh[node_idx] = 0;
        }
    }

    /// Invalidate all cached node commands (e.g. on E-stop or bus reconnect).
    pub fn invalidate_all(&mut self) {
        for slot in &mut self.cache {
            *slot = None;
        }
        for ticks in &mut self.ticks_since_refresh {
            *ticks = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::registers::OperatingMode;
    use crate::transport::I2cTransport;
    use embedded_hal::i2c::ErrorKind;
    use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as I2cTx};

    const NODE: u8 = 0x40;

    fn sample_cmd(pos: f32) -> CommandBlock {
        CommandBlock {
            torque_enable: true,
            operating_mode: OperatingMode::Position,
            goal_position: pos,
            goal_velocity: 0.0,
            goal_current: 1.0,
        }
    }

    fn i2c_write_tx(cmd: &CommandBlock) -> I2cTx {
        let mut frame = std::vec![0x01, 0x2C];
        frame.extend_from_slice(&cmd.to_bytes());
        I2cTx::write(NODE, frame)
    }

    #[test]
    fn zero_heartbeat_is_clamped_to_one() {
        let shadow: ShadowWriter = ShadowWriter::new(0);
        assert_eq!(shadow.heartbeat_interval_ticks(), 1);
    }

    #[test]
    fn deduplicates_unchanged_writes_and_refreshes_on_heartbeat() {
        let cmd1 = sample_cmd(1.0);
        let cmd2 = sample_cmd(2.0);
        let expectations = [
            i2c_write_tx(&cmd1), // initial write
            i2c_write_tx(&cmd1), // heartbeat refresh after 2 skipped ticks
            i2c_write_tx(&cmd2), // changed command
        ];
        let mut bus = I2cMock::new(&expectations);
        {
            let mut client = ControlTableClient::new(NODE, I2cTransport::<_, 32>::new(&mut bus));
            let mut shadow: ShadowWriter<4> = ShadowWriter::new(2);

            // Initial write.
            assert!(shadow.write_if_changed(0, &mut client, &cmd1).unwrap());
            // Two skipped ticks.
            assert!(!shadow.write_if_changed(0, &mut client, &cmd1).unwrap());
            assert!(!shadow.write_if_changed(0, &mut client, &cmd1).unwrap());
            // Third tick hits heartbeat_interval_ticks (2) -> writes.
            assert!(shadow.write_if_changed(0, &mut client, &cmd1).unwrap());
            // Changed value writes immediately.
            assert!(shadow.write_if_changed(0, &mut client, &cmd2).unwrap());
        }
        bus.done();
    }

    #[test]
    fn error_invalidates_cache_so_next_tick_retries() {
        let cmd = sample_cmd(1.0);
        let expectations = [
            i2c_write_tx(&cmd),
            i2c_write_tx(&cmd).with_error(ErrorKind::Other),
            i2c_write_tx(&cmd),
        ];
        let mut bus = I2cMock::new(&expectations);
        {
            let mut client = ControlTableClient::new(NODE, I2cTransport::<_, 32>::new(&mut bus));
            let mut shadow: ShadowWriter<4> = ShadowWriter::new(10);

            assert!(shadow.write_if_changed(0, &mut client, &cmd).unwrap());
            // Force a heartbeat/change? Let's test error on a changed cmd, then retry same cmd.
            let cmd_err = cmd;
            // Invalidate first or use node 1 to trigger error on initial write:
            assert!(shadow
                .write_if_changed(1, &mut client, &cmd_err)
                .is_err());
            // Cache for node 1 must remain None, so identical cmd_err writes again.
            assert!(shadow.write_if_changed(1, &mut client, &cmd_err).unwrap());
        }
        bus.done();
    }

    #[test]
    fn invalidate_and_invalidate_all_force_rewrite() {
        let cmd = sample_cmd(0.5);
        let expectations = [
            i2c_write_tx(&cmd),
            i2c_write_tx(&cmd),
            i2c_write_tx(&cmd),
            i2c_write_tx(&cmd),
        ];
        let mut bus = I2cMock::new(&expectations);
        {
            let mut client = ControlTableClient::new(NODE, I2cTransport::<_, 32>::new(&mut bus));
            let mut shadow: ShadowWriter<4> = ShadowWriter::new(100);

            assert!(shadow.write_if_changed(0, &mut client, &cmd).unwrap());
            assert!(shadow.write_if_changed(1, &mut client, &cmd).unwrap());
            assert!(!shadow.write_if_changed(0, &mut client, &cmd).unwrap());

            shadow.invalidate(0);
            assert!(shadow.write_if_changed(0, &mut client, &cmd).unwrap());
            assert!(!shadow.write_if_changed(1, &mut client, &cmd).unwrap());

            shadow.invalidate_all();
            assert!(shadow.write_if_changed(1, &mut client, &cmd).unwrap());
        }
        bus.done();
    }

    #[test]
    fn out_of_range_node_idx_returns_invalid_address() {
        let expectations: [I2cTx; 0] = [];
        let mut bus = I2cMock::new(&expectations);
        {
            let mut client = ControlTableClient::new(NODE, I2cTransport::<_, 32>::new(&mut bus));
            let mut shadow: ShadowWriter<2> = ShadowWriter::new(1);
            assert_eq!(
                shadow.write_if_changed(2, &mut client, &sample_cmd(0.0)),
                Err(ClientError::Transport(TransportError::InvalidAddress(2)))
            );
        }
        bus.done();
    }
}
