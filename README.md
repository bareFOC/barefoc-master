# barefoc-master

A `#![no_std]`, zero-heap host-side master controller SDK for discovering, synchronizing, and commanding multi-axis BareFOC actuator nodes over multidrop buses.

## Overview

`barefoc-master` mirrors the target firmware's canonical 384-byte control table and servo instruction set while depending only on `embedded-hal` 1.0, `embedded-io`, and `heapless`. A host MCU can discover, configure, and command BareFOC nodes without linking motor-control math, ADC, or gate-driver code.

- All register addresses are `u16` because RAM registers exceed `0xFF`.
- Multi-byte register **values** are little-endian; the I2C register pointer is a two-byte big-endian address.

## Modules

- `client` — `ControlTableClient` for typed register reads/writes and bounds-checked access
- `multibus` — `SimpleFocClient` and register helpers for `barefoc-multibus`
- `passthrough` — bus passthrough helpers
- `proxies` — high-level node proxies (`BldcFocNode`, `FishyServoNode`)
- `registers` — canonical 384-byte control table addresses, operating modes, topology presets, and error flags
- `scanner` — bus discovery utilities
- `sync` — synchronized multi-axis command helpers
- `transport` — bus transport abstractions

## Testing

```bash
cargo test
```

## License

MIT
