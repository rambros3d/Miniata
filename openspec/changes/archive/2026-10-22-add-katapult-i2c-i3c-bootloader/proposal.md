## Why

In multi-servo robotics, daisy-chained devices share a common communication harness. While point-to-point UART requires dedicated ports or transceiver multiplexing for each actuator, I2C and I3C provide native multi-drop addressing across the existing two wire lines (`PB6` SCL, `PB7` SDA). 

Adding configurable **I2C Target** and **I3C Target (with I2C fallback)** transports to Katapult enables over-the-wire firmware updates to individual addressed servos on a shared bus without requiring wiring changes or physical intervention.

## What Changes

- **Add Configurable I2C & I3C Transports to Katapult**:
  - Add Kconfig menu options for `I2C (on I2C1 PB6/PB7)` and `I3C with I2C fallback (on I3C1 PB6/PB7)`.
  - Add configurable target address (`CONFIG_I2C_TARGET_ADDRESS`, default `0x30`).
- **Implement I2C1 Target Driver (`src/stm32/i2c_target.c`)**:
  - Configure `I2C1` peripheral on `PB6` (SCL, AF4) and `PB7` (SDA, AF4).
  - Handle master-write command reception and master-read ACK responses with hardware clock stretching during flash operations.
- **Implement I3C1 Target Driver (`src/stm32/i3c_target.c`)**:
  - Configure `I3C1` peripheral on `PB6` (SCL, AF3) and `PB7` (SDA, AF3) in target mode.
  - Implement Common Command Code (CCC) handling (`ENTDAA`, `RSTDAA`, `SETDASA`) and private SDR transfers up to 12.5 MHz with native legacy I2C fallback.
- **Host Flashtool Extensions (`flashtool.py`)**:
  - Implement an `I2CInterface` (Linux `/dev/i2c-*` / `smbus2` or USB adapter) and `I3CInterface` in `flashtool.py`.

## Capabilities

### New Capabilities
- `katapult-i2c-i3c-transport`: Covers I2C and I3C target mode peripheral drivers in Katapult, packet buffering, master-polled request/response handling, hardware clock stretching flow control, and host flashtool adapter extensions.

### Modified Capabilities
<!-- None -->

## Impact

- **Katapult Footprint**: Increases compiled binary by ~0.8 KB (I2C) or ~1.8 KB (I3C), easily fitting in the remaining 5.6 KB margin of Flash Sector 0.
- **Application Compatibility**: No change to application start address (`0x08002000`).
- **Tooling**: `flashtool.py` gains `-i /dev/i2c-X -a 0x30` and I3C adapter target parameters.
