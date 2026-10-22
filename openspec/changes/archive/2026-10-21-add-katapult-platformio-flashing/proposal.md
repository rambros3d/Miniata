## Why

The Miniata board lacks a hardware reset button. Flashing application firmware via Katapult over I2C requires the MCU to be in bootloader mode. Manually timing resets or manually invoking debug probes interrupts the developer workflow. To enable single-step compilation and flashing (`pio run -t upload`) on the bench, PlatformIO must automate putting the target MCU into Katapult bootloader mode via CMSIS-DAP/SWD by writing the Katapult `REQUEST_CANBOOT` signature to RAM before invoking `flashtool.py` over the CH341 USB-to-I2C adapter.

## What Changes

- Add `firmware/scripts/enter_bootloader.py` PlatformIO pre-upload script using `pyocd` to write the Katapult boot signature `0x5984E3FA6CA1589BULL` to `0x20007FF8` and trigger `NVIC_SystemReset()`.
- Update `firmware/platformio.ini` to configure `upload_protocol = custom` with pre-upload script and Katapult `flashtool.py` invocation over CH341 I2C.
- Verify end-to-end `pio run -t upload` builds the binary, resets the board into Katapult, flashes the application, and validates the SHA-1 checksum.

## Capabilities

### New Capabilities
- `katapult-platformio-flashing`: Automated bootloader entry and I2C flashing integration for PlatformIO.

### Modified Capabilities
<!-- None -->

## Impact

- `firmware/platformio.ini`: updated upload protocol and script hooks.
- `firmware/scripts/enter_bootloader.py`: new PlatformIO pre-upload automation script.
- Developer workflow: single-command `pio run -t upload` flashes over I2C without hardware buttons.
