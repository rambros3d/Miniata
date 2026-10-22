## Why

The STM32H503 MCU routes both the native `I2C1` and `I3C1` peripherals to the same physical pins (`PB6` = SCL, `PB7` = SDA) using different alternate functions (AF4 for I2C1, AF3 for I3C1). In hardware, the STM32H5 I3C target peripheral cannot act as an autonomous legacy I2C slave without an active I3C controller performing Dynamic Address Assignment (`ENTDAA`). 

To allow the Miniata board to bootload flexibly whether connected to a standard USB-to-I2C adapter (like the CH341) or a dedicated USB-to-I3C adapter (like the Binho Supernova) without requiring different bootloader flashes, Katapult requires explicit configuration choices in `make menuconfig` and a dynamic auto-detection fallback driver.

## What Changes

- Add three distinct communication choices in Katapult's `make menuconfig` for STM32 targets with I3C:
  1. **I2C (on I2C1 PB6/PB7)**: Pure I2C target mode (AF4).
  2. **I3C with I2C fallback (auto-detect on PB6/PB7)**: Dynamic auto-detect mode listening on `I2C1` for Katapult address `0x30` and I3C broadcast `0x7E`, switching automatically to `I3C1` (AF3) upon detecting an I3C broadcast.
  3. **I3C only (on I3C1 PB6/PB7)**: Pure I3C target mode (AF3).
- Implement `katapult/src/stm32/i3c_dynamic_target.c` to handle seamless dual-peripheral auto-detection and handover.
- Update Katapult STM32 `Kconfig` and `Makefile` to conditionally compile the selected driver.
- Compile and test the auto-fallback bootloader binary on the Miniata hardware with standard I2C flashtool.

## Capabilities

### New Capabilities
- `katapult-i3c-auto-fallback`: Dynamic auto-detect and fallback between I2C target mode and I3C target mode on shared pins `PB6`/`PB7`, alongside Kconfig menu options for pure I2C, auto-fallback, and pure I3C.

### Modified Capabilities
<!-- None -->

## Impact

- **Affected code**: `katapult/src/stm32/Kconfig`, `katapult/src/stm32/Makefile`, `katapult/src/stm32/i3c_dynamic_target.c`.
- **Bootloader binary size**: Fits comfortably within the 8 KB Sector 0 flash budget (~3.8 KB out of 8.0 KB).
- **Tooling**: `flashtool.py` communicates seamlessly over both standard I2C adapters (`--ch341` / `-I`) and I3C controllers (`--i3c`).
