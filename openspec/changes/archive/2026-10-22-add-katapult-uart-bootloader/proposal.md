## Why

The Miniata servo board lacks external USB and debug header access once enclosed in its mechanical housing. ST's built-in factory ROM bootloader does not monitor alternate pins PB6/PB7 for USART or I2C communication (per AN2606), making wire firmware updates impossible without physical SWD probe attachment. 

Porting the Katapult bootloader to the STM32H503 and configuring it to listen on PB6/PB7 allows host controllers to flash new firmware binaries directly across the external harness using standard serial framing (`flashtool.py`).

## What Changes

- **Port Katapult to STM32H503**:
  - Add Cortex-M33 architecture compiler flags to Katapult.
  - Implement STM32H5 HSI (64 MHz) clock initialization and peripheral clock gating in `stm32h5.c`.
  - Implement 8 KB sector erase and 128-bit quad-word programming in Katapult's `flash.c`.
  - Configure `USART1` on `PB6` (TX, AF7) and `PB7` (RX, AF7) at 115200 baud.
- **Relocate Application Flash Offset**:
  - Relocate the Miniata servo firmware start address from `0x08000000` to `0x08002000` (8 KB offset, Sector 1).
  - Update `miniata_h503.json` board definition and linker scripts for vector table relocation (`VECT_TAB_OFFSET=0x2000`).
- **Software Bootloader Request Mechanism**:
  - Implement shared RAM flag (`bootloader_request = 0x55aa55aa`) to permit in-app reboot directly into Katapult mode over serial commands without physical jumpers.

## Capabilities

### New Capabilities
- `katapult-uart-bootloader`: Covers bare-metal Katapult bootloader execution on STM32H503, communication over USART1 (PB6/PB7), sector flash programming, boot timeouts, application vector validation, and software reboot entry.

### Modified Capabilities
<!-- None -->

## Impact

- **Codebase**: `katapult/` tree gains `MACH_STM32H5` target support (`stm32h5.c`, `lib/stm32h5/`).
- **Firmware**: `firmware/` and `test-firmware/` link at `0x08002000` instead of `0x08000000`.
- **Tooling**: Standard `katapult/scripts/flashtool.py` becomes the primary firmware upload utility over `/dev/ttyACM0` or external USB-UART adapters.
