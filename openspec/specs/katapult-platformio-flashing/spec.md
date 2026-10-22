# katapult-platformio-flashing Specification

## Purpose
TBD - created by archiving change add-katapult-platformio-flashing. Update Purpose after archive.
## Requirements
### Requirement: PlatformIO automated bootloader entry via SWD
PlatformIO SHALL provide a pre-upload script that puts the STM32H503 MCU into Katapult bootloader mode by writing `REQUEST_CANBOOT` signature (`0x5984E3FA6CA1589BULL`) to the top of SRAM (`0x20007FF8`) and executing a soft reset over CMSIS-DAP/SWD using `pyocd`.

#### Scenario: Pre-upload bootloader reset
- **WHEN** `pio run -t upload` is executed in the `firmware` project
- **THEN** `enter_bootloader.py` connects to the target via CMSIS-DAP, writes `0x5984E3FA6CA1589BULL` to `0x20007FF8`, triggers target reset, and exits cleanly within 2 seconds

### Requirement: PlatformIO custom upload via Katapult I2C
PlatformIO SHALL configure `upload_protocol = custom` to invoke Katapult's `flashtool.py` over the CH341 USB-to-I2C adapter at address `0x30`.

#### Scenario: Successful flash upload
- **WHEN** the MCU has entered Katapult bootloader mode
- **THEN** PlatformIO runs `flashtool.py --ch341 -a 0x30 -f <firmware.bin>`, transfers the binary blocks, validates the SHA-1 checksum, and exits with code 0

#### Scenario: Bootloader timeout prevention
- **WHEN** the bootloader enters due to `REQUEST_CANBOOT`
- **THEN** Katapult remains indefinitely in bootloader mode until flashing completes, preventing unintended application jumps

