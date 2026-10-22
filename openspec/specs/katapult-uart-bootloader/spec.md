# katapult-uart-bootloader Specification

## Purpose
TBD - created by archiving change add-katapult-uart-bootloader. Update Purpose after archive.
## Requirements
### Requirement: Katapult Execution on STM32H503
The Katapult bootloader SHALL compile for and execute on the STM32H503KBU6 Cortex-M33 architecture, residing within the first 8 KB sector of flash memory (`0x08000000` to `0x08001FFF`).

#### Scenario: Clean boot on power-up
- **WHEN** the MCU is powered on or reset
- **THEN** Katapult initializes the internal 64 MHz HSI oscillator and peripheral clocks within 1 millisecond

### Requirement: Serial UART Bootloader Interface
Katapult SHALL communicate using USART1 on pin `PB6` (TX) and pin `PB7` (RX) at 115200 baud, 8N1 format, responding to the standard Katapult host protocol (`flashtool.py`).

#### Scenario: Host handshake during boot window
- **WHEN** a Katapult host connects and transmits a synchronization frame within the boot window
- **THEN** Katapult acknowledges the frame and remains in bootloader mode awaiting flash commands

#### Scenario: No host connection detected
- **WHEN** no host synchronization frame is received within 250 milliseconds and a valid application is present
- **THEN** Katapult exits and jumps to the application vector table at `0x08002000`

### Requirement: STM32H5 Sector Erase and Quad-Word Flash Programming
The bootloader SHALL execute non-secure sector erases on 8 KB boundaries and program data in 128-bit quad-words using the STM32H5 flash controller registers.

#### Scenario: Application flashing
- **WHEN** the host issues a block write request for an address at or above `0x08002000`
- **THEN** Katapult unlocks the flash controller, erases the required 8 KB sector if not already erased, writes the quad-word data, and verifies the checksum

### Requirement: Application Vector Validation and Launch
Before branching to user code at `0x08002000`, Katapult SHALL verify that the target Initial Stack Pointer (MSP) points to valid internal SRAM (`0x20000000` to `0x20007FFF`).

#### Scenario: Corrupted application flash
- **WHEN** the flash at `0x08002000` does not contain a valid stack pointer address
- **THEN** Katapult aborts application launch and stays in bootloader mode indefinitely

### Requirement: In-Application Software Reboot to Bootloader
The system SHALL support triggering a transition into Katapult mode from the running servo application without hardware pin manipulation.

#### Scenario: Software reboot command received
- **WHEN** the application sets the bootloader request token in RAM and executes `NVIC_SystemReset()`
- **THEN** Katapult detects the token upon restart and remains in bootloader mode awaiting firmware upload

