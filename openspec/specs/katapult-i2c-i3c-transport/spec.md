# katapult-i2c-i3c-transport Specification

## Purpose
TBD - created by archiving change add-katapult-i2c-i3c-bootloader. Update Purpose after archive.
## Requirements
### Requirement: Configurable I2C Target Mode
Katapult SHALL provide a selectable I2C target communication interface using peripheral `I2C1` on pin `PB6` (SCL) and pin `PB7` (SDA) responding to a configurable 7-bit bus address.

#### Scenario: Frame reception over I2C
- **WHEN** an I2C master performs a write transaction matching the target address with Katapult framed data
- **THEN** Katapult buffers the incoming payload, validates CRC-16, and dispatches the command

#### Scenario: Response transmission over I2C
- **WHEN** an I2C master performs a read transaction to the target address following a processed command
- **THEN** Katapult clocks out the framed acknowledgment response

### Requirement: I2C Hardware Clock Stretching
The I2C transport SHALL hold the SCL line LOW when a master initiates a read transaction while the flash controller is actively erasing or programming.

#### Scenario: Master reads while flash is erasing
- **WHEN** the host issues a read transaction before the block write and sector erase operations have concluded
- **THEN** the target asserts hardware clock stretching on SCL until the response is ready in `TXDR`

### Requirement: Configurable I3C Target Mode with I2C Fallback
Katapult SHALL provide a selectable I3C target communication interface using peripheral `I3C1` on pin `PB6` (SCL) and pin `PB7` (SDA) supporting up to 12.5 MHz SDR transfers and backward compatibility with I2C masters.

#### Scenario: Dynamic address assignment on I3C bus
- **WHEN** an I3C master initiates bus enumeration via `ENTDAA` Common Command Code
- **THEN** the target responds with its Provisional ID, BCR, and DCR registers and accepts the assigned Dynamic Address

#### Scenario: Legacy I2C master access on I3C peripheral
- **WHEN** a legacy I2C master addresses the device using its static 7-bit address
- **THEN** the `I3C1` peripheral automatically acknowledges the transfer in open-drain mode and processes data

### Requirement: Host Flashtool I2C/I3C Interface
The host flashing tool (`flashtool.py`) SHALL support communicating with Katapult over I2C and I3C bus interfaces specifying bus ID and target device address.

#### Scenario: Flashing firmware over I2C adapter
- **WHEN** `flashtool.py` is invoked with `-i <bus>` and `-a <address>` arguments
- **THEN** it executes write/read block transactions and completes application firmware programming with SHA verification

