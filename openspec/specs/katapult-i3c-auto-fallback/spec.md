# katapult-i3c-auto-fallback Specification

## Purpose
TBD - created by archiving change add-katapult-i3c-auto-fallback. Update Purpose after archive.
## Requirements
### Requirement: Katapult Kconfig Interface Selection
The Katapult build configuration system SHALL provide three distinct communication interface choices for STM32 targets supporting I3C:
1. `I2C (on I2C1 PB6/PB7)`
2. `I3C with I2C fallback (auto-detect on PB6/PB7)` (Default)
3. `I3C only (on I3C1 PB6/PB7)`

#### Scenario: User selects auto-fallback mode
- **WHEN** user configures Katapult via `make menuconfig` on STM32H5
- **THEN** `I3C with I2C fallback (auto-detect on PB6/PB7)` is available and selected by default

#### Scenario: User selects pure I2C mode
- **WHEN** user selects `I2C (on I2C1 PB6/PB7)`
- **THEN** Katapult compiles only `stm32/i2c_target.c` targeting `I2C1` on AF4

#### Scenario: User selects pure I3C mode
- **WHEN** user selects `I3C only (on I3C1 PB6/PB7)`
- **THEN** Katapult compiles only `stm32/i3c_target.c` targeting `I3C1` on AF3

### Requirement: Dynamic Auto-Detection of I2C vs I3C Bus
In `I3C with I2C fallback` mode, Katapult SHALL initialize on pins `PB6` (SCL) and `PB7` (SDA) listening in I2C target mode with dual address matching:
- Address 1 (`OAR1`): Configured I2C target address (default `0x30`)
- Address 2 (`OAR2`): MIPI I3C Broadcast Address (`0x7E`)

#### Scenario: Host connects via standard I2C adapter
- **WHEN** a standard I2C master addresses `0x30`
- **THEN** Katapult acknowledges via `I2C1`, locks into I2C mode, and executes bootloader commands

#### Scenario: Host connects via USB-to-I3C adapter
- **WHEN** an I3C controller initiates bus discovery at broadcast address `0x7E`
- **THEN** Katapult detects `0x7E` match on `OAR2`, immediately switches pins `PB6`/`PB7` from AF4 (`I2C1`) to AF3 (`I3C1`), enables `I3C1`, and participates in Dynamic Address Assignment (`ENTDAA`)

