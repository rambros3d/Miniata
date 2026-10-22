# drv8311-open-loop-test Specification

## Purpose
TBD - created by archiving change test-drv8311-open-loop. Update Purpose after archive.
## Requirements
### Requirement: Open-loop 6-PWM BLDC motor control with USB current restriction
The firmware SHALL configure TIM1 complementary 6-PWM outputs and drive an 1104 BLDC motor (6 pole pairs) in open-loop velocity mode with a voltage limit between 0.15V and 0.20V to restrict coil current to $\le 200\text{ mA}$ on USB 5V power.

#### Scenario: Safe motor startup and rotation
- **WHEN** the firmware boots
- **THEN** `DRV_SLEEP` (`PB15`) is driven HIGH, TIM1 complementary channels output 6-PWM with `INL_A` on `PB1_ALT1`, and the motor smoothly spins open-loop at 5.0 rad/s without pulling over 200 mA from the 5V rail

### Requirement: In-app I2C Katapult bootloader entry
The firmware SHALL listen as an I2C target on address `0x30` (`PB6` = SCL, `PB7` = SDA) and execute an immediate safe reboot into Katapult upon receiving a bootloader entry command.

#### Scenario: Remote soft-reset to bootloader
- **WHEN** an I2C write of byte `0xF0` is received at address `0x30`
- **THEN** the firmware immediately drives `DRV_SLEEP` LOW, disables interrupts, writes `0x5984E3FA6CA1589BULL` to RAM address `0x20007FF8`, and calls `NVIC_SystemReset()`

#### Scenario: Katapult stays active indefinitely after reset
- **WHEN** the MCU reboots with `REQUEST_CANBOOT` present in RAM
- **THEN** the Katapult bootloader detects the signature, cancels its 250ms jump timer, and stays in bootloader mode permanently waiting for flashing commands

