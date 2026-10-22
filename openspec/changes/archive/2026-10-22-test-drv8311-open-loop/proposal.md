## Why

The Miniata board features a DRV8311HRRWR 3-phase gate driver connected to an STM32H503KBU6 MCU, driving an 1104 4300KV drone motor. The board is powered from a 5V USB rail (max 1A capacity), requiring coil current to be strictly clamped ($\le 200\text{ mA}$) to prevent brownouts. Furthermore, because the board lacks a physical reset button and is connected solely via I2C (`PB6`/`PB7`), firmware must provide an in-app I2C soft-reset command handler to seamlessly enter the Katapult bootloader without power cycling.

## What Changes

- Implement open-loop 6-PWM motor control using TIM1 complementary channels (`INH_A`/`INL_A`, `INH_B`/`INL_B`, `INH_C`/`INL_C`) with `INL_A` mapped to `PB1_ALT1`.
- Drive `DRV_SLEEP` (`PB15`) HIGH during operation and immediately pull LOW upon disarm or reset.
- Configure SimpleFOC open-loop velocity mode with 6 pole pairs (1104 motor) and strict voltage clamping ($V_{\text{limit}} \le 0.20\text{V}$) to ensure peak current $\le 200\text{ mA}$.
- Add an in-app I2C target listener at address `0x30` to service bootloader entry requests by safely disarming the driver, setting `REQUEST_CANBOOT` (`0x5984E3FA6CA1589BULL`) in RAM, and triggering `NVIC_SystemReset()`.
- Flash the test firmware via Katapult over I2C and verify motor rotation and subsequent I2C soft-reset into Katapult.

## Capabilities

### New Capabilities
- `drv8311-open-loop-test`: Open-loop BLDC motor commutation under USB current limits and in-app I2C bootloader soft-reset mechanism.

### Modified Capabilities
<!-- None -->

## Impact

- `firmware/` and `test-firmware/` motor control and communication layers.
- Hardware: DRV8311H gate driver, TIM1 PWM outputs, and USB 5V rail safety.
- Flashing workflow: Enables fully automated I2C flashing without power-cycling or SWD.
