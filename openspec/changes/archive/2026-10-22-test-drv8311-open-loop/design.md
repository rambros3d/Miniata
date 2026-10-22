## Context

The Miniata board drives an 1104 4300KV drone motor (6 pole pairs) via a TI DRV8311HRRWR 3-phase gate driver. Power is supplied via a 5V USB connection. Because the 1104 drone motor has very low phase resistance ($\approx 0.5\,\Omega$), unconstrained voltage will exceed USB current capacity. Furthermore, the board is connected only via I2C (`PB6`/`PB7`) without a reset switch or SWD probe.

## Goals / Non-Goals

**Goals:**
- Provide open-loop velocity control using SimpleFOC and TIM1 hardware complementary 6-PWM with automatic dead-time insertion.
- Enforce strict voltage clamping ($V_{\text{limit}} = 0.18\text{V}$) to keep coil current $\le 200\text{ mA}$ on USB power.
- Implement an in-app I2C target on address `0x30` (`Wire.begin(0x30)`) that services soft-reset requests (`0xF0`) to enter Katapult.
- Extend `flashtool.py` `--request-bootloader` (`-r`) to send `0xF0` over CH341 I2C.

**Non-Goals:**
- Closed-loop current sensing or angle cascade control (reserved for subsequent phase).
- High-voltage or high-speed motor operation.

## Decisions

- **Decision 1: Map Phase A Low-Side to `PB1_ALT1`**
  - *Rationale*: Arduino STM32 Core defaults `PB1` to `TIM1_CH1` (AF14). Specifying `PB1_ALT1` maps the pin to `TIM1_CH3N` (AF1), which is the complementary pair to `PB5` (`TIM1_CH3`).
- **Decision 2: Voltage Limit set to 0.18V**
  - *Rationale*: With $R_{\text{phase}} \approx 0.5\,\Omega$, $I_{\text{phase}} = 0.18\text{V} / 0.5\,\Omega = 180\text{ mA}$, safely below the 200 mA USB limit.
- **Decision 3: Motor disarm before soft-reset**
  - *Rationale*: Pulling `DRV_SLEEP` (`PB15`) LOW immediately upon receiving `0xF0` ensures FETs enter high-impedance mode prior to MCU reboot into Katapult.

## Risks / Trade-offs

- **[Risk]** Motor fails to spin at 0.18V due to cogging torque.
  - *Mitigation*: Start at 5 rad/s with sinusoidal commutation; voltage can be adjusted slightly up to 0.20V if needed.
- **[Risk]** I2C address conflict with Katapult.
  - *Mitigation*: Both use address `0x30`, which is ideal because the host communicates with the device at the same address whether the application or bootloader is running.
