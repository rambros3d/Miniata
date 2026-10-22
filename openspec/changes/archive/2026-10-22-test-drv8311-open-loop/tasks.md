## 1. Host Flashtool Extension

- [x] 1.1 Update `katapult/scripts/flashtool.py` to support `--request-bootloader` (`-r`) on `--ch341` by sending command byte `0xF0` to target address `0x30`

## 2. Firmware Implementation

- [x] 2.1 Implement in-app I2C target on `PB6`/`PB7` at address `0x30` with `0xF0` command handler (`rebootToBootloader`)
- [x] 2.2 Implement DRV8311 6-PWM initialization on TIM1 (`PB5`/`PB1_ALT1`, `PA9`/`PB0`, `PA8`/`PA7`) and `DRV_SLEEP` (`PB15`)
- [x] 2.3 Configure SimpleFOC open loop velocity (6 pole pairs, $V_{\text{limit}} = 0.18\text{V}$, target velocity 5.0 rad/s)
- [x] 2.4 Compile firmware and verify binary fits within application flash limits

## 3. Flashing & Hardware Verification

- [x] 3.1 Put board into Katapult via initial power-cycle sync and flash new firmware via `flashtool.py --ch341 -a 0x30 -f <firmware.bin>`
- [x] 3.2 Verify motor spins smoothly open-loop without exceeding 200 mA current draw
- [x] 3.3 Verify in-app soft-reset into Katapult over I2C via `flashtool.py --ch341 -a 0x30 -r` without touching power cables
