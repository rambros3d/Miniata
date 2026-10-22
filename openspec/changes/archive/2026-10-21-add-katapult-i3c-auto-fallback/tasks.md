## 1. Kconfig & Build System

- [x] 1.1 Update `katapult/src/stm32/Kconfig` to offer the 3 communication choices (`STM32_I2C1_PB6_PB7`, `STM32_I3C1_DYNAMIC_PB6_PB7`, `STM32_I3C1_PB6_PB7`) with auto-fallback selected by default
- [x] 1.2 Update address prompt guards in `katapult/src/stm32/Kconfig` for target and static addresses
- [x] 1.3 Update `katapult/src/stm32/Makefile` to link `stm32/i3c_dynamic_target.c` when `CONFIG_STM32_I3C_DYNAMIC_TARGET` is enabled

## 2. Dynamic Auto-Fallback Driver Implementation

- [x] 2.1 Finalize `katapult/src/stm32/i3c_dynamic_target.c` with dual-address matching on `I2C1` (`0x30` on `OAR1`, `0x7E` on `OAR2`)
- [x] 2.2 Implement seamless pin and peripheral handover from `I2C1` (AF4) to `I3C1` (AF3) on detection of `0x7E` broadcast
- [x] 2.3 Verify `console_sendf` transmission routing based on active mode (`MODE_I2C` vs `MODE_I3C`)

## 3. Compilation & Validation

- [x] 3.1 Test `make menuconfig` in Katapult to verify all 3 options display and select properly
- [x] 3.2 Build `katapult.bin` in auto-fallback mode and verify compiled size is within the 8 KB Sector 0 budget
- [x] 3.3 Flash `katapult.bin` to the Miniata board over SWD
- [x] 3.4 Verify standard I2C communication and bootloader status query using CH341 via `python3 katapult/scripts/flashtool.py --ch341 -a 0x30 -s`
- [x] 3.5 Perform full application firmware write and verification over I2C with the auto-fallback bootloader active
- [x] 3.6 Save compiled binary to `test-firmware/bootloaders/katapult_i3c_fallback.bin` and commit to git
