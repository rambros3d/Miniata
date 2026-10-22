## 1. Kconfig & Build System Updates for I2C and I3C

- [x] 1.1 Add `CONFIG_STM32_I2C1_PB6_PB7` and `CONFIG_STM32_I3C1_PB6_PB7` choices to `katapult/src/stm32/Kconfig`
- [x] 1.2 Add `CONFIG_I2C_TARGET_ADDRESS` (default `0x30`) and `CONFIG_I3C_STATIC_ADDRESS` configuration parameters
- [x] 1.3 Add compilation rules for `i2c_target.c` and `i3c_target.c` in `katapult/src/stm32/Makefile`

## 2. I2C1 Target Driver Implementation

- [x] 2.1 Implement `katapult/src/stm32/i2c_target.c` peripheral initialization (AF4 on PB6/PB7, 400 kHz timing, OAR1 address)
- [x] 2.2 Implement I2C interrupt handler supporting RX byte ring buffering and `STOPF` frame completion detection
- [x] 2.3 Implement slave transmit handling with hardware clock stretching during flash erase and write operations
- [x] 2.4 Test compilation and verify binary size within Sector 0 (< 8 KB)

## 3. I3C1 Target Driver Implementation

- [x] 3.1 Implement `katapult/src/stm32/i3c_target.c` peripheral initialization (AF3 on PB6/PB7, target mode `TGTEN=1`)
- [x] 3.2 Configure Device Characteristics (DCR = `0x63`, BCR = `0x06` for I2C legacy coexistence)
- [x] 3.3 Implement Common Command Code (CCC) handler for `ENTDAA` (Dynamic Address Assignment) and `RSTDAA`
- [x] 3.4 Implement private SDR read/write transfer handling
- [x] 3.5 Test compilation and verify binary size within Sector 0 (< 8 KB)

## 4. Host Tooling Extensions (flashtool.py)

- [x] 4.1 Implement `I2CInterface` in `katapult/scripts/flashtool.py` with device address selection
- [x] 4.2 Implement `I3CInterface` in `katapult/scripts/flashtool.py` supporting USB-to-I3C adapter API
- [x] 4.3 Add command-line arguments `-i / --i2c-bus` and `-a / --address` to `flashtool.py`

## 5. Verification & Benchmark

- [x] 5.1 Build and flash I2C-enabled `katapult.bin` to Sector 0
- [x] 5.2 Verify I2C target communication and flash upload using `flashtool.py`
- [x] 5.3 Build and flash I3C-enabled `katapult.bin` to Sector 0
- [x] 5.4 Verify I3C target communication and 12.5 MHz SDR flash upload with USB-to-I3C adapter
