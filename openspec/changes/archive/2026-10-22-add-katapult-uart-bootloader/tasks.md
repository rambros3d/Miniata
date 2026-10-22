## 1. STM32H5 Architecture & Build Setup in Katapult

- [x] 1.1 Add STM32H5 CMSIS device headers (`stm32h503xx.h`, `system_stm32h5xx.h`, `system_stm32h5xx.c`) into `katapult/lib/stm32h5/`
- [x] 1.2 Add `CONFIG_MACH_STM32H503` and `CONFIG_MACH_STM32H5` entries to `katapult/src/stm32/Kconfig`
- [x] 1.3 Update `katapult/src/stm32/Makefile` with Cortex-M33 compilation flags (`-mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard`) and include paths

## 2. Chip Initialization & Clock

- [x] 2.1 Implement `katapult/src/stm32/stm32h5.c` with 64 MHz HSI clock initialization
- [x] 2.2 Configure peripheral clock gating (`lookup_clock_line`, `get_pclock_frequency`, `gpio_clock_enable`) for STM32H5

## 3. Flash Driver for STM32H5

- [x] 3.1 Update `katapult/src/stm32/flash.c` to define `flash_get_page_size()` returning 8 KB (`0x2000`) for `CONFIG_MACH_STM32H5`
- [x] 3.2 Implement `erase_page()` in `flash.c` using `FLASH_NSCR_SER` and `FLASH_NSCR_SNB` for STM32H5
- [x] 3.3 Implement 128-bit quad-word `write_block()` in `flash.c` matching STM32H5 write requirements

## 4. Serial Port & Boot Control

- [x] 4.1 Update `katapult/src/stm32/stm32f0_serial.c` to support USART1 alternate function on `PB6` (TX) and `PB7` (RX) for `CONFIG_MACH_STM32H5`
- [x] 4.2 Verify Katapult application jump logic (`armcm_boot.c`) targeting `0x08002000` with initial stack pointer check
- [x] 4.3 Build `katapult.bin` and verify size is within 8 KB (Sector 0)

## 5. Firmware Relocation & Deployment

- [x] 5.1 Update `firmware/boards/miniata_h503.json` and `test-firmware/platformio.ini` with `0x08002000` flash origin and `VECT_TAB_OFFSET=0x2000`
- [x] 5.2 Build relocated test application binary (`firmware.bin`)
- [x] 5.3 Flash `katapult.bin` to `0x08000000` via SWD using `probe-rs`
- [x] 5.4 Test flashing relocated `firmware.bin` via `katapult/scripts/flashtool.py` over `/dev/ttyACM0` (PB6/PB7)
- [x] 5.5 Verify application runs after flash and software reboot back to bootloader functions
