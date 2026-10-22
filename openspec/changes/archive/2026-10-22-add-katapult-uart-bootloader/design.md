## Context

The Miniata board uses an STM32H503KBU6 (128 KB Flash, 32 KB RAM, UFQFPN-32). Because the board is enclosed inside a custom mechanical servo housing without exposed SWD debug pins or USB, in-system firmware updates must occur over the external cable harness via pins `PB6` and `PB7`. ST's built-in factory ROM bootloader does not listen on these pins. Katapult is an established, lightweight bootloader with Python host tool integration (`flashtool.py`) that fits in Flash Sector 0 (8 KB).

## Goals / Non-Goals

**Goals:**
- Port Katapult to the STM32H503 microcontroller.
- Implement 8 KB sector flash operations (erase & 128-bit quad-word programming) for STM32H5 flash controller.
- Implement USART1 serial communication on `PB6` (TX) and `PB7` (RX) at 115200 baud.
- Support automatic application launch after 250 ms timeout if no host handshake is received.
- Support seamless software reboot from the servo application into bootloader mode via RAM flag.
- Relocate application start to `0x08002000` (8 KB offset).

**Non-Goals:**
- CAN / FDCAN bootloading (Miniata does not route CAN bus).
- USB DFU bootloading (Miniata has no USB connector routed).
- I2C/I3C bootloading in Katapult (UART is prioritized for immediate reliability and tool support).

## Decisions

### D1: Use Internal 64 MHz HSI Oscillator
* **Choice**: Run Katapult entirely on the internal high-speed RC oscillator (HSI @ 64 MHz) without PLL.
* **Rationale**: Eliminates PLL lock latency and crystal failure modes. HSI provides sufficient clock accuracy (0.5% calibrated) for 115200 baud UART while achieving boot-to-listen latency < 1 ms.
* **Alternative Considered**: Initializing PLL to 250 MHz. Rejected due to code size overhead and unnecessary boot latency.

### D2: 8 KB Bootloader Offset in Sector 0
* **Choice**: Place Katapult in Sector 0 (`0x08000000`–`0x08001FFF`, 8 KB). Application starts at Sector 1 (`0x08002000`).
* **Rationale**: STM32H503 flash sectors are uniformly 8 KB. Erasing Sector 1 during an update cannot accidentally touch Sector 0 where the bootloader lives.
* **Alternative Considered**: 16 KB offset (Sectors 0 & 1). Rejected because Katapult binary size is under 5 KB, preserving an extra 8 KB of flash for the main application.

### D3: Quad-Word Flash Programming
* **Choice**: Write flash in 128-bit (16-byte) quad-words matching the H5 bus width using `FLASH_NSCR_PG`.
* **Rationale**: STM32H5 hardware enforces 128-bit write granularity. Single-word writes trigger flash programming alignment faults.

### D4: Software Reboot Trigger via RAM Token
* **Choice**: Shared token in RAM at `0x20007FF0` (or `bootloader_request = 0x55aa55aa`).
* **Rationale**: Katapult inspects this address immediately on boot. If the application sets this token and calls `NVIC_SystemReset()`, Katapult remains in bootloader mode indefinitely without requiring a power cycle or button press.

## Risks / Trade-offs

- **[Risk] Power loss during application flash erase** → **Mitigation**: Katapult lives in write-protected Sector 0. If application flash is corrupted, Katapult detects an invalid vector table (`MSP` outside SRAM) and stays in bootloader mode, allowing recovery over `flashtool.py`.
- **[Risk] Pin contention with external devices during boot** → **Mitigation**: PB6 (TX) is held in pull-up / high-Z until USART1 is activated; PB7 (RX) is configured with weak pull-up.
