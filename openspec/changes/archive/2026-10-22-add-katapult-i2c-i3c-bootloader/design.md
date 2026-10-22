## Context

The Miniata board routes `PB6` and `PB7` to an external connector for host communications. In addition to USART1, the STM32H503 hardware connects `PB6` to `I2C1_SCL` / `I3C1_SCL` and `PB7` to `I2C1_SDA` / `I3C1_SDA`. Bringing I2C and I3C to Katapult enables daisy-chaining multiple actuators along a shared two-wire bus and flashing them selectively by address.

## Goals / Non-Goals

**Goals:**
- Implement selectable I2C Target transport using `I2C1` peripheral (AF4 on PB6/PB7).
- Implement selectable I3C Target transport using `I3C1` peripheral (AF3 on PB6/PB7) with backward compatibility for I2C.
- Support standard Katapult framing over I2C/I3C without changing high-level command handlers.
- Use hardware clock stretching (`NOSTRETCH = 0`) during sector erases.
- Support host flashing via extended `flashtool.py`.

**Non-Goals:**
- Multi-master arbitration on I2C/I3C (Miniata actuators always act as bus targets / slaves).
- I3C High Data Rate (HDR) modes (Standard SDR up to 12.5 MHz is more than sufficient for bootloading).

## Decisions

### D1: Katapult Framing Preserved over Bus Transactions
* **Choice**: Keep the framing `<0x01><0x88> <cmd> <len> <payload> <crc16> <0x99><0x03>` identical to UART.
* **Rationale**: Reuses `command_find_block()`, CRC verification, and response generation in `command.c` without protocol fragmentation.
* **Bus Mechanism**:
  - Host sends command via I2C/I3C write: `[0x01, 0x88, cmd, len, payload, crc, 0x99, 0x03]`
  - Host reads response via I2C/I3C read: `[0x01, 0x88, ack, len, payload, crc, 0x99, 0x03]`

### D2: Hardware Clock Stretching for Flash Timing
* **Choice**: Keep `I2C_CR1_NOSTRETCH = 0` (clock stretching enabled).
* **Rationale**: When Katapult erases an 8 KB sector (~15 ms), holding SCL low prevents the master from reading garbage or dropping frames while flash is busy, eliminating complex polling states.

### D3: I3C Target Device Characteristics
* **Choice**: DCR = `0x63` (actuator), BCR = `0x06` (I3C Target supporting legacy I2C mode).
* **Rationale**: Enables seamless operation with both modern I3C controllers and legacy I2C masters without software reconfiguration.

## Risks / Trade-offs

- **[Risk] Host controller timeouts during clock stretching** → **Mitigation**: Add a small pre-read delay in `flashtool.py` (e.g. 20 ms on sector boundaries) to prevent aggressive USB adapter timeouts.
- **[Risk] Flash code size in Sector 0** → **Mitigation**: Implement modular Kconfig so only one transport (UART, I2C, or I3C) is compiled into the binary at a time, keeping binary size well under 5 KB.
