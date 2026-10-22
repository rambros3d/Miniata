# Agent Guidelines & Hardware Specifications for Miniata

This document records persistent hardware configurations, developer workflows, and safety rules for agents working on the Miniata codebase.

---

## 1. Bootloader & Firmware Flashing

- **Target MCU**: STM32H503KBU6 (UFQFPN32, 128 KB Flash, 32 KB RAM).
- **No Hardware Reset Button**: The board has no tactile reset switch.
- **Physical Connection Modes on PB6 / PB7**:
  - **Development Mode (UART)**: Host connects via 3.3V USB-to-UART adapter (`PB6` = USART1_TX to adapter RX, `PB7` = USART1_RX to adapter TX) at 250000 baud.
  - **Production Mode (I2C/I3C)**: Host connects via I2C/I3C master bus (e.g. CH341 USB adapter or robot host on `PB6` = SCL, `PB7` = SDA) at address `0x30`.
- **CRITICAL PROTOCOL SYNCHRONIZATION RULE**:
  - Whenever switching bootloader modes between UART and I2C/I3C, the application firmware in Sector 1 MUST be updated simultaneously to match the active protocol on `PB6`/`PB7`.
  - If the application on the chip still configures `PB6`/`PB7` as I2C when the bootloader is switched to UART (or vice versa), the 250 ms Katapult boot-window will elapse on reset, and the application will overwrite the pin alternate functions, rendering the UART/I2C communication port unresponsive from the host side until recovered via SWD.
  - **UART Pin Wiring (WCH-LinkE / USB-UART)**:
    - Host/Adapter **TX** $\rightarrow$ Miniata **`PB7`** (MCU `USART1_RX`)
    - Host/Adapter **RX** $\rightarrow$ Miniata **`PB6`** (MCU `USART1_TX`)
    - Host/Adapter **GND** $\rightarrow$ Miniata **`GND`**
  - **In-App UART Listener Requirement**:
    - In Development Mode, application firmware MUST initialize `HardwareSerial DevSerial(PB7, PB6)` at 250000 baud.
    - Application must continuously stream debug/telemetry and monitor incoming bytes for `0xF0`, `'r'`, or Katapult serial break to trigger `NVIC_SystemReset()` with the Katapult signature `0x5984E3FA6CA1589BULL` at `0x20007FF8`.
- **Katapult Bootloader**:
  - Resides in Sector 0 (`0x08000000`–`0x08001FFF`, 8 KB).
  - Application start address: `0x08002000` (Sector 1).
  - Katapult Magic Signature: `REQUEST_CANBOOT = 0x5984E3FA6CA1589BULL` located at the top of SRAM (`0x20007FF8`).
  - **UART Profile (Current Development Profile)**:
    - Binary: `test-firmware/bootloaders/katapult_uart.bin`
    - Hardware: `USART1` on `PB6` (TX) / `PB7` (RX) @ 250000 baud.
    - Flashtool command:
      ```bash
      python3 katapult/scripts/flashtool.py -d /dev/ttyUSB0 -b 250000 -f <firmware.bin>
      ```
  - **I2C / I3C Profile (Production Profile)**:
    - Binaries: `test-firmware/bootloaders/katapult_i2c.bin` / `katapult_i3c.bin`
    - Hardware: `I2C1` / `I3C1` on `PB6` (SCL) / `PB7` (SDA) @ address `0x30`.
    - Flashtool command:
      ```bash
      python3 katapult/scripts/flashtool.py --ch341 -a 0x30 -f <firmware.bin>
      ```
- **In-App Bootloader Soft-Reset Requirement**:
  - Firmware must provide an entry mechanism to request Katapult without requiring hardware power cycling:
    1. Disarm motor drivers (`digitalWrite(DRV_SLEEP, LOW)` and disable PWM).
    2. Disable interrupts (`__disable_irq()`).
    3. Write `*(volatile uint64_t*)0x20007FF8 = 0x5984E3FA6CA1589BULL`.
    4. Trigger soft-reset via `NVIC_SystemReset()`.
  - On reboot, Katapult detects the signature, cancels its jump timer, and stays in bootloader mode permanently for flashing.

---

## 2. DRV8311H 3-Phase Gate Driver & Motor Control

- **Driver Architecture**: DRV8311HRRWR in 6x PWM hardware mode.
- **Enable / Sleep Control**:
  - `DRV_SLEEP` on **`PB15`**.
  - Drive `HIGH` to wake up the charge pump and gate drives. Drive `LOW` for high-impedance safe state.
- **Timer & PWM Pin Mapping (TIM1 Complementary)**:
  - Phase A High-Side: `INH_A` = **`PB5`** (`TIM1_CH3`, AF1)
  - Phase A Low-Side:  `INL_A` = **`PB1_ALT1`** (`TIM1_CH3N`, AF1) — **CRITICAL**: Default `PB1` maps to `TIM1_CH1` (AF14); `PB1_ALT1` must be specified to select `TIM1_CH3N`.
  - Phase B High-Side: `INH_B` = **`PA9`** (`TIM1_CH2`, AF1)
  - Phase B Low-Side:  `INL_B` = **`PB0`** (`TIM1_CH2N`, AF1)
  - Phase C High-Side: `INH_C` = **`PA8`** (`TIM1_CH1`, AF1)
  - Phase C Low-Side:  `INL_C` = **`PA7`** (`TIM1_CH1N`, AF1)
- **USB Power & Current Safety (Open-Loop Testing)**:
  - Connected motor: **1104 4300KV drone motor** (typically 9N12P = **6 pole pairs**).
  - Internal winding resistance is very low ($\approx 0.3\,\Omega\text{--}0.7\,\Omega$).
  - When powered via USB (5V rail, 1A max capacity), coil current MUST be restricted to **$\le 200\text{ mA}$**.
  - **Voltage limit rule**: To maintain $I \le 200\text{ mA}$, set `voltage_limit` strictly between **`0.15V` and `0.20V`** ($V = I \times R \approx 0.2\text{A} \times 0.5\,\Omega = 0.1\text{V}$). Setting higher voltages (e.g. > 0.5V) will cause excessive current and brown out USB power.
  - Keep open-loop velocity conservative (e.g. 5 to 10 rad/s).

---

## 3. Directory Conventions

- `firmware/`: Authoritative production firmware project (SimpleFOC motor control + dual MT6701 SSI encoders).
- `test-firmware/`: Authoritative hardware diagnostic tests and compiled bootloader binaries (`katapult_i2c.bin`, `katapult_i3c.bin`, `katapult_i3c_fallback.bin`, `katapult_uart.bin`).

---

## 4. Agent Interaction & Decision Making

- **MANDATORY**: Always use the `ask_question` tool to discuss requirements, architecture options, control designs, and trade-offs with the user. Never rely solely on open-ended free text when proposing architectural paths or seeking user alignment.
