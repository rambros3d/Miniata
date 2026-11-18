# Miniata Hardware & Flashing Guide

## Current board state (2026-10-27, evening)

**Katapult bootloader restored at `0x08000000`** (2,600 B canboot, serial
protocol on USART1 `PB6/PB7` @ **115200**, launches the app at
`CONFIG_LAUNCH_APP_ADDRESS = 0x08002000`). The app region was programmed from
scratch after the restore: the pre-existing third-party image (which carried a
"`MINI` v2" config block with a `BDB1FACE` sentinel at `0x0801E000`) is gone;
its full-chip backup is `/tmp/opencode/miniata_full_flash_backup.bin` (128 KB).

`memory.x` matches: `FLASH ORIGIN = 0x08002000, LENGTH = 56K`, so the app is
confined to bank 1 sectors 1..7 and the Phase E1 config sector (bank 2,
`0x0801E000`) stays out of the app's erase range. Current build: 50,120 B text,
`Reset` at `0x08002258`.

Always verify after flashing:

```bash
# word 0 = initial SP (0x20008000), word 1 = reset vector
pyocd commander -t stm32h503kbux -c "read32 0x08002000 8"
```

The reset vector must read `0x08002259` (i.e. `Reset+1` for `Reset = 0x08002258`).

## Flashing via SWD (primary method)

Use pyocd (WCH-LinkE or any SWD probe):

```bash
cd firmware-barefoc
cargo build --release
arm-none-eabi-objcopy -O binary target/thumbv8m.main-none-eabihf/release/miniata_barefoc /tmp/miniata.bin
pyocd flash -t stm32h503kbux --format bin --base-address 0x08002000 /tmp/miniata.bin
```

SWD works even when the app crashes, so this is the recovery path.
**Never flash at `0x08000000`** — that range belongs to Katapult now.

## Flashing via Katapult serial protocol

```bash
python3 katapult/scripts/flashtool.py \
    -d /dev/serial/by-id/usb-wch.cn_WCH-Link_810F8F0605AA-if02 \
    -b 115200 -f /tmp/miniata.bin
```

Notes:
- Point flashtool at the **WCH-LinkE CDC** (`...-if02`), *not* `/dev/ttyACM0` —
  that node belongs to a USB hub and will never talk to the board.
- This path requires the *bidirectional* WCH-LinkE UART bridge (see the wiring
  section below); it is currently **one-way only**: host→MCU bytes arrive on
  `PB7`, but MCU (`PB6`) → host reads back empty through the CDC. Until that
  wire/passthrough is fixed, stick to the SWD method.
- `flashtool.py` has no `--timeout` handling and scans `/proc` per open; on
  this board it hangs until SIGINT even when wiring is fine. The connect frame
  itself (`01 88 …') was probed directly and the bootloader ignored it at
  115200 — if the RX direction is fixed and the handshake still fails, check
  that Katapult is actually in its connect-wait window (250 ms after reset) or
  reset it with `pyocd … session.target.reset()` right before running
  flashtool.

## UART wiring (WCH-LinkE)

| WCH-LinkE pin | Miniata pin | Signal |
|---|---|---|
| TX | PB7 | USART1_RX |
| RX | PB6 | USART1_TX |
| GND | GND | common ground |

TX/RX must be crossed. A bring-up test proved the host→MCU direction
(WCH-LinkE TX → PB7) works, but the MCU→host direction (PB6 → WCH-LinkE RX)
was not reaching the probe; check that wire/pin first if the console is silent.

## Avoiding Katapult Lockout (once Katapult is restored)

- **Never flash at 0x08000000** while Katapult is installed — that erases it.
- Use offset 0x08002000 (app region) or the Katapult serial protocol.
- Keep a working firmware with 'r' command support so you can re-enter Katapult.
- If locked out, recover via SWD (see above).
- **Baud decision (2026-10-27): 115200 for everything on `PB6/PB7`** — Katapult
  and the app share it, no exceptions. The WCH-LinkE passthrough's documented
  baud table (1200…921600, discrete steps) does **not** include 250000, and the
  historical C++ bring-up's 250 k is retired with it. Old notes calling for
  250000 refer to the pre-Katapult profile and are superseded.

---

## Communications on PB6/PB7 (I2C1 target, addr 0x30)

As of the `add-barefoc-multibus` change, `PB6`/`PB7` no longer carry a USART1
console. The app runs an **I2C1 target** on those pins at address `0x30` and
exposes the Miniata control table through the `barefoc-multibus` register-pointer
protocol. The USART1 console (`c`/`P`/`J`/`S`/`v`/`?`) is retired; equivalent
semantics now live in registers (see the table below). `defmt`/RTT remains the
bench debug channel (`defmt-rtt` + `defmt.x` linker script).

### Protocol

- **Register-pointer idiom** (NOT the legacy C++ `0xFF` burst protocol from
  `comm_i2c.cpp`, which is intentionally not ported — no host script used it):
  - Write phase: first byte latches the register pointer; following bytes are
    payload at that pointer with auto-increment across registers.
  - Read phase: `N` bytes stream from the latched pointer, little-endian, with
    auto-increment until the end of the map.
  - Pointer latch alone (`[ptr]`) is legal and leaves the pointer set for a
    following read/write phase.
- Address: `0x30` (7-bit), I2C1 on `PB6` (SCL) / `PB7` (SDA).
- Floats are little-endian IEEE-754 (`f32`), matching the legacy table.
- The I2C target is drained in the single motor-loop task under
  `critical_section::with` (ISR only buffers bytes + sets an event flag); the
  `RegMap` is never touched from IRQ context.

### Table map summary

Legacy range `0x00`–`0x53` is byte-for-byte compatible with
`ref/Miniata/firmware/src/control_table.h`; identity registers append beyond
`0x53` (design D8) so the legacy range is untouched.

| Offset | Name | Width | Access | Notes |
|---|---|---|---|---|
| 0x00 | REG_DEVICE_ID | 1 | RO | `0x4D` |
| 0x01 | REG_I2C_ADDR | 1 | RW | target address, default `0x30` |
| 0x02 | REG_CONTROL_MODE | 1 | RW | 0=IDLE,1=TRAP_POS,2=DIRECT_POS,3=VELOCITY,4=TORQUE |
| 0x03 | REG_ERROR_CODE | 1 | RO | fault flags |
| 0x04 | REG_ARM_STATE | 1 | RO | 0=DISARMED,1=ARMED |
| 0x05 | REG_CALIBRATED | 1 | RO | 0/1 |
| 0x06–0x07 | reserved | 2 | RW | |
| 0x08 | REG_TARGET_POS | 4 | RW | f32, rad |
| 0x0C | REG_TARGET_VEL | 4 | RW | f32, rad/s |
| 0x10 | REG_TARGET_EFFORT | 4 | RW | f32, V |
| 0x14 | REG_VEL_MAX | 4 | RW | f32 |
| 0x18 | REG_ACC_MAX | 4 | RW | f32 |
| 0x1C | REG_RESERVED_1C | 4 | RW | f32 |
| 0x20 | REG_PRESENT_OUT_POS | 4 | RO | f32, rad |
| 0x24 | REG_PRESENT_OUT_VEL | 4 | RO | f32, rad/s |
| 0x28 | REG_PRESENT_TORQUE_IQ | 4 | RO | f32 |
| 0x2C | REG_PRESENT_MOT_POS | 4 | RO | f32, rad |
| 0x30 | REG_PRESENT_MOT_VEL | 4 | RO | f32, rad/s |
| 0x34 | REG_PRESENT_VBUS | 4 | RO | f32, V |
| 0x38 | REG_PRESENT_TEMP | 4 | RO | f32, °C |
| 0x3C | REG_POS_KP | 4 | RW | f32 |
| 0x40 | REG_POS_KI | 4 | RW | f32 |
| 0x44 | REG_POS_KD | 4 | RW | f32 |
| 0x48 | REG_LIMIT_VOLTAGE | 4 | RW | f32, V |
| 0x4C | REG_ZERO_OFFSET | 4 | RW | f32, rad |
| 0x50 | REG_SYSTEM_CMD | 1 | RW (hooked) | self-clearing command (see below) |
| 0x51–0x53 | reserved tail | 3 | RW | |
| 0x54 | REG_FW_VERSION | 4 | RO | u32, default `0x0000_0100` |
| 0x58 | REG_UID | 12 | RO | raw 96-bit STM32 UID |
| 0x64 | REG_JOINT_SLOT | 1 | RW (hooked) | u8 semantic slot, persisted |

### Multi-motor selector (REG_MOTOR_SELECT, 0x70)

As of the `add-multibus-multi-motor` change, a single register gates a shared
*motor window* (the legacy `0x00`–`0x53` layout, applied to the selected motor):

| Offset | Name | Width | Access | Notes |
|---|---|---|---|---|
| 0x70 | REG_MOTOR_SELECT | 1 | RW | u8, default 0; selects which motor the motor-window registers apply to |

- Board-level registers (`0x00`, `0x01`, `0x03`, `0x04`, `0x05`, `0x50`,
  `0x54`, `0x58`, `0x64`) ignore the selector and always describe the board.
- Motor-window registers (`0x02`, `0x08`–`0x53`) apply to the currently selected
  motor.
- Out-of-range writes (`>= N`, the compile-time motor count) are rejected with no
  state change and the register self-clears to 0.
- Single-motor builds (`N == 1`) keep the map byte-identical to the Phase 4
  layout plus this one register at `0x70`, which defaults to 0 and may be ignored
  by a single-motor host.

#### Canonical host multi-motor telemetry loop

For N motors, 2N transactions (select + read), leveraging pointer auto-increment:

```
for m in 0..N:
    write [REG_MOTOR_SELECT, m]   // 2 bytes
    read  [0x20, 16]              // present_out_pos..present_mot_pos of selected motor
```

At 400 kHz I2C this is roughly 2N × 15 µs ≈ 30N µs (≈ 120 µs for 4 motors),
well inside a 1 ms control tick. On SPI it is cheaper (CS-toggle overhead only).

### Identity registers

- **REG_UID** (0x58, 12 B, RO): raw STM32 96-bit UID read via the PAC — factory
  truth, differs per physical unit, no software assignment.
- **REG_FW_VERSION** (0x54, u32, RO): firmware version word (`0x0000_0100`).
- **REG_JOINT_SLOT** (0x64, u8, RW): semantic joint identity (e.g. `left_elbow = 2`).
  Writing it sets `save_requested` so the binding layer persists it through the
  flash config block (design D7); the actual blocking flash write happens in the
  main loop, never inside the bus hook (design D4).

### System commands (REG_SYSTEM_CMD, 0x50)

Self-clearing write-trigger: write a command byte, the hook fires, the register
clears. Commands:

| Value | Name | Effect |
|---|---|---|
| 0 | CMD_NONE | no-op |
| 1 | CMD_SAVE_CONFIG | persist config block (flash) |
| 2 | CMD_LOAD_CONFIG | reload config block |
| 3 | CMD_ERASE_CONFIG | erase config sector |
| 4 | CMD_ZERO_POS | reset encoder unwrapping |
| 5 | CMD_REBOOT_BOOTLOADER | write Katapult signature + soft reset |
| 6 | CMD_REBOOT_SYSTEM | soft reset |
| 7 | CMD_CALIBRATE | run commutation calibration (extension) |

`CMD_CALIBRATE = 7` is an extension of the upstream command set (design D5); the
standard command bytes 0–6 are unchanged.

### Manual multi-joint addressing ritual

Addressing stays manual (no SMBus ARP / lottery / I3C dynamic assignment).
To give a board a new address and slot on a shared bus:

1. Write the new address to `REG_I2C_ADDR` (0x01).
2. Write `CMD_SAVE_CONFIG` (1) to `REG_SYSTEM_CMD` (0x50) — persists
   `i2c_addr` + `joint_slot` + calibration to the flash config block (v2).
3. Reset the board (or write `CMD_REBOOT_SYSTEM`); it comes up at the new
   address.
4. Optionally set `REG_JOINT_SLOT` (0x64) and save again.

`REG_JOINT_SLOT` writes also set `save_requested`, so a save command finalises
them. Because the address change only takes effect after reset, configure boards
one at a time on an isolated bus (or via SWD) to avoid collisions.

### Protocol Sync Rule with Katapult

`PB6`/`PB7` are shared between the bootloader and the app. The bootloader
profile and the app's pin function must agree:

- If Katapult is the **I2C profile** (`katapult_i2c.bin`, target `0x30`), the
  app MUST configure `PB6`/`PB7` as I2C1 target. If the app still drives them
  as USART1, the 250 ms Katapult boot window elapses on reset and the app
  overwrites the pin alternate functions, leaving the port unresponsive until
  recovered via SWD.
- Conversely, the current restored Katapult (2026-10-27) is the **UART profile**
  at 115200 on `PB6`/`PB7`. Switching to the I2C Katapult profile requires
  reflashing Katapult *and* the app (I2C target mode) in the same operation.
- Recovery from any mismatch: SWD (pyocd) — see "Flashing via SWD".

### Console retirement

- The USART1 console is removed from the app; `PB6`/`PB7` are I2C1 only.
- `defmt`/RTT (`defmt-rtt`) remains for bench debugging; RTT is the supported
  channel for `info!`/`warn!` output during bring-up.
- Calibration (`c`), arming (`g`/`s`), step commands, voltage selection and
  telemetry now flow through the control table registers above rather than
  UART text commands.

---

# Miniata Pinout & Hardware Mapping

- **MCU**: STM32H503KBU6 (Cortex-M33 @ 250 MHz, UFQFPN-32)
- **Motor Driver**: DRV8311HRRWR (3x PWM hardware mode)
- **Position Sensors**: 2 × MT6701QT (14-bit absolute, shared SSI bus)
- **Gear Reduction Ratio**: 21.1538461 : 1 (275/13)

### Host Communication & Debug
| Signal | MCU Pin | Function |
|---|---|---|
| SCL / UART_TX | PB6 | I2C1_SCL / USART1_TX (115200) |
| SDA / UART_RX | PB7 | I2C1_SDA / USART1_RX (115200) |
| SWDIO | PA13 | SWD debug data |
| SWCLK | PA14 | SWD debug clock |
| SWO | PB3 | TRACESWO |

### Status Indicators
| Indicator | MCU Pin | Role |
|---|---|---|
| LED_R (Red) | PC14 | Motor status |
| LED_B (Blue) | PB8 | Communication status |

### Motor Driver (DRV8311HRRWR 3x PWM)
| Signal | MCU Pin | Function |
|---|---|---|
| INH_A | PB5 | TIM1_CH3 |
| INL_A | PB1 | GPIO (EN_A) |
| INH_B | PA9 | TIM1_CH2 |
| INL_B | PB0 | GPIO (EN_B) |
| INH_C | PA8 | TIM1_CH1 |
| INL_C | PA7 | GPIO (EN_C) |
| SLEEP | PB15 | Global driver sleep |

### Current Sense & BEMF
| Signal | MCU Pin | ADC |
|---|---|---|
| CS_A | PA4 | ADC1_INP18 |
| CS_B | PA5 | ADC1_INP19 |
| CS_C | PA6 | ADC1_INP3 |
| COMMON | PA0 | ADC1_INP0 |
| PH_A | PA1 | ADC1_INP1 |
| PH_B | PA2 | ADC1_INP14 |
| PH_C | PA3 | ADC1_INP15 |

### Dual Encoders (MT6701QT Shared SSI)
| Signal | MCU Pin | Role |
|---|---|---|
| CLK | PA12 | SPI2_SCK (8 MHz, Mode 1) |
| SDO | PA15 | SPI2_MISO |
| SS1 | PA11 | Motor shaft encoder CS |
| SS2 | PC15 | Output shaft encoder CS |
