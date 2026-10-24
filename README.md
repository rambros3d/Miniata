# Miniata — SimpleFOC Servo Firmware

Firmware for the **Miniata** custom BLDC servo board: an STM32H503KBU6 driving a
DRV8311H three-phase driver, with two MT6701 magnetic encoders (motor shaft and
servo output shaft).

> **Status: design / bring-up.** No firmware code exists yet. This README records
> the hardware facts, the toolchain, and the implementation plan.

---

## Hardware

| Item | Part | Notes |
|---|---|---|
| MCU | STM32H503KBU6 | Cortex-M33, 250 MHz, 128 KB flash, 32 KB RAM, UFQFPN-32 |
| Motor driver | DRV8311HRRWR | Hardware variant, **no SPI**; 6x/3x PWM, 5 A peak, integrated current-sense amplifiers |
| Encoder 1 | MT6701QT | Motor shaft, 14-bit absolute, SSI |
| Encoder 2 | MT6701QT | Servo output shaft, 14-bit absolute, SSI |
| Motor | 1104 BLDC | Geared output with exact 21.1538461:1 reduction (275/13) |
| Host interface | I2C / I3C target | PB6/PB7 |
| Debug | SWD | PA13/PA14, SWO on PB3. **No USB on this board.** |

### Pin map

| Function | Signal | MCU pin | Peripheral |
|---|---|---|---|
| Motor driver | `INH_A` | PB5 | TIM1_CH3 |
| | `INL_A` | PB1 | TIM1_CH3N |
| | `INH_B` | PA9 | TIM1_CH2 |
| | `INL_B` | PB0 | TIM1_CH2N |
| | `INH_C` | PA8 | TIM1_CH1 |
| | `INL_C` | PA7 | TIM1_CH1N |
| | `SLEEP` | PB15 | GPIO output (drive high to enable) |
| Motor encoder | `SDO` | PA15 | SPI2_MISO |
| | `CLK` | PA12 | SPI2_SCK |
| | `SS1` | PA11 | GPIO chip select |
| Output encoder | `SS2` | PC15 | GPIO chip select |
| Current sense | `CS_A` | PA4 | ADC1_INP18 |
| | `CS_B` | PA5 | ADC1_INP19 |
| | `CS_C` | PA6 | ADC1_INP3 |
| BEMF | `COMMON` | PA0 | ADC1_INP0 |
| | `PH_A` | PA1 | ADC1_INP1 |
| | `PH_B` | PA2 | ADC1_INP14 |
| | `PH_C` | PA3 | ADC1_INP15 |
| Host bus | `SDA` | PB7 | I2C1_SDA / I3C1_SDA |
| | `SCL` | PB6 | I2C1_SCL / I3C1_SCL |
| UART (`.ioc` only) | `TX` | PB4 | USART2 half-duplex — not listed in `PINOUT.md`, confirm |
| LEDs | `LED_R` | PC14 | GPIO |
| | `LED_B` | PB8 | GPIO |
| Debug | `SWDIO` | PA13 | SWD |
| | `SWCLK` | PA14 | SWD |
| | `SWO` | PB3 | trace |

The three half-bridges map to TIM1 channels in the order **C, B, A** (CH1/CH2/CH3).
That is only a naming detail: phase order is fixed in software, and TIM1 provides
hardware complementary outputs with dead-time insertion.

### Notes and caveats

- **DRV8311H straps.** The hardware variant DRV8311HRRWR is configured in **3x PWM Mode** (`MODE` pin floating/Hi-Z). In 3x PWM Mode, `INH_x` drives the phase outputs, and `INL_x` operates as active-high bridge enable (`EN_x`). `GAIN` configures current-sense gain, and `SLEW` sets the output slew rate.
- **`nFAULT` is absent from `PINOUT.md`.** If it is not routed, driver faults are
  invisible to the MCU and must be inferred from current/position behaviour.
- **No VM (supply voltage) sense is listed.** The firmware may need a fixed
  configured voltage or a software measurement path.
- **Current-sense outputs** are analog CSA outputs with a mid-scale bias, not raw
  shunt voltages. Offset and gain must be calibrated in firmware.
- **BEMF network** (`COMMON`, `PH_A/B/C`) is an AM32-style divider. Not required
  for encoder-based FOC; keep it as a future sensorless/fallback option.
- LEDs are likely active-low; polarity to be confirmed on the assembled board.

---

## Why this isn't a stock SimpleFOC port

SimpleFOC **2.4.0** does not support STM32H5. Its STM32 hardware layer implements
timer and current-sense paths for F1, F4, F7, G4, L4 and H7 only — there is no
`STM32H5`/`H503` code in `Simple FOC/src`. Building the stock library for this
MCU will not produce working PWM.

The firmware therefore uses a two-layer approach:

```
┌─────────────────────────────────────────────┐
│ SimpleFOC core (portable)                   │
│   BLDCMotor, Sensor, PID, Commander,        │
│   motion control types                      │
├─────────────────────────────────────────────┤
│ Miniata hardware layer (this project)       │
│   TIM1 3-PWM + GPIO bridge enables          │
│   MT6701 SSI driver (2 devices, 1 bus)      │
│   ADC1 current-sense + BEMF sampling        │
│   I2C target register protocol              │
└─────────────────────────────────────────────┘
```

The H5 layer may be kept local, or contributed upstream to SimpleFOC later.

### Control architecture

The board has two encoders for a reason:

```
 I2C cmd ──▶ ┌────────────────┐  θ_out   ┌────────────────┐  i_q*  ┌───────┐
             │ output-shaft   │─────────▶│  velocity /    │───────▶│  FOC  │──▶ DRV8311H
             │ position PID   │          │  torque loop   │        └───┬───┘
             └────────────────┘          └────────────────┘            │ θ_elec
                      ▲                                                │
                MT6701 #2                                       MT6701 #1 (motor)
```

- **Motor encoder** → electrical angle for FOC commutation (fast, rigidly coupled).
- **Output encoder** → absolute servo position, unaffected by gear backlash.
- SimpleFOC natively supports one sensor. The output loop is therefore a custom
  cascade around `motor.move()`, not a stock `MotionControlType::angle`.

A simpler fallback for initial bring-up is motor-encoder-only angle control; the
output encoder is then used only for homing and calibration.

---

## Toolchain

- **PlatformIO** + STM32duino Arduino core.
- Board definition: copy `genericSTM32H503KBU6.json` from
  `/home/sun/Filelink/Firmwares/N20-Servo/boards/`.
- 250 MHz from internal CSI + PLL; no external crystal.
- **Upload via SWD + pyOCD.** The OpenOCD shipped with the PlatformIO `ststm32`
  platform has no STM32H5 flash driver in this environment:

  ```ini
  upload_protocol = custom
  upload_command = pyocd flash -t stm32h503kbux "${BUILD_DIR}/firmware.elf"
  ```

- No USB and no serial monitor. Debug output options: SWO (PB3), the I2C bus, or
  the half-duplex UART on PB4 if it is actually wired.

---

## Vendored libraries and firmware

`firmware/` is a PlatformIO project (env `miniata`) for this board. It is modeled
on the committed layout reference
[`references/microspora_simplefoc_firmware/`](references/microspora_simplefoc_firmware/)
— pin defines as `-D` build flags, single `src/main.cpp`, and, crucially, the
proven **dummy-MOSI transport pattern**:

```cpp
SPIClass SPI_2(ENC_NC /*dummy MOSI*/, ENC_SDO /*MISO*/, ENC_CLK /*SCK*/);
MagneticSensorMT6701SSI sensor(ENC_CS, MT6701SSISettings);
sensor.init(&SPI_2);   // stock begin(); PB15 re-muxed back to SLEEP GPIO afterward
```

The board definition is custom (`firmware/boards/miniata_h503.json`): ststm32
19.x ships no generic H503 entry, only `nucleo_h563zi`; the JSON models the
framework's `STM32H5xx/H503KBU` variant (UFQFPN32, 128 KB / 32 KB, Cortex-M33
@ 250 MHz, stlink upload).

Two libraries are **vendored as git clones and gitignored** (not submodules, not
committed source — that keeps branch/push workflow friction-free):

| Directory | Clone URL | Base ref / role |
|---|---|---|
| `simplefoc-firmware/` | `https://github.com/simplefoc/Arduino-FOC` | SimpleFOC core 2.4.0 — read-only API reference for the `Sensor` base class etc. |
| `simplefoc-drivers/` | `https://github.com/simplefoc/Arduino-FOC-drivers` | master @ `ed05aa1`; the MT6701 SSI patch lives on branch **`feat/mt6701-ssi-crc`**, created from `origin/dev` inside this clone |

`firmware/platformio.ini` consumes both via live symlinks:

```ini
lib_deps =
    symlink://../simplefoc-firmware
    symlink://../simplefoc-drivers
```

so every build uses the working-tree state of the feature branch directly — edits
to the driver are picked up without re-copying. **Never patch a `.pio/libdeps`
copy.** (The drivers library's own `library.json` declares a `Simple FOC`
dependency; PlatformIO copies the registry package into `.pio/libdeps` but never
compiles it — `lib_ignore = Simple FOC` keeps the symlink the single source.)

Upstreamable changes (CRC-6 frame verification, mode-aware slicing, the example
sketch, the CI-matrix line) are developed on `feat/mt6701-ssi-crc` and intended as
a PR against `dev` of `simplefoc/Arduino-FOC-drivers`; the local clone stays the
canonical fixed copy regardless of upstream's schedule. Board-side-only code
(dummy-MOSI shim, pin defines, bench sweep harness) stays in `firmware/`.

Bring-up findings for the shared encoder bus (frame format per mode, CRC
details, sweep method and criteria, failure ladder) are tracked in
[`hardware/ENCODER_BRINGUP.md`](hardware/ENCODER_BRINGUP.md).

---

## Implementation plan

### Phase 0 — Board bring-up

- [ ] LED blink, confirm LED polarity
- [ ] Read both MT6701 encoders over the shared SPI2 bus
- [x] Verify TIM1 3-PWM outputs and DRV8311H bridge enables
- [ ] Read the three current-sense channels and the BEMF divider
- [ ] Confirm DRV8311H `SLEEP` enables the outputs

### Phase 1 — Motor spinning

- [ ] Open-loop voltage control
- [ ] Motor-encoder alignment (`initFOC`)
- [ ] Closed-loop velocity and angle on the motor encoder
- [ ] Current-sense offset/gain calibration and torque control

### Phase 2 — Servo

- [ ] Map output encoder to motor angle / gear ratio
- [ ] Cascaded output-shaft position loop
- [ ] Backlash characterisation and compensation (if needed)
- [ ] Homing, limits, and zero offset
- [ ] Persist calibration and gains to flash

### Phase 3 — Integration

- [ ] I2C target register protocol (position, velocity, torque, status, config)
- [ ] I3C support (optional; STM32duino support is not assumed)
- [ ] LED status indications
- [ ] Fault handling: overcurrent, stall, undervoltage, overtemperature
- [ ] Multi-servo bus addressing and update-rate testing

---

## Open questions

1. DRV8311H strap values: `MODE`, `GAIN`, `SLEW`, `CSAREF`; is `nFAULT` routed?
2. Motor pole pairs, rated voltage/current (gear ratio confirmed: exact **21.1538461:1** / 275:13).
3. Host protocol: I2C register map format, address assignment, broadcast support.
4. Is PB4/USART2 used, or is it only a test pad?
5. Is BEMF intended for sensorless operation, or left unused?
6. Control scope: position-only servo, or also torque/impedance control?

---

## References

| Resource | Location |
|---|---|
| Board pinout | [`../hardware/PINOUT.md`](../hardware/PINOUT.md) |
| CubeMX pin/clock config | `/home/sun/Filelink/Project 30K/Datasheets/h503-miniata.ioc` |
| DRV8311 datasheet | `/home/sun/Filelink/Project 30K/Datasheets/drv8311.pdf` |
| MT6701 datasheet | `/home/sun/Filelink/Project 30K/Datasheets/MT6701QT-STD.pdf` |
| STM32H503 datasheet | `/home/sun/Filelink/Project 30K/Datasheets/stm32h503eb.pdf` |
| H503 board definition + pyOCD setup | `/home/sun/Filelink/Firmwares/N20-Servo/` |
| Reference SimpleFOC firmware (G4) | `/home/sun/Filelink/Arduino/microspora_simplefoc_firmware/` |
| AM32 six-step reference | `/home/sun/Filelink/Arduino/Arduino-FOC-driver-6step/ref/AM32/` |
