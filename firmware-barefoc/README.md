# Miniata Robotic Actuator

**Miniata** is an ultra-compact robotic actuator integrating field-oriented control (FOC), a 3-phase power stage, dual absolute magnetic angle encoders, and a simple gearbox.

Designed for precision micro-robotics, robot joints, and pan-tilt mechanisms, Miniata uses dual encoders to close high-bandwidth velocity loops at the motor rotor while achieving true zero-backlash, stiff position control directly at the output shaft horn.

---

## Architecture Overview

```
                        +-------------------------------------------------+
                        |              STM32H503KBU6 (250 MHz)            |
                        |                                                 |
  +---------------+     |  [TIM1 3x PWM]     [SPI2 Mode 1 @ 12 MHz]       |     +------------------+
  | Host Comm     |<--->|  PA8, PA9, PB5     PA12 (SCK), PA15 (MISO)      |---->| DRV8311HRRWR     |
  | UART1 / I2C1  |     +----+-------------------+--------------------+---+     | 3x PWM / 5A Peak |
  +---------------+          |                   |                    |         +--------+---------+
                             v                   v                    v                  | Phase U,V,W
                     +----------------+  +----------------+  +------------------+        |
                     | MT6701 (Motor) |  | MT6701 (Output)|  | 1104 BLDC Motor  |<-------+
                     | Rotor Comm/Vel |  | Horn Position  |  | 4300KV, PP = 7   |
                     +----------------+  +-------+--------+  +--------+---------+
                                                 ^                    |
                                                 |   21.1538:1 Ratio  |
                                                 +--- Planetary Stage <

```

*For complete pin allocations, schematic routing, and bootloader/flashing procedures, see [HARDWARE.md](HARDWARE.md).*

---

## Core Specifications

| Subsystem | Specification | Description |
| --- | --- | --- |
| **MCU** | STM32H503KBU6 | Arm Cortex-M33 @ 250 MHz (internal CSI + PLL1, no HSE), 32 KB RAM, 128 KB Flash |
| **Inverter** | TI DRV8311HRRWR | 3x PWM mode, integrated MOSFETs (5 A peak), internal bidirectional CSAs |
| **PWM Carrier** | 25.0 kHz | Center-aligned on TIM1 CH1–CH3 |
| **Motor** | 1104 Outrunner | 4300KV, 7 pole pairs ($PP=7$), phase resistance $R_{\text{phase}} \approx 0.55\,\Omega$ |
| **Gear Reduction** | 21.153846:1 | $275 / 13$ ratio, multi-stage planetary |
| **Encoders** | 2× MagnTek MT6701QT | 14-bit absolute resolution ($16,384\text{ counts/rev}$), shared SSI bus over SPI2 |
| **Host Protocols** | USART1 / I2C1 | 115,200 baud ASCII console / I2C address `0x30` with 16-byte burst telemetry |

---

## Key Engineering Considerations

### 1. Dual MT6701 Shared-Bus Operation

The two MT6701 encoders share the SPI2 bus in SSI mode. When deselected (`CS = HIGH`), the MT6701 enters an internal I2C listener mode on the same pins. To prevent false-ACK bus contention on `SDO`:

* **Bus Speed:** SPI2 must run at **$\ge 8.0\text{ MHz}$** (nominally $12.0\text{--}15.6\text{ MHz}$), well above the MT6701 I2C input glitch filter bandwidth ($1\text{ MHz}$).
* **SPI Mode:** Run in **SPI Mode 1 (CPOL=0, CPHA=1)** so `SCK` idles low between transfers and reads 24-bit frames without dummy bits.

### 2. Standstill OCP Protection & Dynamic Voltage Clamping

Due to the motor's low phase resistance ($0.55\,\Omega$), stationary voltage vectors $>1.5\text{ V}$ exceed the DRV8311 cycle-by-cycle overcurrent threshold ($3.2\text{ A}$), stalling the motor and causing a 25 kHz acoustic screech. The firmware applies a speed-dependent voltage ceiling:

$$V_{\text{safe}}(\omega_{\text{out}}) = \min\left(5.0\text{ V},\, 1.0\text{ V} + \frac{21.1538 \cdot \vert{}\omega_{\text{out}}\vert{}}{450.0}\right)$$

### 3. Kinematic Sign Inversion

The internal planetary stage inverts rotation between the motor rotor and output horn:

$$\omega_{\text{mot\_target}} = -21.1538461 \cdot \omega_{\text{out\_target}}$$

---

### Driver Setup Snippet

```rust
// 1. Configure high-speed SPI2 in Mode 1 for MT6701 SSI
let mut spi_cfg = embassy_stm32::spi::Config::default();
spi_cfg.frequency = embassy_stm32::time::mhz(12);
spi_cfg.mode = embassy_stm32::spi::MODE_1;
let spi = embassy_stm32::spi::Spi::new_rxonly(p.SPI2, p.PA12, p.PA15, spi_cfg);

// 2. Wrap shared bus for independent chip selects
let spi_bus = core::cell::RefCell::new(spi);
let mot_encoder = Mt6701Ssi::new(ExclusiveDevice::new(&spi_bus, Output::new(p.PA11, Level::High, Speed::VeryHigh)));
let out_encoder = Mt6701Ssi::new(ExclusiveDevice::new(&spi_bus, Output::new(p.PC15, Level::High, Speed::VeryHigh)));

// 3. Inverter PWM generation (25 kHz center-aligned)
let driver = BLDCDriver3PWM::new(p.PB5, p.PA9, p.PA8, 5.0 /* V_supply */);

```

---

## Serial Console Commands

USART1 (`PB6` TX / `PB7` RX) @ 115,200 baud, 8N1:

* `arm` / `disarm` — Toggle driver enable (`PB15`)
* `p <pos>` — Commanded position in radians
* `q <pos> [vel] [acc]` — Profiled trajectory position move
* `v <vel>` — Commanded velocity in rad/s
* `t <effort>` — Commanded voltage effort ($V_q$)
* `save` — Write active calibration to Flash Sector 15
* `r` — Arm magic cookie and reset into bootloader

---

## License

This project is licensed under the MIT License. See [LICENSE](https://www.google.com/search?q=LICENSE) for details.
