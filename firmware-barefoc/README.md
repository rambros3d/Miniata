# Miniata BareFOC Firmware (Upstream Reference)

The firmware for the Miniata robotic joint actuator has been upstreamed into the core [BareFOC](https://github.com/simplefoc/Arduino-FOC) ecosystem as an official reference example.

Canonical source location:
**`bareFOC/examples/miniata_stm32h5`**

This repository (`Miniata`) is dedicated strictly to hardware design, mechanical CAD models, schematics, PCB fabrication files, and test scripts.

---

## Building and Flashing Upstream Firmware

### 1. Prerequisites

Ensure you have Rust and the Cortex-M33 target installed:

```sh
rustup target add thumbv8m.main-none-eabihf
```

### 2. Standalone Build (Direct Flash Origin 0x08000000)

```sh
cd /path/to/bareFOC/examples/miniata_stm32h5
cargo build --release
```

To flash via SWD using `probe-rs`:

```sh
cargo run --release
```

### 3. Katapult / BareBoot Relocated Build (Flash Origin 0x08002000)

When operating behind a resident Katapult or BareBoot bootloader:

```sh
cd /path/to/bareFOC/examples/miniata_stm32h5
cargo build --release --features bootloader
```

To extract a raw binary for USB/I2C/serial bootloader flashing:

```sh
arm-none-eabi-objcopy -O binary \
  target/thumbv8m.main-none-eabihf/release/miniata_stm32h5 \
  target/thumbv8m.main-none-eabihf/release/miniata_stm32h5_bootloader.bin
```

---

## Features Implemented in Upstream Example

- **DRV8311 3x PWM Actuation**: 25 kHz center-aligned complementary PWM on TIM1 with hardware sleep and phase enable control.
- **Dual MT6701 SSI Encoders**: 14-bit magnetic sensing on shared SPI2 bus (8 MHz Mode 1) with CRC-6 validation for motor rotor and gearbox output horn.
- **Cascaded Robotic Joint Control**: `Actuator1DOF` position servo with planetary gearbox ratio (275 / 13) and mechanical sign inversion.
- **MultiBus I2C Target Interface**: Standardized Control Table on `PB6`/`PB7` at target address `0x30`.
- **SEGGER RTT ASCII Commander**: Real-time interactive command line on Channel 0 for parameter tuning, calibration, and diagnostics.
- **Flash NVM Calibration Persistence**: Bank 2 Sector 15 non-volatile parameter storage protected by IEEE 802.3 CRC32.
