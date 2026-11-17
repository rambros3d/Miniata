# Miniata - Ultra-Compact BLDC Smart Servo with Dual Absolute Encoders

![Miniata 3D Perspective](https://raw.githubusercontent.com/rambros3d/Miniata/main/oshwlab/assets/3d-pers.png)

Miniata is an open-source, ultra-compact brushless DC (BLDC) smart servo actuator engineered for high-performance robotic joints, precision pan-tilt gimbals, and miniature robotic limbs.

Built around an STM32H503KBU6 (Arm Cortex-M33 running at 250 MHz) and a Texas Instruments DRV8311H 3-phase gate driver, Miniata integrates Field-Oriented Control (FOC) commutated by a motor-shaft magnetic encoder and closed-loop output position tracking via a second output-shaft encoder to achieve low-backlash absolute positioning, quiet actuation, and dynamic torque control.

---

## Key Features

- **High-Performance Compute**: STM32H503KBU6 (Arm Cortex-M33 @ 250 MHz, 128 KB Flash, 32 KB SRAM, UFQFPN-32).
- **Integrated Power Stage**: TI DRV8311HRRWR 3-phase motor driver with integrated power MOSFETs, 5 A peak current capability, and built-in current-sense amplifiers (CSAs).
- **Dual 14-Bit Magnetic Encoders**: Two MagnTek MT6701QT sensors communicating over a shared high-speed SPI2 SSI bus (8 MHz+).
  - **Encoder 1 (Motor Shaft)**: High-speed electrical angle tracking for smooth FOC commutation and velocity feedback.
  - **Encoder 2 (Output Shaft)**: Absolute position tracking directly on the servo horn, eliminating gearbox backlash and gear tooth wear errors.
- **Precision Kinematics**: Custom compound reduction with an exact ratio of **21.1538461 : 1** ($275 / 13$).
- **Multi-Protocol Host Bus**: Flexible interface on PB6 / PB7 supporting high-speed **I2C / I3C** target mode (production, address `0x30`) or **USART1** (development / telemetry, 250,000 baud).
- **Zero-Touch Bootloader**: Katapult bootloader supporting in-application software reboot and firmware flashing without needing a physical reset switch.
- **Integrated Telemetry**:
  - 3-phase low-side current shunt amplification for FOC torque control.
  - AM32-style phase BEMF divider network with virtual neutral reference for optional sensorless operation.
- **Ultra-Compact Form Factor**: Circular PCB engineered to fit inside a lightweight 3D-printable servo housing.

---

## Hardware Specifications

### Core Specifications

| Specification | Value | Notes |
|---|---|---|
| Microcontroller | STM32H503KBU6 | Arm Cortex-M33 @ 250 MHz, 128 KB Flash, 32 KB SRAM |
| Motor Driver | TI DRV8311HRRWR | 3x PWM Hardware Mode, 5 A peak, integrated CSAs |
| Supply Voltage | 5.0 V nominal | 4.5 V to 5.5 V operating range |
| Motor Type | 1104 4300KV BLDC | 12N14P configuration (7 pole pairs) |
| Position Sensors | 2 × MagnTek MT6701QT | 14-bit (16,384 cpr) absolute magnetic encoders |
| Gear Reduction | 21.1538461 : 1 (275 / 13) | Kinematic sign: $\theta_{\text{out}} = -\frac{\theta_{\text{mot}}}{21.1538} + \text{offset}$ |
| Host Bus | I2C / I3C / USART1 | Shared pins PB6 / PB7 |
| Programming & Debug | SWD & Katapult Bootloader | SWDIO (PA13), SWCLK (PA14), SWO (PB3) |
| Feedback Indicators | Red & Blue LEDs | PC14 (Red), PB8 (Blue) |

### Implementation Notes

- **DRV8311H Straps**: The hardware variant DRV8311HRRWR is configured in **3x PWM Mode** (`MODE` pin floating / Hi-Z). In 3x PWM Mode, `INH_x` drives the phase outputs, and `INL_x` operates as active-high bridge enable (`EN_x`). `GAIN` configures current-sense gain, and `SLEW` sets output slew rate.
- **`nFAULT` Line Omission**: The driver fault line is not routed to an MCU GPIO. Driver faults must be inferred in firmware from current/position telemetry.
- **Power Envelopes & Limits**:
  - **USB 5V (1 A port budget)**: Coil current must stay $\le 1\text{ A}$ total (stationary `voltage_limit` $\le 0.4\text{ V}\text{--}0.5\text{ V}$). Sustained motion above 20 rad/s is not feasible under USB power.
  - **External 5V Battery**: Stationary `voltage_limit` $\le 0.8\text{ V}\text{--}1.0\text{ V}$ ($\approx 1.6\text{ A}\text{--}2.0\text{ A}$, safely below driver overcurrent protection). As rotor velocity increases, voltage rises toward 5.0 V as back-EMF opposes supply voltage: $V_{\text{ceiling}} \approx 1.0 + |\omega_{\text{rotor}}| / 450$.
- **Current-Sense Outputs**: CSA outputs on `PA4`, `PA5`, and `PA6` are analog signals with a mid-scale bias, not raw shunt voltages. Offset and gain are calibrated in firmware.
- **Shared SSI Bus Timing**: Dual MT6701QT encoders share SPI2 (`CLK` on PA12, `SDO` on PA15). When chip-select is de-asserted, the MT6701 acts as an I2C slave on the same pins. Clocking SSI at $\ge 8\text{ MHz}$ prevents eavesdropping false-ACKs from corrupting data.

---

## Hardware Architecture & Pinout

### System Architecture

```mermaid
flowchart TD
    Host["Host Controller (I2C / I3C / UART)"] -->|"PB6 / PB7"| MCU["STM32H503KBU6 (250 MHz Cortex-M33)"]

    subgraph sensing_arch ["Sensing Architecture"]
        EncBus["Shared SSI Bus"]
        Enc1["MT6701QT 1 (Motor Shaft)"]
        Enc2["MT6701QT 2 (Output Shaft)"]
        CSA["Current Shunts and BEMF"]
    end

    subgraph actuation_stage ["Actuation and Power Stage"]
        Driver["TI DRV8311H Gate Driver"]
        Motor["1104 4300KV BLDC Motor"]
        OutputShaft["Servo Output Horn"]
    end

    MCU -->|"SPI2 SCK / MISO"| EncBus
    EncBus -->|"CS1 (PA11)"| Enc1
    EncBus -->|"CS2 (PC15)"| Enc2
    CSA -->|"ADC1"| MCU

    MCU -->|"TIM1 3x PWM + Enables"| Driver
    MCU -->|"PB15 (nSLEEP)"| Driver
    Driver -->|"3-Phase PWM (A, B, C)"| Motor
    Motor -->|"Rotor Shaft"| Enc1
    Motor -->|"Gearbox 21.15:1"| OutputShaft
    OutputShaft --> Enc2
```

### Pinout and Peripheral Assignment

#### 1. Motor Driver (DRV8311H in 3x PWM Mode)

| Signal | MCU Pin | Peripheral | Description |
|---|---|---|---|
| `INH_A` | PB5 | TIM1_CH3 (AF1) | Phase A PWM High Input |
| `INL_A` | PB1 | GPIO Output | Phase A Half-Bridge Enable (`EN_A`, active HIGH) |
| `INH_B` | PA9 | TIM1_CH2 (AF1) | Phase B PWM High Input |
| `INL_B` | PB0 | GPIO Output | Phase B Half-Bridge Enable (`EN_B`, active HIGH) |
| `INH_C` | PA8 | TIM1_CH1 (AF1) | Phase C PWM High Input |
| `INL_C` | PA7 | GPIO Output | Phase C Half-Bridge Enable (`EN_C`, active HIGH) |
| `SLEEP` | PB15 | GPIO Output | Global Driver Sleep (`nSLEEP`, HIGH = active) |

#### 2. Dual Magnetic Encoders (Shared SSI Bus)

| Signal | MCU Pin | Bus / Function | Role |
|---|---|---|---|
| `CLK` | PA12 | SPI2_SCK | Shared SSI clock (8 MHz, SPI Mode 1) |
| `SDO` | PA15 | SPI2_MISO | Shared serial data line |
| `SS1` | PA11 | GPIO Output | Chip select for Motor Shaft Encoder |
| `SS2` | PC15 | GPIO Output | Chip select for Servo Output Shaft Encoder |

#### 3. Current & Voltage Telemetry

| Signal | MCU Pin | ADC Channel | Role |
|---|---|---|---|
| `CS_A` | PA4 | ADC1_INP18 | Phase A low-side CSA output |
| `CS_B` | PA5 | ADC1_INP19 | Phase B low-side CSA output |
| `CS_C` | PA6 | ADC1_INP3 | Phase C low-side CSA output |
| `COMMON` | PA0 | ADC1_INP0 | Phase virtual neutral point comparator |
| `PH_A` | PA1 | ADC1_INP1 | Phase A voltage divider sense |
| `PH_B` | PA2 | ADC1_INP14 | Phase B voltage divider sense |
| `PH_C` | PA3 | ADC1_INP15 | Phase C voltage divider sense |

#### 4. Host Bus, Debug & Status

| Signal | MCU Pin | Alternate Functions | Function |
|---|---|---|---|
| `SCL` / `TX` | PB6 | I2C1_SCL / I3C1_SCL / USART1_TX | Host clock or Telemetry TX |
| `SDA` / `RX` | PB7 | I2C1_SDA / I3C1_SDA / USART1_RX | Host data or Telemetry RX |
| `SWDIO` | PA13 | SWDIO | SWD Debug Data |
| `SWCLK` | PA14 | SWCLK | SWD Debug Clock |
| `SWO` | PB3 | TRACESWO | Optional Trace Output |
| `LED_R` | PC14 | GPIO Output | Red Status Indicator (Active High) |
| `LED_B` | PB8 | GPIO Output | Blue Status Indicator (Active High) |

---

## Mechanical Assembly

![Mechanical Assembly](https://raw.githubusercontent.com/rambros3d/Miniata/main/oshwlab/assets/3d-assembly.png)

![Mechanical Side View](https://raw.githubusercontent.com/rambros3d/Miniata/main/oshwlab/assets/3d-side.png)

![Mechanical Bottom View](https://raw.githubusercontent.com/rambros3d/Miniata/main/oshwlab/assets/3d-bottom.png)

Miniata uses custom 3D-printable mechanical housings and fixtures located in [mechanical/](https://github.com/rambros3d/Miniata/tree/main/mechanical).

### Kinematic Mapping
- **Gear Reduction Ratio**: **`21.1538461 : 1`** ($\frac{275}{13} : 1$)
- **Kinematic Sign**: $\theta_{\text{out}} = -\frac{\theta_{\text{mot}}}{21.1538461} + \text{offset}$

---

## Firmware & Control System

Firmware source files and build configurations are located in the [firmware/](https://github.com/rambros3d/Miniata/tree/main/firmware) directory.

### Cascaded Control Pipeline

```mermaid
flowchart TD
    Cmd["Target Position (Host)"] --> PosPID["Outer Loop: Output Position PID"]
    
    subgraph cascade ["Forward Control Pipeline"]
        direction TB
        PosPID -->|"theta_vel*"| VelLoop["Velocity and Accel Limiter"]
        VelLoop -->|"i_q* (Torque)"| FOCLoop["SimpleFOC Commutation Loop"]
        FOCLoop -->|"3x PWM"| Driver["TI DRV8311H Gate Driver"]
        Driver -->|"Phase Drive"| Motor["1104 BLDC Motor"]
        Motor -->|"21.15:1 Ratio"| Gearbox["Gearbox and Output Horn"]
    end

    subgraph feedback ["Dual Encoders"]
        direction TB
        Enc1["MT6701QT 1 (Motor Shaft)"]
        Enc2["MT6701QT 2 (Output Shaft)"]
    end

    Motor -.-> Enc1
    Gearbox -.-> Enc2

    Enc1 -->|"theta_elec"| FOCLoop
    Enc1 -->|"omega_mot"| VelLoop
    Enc2 -->|"theta_out (True Pos)"| PosPID
```

- **Inner Loop (FOC Commutation)**: Consumes angle feedback from the motor shaft encoder (Encoder 1) at high bandwidth (up to 20 kHz) to commutate the BLDC motor with field-oriented vector control.
- **Intermediate Velocity Loop**: Regulates rotor velocity based on Encoder 1 derivative.
- **Outer Position Loop**: Closes the loop using the output horn encoder (Encoder 2), ensuring precise positioning regardless of gearbox backlash or deflection.

### Bootloader & Upload Guide

The board does not have a physical reset button. Firmware uploads and updates are performed through the Katapult bootloader (residing in Sector 0, 8 KB):

1. **Development Mode (UART)**:
   - Host connects via 3.3V USB-to-UART adapter to `PB6` (USART1_TX) and `PB7` (USART1_RX) at 250,000 baud.
   - Command:
     ```bash
     python3 katapult/scripts/flashtool.py -d /dev/ttyUSB0 -b 250000 -f firmware.bin
     ```
2. **Production Mode (I2C / I3C)**:
   - Host connects via I2C master bus to `PB6` (SCL) and `PB7` (SDA) at address `0x30`.
   - Command:
     ```bash
     python3 katapult/scripts/flashtool.py --ch341 -a 0x30 -f firmware.bin
     ```
3. **In-Application Soft-Reset**:
   - Firmware disarms drivers, writes the signature `0x5984E3FA6CA1589BULL` to `0x20007FF8`, and triggers `NVIC_SystemReset()`. On reboot, Katapult detects the signature and remains in bootloader mode.

---

## EasyEDA Spark

![EasyEDA Spark](https://raw.githubusercontent.com/rambros3d/Miniata/main/oshwlab/assets/spark.gif)

![Spark PCB Boards](https://raw.githubusercontent.com/rambros3d/Miniata/main/oshwlab/assets/spark-pcb.jpg)

This project's PCB and PCBA service was sponsored by the [OSHWLab Spark campaign](https://oshwlab.com/).
Project was completed in November 2026.
