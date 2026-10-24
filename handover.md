# Miniata Actuator — Engineering Handover Document
**Target MCU:** STM32H503KBU6 (32 KB RAM, 128 KB Flash)  
**Hardware Revision:** Miniata Integrated BLDC Servo Board (DRV8311H + Dual MT6701 SSI)  
**Date:** October 24, 2026  
**Status:** Firmware compiled, flashed, calibrated, and motor disarmed in safe state.

---

## 1. Executive Summary & Hardware Architecture

The Miniata board is an ultra-compact robotic actuator integrating motor control, gate drive, dual absolute magnetic encoders, and planetary gearing on a single PCB.

- **Microcontroller:** STM32H503KBU6 (UFQFPN32, 250 MHz Cortex-M33, 128 KB Flash, 32 KB SRAM).
  - **Katapult Bootloader:** Sector 0 (`0x08000000`–`0x08001FFF`, 8 KB).
  - **Application Space:** Sector 1 (`0x08002000`–`0x0800FFFF`).
  - **Configuration Storage:** Sector 15 (`0x0801E000`, 8 KB Bank 2 top).
  - **CRITICAL BINARY SIZE CONSTRAINT:** The application binary **MUST remain strictly under 56 KB (57,344 bytes)** to avoid Katapult's single-bank flash boundary bug. Current build is **56,180 bytes (97.9% of safe ceiling)**.
- **Motor:** 1104 4300KV micro BLDC motor.
  - **Stator / Rotor Poles:** **12 stator coils / slots, 14 rotor magnets $\implies$ 7 pole pairs ($PP = 7$)**.
  - **Phase Resistance:** Very low, $R_{\text{phase}} \approx 0.50\,\Omega\text{--}0.60\,\Omega$.
- **Gearbox:** Integrated 21.1538:1 planetary gearhead (3 stages).
  - **Kinematic Inversion:** Motor rotor and gearbox output shaft rotate in opposite directions:
    $$\Delta \theta_{\text{out}} = -\frac{\Delta \theta_{\text{mot}}}{21.1538461}$$
- **Gate Driver:** DRV8311HRRWR in **3x PWM mode** (`MODE` pin Hi-Z floating).
  - `DRV_SLEEP` on **`PB15`** (`nSLEEP` active HIGH).
  - Phase A: `INH_A` = `PB5` (`TIM1_CH3`), `INL_A` = `PB1` (GPIO Output)
  - Phase B: `INH_B` = `PA9` (`TIM1_CH2`), `INL_B` = `PB0` (GPIO Output)
  - Phase C: `INH_C` = `PA8` (`TIM1_CH1`), `INL_C` = `PA7` (GPIO Output)
  - **Built-in Overcurrent Protection (OCP):** Current comparator trips cycle-by-cycle at $\approx 3.2\text{A}$.
- **Dual Encoders (Shared SPI2 Bus):**
  - Motor rotor encoder: MT6701 SSI (`CS1` = `PA11`).
  - Output horn encoder: MT6701 SSI (`CS2` = `PC15`).
  - Common lines: `ENC_CLK` = `PA12`, `ENC_SDO` = `PA15`, `ENC_NC` = `PB15` (dummy MOSI).
  - Mode: SPI Mode 1 @ 15.6 MHz, 24-bit frame with 6-bit CRC.
    - **Caveat:** 15.6 MHz works well enough in practice that closed-loop FOC runs CRC-clean, but it has never been formally validated. `firmware/src/enc_bus.h` still labels `ENC_SHIP_CLOCK` a placeholder, and the acceptance-sweep table in `hardware/ENCODER_BRINGUP.md` is still empty (tasks 4.1–4.4 of `add-mt6701-dual-sensor-ssi`). If encoder faults ever appear at speed, run the sweep before blaming the motor.
- **Host Communication:**
  - `USART1` on `PB6` (TX) / `PB7` (RX) @ 250,000 baud (enumerated as `/dev/ttyACM0`).

---

## 2. Root Cause Analysis: The "High-Pitch Noises"

### The Phenomenon
During earlier bench steps, the user reported: *"i only hear high pitch noises"*.

### The Physical Mechanism
1. **Ohmic Voltage Limit Violation:**
   - The 1104 motor winding resistance is only $R \approx 0.50\,\Omega$.
   - When a test script commands $V \ge 1.5\text{V}$ into a stationary motor ($V_{\text{BEMF}} = 0$), the instantaneous current drawn is:
     $$I_{\text{stall}} = \frac{V_{\text{cmd}}}{R} = \frac{1.5\text{V}}{0.5\Omega} = 3.0\text{A} \quad (\text{or } 5.0\text{A at } 2.5\text{V}, \; 10.0\text{A at } 5.0\text{V})$$
2. **Cycle-by-Cycle OCP Tripping:**
   - The DRV8311 gate driver has an internal current limit of $\approx 3.2\text{A}$.
   - As soon as phase current reaches $3.2\text{A}$, the driver immediately cuts off gate drive for that PWM cycle.
   - At a 25 kHz PWM frequency, the driver rapidly switches into and out of OCP shutdown every 40 microseconds. This produces a loud, piercing, acoustic high-pitch whine while transferring near-zero average mechanical torque to the rotor.
3. **The Solution:**
   - At zero and low speeds, voltage must remain clamped to $\le 0.80\text{V}\text{--}1.0\text{V}$ (drawing $\le 1.6\text{A}\text{--}2.0\text{A}$, safely below 3.2A OCP).
   - Higher voltages (up to the full 5.0V supply rail) are only physically permissible when the rotor is spinning fast enough that Back-EMF opposes current:
     $$V_{\text{safe}}(\omega) = V_{\text{stall\_limit}} + V_{\text{BEMF}}(\omega) \approx 1.0\text{V} + \frac{|\omega_{\text{mot}}|}{450.0}$$

---

## 3. Calibrated State & Kinematic Truth

All calibrations are verified and saved in STM32H5 Flash Sector 15:

| Parameter | Calibrated Value | Notes |
|---|---|---|
| `pole_pairs` | `7` | 12 stator slots, 14 rotor magnets (verified $\Delta \theta_m = 0.8904$ rad/elec-turn) |
| `sensor_direction` | `-1` (`Direction::CCW`) | Encoder angle decreases as stator vector advances |
| `zero_electric_angle` | `5.7600 rad` ($330.0^\circ$) | Empirically mapped parabolic torque peak |
| `gear_ratio` | `21.1538461` | 3-stage planetary gearbox |
| `kinematic_sign` | Inverted (`-`) | Motor velocity must be inverted: $\omega_{\text{mot}} = -21.1538 \cdot \omega_{\text{out}}$ |

### Verified Hardware Bench Benchmark (Step 1382)
Using `zero_ang = 5.7600`, `dir = -1`, and safe `t = 0.50V`:
- **Forward Torque (`t 0.50`):** Spun continuously from `pos: 44.69 rad` to `52.32 rad` (+7.63 rad), reaching **$+12.057\text{ rad/s}$ ($115.1\text{ RPM}$)** on the gearbox output shaft.
- **Reverse Torque (`t -0.50`):** Spun continuously from `pos: 52.50 rad` to `45.02 rad` (-7.48 rad), reaching **$-13.895\text{ rad/s}$ ($132.7\text{ RPM}$)** on the gearbox output shaft.

---

## 4. Key Firmware Code Modifications Made

The following fixes have been built, verified, and flashed to the chip:

1. **Kinematic Inversion in [`firmware/src/motor_app.cpp`](file:///home/sun/Filelink/PCBs/Miniata/firmware/src/motor_app.cpp#L274-L295):**
   ```cpp
   // Output shaft to motor rotor kinematic inversion (-21.1538)
   target_mot_vel = -MINIATA_GEAR_RATIO * v_cmd;
   ```
   *Rationale:* Eliminates positive-feedback runaway where commanding positive velocity pushed the motor in reverse.
2. **Dynamic Velocity PID Limit Synchronization in [`firmware/src/motor_app.cpp`](file:///home/sun/Filelink/PCBs/Miniata/firmware/src/motor_app.cpp#L213-L216):**
   ```cpp
   motor.voltage_limit = controlTable.data.limit_voltage;
   motor.PID_velocity.limit = controlTable.data.limit_voltage;
   driver.voltage_limit = PSU_VOLTAGE;
   ```
   *Rationale:* Previously `motor.PID_velocity.limit` was stuck at 5.0V even when `lim_volt` was lowered, causing PID integrator windup and OCP tripping.
3. **Explicit Motor & Sleep Pin Assertion in [`firmware/src/comm_uart.cpp`](file:///home/sun/Filelink/PCBs/Miniata/firmware/src/comm_uart.cpp):**
   - Commands `arm`, `calib`, `set_zero`, and `stiction` explicitly invoke `digitalWrite(DRV_SLEEP, HIGH)` and `motor.enable()`, preventing `motor.enabled` from staying 0 after `initFOC()`.
   - `disarm` asserts `digitalWrite(DRV_SLEEP, LOW)` and `motor.disable()`.

---

## 5. Serial Command Interface Reference (250,000 baud)

Connect via `/dev/ttyACM0` at 250,000 baud. All commands are newline-terminated (`\n`).

| Command | Syntax | Description | Example |
|---|---|---|---|
| `arm` | `arm` | Wake DRV8311 (`PB15` HIGH) and enable FOC loop | `arm` |
| `disarm` | `disarm` | Put DRV8311 to sleep (`PB15` LOW) and disable PWM | `disarm` |
| `t` | `t <effort>` | Closed-loop torque mode (command in Volts) | `t 0.60` |
| `v` | `v <rad/s>` | Closed-loop velocity mode (output shaft rad/s) | `v 5.0` |
| `p` | `p <rad>` | Closed-loop direct position step (output shaft rad) | `p 1.57` |
| `q` | `q <rad> [vmax] [amax]` | Closed-loop trapezoidal profile position | `q 3.14 10.0 50.0` |
| `lim_volt` | `lim_volt <V>` | Sets dynamic voltage ceiling (up to 5.0V) | `lim_volt 1.2` |
| `pole_pairs`| `pole_pairs <N>` | Sets motor pole pairs (keep at 7) | `pole_pairs 7` |
| `set_zero` | `set_zero <ang> [dir]` | Sets zero electric angle and direction | `set_zero 5.7600 -1` |
| `save` | `save` | Writes current config & zero angle to Sector 15 | `save` |
| `open` | `open <v> <V> <dur>` | Open-loop velocity benchmark | `open 6.28 0.40 3.0` |
| `r` / `0xF0`| `r` | Soft-resets MCU directly into Katapult bootloader | `r` |

---

## 6. Action Plan for the Incoming Agent

The user explicitly selected:
> **"(Recommended) Run automated velocity ramp test (0 to 60 rad/s) with dynamic back-EMF voltage ceiling"**

### Test Script

The runner already exists — do not write a new one. Use
`firmware/scripts/characterize_closed_loop.py`, which is exercised without
hardware by `python3 fake_miniata_pty.py --self-test` (pty-hosted fake firmware;
asserts ceiling gating, sample counts, saturation detection, direction
assertions, and the final `arm:0`).

```bash
cd firmware/scripts
python3 characterize_closed_loop.py --report run1.json
python3 characterize_closed_loop.py --stages velocity      # one stage only
```

What it does:
1. **Initialize & check telemetry:** opens `/dev/ttyACM0` at 250,000 baud, enables
   key:value telemetry, arms, and parses `pos`, `vel`, `iq`, `mot`, `mvel`, `arm`, `lhz`.
2. **Velocity ramp with back-EMF compensation:** $5.0 \to 100.0\text{ rad/s}$ in
   $5.0\text{ rad/s}$ steps, `--dwell 1.0` s per step (20 samples at 20 Hz telemetry).
   Before each step it sets the ceiling
   $$V_{\text{ceiling}} = \min\left(5.0,\, 1.0 + \frac{21.1538 \cdot |v|}{450.0}\right)$$
   and asserts that measured motion keeps the commanded sign — a reversed
   kinematic sign aborts the run instead of reporting a healthy ceiling.
3. **Data recording:** every sample goes into a timestamped JSON report (written
   by default; `--no-report` to skip). The reported ceiling carries rotor rad/s,
   electrical Hz at 7 pole pairs, the loop rate, and the inferred limiting
   mechanism (commutation / rail / torque-load), plus a caveat when supply sag
   cannot be excluded (this board has no VBUS sense).
4. **Position mode verification:** direct `p` steps and trapezoidal `q` moves,
   reporting settled position and residual error.
5. **Always disarms:** `v 0.0`, `t 0.0`, `disarm`, then confirms `arm:0`; an
   unconfirmed disarm exits non-zero and says so.
