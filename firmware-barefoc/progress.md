# Miniata BareFOC Firmware — Progress & Plan

**Board:** Miniata (STM32H503KBU6, DRV8311H, dual MT6701)
**Status:** Bring-up — dual MT6701 encoders and 20 rpm open-loop driver verified on hardware; closed-loop cascade firmware is flashed and arms safely, but produces **no torque at standstill** (zero-angle/field alignment suspect)
**Reference:** `examples/miniata_barefoc/miniata-report.md`, `ref/Miniata/firmware/src/`

---

## 0. Goal

Port the Miniata actuator firmware onto the BareFOC Rust stack (`#![no_std]`,
`embedded-hal` v1.0, Embassy) so the actuator can be driven with closed-loop
FOC using the dual-encoder cascaded control architecture described in the
engineering report, while staying under the 56 KB Katapult flash ceiling.

---

## 1. Gap Analysis (vs. current repo)

| Subsystem | Exists? | Gap |
|---|---|---|
| Core FOC math (`barefoc`) | ✅ | none |
| `BLDCMotor` / `BLDCDriver3PWM` | ✅ | none |
| `drv83xx-rs` (Drv8311H) | ✅ | verify 3x-PWM + sleep-pin API |
| Dual MT6701 SSI (`mt6xxx-rs`) | ✅ | Mode 1 (24 clocks, CPOL=0/CPHA=1) verified on hardware at 8 MHz on both CS lines, 0 CRC failures |
| `barefoc-kinematics` (gear ratio + inversion) | ✅ | plugged in: `J<deg>` mode runs a cascaded dual loop via `Actuator1DOF` + `LinearGear(275/13, inverted)` on the PC15 output encoder |
| `barefoc-stm32` HAL bridge | ⚠️ H5 feature + generic re-exports | TIM1 3-PWM, SPI2 and USART1 are driven via `embassy-stm32` directly in the example; no H5-specific 3-PWM/USART/SPI wrappers |
| Example crate | ✅ | `examples/miniata_barefoc/` (UART console, dual encoder, open loop + closed-loop cascade firmware with faults and trajectory recorder) |
| Katapult memory.x / cookie | ⚠️ absent | Sector 0 overwritten; app links at `0x08000000` until Katapult is restored |
| Flash config (Sector 15) | ❌ | 64-byte aligned struct + quadword writes |
| Control table / comms | ⚠️ partial | UART RX command set works; TX to host not reaching the probe; I2C target not started |

---

## 2. Execution Phases (sequential)

### Phase A — Add STM32H5 support to `barefoc-stm32` (HAL)
**Goal:** Reusable H5 platform module so TIM1 3-PWM, SPI2 rx-only, USART1, ADC1
work through the same traits as f4/g4.

Tasks:
- [x] A1. `stm32h5` / `stm32h503kb` feature flags added to `barefoc-stm32/Cargo.toml`.
- [~] A2. `barefoc-stm32/src/stm32h5/` exists but only re-exports the generic
      6-PWM driver, clock, encoder and `FocConfig`. The example drives TIM1
      3-PWM, SPI2 and USART1 via `embassy-stm32` directly; the 250 MHz PLL and
      ADC1 current-sense trigger are not implemented.
- [~] A3. Trait surface is used directly from `embassy-stm32`; no H5-specific
      3-PWM/USART/SPI wrappers yet.
- [x] A4. `cargo build --release` for `stm32h503kb` passes.

Deliverable: H5 builds, TIM1 PWM toggles on PB5/PA9/PA8.

### Phase B — Encoder verification (Mode 1)
**Goal:** Confirm Mt6701Ssi works with SPI Mode 1 24-cycle framing on H5.

Tasks:
- [x] B1. Audited `mt6xxx-rs` Mode 1 framing: 24 clocks, angle in [23:10],
      CRC in [5:0], 3-byte read — matches the MT6701 SSI frame; no accidental
      Mode-2 shift.
- [x] B2. Mode is configurable (`SpiMode::Mode1` / `Mode2`); Mode 1 used.
- [x] B3. Bench-tested at 8 MHz (SPI2 kernel = HSI/8) on both CS lines:
      `crc ok` counters rise continuously with **0 CRC failures** for both
      encoders, including while the motor is spinning.

Deliverable: reliable encoder reads on both CS pins.

### Phase C — Minimal motor bring-up example
**Goal:** `examples/miniata_barefoc/` crate that spins the motor closed-loop on
the motor encoder only (no output encoder, no outer loop).

Tasks:
- [x] C1. Crate, `memory.x` and `build.rs` exist. Because the board currently
      has **no Katapult**, `memory.x` links the app at `0x08000000` (128K)
      instead of `0x08002000`.
- [x] C2. `main.rs`: clock init, SPI2 (PA12/PA15) + dual CS (PA11/PC15), TIM1
      3-PWM (PB5/PA9/PA8), DRV8311 nSLEEP (PB15), both MT6701 encoders.
- [~] C3. Closed-loop velocity PI on the motor encoder **is implemented** in
      `main.rs` (arm `c`/`g`, sensor-commutated `apply_vector`, stall / overspeed /
      host-timeout faults) but on hardware the rotor does **not** move: at a
      +10° output step the PI saturates at 1.5 V, PWM duties update correctly
      (TIM1 CCR 160/93/0, CCER=0x111, INL_A/B/C high, nSLEEP high) yet both
      encoders stay frozen. Open-loop align vectors *do* move the rotor, so the
      drive chain works — the closed-loop electrical angle (zero/direction math)
      most likely lands the field at a torque null.
- [ ] C4. Dynamic voltage ceiling (`V_limit = f(ω_out)`) not implemented; the
      firmware uses a fixed selectable ceiling (`v` command: 0.4 / 0.75 /
      1.0 / 1.5 V).
- [x] C5. 44.8 KB text+data, under the 56 KB Katapult ceiling (currently in a
      128K layout).

Deliverable: motor spins under FOC, no acoustic screech at stall.

**Status:** open-loop 20 rpm spin and dual-encoder feedback verified;
closed-loop cascade is coded and safe but produces no torque yet (C3 blocked on
field alignment, C4 open).

### Phase D — Dual-encoder cascaded servo
**Goal:** Add output encoder + outer position loop + kinematic inversion.

Tasks:
- [~] D1. Output encoder on PC15 (MT6701, Mode 1) wired into the
      `barefoc-kinematics` `Actuator1DOF` output-sensor slot; unwrapping
      handled by the `barefoc` `Sensor` trait defaults. (Wired; unverified in
      motion — the rotor does not yet close a torque loop.)
- [~] D2. Outer P loop now implemented through `barefoc-kinematics` instead
      of the hand-rolled `ω_mot_target = -21.1538 * v_cmd`:
      `LinearGear::new(275/13).with_inverted(true)` reproduces the measured
      hardware inversion (motor encoder reads negative while the output
      encoder reads positive, ratio ≈ −21), and `Actuator1DOF::step_outer`
      does the Jacobian gain scheduling `v_mot = v_joint / J(θ)` with the
      PID limit `VEL_CLAMP / 21.15`, feeding the unchanged inner velocity PI.
- [~] D3. ω_mot_target feeds the inner velocity PI; V_limit is a fixed
      selectable ceiling (`v` command: 0.4/0.75/1.0/1.5 V), not yet a function
      of ω_out.
- [ ] D4. Trapezoidal profile generator (vel_max, acc_max) for `q` command.

Deliverable: position control with backlash elimination.

### Phase E — Persistence & comms
**Goal:** Flash config (Sector 15) + UART console + I2C target.

Tasks:
- [~] E1. `src/config.rs`: 64-byte CRC32 record (`magic 0x4D494E49` "MINI",
      16-byte aligned = the H503 quadword program unit) in the last 8 KB
      sector of bank 2 (`0x0801E000`, flash offset `0x1E000`) via the
      `embassy-stm32` blocking flash driver; boot-time auto-load seeds
      `zero_angle` / `sensor_dir` (skips the rotating `c` step after a power
      cycle); new `f` command stores a successful `c` calibration while
      disarmed. Sector placement verified against the generated layout
      (`FLASH_BASE`/`FLASH_SIZE`/`WRITE_SIZE = 16`); hardware flash verify
      pending.
- [ ] E2. Bootloader trap: magic cookie at 0x20007FF8 on fault / `r` command;
      clear on cold boot.
- [ ] E3. UART console: `arm`, `disarm`, `t`, `v`, `p`, `q`, `lim_volt`, `save`,
      `r`; periodic telemetry string.
- [ ] E4. I2C target @0x30 with register table + 16-byte burst read @0x20.

Deliverable: full feature parity with C++ firmware.

### Phase F — Tuning & hardware validation
- [ ] F1. Calibrate zero_electric_angle / sensor_direction; store to flash.
- [ ] F2. Verify OCP trap avoided (stall current < 3.2 A).
- [ ] F3. Hardware-in-the-loop test of position tracking.
- [ ] F4. Mark `[*]` in PORTING_STATUS.md.

### Phase G — Console → I2C control table (barefoc-multibus)
**Goal:** Retire the USART1 console on PB6/PB7 in favour of an I2C1 target
control-table service at address 0x30, with identity registers and config v2.

Tasks:
- [x] G1. Port the Miniata register map into the example as a `RegMap` descriptor
      set (offsets/widths/modes per `control_table.h`; command hook includes
      save/load/erase/zero/reboot plus added `CALIBRATE=7`).
- [x] G2. Replace the USART1 console with the I2C1 target (`PB6=SCL`/`PB7=SDA`,
      addr 0x30) driving `bus_target_i2c` + `RegMap` in the motor-loop task under
      `critical_section::with`.
- [x] G3. Wire table↔motor/joint bindings: `REG_TARGET_*`, `REG_PRESENT_*`
      telemetry fill, `REG_CONTROL_MODE` dispatch, PID gains, zero offset, system
      commands (incl. `CMD_REBOOT_BOOTLOADER` via the katapult signature path).
- [ ] G4. (4.4) Bench bring-up via SWD: confirm I2C1 target answers at 0x30 on
      PB6/PB7, register reads/writes round-trip, control loop responds to table
      writes.
- [x] G5. (4.5) Identity registers beyond legacy 0x53: `REG_UID` (12 B RO, raw
      MCU UID via PAC), `REG_FW_VERSION` (RO word), `REG_JOINT_SLOT` (u8 RW +
      save hook); extend `FlashConfigData` with `i2c_addr` + `joint_slot` (bump
      `CONFIG_VERSION` to 2, legacy v1 blocks load with defaults).
- [ ] G6. (4.6) Once CH341 replug clears: validate end-to-end with
      `flashtool.py --ch341 -a 0x30` and a host register client; document the
      manual multi-joint addressing ritual (`REG_I2C_ADDR` write + save).
- [x] G7. (4.7) Update `HARDWARE.md` and `progress.md` for the console
      retirement + I2C command surface.

Deliverable: full feature parity with the C++ control table over I2C, with
identity registers and persisted addressing.

---

## 3. Risks / Unknowns

1. **H5 HAL wrappers still missing** — TIM1 3-PWM, SPI2 and USART1 currently use
   `embassy-stm32` directly; moving them behind `barefoc-stm32` is still open.
2. ~~Encoder Mode 1 vs Mode 2~~ — resolved: Mode 1 verified at 8 MHz, 0 CRC errors.
3. **Flash size** — 44.8 KB now; the 56 KB ceiling only applies once Katapult is
   restored and the app returns to `0x08002000`.
4. **No nFAULT pin** — OCP/OTSD/UVLO faults are invisible to the MCU; detection
   must be software-derived (current sense or stall detection).
5. **Katapult absent** — sector 0 was overwritten; the app must stay linked and
   flashed at `0x08000000` until Katapult is reinstalled.
6. **UART TX path** — board → host does not reach the WCH-LinkE (`TC/TXE` set,
   `/dev/ttyACM0` receives nothing) while host → board works. RX commands are
   usable; telemetry is currently read over SWD.
7. **Closed-loop field alignment** — calibration returns `DIR=−1`, `zero≈6.06`,
   but the closed-loop field appears to land at a torque null: the velocity PI
   saturates at 1.5 V while PWM duties / INL / nSLEEP are all correct at the
   pins, yet the rotor never moves. The quarter-turn zero shift in `calibrate()`
   is the prime suspect (with it removed the loop ran away earlier; with it,
   zero torque). Open-loop align vectors *do* move the rotor, so the drive chain
   itself is proven. The old open-loop direction observation (commanded +20 rpm
   reads negative on the motor encoder, ratio ≈ −21) is consistent with
   `sensor_direction = −1` and is already handled in the loop error sign.
8. **Supply voltage assumption** — `SUPPLY_VOLTAGE = 12.0`; if VM is lower the
   applied phase voltage is proportionally lower and torque drops.
9. ~~No timeout / stall cutoff~~ — implemented in the closed-loop firmware:
   stall (pos error > 0.6 rad for 1 s), overspeed (> 60 rad/s), 60 s host-command
   timeout, calibration failure; auto-disarm with code in `FAULT_CODE`.
10. **SWD while running** — background reads at 4–8 MHz were reliable in this
    session (LOOP_COUNT advances, samples consistent); earlier failures were at
    higher clock or during flash. `probe-rs` remains unreliable; pyocd with
    `connect_mode=attach` works.
11. **pyocd target name** — the pack target is `stm32h503kbux`, not
    `stm32h503kb` (otherwise `TargetSupportError`).

---

## 4. Current focus

Phases A and B are complete, Phase C bring-up (dual encoder + open-loop 20 rpm)
is verified, and a full **closed-loop cascade firmware** (outer P on the output
encoder → inner PI on the motor encoder → sensor-commutated voltage) is flashed
with safety faults and an SWD trajectory recorder. It arms and holds, but a
+10° step saturates the PI at 1.5 V without moving the rotor — see risk #7.

**Next action: prove torque in closed loop.** Concretely, in order:
1. Add an open-loop `apply_vector` debug command (`o` + angle/magnitude) that
   sweeps the field electrically from the *closed-loop* angle path, so we can
   see whether `ea = (raw − zero)·dir·PP` puts the field at the rotor or 90° off.
2. Fix the zero/quarter-turn math in `calibrate()` (or swap two phases) based on
   that sweep, then re-run the +10° step and read the trajectory buffer.
3. Re-tune KP_POS/KP_VEL/KI_VEL from the recorded step response; then add the
   dynamic V_limit (D3) and profile generator (D4).

# Miniata BareFOC Firmware — Progress Report

**Last updated:** 2026-10-27

## Completed
- Phase E1 persistent calibration (2026-10-27): `src/config.rs` implements a
  64-byte / 16-byte-aligned CRC32-checked record ("MINI" magic) in the last
  8 KB sector of bank 2 (`0x0801E000` — unused by the 50 KB app, and a
  different bank from the executing code, so erase/program never stalls the
  control loop). Boot auto-loads `zero_angle` / `sensor_dir` and marks the
  board calibrated (CRC failure or blank sector → run `c`); the new `f`
  command persists a successful calibration while disarmed. 50.1 KB text.
  ✅
- barefoc-kinematics joint-servo integration (2026-10-27): repaired the
  working-tree `main.rs` (the previous session left 10 compile errors —
  dropped braces in the `P<deg>` parser, missing `last` / `last_telem` loop
  anchors, a stall check whose `if` was swallowed by its comment line, a
  no-op velocity "ramp", a stale `driver.combination_code()` call, and a
  trajectory-recorder type mismatch) and wired the `barefoc-kinematics`
  robot layer: `Actuator1DOF` + `LinearGear(275/13, with_inverted(true))`
  with the output MT6701 (PC15) in the output-sensor slot, a `MotorControl`
  mirror adapter around the existing inner velocity PI, a `TickClock` driven
  from the measured loop delta, the outer P loop every 3rd control tick with
  Jacobian gain scheduling, and the new `J<deg>` output-shaft position mode
  plus an `OUT` telemetry line (position / target / error / CRC) and SWD
  atomics. Mode-1 stall fault restored and the velocity setpoint is now
  slew-limited. 48.7 KB text — the motor bring-up modes (`c`, `P`, `S`, `v`)
  are byte-for-byte unchanged. ✅
- Phase A (partial): `stm32h503kb` feature plus generic 6-PWM/clock/encoder/`FocConfig` re-exports added to `barefoc-stm32`; TIM1 3-PWM, SPI2 and USART1 are still driven via `embassy-stm32` directly. ✅
- Katapult boot helper added to `barefoc-stm32` (`katapult` feature): `clear_boot_cookie`, `request_bootloader`. ✅
- Minimal async blink example created (`examples/miniata_barefoc`). ✅
- defmt-rtt output wired (defmt.x linker script). ✅
- UART bring-up firmware: USART1 PB6/PB7 @ 115200 8N1, banner + echo + heartbeat. ✅
- Flash-layout fix: app linked and flashed at `0x08000000`, boots correctly. ✅
- Dual MT6701 bring-up on shared SPI2 @ 8 MHz Mode 1: both CS lines
  (PA11 motor, PC15 output), **0 CRC failures**. ✅
- Open-loop DRV8311 3-PWM spin test at 20 rpm motor shaft (0.75 V, 25 kHz,
  ~250 ms soft-start): both encoders track; measured ratio −20.9 … −24.3 vs
  nominal −21.1538. ✅
- Closed-loop cascade firmware written, built and flashed (46.4 KB text):
  outer P on output encoder → inner PI on motor encoder → `apply_vector`
  commutation, with calibration (`c`), arm/disarm (`g`/`s`), step commands
  (`+ - u d 0`), voltage selector (`v`), faults (stall/overspeed/host-timeout/
  cal-fail) and a 480-sample RAM trajectory recorder read in one SWD burst. ✅
- Console → I2C control-table migration (Phase G, 2026-10-28): USART1 console
  on PB6/PB7 retired; an I2C1 target at 0x30 now serves the Miniata register
  map via `barefoc-multibus` (register-pointer idiom, legacy 0x00–0x53 offsets
  untouched). Identity registers added: REG_UID (12 B RO), REG_FW_VERSION (u32
  RO), REG_JOINT_SLOT (u8 RW + save hook). `FlashConfigData` bumped to v2 with
  `i2c_addr` + `joint_slot` (v1 records load with defaults). System commands
  extended with CALIBRATE=7. HARDWARE.md documents the protocol, table map,
  manual addressing ritual, Protocol Sync Rule and console retirement. ✅

## Current State (2026-10-27)
- **Flash/base:** no Katapult on the board (sector 0 was overwritten). The app is
  linked and flashed at `0x08000000`; `memory.x` matches. An image linked for
  `0x08002000` but flashed at `0x08000000` locks up (reset vector +0x2000 past
  `Reset`), which is what happened to the previous build.
- **UART:** MCU side verified (`CR1=0x2000000D`, `BRR=0x22C`, PB6/PB7 AF7).
  Host → MCU works; MCU → host still does not reach `/dev/ttyACM0` (WCH-LinkE RX
  wire/pin suspect). All code/docs/scripts now use **115200**, not 250000.
- **Firmware behavior:** boots DISARMED. `c` = calibrate (rotates ~13°),
  `g` = arm/hold, `s` = stop, `+`/`-` = ±10° and `u`/`d` = ±1° output steps,
  `0` = re-center, `v` = 0.4/0.75/1.0/1.5 V ceiling, `?` = help. Telemetry every
  200 ms over UART and into `#[no_mangle]` atomics for SWD reads; trajectory
  recorder captures the step response at 20 ms cadence.
- **Closed-loop test result (2026-10-27):** calibration succeeds (`DIR=−1`,
  `zero≈6.06` rad) and arming holds position with ~0° error, but a +10° step
  **does not move the rotor**: velocity target −5.54 rad/s, PI saturates at
  1.50 V, output encoder frozen at 117.75° for 4.8 s, `mot_vel = 0`, no fault
  (error 10° < 0.6 rad stall limit). Register-level SWD check while armed:
  TIM1 `CCER=0x111`, `CCR = 160/93/0` (duties updating), INL_A/B/C = 1,
  nSLEEP = 1, pins toggling — so MCU → DRV8311 inputs are all correct. The
  open-loop align vectors in `calibrate()` *do* move the rotor, so the power
  stage works; the closed-loop electrical angle is landing the field at a
  torque null (quarter-turn zero shift is the suspect).
- **Open-loop observations:** 20 rpm is the *motor* shaft; output ≈ 0.95 rpm.
  The motor encoder reads negative while the output reads positive (ratio ≈ −21),
  so phase order or encoder polarity is opposite to the assumed positive
  direction. Instantaneous 200 ms speed is noisy (−22 … −29 rpm); use a 1 s
  average before drawing conclusions.
- **Safety:** stall / overspeed / 60 s host-timeout / cal-fail faults auto-disarm
  (`FAULT_CODE`); no current sense and no nFAULT pin still. The board was left
  disarmed (`RUN_STATE=0`) at the end of the session.
- **SWD:** pyocd (`connect_mode=attach`, 4 MHz, target **`stm32h503kbux`**) reads
  telemetry atomics reliably while the core runs; `probe-rs` remains unreliable.
- **Telemetry symbols (current build):** `0x20000458`–`0x200004ac` plus `TRAJ`
  at `0x200004a0` (1920 B) / `TRAJ_LEN` — addresses shift each rebuild, resolve
  with `arm-none-eabi-nm`.

### Next Steps
1. **Bench bring-up of the I2C control table (G4 / task 4.4)** — flash the
   I2C-target build and confirm over SWD that `I2C1` answers at 0x30 on PB6/PB7,
   register reads/writes round-trip, and the control loop responds to table writes.
2. **CH341 end-to-end validation (G6 / task 4.6)** — once the CH341 replug
   clears, validate with `flashtool.py --ch341 -a 0x30` and a host register
   client; document the manual multi-joint addressing ritual
   (`REG_I2C_ADDR` write + `CMD_SAVE_CONFIG`).
3. **Wire the `J<deg>` mode into boards bring-up** — flash and run
   `c` then `J+10`: expect a *negative* motor-encoder velocity demand for a
   positive output step (inverted Jacobian) and an `OUT` telemetry line
   coming alive. `P`/`S`/inner-loop behaviour is unchanged, so the field
   alignment work below benefits both control paths.
2. **Prove torque in closed loop** — add an open-loop field-sweep debug command
   that uses the closed-loop angle path (`ea = (raw − zero)·dir·PP`), verify
   whether the field sits on the rotor or 90° off, and fix the quarter-turn zero
   math in `calibrate()` (or swap two phases) accordingly.
3. Re-run the +10° step, read the trajectory buffer, and re-tune
   KP_POS / KP_VEL / KI_VEL from the recorded response; then dynamic V_limit
   (D3) and the profile generator (D4).
4. **Restore the MCU→host UART direction** — SWD probes proved host→`PB7`
   arrives (WCH-LinkE TX forwards fine) but `PB6 → WCH-LinkE RX → CDC` still
   returns zero bytes even with the app halted and `PB6` bit-banged over SWD;
   check the LinkE-side RX pin / passthrough or fall back to a USB-CDC console
   in the app (`peripherals::USB` exists on the H503 in embassy-stm32 0.2).
   Until then telemetry stays SWD-only (pyocd attach).
5. Confirm the VM rail and set `SUPPLY_VOLTAGE` to the real value.
5. ~~Restore Katapult~~ **Done (2026-10-27 evening):** canboot flashed at
   `0x08000000` via SWD (byte-verified, launch `0x08002000`), the app relinked
   via `memory.x` (`56K` ceiling) and programmed at `0x08002000`, and the old
   third-party image + its `MINI`-v2 config sector are backed up in
   `/tmp/opencode/miniata_full_flash_backup.bin` /
   `miniata_bank2_sector0x1E000.bin` respectively. Console baud fixed at
   **115200** for both bootloader and app (250000 retired — it is not on the
   WCH-LinkE passthrough's supported baud table); see `HARDWARE.md`.
