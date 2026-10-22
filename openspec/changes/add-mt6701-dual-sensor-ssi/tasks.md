# Tasks: add-mt6701-dual-sensor-ssi

## 1. Firmware scaffold (`firmware/`)

- [x] 1.1 Create the PlatformIO project in `firmware/` modeled on `references/microspora_simplefoc_firmware` (`platformio.ini`: `platform = ststm32`, `framework = arduino`, `upload_protocol = stlink`, `monitor_speed` per reference); resolve the H503 board entry (`pio boards stm32h503` — generic board or custom board JSON, open question 6)
- [x] 1.2 Wire `lib_deps = symlink://../simplefoc-firmware, symlink://../simplefoc-drivers` (live links to the vendored clones; never a copied `.pio/libdeps` duplicate)
- [x] 1.3 Add pin `-D` build flags in reference style from `hardware/PINOUT.md`: `ENC_SDO=PA15`, `ENC_CLK=PA12`, `SS1=PA11`, `SS2=PC15`, `ENC_NC=PB15` (dummy MOSI — re-muxed to SLEEP afterward) — CS defines renamed `ENC_CS1`/`ENC_CS2`: bare `SS1`/`SS2` collide with the STM32duino core's SPI SS aliases in `pins_arduino.h`
- [x] 1.4 Repo hygiene: add `simplefoc-firmware/`, `simplefoc-drivers/`, `firmware/.pio/` to `.gitignore`; document clone URLs, base refs (`drivers` master `ed05aa1`, branch from `origin/dev`), the patch-branch strategy, and the reference's role in README
- [ ] 1.5 Minimal `src/main.cpp` (blink over SWD serial) compiles and flashes → environment proven before anything else — **compiles, flash pending**: `pio run` SUCCESS for envs `miniata` + `miniata_motor` (RAM 9.7%, Flash 41.5%); flash not performed (no board attached)

## 2. SPI2 transport shim (board-side, mirrors the reference)

- [x] 2.1 Verify stm32duino `SPIClass` constructor signature/arg order against core headers (reference reads `SPIClass SPI_1(ENC_NC, ENC_SDO, ENC_CLK)` = (mosi, miso, sck)) and confirm the NSS default leaves PA11 unclaimed (no hardware NSS) — verified in framework-arduinoststm32 4.21200.0 (core 2.12.0): `SPIClass(uint32_t mosi = MOSI, uint32_t miso = MISO, uint32_t sclk = SCK, uint32_t ssel = PNUM_NOT_DEFINED)`; `spi_init` sets `SPI_NSS_SOFT` when ssel is NC and only muxes MOSI/MISO/SCLK
- [x] 2.2 Instantiate `SPIClass SPI_2(PB15, PA15, PA12)`; call `sensor.init(&SPI_2)` (stock `begin()`); re-mux PB15 to GPIO and restore SLEEP immediately after — ordered before the motor driver is enabled
- [ ] 2.3 Scope-verify transport: CS setup/hold margins (TL ≥ 100 ns, TH ≥ ½TCLK), 24/32 clocks per mode, measured SCK vs prescaler setting, SLEEP undisturbed during reads, CS1/CS2 never overlap

## 3. Patch the vendored drivers clone

- [x] 3.1 In `simplefoc-drivers/`: `git checkout -b feat/mt6701-ssi-crc origin/dev`
- [x] 3.2 Patch `MagneticSensorMT6701SSI.h`: mode-aware frame constants (MODE 1 → 24 clocks / slice `[23:0]`; MODE 2 → 32 clocks / slice `[24:1]`), CRC/retry/counter/fault/Mg members, runtime `setSettings()`; keep constructor/`init`/`getSensorAngle` source-compatible — note: `spiMode`/`crcInit` added as trailing defaulted ctor args; stm32duino ≥2.9 keeps `SPISettings` members private, so `setSettings(SPISettings, spiMode)` overload carries the mode where the core hides it
- [x] 3.3 Patch `MagneticSensorMT6701SSI.cpp`: full-frame read, CRC-6 verify (X⁶+X+1, MSB-first, parameterized init), retry ×2 + last-known-good + persistent fault flag + counters, Mg getter; delete the `// check 40us delay between each read?` folklore and cite the datasheet timing (TCLK ≥ 64 ns, no inter-read minimum, 5 µs propagation delay) — CRC validated on host against an independent GF(2) long-division model over all 2¹⁸ inputs (+ reference vectors in the source comment); `transfer8` → portable `transfer(uint8_t)` (stm32duino has no `transfer8`)
- [ ] 3.4 CRC self-test gate: static magnet, 1,000 reads → all verify, constant angle, CRC init confirmed (try 0) — no dynamic testing until this passes — CRC impl validated on host (bitwise vs GF(2) long-division, all 2¹⁸ inputs + reference vectors); the magnet gate itself is bench work (`runStaticGate()` in `firmware/src/sweep.cpp` runs it at session start)
- [x] 3.5 Add `examples/encoders/mt6701_ssi/` sketch and add it to the `.github/workflows/ccpp.yml` matrix so CI compiles MT6701 sources (it never has) — added to all 9 matrix entries (avr nano, due, samd, metro m4, esp32, esp32s2, bluepill, nucleo f411, rp2040); sketch verified to compile locally on ststm32 (nucleo_f411re) against SimpleFOC 2.4.0 + patched drivers
- [x] 3.6 Fix upstream MT6701 README include-path case bug (`encoders/MT6701/` → `encoders/mt6701/`)
- [ ] 3.7 Instantiate both readers (SS1 = PA11, SS2 = PC15) on `SPI_2`; alternate reads in one loop; confirm no overlapping CS assertions and both CRC-clean at rest — **code complete** (`firmware/src/enc_bus.cpp` + `main.cpp` dual-instance alternating loop, builds; CS-overlap impossible by construction — each read asserts its own CS inside one transaction); CRC-clean-at-rest needs hardware

## 4. Sweep harness (acceptance test)

- [ ] 4.1 Build sweep harness in `firmware/`: runs {MODE 1, MODE 2} × {1, 4, 8, 15.6} MHz via `setSettings` (nearest legal prescalers), 10k logical reads per cell, other sensor deselected (CS high) and powered; record configured + measured SCK frequency per cell — **code complete** (`firmware/src/sweep.{h,cpp}`, auto-runs after the gate; predicts the 50 MHz-kernel prescaler quantization 0.78/3.13/6.25/12.5 MHz and logs read-duration SCK estimates); bench run still required
- [ ] 4.2 Pre-flight gate: static-magnet phase (1,000 reads, constant angle, zero CRC failures) — from task 3.4, run at session start
- [ ] 4.3 Record per-cell CRC-failure counts over 10k reads plus failure-vs-angle distribution (UART log; artifact committed to repo as bring-up evidence)
- [ ] 4.4 Apply pass/fail criteria: ship point = fastest cell ≤ 1 failure/10k; > 5/10k = fail; write the table + hypothesis comparison (failure rate vs clock rate, 1 MHz = documented-failure reproduction point) into README/hardware notes, formatted for the upstream PR
- [ ] 4.5 If all cells fail: follow the documented ladder — record verdict, flag buffer-bodge contingency (CSNs tied low + two tri-state buffers), do **not** attempt I2C fallback (out of scope by decision)

## 5. Integration, documentation, upstream

- [ ] 5.1 Set reader defaults to the sweep-selected (mode, rate); wire both instances into a SimpleFOC `Motor` + `AngleControl` skeleton (motor encoder each FOC cycle, output encoder at loop rate) — **skeleton complete** (`firmware/src/motor_app.cpp`, env `miniata_motor`, builds+links on H5; ship-point constants `ENC_SHIP_MODE`/`ENC_SHIP_CLOCK` in `src/enc_bus.h` as placeholders for the sweep result); simplefoc 2.4.0 has no H5 PWM runtime (Phase 1), bench bring-up pending
- [ ] 5.2 Verify by hand-rotating the motor: both angles move correctly, no fault flags, fault counter stays 0 over a sustained run
- [ ] 5.3 Document findings in the repo: frame format per mode, CRC init confirmation, sweep table + hypothesis comparison, failure ladder — **partial** (`hardware/ENCODER_BRINGUP.md`: frame formats, CRC details + vectors, method/criteria, ladder written; CRC-init confirmation, sweep table + hypothesis comparison pending bench)
- [ ] 5.4 Upstream: add fork remote, push `feat/mt6701-ssi-crc`, open PR against `dev` carrying the sweep table; rewrite the drivers README warning ("not able to work correctly together with other SPI devices") with measured data — confirming the maintainer's I2C-eavesdropper cause, adding the clock-rate condition
- [ ] 5.5 If the PR is stalled or rejected: record the verdict; the local clone remains the canonical fixed copy (documented in README)
- [ ] 5.6 Close the loop: `openspec validate add-mt6701-dual-sensor-ssi` and confirm all spec scenarios are demonstrably met
