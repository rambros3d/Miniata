# add-mt6701-dual-sensor-ssi

## Why

The Miniata board has two MT6701QT magnetic encoders (motor shaft + servo output shaft) wired onto a **single shared SPI2 SSI bus** (SCK = PA12, SDO = PA15, separate chip-selects SS1 = PA11 and SS2 = PC15). SimpleFOC 2.4.0 ships no H5 support, and the upstream MT6701 SSI driver (SimpleFOCDrivers, vendored here as `simplefoc-drivers/`) is unsuitable for this topology:

1. **The deselected MT6701 is not idle.** When CSN is high the chip is an active I2C slave on the same two wires (DO→SDA, CLK→SCL, default address 0x06). Community reports (runger/SimpleFOC) document bus corruption when MT6701s share a bus — but the failure is clock-rate-dependent: the chip's I2C engine is only specified to 1 MHz (TSCL ≥ 1 µs) while SSI runs to 15.6 MHz (TCLK ≥ 64 ns). At the upstream driver's 1 MHz default the eavesdropper can track every edge and false-ACK; at ≥ 8 MHz its input filter should reject the pulses. This hypothesis is untested on real hardware.
2. **The upstream driver reads only 16 bits in SPI MODE 2**, discarding the 4-bit magnetic-field status and 6-bit CRC — so corruption is silent, and the motor's commutation angle can glitch undetected. Its frame alignment is also a platform-dependent guess: upstream history contains repeated per-platform fixes (`fix SSI data position for mt6701 on teensy`, `change bits skipped for MT6701 on ESP32`, `fix MT6701 sensor on RP2040`) — a bug class CRC would have caught before release. Upstream CI never compiles the MT6701 files at all (no example sketch exists).
3. **No firmware exists for the encoders yet** (board is in bring-up; README status: "design / bring-up. No firmware code exists yet.").

This change delivers the fix **in the vendored SimpleFOCDrivers clone** — testable on this board now, upstreamable to `github.com/simplefoc/Arduino-FOC-drivers` later — so bus-sharing corruption becomes *visible and recoverable*, plus the bench sweep that validates (or refutes) the shared-bus design before the rest of the firmware depends on it. The sweep data then travels upstream as the PR: the first published test of multi-MT6701 shared-SSI operation.

## What Changes

- **Patch the vendored `simplefoc-drivers/` clone** (origin = `github.com/simplefoc/Arduino-FOC-drivers`, master @ `ed05aa1`) on a feature branch, instead of writing a parallel local class:
  - **Mode-aware full-frame read**: MODE 1 → 24 clocks, frame at bits `[23:0]`; MODE 2 → 32 clocks, frame at bits `[24:1]` past the leading ignore bit. The leading-bit question becomes structural instead of per-platform empirical.
  - **CRC verification with bounded retry** (2 retries, then fault flag) + CRC-ok/failed/exhausted counters — turns silent eavesdropper corruption into a counted, recoverable event.
  - Full 24-bit frame: 14-bit angle `D[13:0]`, field status `Mg[3:0]`, CRC `CRC[5:0]` (X⁶+X+1, MSB-first, over the 18 data bits).
  - Runtime `setSettings()` so the sweep can switch {mode × clock} within one session; existing public API (`MagneticSensorMT6701SSI(nCS, SPISettings)`, `init(SPIClass*)`, `getSensorAngle()`) stays source-compatible for current users.
  - MODE 1 at a sweep-selected clock as the Miniata instance configuration; the upstream default (1 MHz, MODE 2) is left to the maintainer, backed by data.
  - Exposes `Mg[3:0]` field-status bits for magnet-health telemetry during bring-up.
  - Replace the `// check 40us delay between each read?` folklore comment with datasheet-cited timing.
  - New example sketch `examples/encoders/mt6701_ssi/` wired into the CI compile matrix, so CI actually compiles MT6701 sources (it never has).
  - Fix upstream MT6701 README include-path case bug (`encoders/MT6701/` → `encoders/mt6701/` — breaks on case-sensitive filesystems).
- **New `firmware/` PlatformIO project** modeled on `references/microspora_simplefoc_firmware` (pin `-D` build flags in reference style, single `src/main.cpp`, stlink upload); green field — no existing firmware to modify.
- **Repo hygiene**: add both vendored clones (`simplefoc-firmware/`, `simplefoc-drivers/`) to `.gitignore` along with `firmware/.pio/`; document clone URLs, base refs, and the patch-branch strategy in README (decision: not submodules, not committed source).
- **Board-side work stays in `firmware/`** (never upstream): the dummy-MOSI SPI2 shim — `SPIClass(PB15, PA15, PA12)` constructor pattern proven by the reference project (`SPIClass SPI_1(ENC_NC, ENC_SDO, ENC_CLK)`), PB15/SLEEP re-mux after `begin()`, two instances sharing SPI2 with CS pins PA11/PC15.
- **Bench acceptance sweep**: {MODE 1, MODE 2} × {1, 4, 8, 15.6} MHz (nearest legal SPI prescaler per rate; the 1 MHz point reproduces the upstream default under which interference was documented), CRC-failure counts per 10k reads with the other sensor deselected, magnet rotated through 360° — the first published test of multi-MT6701 SSI bus sharing.
- **Upstream contribution** (after the sweep passes): push the feature branch to a fork, open a PR against `dev` carrying the sweep table; rewrite the drivers README warning ("not able to work correctly together with other SPI devices") with measured data — confirming the maintainer's I2C-eavesdropper cause and adding the missing clock-rate condition.
- **Documented contingency** (not implemented unless sweep fails): runger-style isolation with the CSN lines tied low permanently + external tri-state buffers gated by the real CS.

## Capabilities

### New Capabilities
- `mt6701-ssi-reader`: MT6701 SSI reading via the patched SimpleFOCDrivers driver — mode-aware full 24-bit frame with CRC + retry, runtime-configurable mode/clock, dual-instance shared-bus support, field-status exposure, upstreamable API delivery.
- `encoder-bus-sweep`: Shared-bus validation sweep — CRC-failure-rate measurement across SPI mode/clock combinations, with pass/fail criteria, hypothesis test, and documented contingency path.

### Modified Capabilities

(none — no existing specs in this repo)

## Impact

- **Vendored drivers clone**: ~100–120-line patch across `src/encoders/mt6701/MagneticSensorMT6701SSI.{h,cpp}` + README fixes + new example + one CI-matrix line, delivered on a feature branch inside `simplefoc-drivers/`.
- **New firmware code**: `firmware/` PlatformIO project (modeled on the reference) with `lib_deps` symlinks to both clones, the dummy-MOSI SPI2 shim (~40 lines), and the bench sweep harness. Green field — no existing firmware to modify.
- **Depends on**: STM32duino `SPI.h` / `SPIClass` explicit-pin constructor (dummy-MOSI pattern proven by the reference), `SimpleFOC.h` `Sensor` base class (via vendored `simplefoc-firmware`), H503 pins PA11/PA12/PA15/PC15 (PA11 must stay free of hardware NSS — the `.ioc` config never runs under STM32duino; verify at implementation).
- **Git**: both clones become gitignored; Miniata tracks only its own files + the `.gitignore`/README documentation of the strategy.
- **Board**: no hardware changes if the sweep passes at some (mode, rate). If it fails at all rates, contingency requires two external tri-state buffer parts (bodge, not respin).
- **Upstream**: PR deliverable to `simplefoc/Arduino-FOC-drivers` (target `dev`) — independent of Miniata's schedule; if rejected or stalled, the local clone remains the canonical fixed copy.
- **Risk closed by this change**: whether the dual-encoder shared SSI bus works at all on this board — currently the single largest unknown in the encoder subsystem.
- **Feeds**: Phase 0 bring-up (read both encoders over the shared bus) and all downstream FOC loops (motor encoder = electrical angle; output encoder = servo position).
