# Design: MT6701 dual-sensor shared-bus SSI reader

## Context

Miniata (STM32H503KBU6 + DRV8311H, SimpleFOC) has two MT6701QT encoders wired to one shared SPI2 bus:

- SCK = PA12 (shared), SDO = PA15 (shared — both sensors' DO tie to this net)
- SS1 = PA11 (motor encoder), SS2 = PC15 (output encoder), both software GPIO
- **No MOSI pin exists on this pinout** (SPI2_MOSI candidates PA8/PB1/PB15 are all motor-phase or SLEEP pins)

Two facts make this non-trivial:

1. **CSN is a mode switch, not a chip select.** MT6701 pin table: DO = "A/U, or I2C 'SDA', or SSI 'DO'", CLK = "B/V, or I2C 'SCL', or SSI 'CLK'". CSN low → SSI slave; CSN high → I2C slave (default addr 0x06) **on the same two wires**. No SSI-only strap, no EEPROM disable (verified against datasheet §7.1). While the MCU reads sensor #1, sensor #2 is a live I2C listener on the data line.
2. **Community evidence is contradictory.** runger/SimpleFOC: "you cannot run multiple MT6701s on a bus" (tested, cause admittedly assumed) + SimpleFOCDrivers README "not able to work correctly together with other SPI devices". I-AM-ENGINEER/MT6701-arduino: "you can connect many encoders, setting different CSN for each one" (prose claim, no data). No evidence-backed success report exists anywhere.

The datasheet resolves the contradiction — **it is a clock-rate effect**:

| | SSI side (we transmit) | I2C side (eavesdropper receives) |
|---|---|---|
| Spec | TCLK ≥ 64 ns → **15.6 MHz max** | TSCL ≥ 1 µs → **1 MHz max**, START hold ≥ 250 ns, I2C spec spike filter 50 ns |

At the upstream driver's 1 MHz default the eavesdropper's I2C engine tracks every edge → false-ACK → runger's failure. At ≥ 8 MHz pulses are ≤ 62 ns → below START hold / near spike filter → engine blind → I-AM-ENGINEER's success. Both reports fit the same physics; neither author knew the variable. Corruption, when it happens, is open-drain zeros only (never contention current) — precisely the pattern CRC catches.

**Project layout decisions (this repo):**

- **Firmware** lives in `firmware/` — a PlatformIO project modeled on `references/microspora_simplefoc_firmware` (single `src/main.cpp`, pin defines as `-D` build flags, stlink upload, local `lib_deps`).
- **The reference project already solved the transport seam.** `references/microspora_simplefoc_firmware/src/main.cpp` does:
  ```cpp
  SPISettings MT6701SSISettings_new(10000000, MT6701_BITORDER, SPI_MODE2); // 10 MHz, not upstream's 1 MHz
  SPIClass SPI_1(ENC_NC, ENC_SDO, ENC_CLK);   // ENC_NC = "dummy MOSI" define
  MagneticSensorMT6701SSI sensor(ENC_CS, MT6701SSISettings_new);
  sensor.init(&SPI_1);                        // upstream class works as-is
  ```
  stm32duino `SPIClass` takes explicit pins in its constructor, so a **dummy MOSI** satisfies `spi_init` without any register hacking — the stock upstream class then works unmodified in transport. Its `platformio.ini` also pins the drivers library to `#dev`, confirming the branch flow.
- **The driver repo is vendored here**: `simplefoc-drivers/` = clean clone of `github.com/simplefoc/Arduino-FOC-drivers` (master @ `ed05aa1`, in sync with origin, MIT, maintainer = runger). Upstream `MagneticSensorMT6701SSI` already fits the topology (`(nCS, SPISettings)` constructor, `init(SPIClass*)` — two instances on one bus is structurally fine). Its frame handling is the problem: upstream history shows seven per-platform alignment commits (`fix SSI data position for mt6701 on teensy`, `change bits skipped for MT6701 on ESP32`, `fix MT6701 sensor on RP2040`), `MT6701_DATA_POS=1` hacks, no CRC, no field status, a `// check 40us delay between each read?` folklore comment — and CI never compiles MT6701 sources (no example exists).

## Goals / Non-Goals

**Goals:**
- Read both MT6701s over shared SPI2 at FOC loop rates (≤ ~6 µs combined per cycle at 10 MHz).
- Make bus corruption **visible and recoverable**: full frame + CRC + bounded retry + counters.
- Pick SPI mode and clock **by measurement** (bench sweep), not convention.
- Deliver the fix **as a patch to the vendored `simplefoc-drivers` clone**, upstreamable to `Arduino-FOC-drivers`; keep existing API consumers source-compatible.
- Magnet-health telemetry (`Mg[3:0]`) for bring-up.
- Document the failure ladder; contingency documented, not implemented.

**Non-Goals:**
- I2C-mode operation for either sensor (user decision: shared SSI only, no fallback).
- Any PCB change.
- H503-specific transport code inside the drivers library (dummy-MOSI shim stays in `firmware/`).
- Changing the upstream default clock/mode without sweep data + maintainer agreement.
- ABZ/UVW/analog modes; mode-select pin is strapped for the I2C/SSI family.

## Decisions

### D1: Patch the vendored `simplefoc-drivers` clone — not a parallel local class
Deliver the reader by patching `simplefoc-drivers/` on a feature branch and consuming the clone from `firmware/platformio.ini` via `lib_deps = symlink://../simplefoc-drivers` (live symlink — patch edits are picked up without re-copying; never patch a `.pio/libdeps` copy). Rationale:
- Same ~100–120 lines either way, but single source of truth; no local-copy drift; the fix benefits every SimpleFOC user (stated goal: test here, contribute upstream).
- Upstream's own commit history proves frame logic belongs there: five+ per-platform alignment fixes that CRC would have caught before release.
- Public API already fits (per-instance `nCS`, `SPISettings` param, `init(SPIClass*)`); additions are internal + one `setSettings()` getter/setter, keeping existing user code compiling unchanged.
- The sweep table becomes the PR package — the first published multi-MT6701 shared-SSI test — refining the maintainer's README warning with data (his I2C-eavesdropper cause confirmed; missing variable = clock rate).
*Alternatives*: custom local `Sensor` subclass (previous D1) — rejected: duplicates upstream, drifts, loses the contribution. GitHub fork URL in `lib_deps` from day one — deferred: local clone + branch works offline; fork remote added at PR time.
*Branch base*: `origin/dev` (reference's own `lib_deps` pins `#dev`; PR #60 shows `dev` → `master` at release; MT6701 files verified identical between dev and master at patch time).

### D2: Mode-aware frame slicing; MODE 1 is Miniata's configuration
Datasheet: "DO is driven at the rising edge of CLK and should be captured at the falling edge." Rather than one global alignment:

```
MODE 1 (Miniata pick): idle low, first edge = rising → drives D13 → 1st falling captures it
  → 24 clocks (transfer16 + transfer8), frame at bits [23:0], no ignore bit
  → SCL parked low between reads (denies eavesdropper idle-high window)
MODE 2 (upstream default): idle high, 1st falling edge arrives before any rising
  → 32 clocks (2×transfer16), frame at bits [24:1], skip leading stale bit
```

The active `SPISettings` mode selects the slice — the leading-bit question becomes structural instead of per-platform empirical (the class of bug upstream's history keeps hitting). MODE 1 satisfies every numeric datasheet constraint (its first falling edge comes later, not earlier) and I-AM-ENGINEER ships MODE 1; mode is one register bit, so the sweep tests both and the bench decides. Upstream default stays MODE 2/1 MHz until data + maintainer say otherwise; Miniata instances construct MODE 1 at the sweep-selected clock.

### D3: Full-frame read + CRC-6 with bounded retry
24 (MODE 1) or 32 (MODE 2) clocks; decode `[angle 14 | Mg 4 | CRC 6]`; CRC = X⁶+X+1, MSB-first, over the 18 data bits, **init unspecified in datasheet** → parameterized, confirmed empirically (static magnet → static frame → try init 0). On CRC fail: retry, max 2 (3 attempts); then keep last-known-good angle + persistent fault flag; expose CRC-ok/failed/exhausted counters. Residual glitch rate p³ (p=1% → 10⁻⁶). Replaces upstream's 16-bit blind read and the `// check 40us` folklore (datasheet specifies no inter-read delay; real number = 5 µs propagation delay ≈ 0.6° elec lag at 10k RPM × 7 pp — an FOC tuning input).

### D4: Board-side transport = constructor-pins SPIClass + dummy MOSI (proven pattern)
Mirror the reference: `SPIClass SPI_2(PB15 /* dummy MOSI, see below */, PA15 /* MISO */, PA12 /* SCK */);` then `sensor.init(&SPI_2)` runs stock `begin()`. Notes:
- **No wired MOSI exists**, but full-duplex master needs no *routing* — the dummy pin absorbs `spi_init`'s MOSI requirement exactly like the reference's `ENC_NC`; MOSI data shifts into an unused AF pad.
- Dummy pin must be in SPI2_MOSI PinMap: PA8 / PB1 / PB15 — all three have board roles. **PB15 (SLEEP, static level) is least-bad**: re-mux `pinMode(PB15, OUTPUT)` + restore SLEEP immediately after `init()`, ordered *before* the motor-driver is enabled (begin() window harmless at setup time).
- CS = plain GPIO: the upstream class `pinMode`s `nCS` itself in `init()`. The `.ioc`'s hardware-NSS config on PA11 never runs under STM32duino — verify `spi_init`'s NSS handling leaves PA11 free (it takes an optional 4th constructor pin; pass none/NP).
- Verify at implementation: constructor arg order (reference reads `(mosi, miso, sck)`), and that SCK/MISO defaults don't override our explicit pins.
*Alternative (previous D4)*: register-level RX-only init bypassing `SPIClass` — **rejected now**: the reference proves the stock path works, and stock `SPIClass` is exactly what the upstream class takes — keeping transport generic is what lets the same driver code ship upstream.

### D5: Clock chosen by sweep; rates are prescaler-quantized
SPI2 baud derives from PCLK prescalers (÷2ⁿ), so test the nearest-legal settings to **{1, 4, 8, 15.6} MHz** — at 250 MHz APB: ≈0.98 / 3.91 / 7.81 / 15.63 MHz (datasheet max 15.625 = ÷16). The 1 MHz point reproduces the upstream default under which interference was documented (hypothesis check: failures should drop as rate rises). Record *measured* SCK per cell (the `.ioc` clock tree shows an anomalous 258 MHz SPI2 kernel — firmware uses stm32duino clock init; verify actual PCLK on the bench). Full matrix {MODE 1, MODE 2} × {1, 4, 8, 15.6}: one sensor read in a loop ≥10k reads/cell, other sensor powered + deselected, magnet rotated 360°, failure-vs-angle recorded (angle clustering = pirate-ACK signature). Ship = fastest cell ≤ 1 failure/10k; > 5/10k = fail.

### D6: Failure ladder (contingency, documented not implemented)
(1) CRC+retry at sweep-selected rate — default. (2) Output encoder tolerates more than commutation — per-sensor verdicts allowed. (3) All rates > 5/10k → runger's fix: CSNs tied low permanently (chip stays SSI, never an I2C listener) + two external tri-state buffers gated by real CS (e.g. NLSV4T3144, piggyback bodge, no respin). (4) I2C fallback explicitly excluded by decision.

### D7: Repo hygiene — gitignore + README, clones stay live
Both clones (`simplefoc-firmware/`, `simplefoc-drivers/`) go in `.gitignore` with clone URLs, base refs (`drivers` master@`ed05aa1`, branch from `origin/dev`), and patch-branch strategy documented in README. Chosen over submodules (workflow friction) and committing source (kills branch/push). `references/` is committed normally (its `.*/`-style nested `.git` is covered by the existing dot-dir ignore rule). Miniata tracks only its own files.

## Risks / Trade-offs

- [Eavesdropper START detector is analog, not filtered digital → fast clock doesn't blind it] → CRC+retry bounds it; sweep quantifies p; ladder step 3.
- [CRC init/polynom misimplementation → false faults or missed corruption] → static-magnet self-test gate before any dynamic data is trusted.
- [MODE 1 violates an undocumented "CLK idle high" requirement on real silicon] → mode is a register bit; sweep covers both; MODE 2 slice path exists in the same patch.
- [Reference patterns don't transfer G431 → H503] → constructor signature, NSS default, and prescaler math each have explicit verify tasks (2.x); worst case = tiny board-side adjustment, no library change.
- [PB15 dummy-MOSI window disturbs SLEEP] → SPI init ordered before motor-driver enable; re-mux immediately after `begin()`; SLEEP is static (not PWM).
- [Upstream PR rejected or stalled] → local clone is the canonical fixed copy regardless; PR is upside, not dependency.
- [Patch base drift: dev vs master] → branch from `origin/dev`; MT6701 files verified identical across both at patch time.
- [Both retries fail mid-rotation] → fault flag surfaced; motor behavior-on-fault policy belongs to bring-up sequencing, out of scope here.

## Migration Plan

Green field. Order: scaffold `firmware/` (D7 hygiene alongside) → transport shim proven with scope (D4) → patch branch + CRC self-test gate (D1–D3) → sweep selects (mode, rate) (D5) → integrate both `Sensor` instances into the SimpleFOC skeleton → docs + fork/PR (D6 fallback only if sweep fails). Rollback = other mode/rate, or single-sensor reads while contingency parts are sourced.

## Open Questions

1. CRC init value (datasheet silent) — static-magnet test; almost certainly 0.
2. Sweep results → the (mode, rate) ship point; first published multi-MT6701 SSI data.
3. Does the eavesdropper false-ACK at all on H503-speed edges? (p ≈ 0 vs p > 5% decides the ladder.)
4. Retry policy on permanent fault: keep last angle vs safe-shutdown — bring-up sequencing thread.
5. Upstream PR details at PR time: target branch (`dev` assumed), whether to propose a default-clock change (data-backed, maintainer's call), example placement in the CI matrix.
6. H503 board entry for `pio boards` (genericSTM32H503KB vs custom board JSON) — resolved during scaffold.
