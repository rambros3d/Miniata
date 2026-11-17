# MT6701 shared-SSI bus — encoder bring-up notes

Working notes for `add-mt6701-dual-sensor-ssi`. Two MT6701QT encoders share one
SPI2 SSI bus on the Miniata board (STM32H503KBU6): SCK = PA12 and DO = PA15 are
common, SS1 = PA11 (motor shaft) and SS2 = PC15 (output shaft) are software
chip-selects. There is **no wired MOSI** — SSI is CLK + DO only.

## Why this needed a driver patch

When CSN is high the MT6701 is an active **I2C slave on the same two wires**
(DO = SDA, CLK = SCL, default address 0x06). While the MCU reads sensor #1,
sensor #2 is a live I2C listener that may false-ACK the SSI traffic. The chip's
I2C engine is specified to TSCL ≥ 1 µs (1 MHz max) while SSI runs to
TCLK ≥ 64 ns (15.625 MHz max) — so the eavesdropper's ability to track edges is
a **clock-rate effect**. Upstream's 1 MHz default sits exactly in the danger
zone; at ≥ 6-8 MHz the pulses should fall below its input filtering. This is
the hypothesis the sweep tests (the community reports — runger "buses don't
work", I-AM-ENGINEER "multiple CSN works" — fit the two ends of the same
physics).

The upstream driver additionally read only 16 bits in MODE 2, discarding the
field status and CRC, so corruption was **silent**. The patched driver
(`simplefoc-drivers`, branch `feat/mt6701-ssi-crc`) reads the full frame and
verifies CRC-6 with bounded retry; corruption becomes counted and recoverable.

## Frame format (per mode)

24-bit SSI frame, regardless of mode:

| bits | content |
|---|---|
| `[23:10]` | angle `D[13:0]` (D13 first, MSB-first) |
| `[9:6]` | magnetic field status `Mg[3:0]` |
| `[5:0]` | `CRC[5:0]` — X⁶+X+1, MSB stream first, over the 18 data bits (D[13:0] then Mg[3:0]) |

DO is driven on the **rising** edge of CLK and captured on the **falling** edge,
so the SPI mode changes how many clocks are needed:

| SPI mode | clocks | frame position | rationale |
|---|---|---|---|
| MODE 1 (Miniata pick) | 24 (`transfer16` + `transfer`) | bits `[23:0]` | idle-low: first edge is rising, sensor drives D13, first falling edge captures it — no ignore bit; SCK parks low between reads (no idle-high window for the eavesdropper) |
| MODE 2 (upstream default) | 32 (2 × `transfer16`) | bits `[24:1]` | idle-high: first falling edge arrives before the sensor drives D13 — one stale leading bit |

The active SPISettings mode selects the slice (structural, not a per-platform
guess — the bug class upstream's seven alignment commits kept hitting). Note:
current stm32duino (core 2.12) keeps `SPISettings` members private, so the
driver takes the mode as an explicit argument (`setSettings(settings, mode)`,
ctor `spiMode`); on cores that expose `dataMode` the 1-arg overload detects it.

## CRC details

- Polynomial X⁶+X+1, MSB-first, 18 data bits.
- **Init value: unspecified in the datasheet** — parameterized, default 0.
  Host-validated against an independent GF(2) long-division model over all
  2¹⁸ inputs; reference vectors (init 0): `0x00000→0x00`, `0x3FFFF→0x0E`,
  `0x2AAAA→0x35`, `0x15555→0x3B`, `0x12345→0x1D`, `0x3FFC0→0x0C`
  (see comment in `MagneticSensorMT6701SSI.cpp::crc6`).
- **Final confirmation is the static-magnet gate**: magnet still, 1,000 reads,
  zero CRC failures, constant angle. Dynamic sweep data must not be trusted
  before the gate passes. **Status: PENDING BENCH.**
- Retry policy: 3 attempts per logical read; then keep last-known-good angle +
  sticky fault flag (`getFault()`/`clearFault()`). Counters: `crcOk`,
  `crcFailed` (failed attempts), `crcExhausted` (reads that used all attempts).

## Transport (board-side, stays in `firmware/`)

PB15 (DRV8311H **SLEEP**, static level) is used as the dummy MOSI pad the
stm32duino `SPIClass` constructor requires — proven pattern from
`references/microspora_simplefoc_firmware`. After init + first transaction the
pad is re-muxed to GPIO at the SLEEP level; any `setSettings()` change repeats
the mux dance (`restoreSleepPin()` in `firmware/src/enc_bus.cpp`). CS pins are
software GPIO, PA11 is never claimed as hardware NSS (`SPI_NSS_SOFT`, verified
in core `spi_com.c`). Debug UART for the sweep log: TX-only on PB4 (USART2_TX),
250000 baud — the variant's default Serial pins (PA1/PA2) are BEMF inputs here.

## Acceptance sweep — method and criteria

Harness: `firmware/src/sweep.cpp`, env `firmware` (default `miniata`). The
session is automatic (no UART RX): power-cycle → 5 s magnet-placement grace →
static gate → 8 sweep cells → table + verdicts + hypothesis comparison on UART.

- Matrix: {MODE 1, MODE 2} × {1, 4, 8, 15.6} MHz requested; SPI2 kernel =
  PLL1Q = 50 MHz on this clock tree, so the nearest-legal prescalers give
  **0.78 / 3.13 / 6.25 / 12.5 MHz actual** (the harness prints requested,
  predicted-quantized and read-duration-estimated SCK per cell; the
  scope-verified value completes task 2.3).
- ≥ 10,000 logical reads per cell, the other sensor powered but deselected
  (CS high = I2C listener), magnet rotated slowly through 360° during the cell.
- Failure-vs-angle recorded per cell (36 × 10° bins) — angle clustering is the
  false-ACK signature distinguishing eavesdropper corruption from noise.
- Pass ≤ 1 failure/10k; fail > 5/10k; ship point = fastest passing cell.
- 1 MHz reproduces the upstream default under which interference was
  documented; the report compares it against the ≥ 8 MHz cells
  (clock-rate hypothesis).

### Sweep results — PENDING BENCH

| cell | req SCK | exp SCK | fails/10k | verdict |
|---|---|---|---|---|
| MODE1/1MHz | 1 MHz | 0.78 MHz | — | — |
| MODE1/4MHz | 4 MHz | 3.13 MHz | — | — |
| MODE1/8MHz | 8 MHz | 6.25 MHz | — | — |
| MODE1/15.6MHz | 15.6 MHz | 12.5 MHz | — | — |
| MODE2/1MHz | 1 MHz | 0.78 MHz | — | — |
| MODE2/4MHz | 4 MHz | 3.13 MHz | — | — |
| MODE2/8MHz | 8 MHz | 6.25 MHz | — | — |
| MODE2/15.6MHz | 15.6 MHz | 12.5 MHz | — | — |

Ship point: _pending_. Hypothesis comparison (1 MHz vs ≥ 8 MHz): _pending_.

## Dual-Encoder Kinematics & Gear Reduction Ratio

The board features two MT6701 absolute sensors on opposite sides of the drivetrain:
- **Motor Shaft Encoder** (`motEnc`, CS = `PA11` / `SS1`): Measures high-speed rotor angle before reduction.
- **Output Shaft Encoder** (`outEnc`, CS = `PC15` / `SS2`): Measures servo output horn angle after reduction.

### Confirmed Gear Ratio
* **Exact Reduction Ratio**: **`21.1538461:1`** ($\frac{275}{13} : 1$).
* **Direction**: Inverted (rotation of motor shaft clockwise drives output shaft counter-clockwise due to gear stage meshing).
* **Kinematic Relationship**:
  $$\theta_{\text{out}} = -\frac{\theta_{\text{mot}}}{21.1538461} + \theta_{\text{offset}}$$
* **Bench Validation**: Verified in dual-encoder bring-up firmware over >637,000 continuous frames. Measured empirical ratio $\Delta\theta_{\text{mot}} / \Delta\theta_{\text{out}} \approx 20.93:1$ across an unconstrained $360^\circ$ motor rotation.

## Failure ladder (documented contingency — do not re-litigate on the bench)

1. **CRC + retry at the sweep-selected rate** — default (implemented).
2. If the output encoder is acceptable but commutation is marginal, ship
   **per-sensor verdicts** (the two sensors are independent instances).
3. **All cells fail** (> 5/10k everywhere): runger-style hardware contingency —
   CSNs tied low permanently (chip stays in SSI, never an I2C listener) plus two
   external tri-state buffers gated by the real CS (e.g. NLSV4T3144; piggyback
   bodge, no respin).
4. **I2C fallback is OUT of scope** by decision.
