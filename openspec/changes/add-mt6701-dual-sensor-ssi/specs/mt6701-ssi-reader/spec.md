# Delta Spec: mt6701-ssi-reader

## ADDED Requirements

### Requirement: Full-frame SSI read with CRC verification

The reader SHALL read the complete 24-bit MT6701 SSI frame from an addressed sensor and verify its CRC before returning an angle. The frame layout SHALL be bits `[23:10]` = angle `D[13:0]` (D13 first, MSB-first), `[9:6]` = magnetic field status `Mg[3:0]`, `[5:0]` = `CRC[5:0]`, with the CRC computed as X⁶+X+1 over the 18 data bits, MSB stream first. A read SHALL NOT be accepted, and SHALL NOT update the reported angle, unless the CRC verifies.

#### Scenario: Valid frame accepted
- WHEN a sensor responds to a read with a frame whose CRC matches the computed CRC
- THEN the reader returns the 14-bit angle, stores the Mg status bits, and increments the CRC-ok counter

#### Scenario: Corrupted frame rejected
- WHEN a read returns a frame whose CRC does not match (e.g. a bit pulled low by the deselected sensor's false I2C ACK)
- THEN the reader rejects the frame, does not update the reported angle, and counts a CRC failure

### Requirement: Bounded retry on CRC failure

On CRC failure the reader SHALL retry the read up to 2 times (3 attempts total per logical read). After all attempts fail, the reader SHALL keep the last known-good angle and raise a persistent fault flag retrievable by the caller. The reader SHALL expose cumulative counters for CRC-ok reads, CRC-failed attempts, and exhausted reads.

#### Scenario: Transient corruption recovered
- WHEN attempt 1 fails CRC but attempt 2 succeeds
- THEN the caller receives a valid angle and the transient failure is counted

#### Scenario: Persistent corruption faults
- WHEN all 3 attempts in a logical read fail CRC
- THEN the caller receives the last known-good angle and the fault flag is set

### Requirement: SPI mode and clock configuration

The reader SHALL support both SPI MODE 1 and MODE 2, selecting frame extraction from the active `SPISettings` mode, and SHALL provide a runtime settable settings accessor (`setSettings`) so the acceptance sweep can switch {mode × clock} within a single session without recompilation. Frame extraction SHALL be mode-aware: MODE 1 issues 24 clocks (`transfer16` + `transfer8`) and takes the frame at bits `[23:0]` (no leading ignore bit); MODE 2 issues 32 clocks (`2 × transfer16`) and takes the frame at bits `[24:1]`, past the leading stale bit. Configured clock rates SHALL be kept at or below the datasheet maximum (TCLK ≥ 64 ns → 15.625 MHz). MODE 1 at a sweep-selected clock SHALL be the configuration used by this board.

#### Scenario: Default configuration
- WHEN a reader is instantiated for this board without further configuration
- THEN it uses MODE 1 at the sweep-selected default clock

#### Scenario: Sweep override within one session
- WHEN the sweep harness calls `setSettings` with MODE 2 at 4 MHz between measurement runs
- THEN subsequent reads use MODE 2 at that clock, the frame is sliced at offset `[24:1]`, and no recompilation occurred

#### Scenario: Both modes agree
- WHEN the magnet is held static and one frame is read in MODE 1 and another in MODE 2
- THEN both decode to the same 14-bit angle value

### Requirement: Dual instances on one shared bus

The reader SHALL support two instances sharing a single SPI2 bus, each bound to its own CS pin (PA11 = motor encoder, PC15 = output encoder), with both CS pins configured as software-controlled GPIO outputs (push-pull, idle high). Between reads the reader SHALL leave exactly one CS asserted at a time and SHALL NOT hold both CS low simultaneously (bus contention). The shared bus SHALL be usable on a pinout with no wired MOSI: the SPI master is initialized through an `SPIClass` instance constructed with explicit pin assignments including a dummy MOSI (the sensor never receives), and PA11 SHALL NOT be claimed as hardware NSS.

#### Scenario: Alternate reads
- WHEN sensor A is read and then sensor B is read
- THEN CS_A is deasserted before CS_B is asserted, no frame has overlapping selects, and both reads return CRC-valid angles

#### Scenario: No-MOSI initialization
- WHEN the firmware initializes SPI2 on this pinout where no SPI2_MOSI pin is free
- THEN initialization succeeds via the explicit-pin `SPIClass` construction with a dummy MOSI, reads proceed at the configured clock, and the dummy pin's board function is restored immediately afterward

### Requirement: Field status exposure

The reader SHALL expose the raw `Mg[3:0]` field-status bits of the most recent valid frame through the sensor instance, so firmware can report magnet field strength / loss-of-track during bring-up.

#### Scenario: Magnet health telemetry
- WHEN a valid frame is decoded
- THEN the caller can read the Mg status value corresponding to that frame (e.g. field-too-weak or loss-of-track)

### Requirement: Upstreamable delivery through the vendored drivers library

The reader SHALL be delivered as a patch to the vendored `simplefoc-drivers` clone (`src/encoders/mt6701/MagneticSensorMT6701SSI.{h,cpp}`) on a feature branch, not as a parallel in-repo class. The patch SHALL keep the existing public API source-compatible (constructor `(nCS, SPISettings)`, `init(SPIClass*)`, `getSensorAngle()`), SHALL be reachable by the library's CI (an MT6701 SSI example sketch added to the compile matrix, since CI currently never compiles MT6701 sources), and SHALL contain no board-specific code (dummy-MOSI shim, pin defines, and sweep harness remain in `firmware/`).

#### Scenario: Existing user code compiles unchanged
- WHEN code written against the current upstream API (e.g. `MagneticSensorMT6701SSI sensor(5);`) is compiled against the patched library
- THEN it compiles without modification and additionally benefits from CRC validation

#### Scenario: CI compiles the patched sources
- WHEN the library CI workflow runs on the feature branch
- THEN the new MT6701 SSI example sketch is part of the compile matrix and the modified files are built

#### Scenario: Firmware consumes the live patch
- WHEN `firmware/platformio.ini` declares `lib_deps = symlink://../simplefoc-drivers`
- THEN builds pick up the feature-branch edits directly, with no copied library duplicates
