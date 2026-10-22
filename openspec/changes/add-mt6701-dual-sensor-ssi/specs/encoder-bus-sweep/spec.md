# Delta Spec: encoder-bus-sweep

## ADDED Requirements

### Requirement: Shared-bus acceptance sweep

The change SHALL include a bench harness that measures the CRC-failure rate of shared-bus reads across the matrix {SPI MODE 1, SPI MODE 2} × {1, 4, 8, 15.6} MHz, using the nearest legal SPI prescaler for each rate. For every (mode, rate) cell the harness SHALL read one sensor continuously for at least 10,000 logical reads while the second sensor is powered but deselected (its CS held high = I2C mode), with the magnet rotated slowly through a full 360° during the measurement. The harness SHALL record the configured and the measured SCK frequency for each cell.

#### Scenario: Full matrix measured
- WHEN the sweep is run on bench hardware
- THEN one CRC-failure count per 10k reads is recorded for each of the 8 (mode, rate) cells, together with the measured SCK frequency and the magnet-rotation condition

#### Scenario: Angle-dependence captured
- WHEN failures occur during the sweep
- THEN their distribution over rotation angle is recorded (angle clustering is the false-ACK signature distinguishing eavesdropper corruption from random noise)

### Requirement: Pass/fail criteria and ship-point selection

A (mode, rate) cell SHALL be considered passing at ≤ 1 CRC failure per 10,000 reads, and marginal/failing above 5 per 10,000. The firmware default SHALL be the fastest tested (mode, rate) that passes. The sweep result table SHALL be committed to the repo as bring-up evidence and formatted for inclusion in the upstream SimpleFOCDrivers PR.

#### Scenario: Sweep passes
- WHEN at least one cell meets the pass criterion
- THEN that (mode, rate) becomes the reader default and the shared-bus design is accepted as-is

#### Scenario: Sweep fails everywhere
- WHEN every cell exceeds the fail threshold
- THEN the documented contingency path is triggered: quarantine = ship single-sensor reads as interim, and the buffer-bodge contingency (CSNs tied low permanently + two external tri-state buffers gated by the real CS) is raised as the hardware follow-up

### Requirement: Clock-rate hypothesis test

The sweep SHALL evaluate the eavesdropper clock-rate hypothesis: the failure rate at the 1 MHz cell (the upstream default, under which bus interference was documented) SHALL be compared against the ≥ 8 MHz cells, and the report SHALL state whether failures decrease with increasing clock rate. Either outcome SHALL be recorded as evidence — the comparison, not a predetermined result, is the deliverable.

#### Scenario: Hypothesis comparison reported
- WHEN all cells have measurements
- THEN the report includes a per-rate failure-rate comparison and states whether the data supports the clock-rate model

### Requirement: Failure-mode ladder documented

The repository documentation SHALL record the failure ladder for the shared bus: (1) CRC+retry at sweep-selected rate — default; (2) if the output encoder is acceptable but commutation is marginal, evaluate per-sensor verdicts; (3) all rates fail → runger-style external buffer bodge, two SOT-23-6 parts, no respin; (4) I2C fallback is explicitly OUT of scope by decision.

#### Scenario: Ladder consulted on failure
- WHEN the sweep yields failures above threshold
- THEN the documented ladder is followed in order without re-litigating already-made decisions (no I2C fallback)

### Requirement: Sweep doubles as reader self-test

The sweep run SHALL begin with a static-magnet phase: with the magnet held still, 1,000 reads SHALL show zero CRC failures and a constant angle; the CRC init value SHALL be confirmed at this point (datasheet unspecified — verify init 0 first against a captured frame). Dynamic sweep data SHALL NOT be trusted until this gate passes.

#### Scenario: CRC implementation validated
- WHEN the magnet is held still and 1,000 reads are taken
- THEN all frames verify CRC and the angle value is constant, confirming the polynomial/init implementation before any dynamic sweep data is trusted
