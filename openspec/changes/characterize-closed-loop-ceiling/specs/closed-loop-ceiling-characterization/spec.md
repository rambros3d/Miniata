## ADDED Requirements

### Requirement: Loop-rate telemetry
The firmware SHALL measure and report the superloop iteration rate in hertz, published as a field in the streaming telemetry line, so that commutation capability can be related to commanded electrical frequency.

#### Scenario: Loop rate visible in telemetry
- **WHEN** the host enables telemetry and reads the `pos:`/`vel:`/`iq:`/`mot:`/`arm:` line
- **THEN** the line SHALL include a loop-rate field expressed in whole hertz, refreshed at the telemetry rate

#### Scenario: Measurement does not perturb the measured loop
- **WHEN** the loop rate is being measured
- **THEN** the firmware SHALL NOT emit the per-second TIM1 register dump (`[DIAG]`) that previously occupied the same loop

#### Scenario: Flash budget preserved
- **WHEN** the motor application is built for `miniata_uart`
- **THEN** the resulting `firmware.bin` SHALL remain below the 57,344-byte Katapult single-bank ceiling

### Requirement: Rotor velocity telemetry reflects measured encoder speed
The firmware SHALL report motor rotor angular velocity derived from the motor encoder angle, rather than a PID-side low-pass-filtered estimate, so that velocity characterization data is not shaped by the control filter.

#### Scenario: Rotor velocity reported while spinning
- **WHEN** the motor is armed and rotating at a constant commanded velocity
- **THEN** the reported rotor velocity SHALL track the rate of change of the reported rotor position without the 5 ms velocity-filter lag

### Requirement: Velocity characterization with a dynamic voltage ceiling
The characterization runner SHALL raise the voltage ceiling in proportion to commanded output velocity and re-apply it before each velocity setpoint, so that stationary stall current never exceeds the actuator's commutation limit.

#### Scenario: Ceiling applied before setpoint
- **WHEN** the runner commands an output velocity `v`
- **THEN** it SHALL first set `lim_volt` to `min(5.0, 1.0 + 21.1538461·|v|/450.0)` and only then issue the `v` command

#### Scenario: Sufficient dwell for 20 Hz telemetry
- **WHEN** the runner holds a velocity step
- **THEN** the dwell SHALL be at least 1.0 s, yielding at least 20 telemetry samples for the steady-state window

#### Scenario: Ceiling reported with its limiting mechanism
- **WHEN** the velocity ramp terminates because measured output velocity stops increasing
- **THEN** the runner SHALL report the peak sustained output velocity, the corresponding rotor velocity and electrical frequency at 7 pole pairs, and the loop rate observed at that step

#### Scenario: Ceiling persisted by default
- **WHEN** a characterization run terminates
- **THEN** the runner SHALL write its JSON summary to a timestamped report file unless explicitly told not to, so the measured ceiling is not left only in terminal scrollback

#### Scenario: Unmeasurable cause is not misattributed
- **WHEN** the velocity ceiling is reached with the voltage ceiling below the rail and with adequate commutation sampling
- **THEN** the report SHALL state that supply sag cannot be excluded, because bus voltage is not measured on this board

### Requirement: Kinematic direction assertion
The runner SHALL verify that measured output motion shares the sign of the commanded direction and SHALL abort the run when it does not, because velocity magnitudes alone cannot distinguish correct motion from an inverted kinematic sign.

#### Scenario: Reversed sign under velocity command
- **WHEN** `v <target>` produces output velocity of the opposite sign
- **THEN** the runner SHALL abort before recording any ceiling, and SHALL report the failure as an inverted output-to-rotor kinematic sign

#### Scenario: Reversed sign under torque command
- **WHEN** `t <effort>` produces steady output rotation opposing the commanded torque direction
- **THEN** the runner SHALL treat the run as invalid rather than as a successful torque stage

#### Scenario: Sign is preserved in tracking statistics
- **WHEN** tracking error is reported per velocity step
- **THEN** it SHALL be signed, so reversed motion reads as negative tracking rather than as 100%

### Requirement: Guaranteed motor disarm on every exit path
The characterization runner SHALL leave the actuator disarmed regardless of how it terminates.

#### Scenario: Normal completion
- **WHEN** all stages complete
- **THEN** the runner SHALL command `v 0.0`, `t 0.0` and `disarm`, and SHALL confirm an `arm:0` telemetry reading before closing the port

#### Scenario: Interrupted or failed run
- **WHEN** a stage raises an exception, receives an `err:` reply, or the user interrupts with Ctrl-C
- **THEN** the runner SHALL still issue `disarm` and report the observed arm state

### Requirement: Torque-stage characterization
The torque stage SHALL sweep `t` from 0.5 V to 4.0 V at a 4.5 V ceiling and record delivered motion per step, serving as a go/no-go gate that the motor spins at all before velocity characterization.

#### Scenario: Torque step recorded
- **WHEN** the runner commands `t <effort>` and holds for a 1.2 s dwell followed by a 0.2 s gap
- **THEN** it SHALL record the resulting output-shaft velocity and total travel, and report the per-step current estimate derived from the measured quadrature voltage (reported as `iq`/2) minus measured back-EMF over winding resistance

#### Scenario: Stall step identified
- **WHEN** a torque step produces no measurable motion while the driver is armed
- **THEN** the runner SHALL flag that step as stall/chopped rather than reporting it as delivered torque

### Requirement: Position-mode verification
The runner SHALL verify both direct position steps (`p`) and trapezoidal profile moves (`q`) and report steady-state error against the commanded position.

#### Scenario: Direct step settles
- **WHEN** the runner commands `p <pos>`
- **THEN** it SHALL report the settled output position and the residual error in radians and degrees

#### Scenario: Trapezoidal move tracks its profile
- **WHEN** the runner commands `q <pos> <vmax> <amax>`
- **THEN** it SHALL report settled position, peak observed velocity relative to `vmax`, and residual error
