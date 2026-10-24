## ADDED Requirements

### Requirement: Kinematic Sign Inversion in Closed-Loop Position and Velocity
The servo controller SHALL map output shaft velocity to motor rotor velocity using the inverted gearbox ratio $\omega_{\text{mot}} = -21.1538461 \times \omega_{\text{out}}$.

#### Scenario: Negative feedback in position control
- **WHEN** the output horn position is behind target position ($e_{\text{pos}} > 0$)
- **THEN** the outer loop SHALL command negative motor rotor velocity, driving the output horn forward toward the target position without positive feedback instability.

### Requirement: Unconstrained Voltage Limit Configuration
The firmware SHALL allow setting the operational voltage limit up to 4.5V via the `lim_volt` command or control table register.

#### Scenario: Full battery rail voltage command
- **WHEN** the host issues `lim_volt 4.5`
- **THEN** `controlTable.data.limit_voltage`, `motor.voltage_limit`, and `motor.PID_velocity.limit` SHALL update to 4.5V, allowing full torque during stiction breakaway and high-speed motion.

### Requirement: Closed-Loop Velocity Mode Operation and Max Speed Discovery
The actuator SHALL operate under closed-loop FOC velocity control using `motEnc` feedback and report actual output shaft velocity and rotor velocity.

#### Scenario: Velocity setpoint tracking
- **WHEN** the host commands `v <vel>` with `<vel>` up to the motor's saturation limit
- **THEN** SimpleFOC SHALL regulate rotor velocity to match $-21.1538461 \times \text{vel}$ and achieve continuous rotation.

#### Scenario: Maximum velocity characterization
- **WHEN** velocity setpoints are stepped from 10 rad/s to 100+ rad/s
- **THEN** the test runner SHALL record steady-state output velocity, rotor velocity, and identify the peak velocity ceiling before back-EMF saturation.

### Requirement: Closed-Loop Torque Mode Operation
The actuator SHALL support direct $U_q$ voltage torque commands via `t <effort>`.

#### Scenario: Direct torque application
- **WHEN** the host commands `t <effort>` with values up to $\pm 4.0\text{V}$
- **THEN** the driver SHALL apply the commanded voltage vector in quadrature to the rotor angle and produce proportional rotational torque.

### Requirement: Closed-Loop Position Mode Operation (Direct and Trapezoidal)
The actuator SHALL support both direct PD position control (`p <pos>`) and smooth trapezoidal profiled position control (`q <pos> <vmax> <amax>`).

#### Scenario: Trapezoidal move
- **WHEN** the host commands `q 3.14 5.0 20.0`
- **THEN** the actuator SHALL smoothly profile velocity and settle at 3.14 radians with zero steady-state error.
