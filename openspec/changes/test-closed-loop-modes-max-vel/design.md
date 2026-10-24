## Context

The Miniata actuator consists of an STM32H503KBU6 MCU, a TI DRV8311HRRWR 3-phase gate driver (3x PWM hardware mode with TIM1 complementary drive), an 1104 4300KV BLDC drone motor (6 pole pairs), a 21.15:1 reduction gearbox, and dual 14-bit MT6701 absolute magnetic encoders (`motEnc` on motor rotor SS1, `outEnc` on output horn SS2 over SPI2 SSI).

The user has approved unconstrained testing with no voltage limit or current limit on an external 5V battery pack (up to 4.5V–5.0V output). The DRV8311H includes internal overcurrent (OCP) and overtemperature (TSD) protections. During diagnostic bring-up, two critical factors were established:
1. The gearbox kinematics invert sign: $\theta_{\text{out}} = -\frac{\theta_{\text{mot}}}{21.1538}$. In the outer loop of `motor_app.cpp`, missing this negative sign created positive feedback, pinning the position controller.
2. The low torque constant of the drone motor ($K_t \approx 0.0022\text{ N}\cdot\text{m/A}$) requires active electrical field alignment with stiction-dither to prevent falling into an off-quadrature $d$-axis electromagnetic detent.

## Goals / Non-Goals

**Goals:**
- Correct the kinematic sign in `motor_app.cpp` for cascaded position and velocity control: $\omega_{\text{mot}} = -21.1538461 \times \omega_{\text{out}}$.
- Add a friction-dithered calibration command / helper to overcome static friction when determining `zero_electric_angle`.
- Ensure `controlTable.data.limit_voltage` can be set up to 4.5V across all modes without hitting stale default clamps.
- Create an automated Python test runner in `scripts/test_closed_loop_modes.py` to step through Torque Mode (0.5V to 4.0V), Velocity Mode (10 rad/s to 100+ rad/s), and Position Mode (Direct & Trapezoidal), logging steady-state velocity, settling time, and finding the maximum achievable velocity.

**Non-Goals:**
- Sensorless BEMF commutation (the dual MT6701 encoders provide full continuous coverage).
- Modifying Sector 0 Katapult bootloader (Katapult UART is fully operational).

## Decisions

### 1. Invert Kinematics Sign in `motor_app.cpp`
- **Decision**: Define `MINIATA_GEAR_RATIO` or invert `v_cmd` when computing rotor target velocity:
  `target_mot_vel = -MINIATA_GEAR_RATIO * v_cmd;`
- **Rationale**: Output angle increases counter-clockwise while motor rotor turns clockwise through the gearbox. Inverting the sign restores negative feedback, enabling stable servo tracking.

### 2. Dither-Assisted Electrical Zero Alignment
- **Decision**: When calibrating electrical zero, oscillate the alignment angle across $\pm 15^\circ$ electrical at 2.5V–3.5V for 300 ms before settling at $3\pi/2$.
- **Rationale**: High mechanical stiction at the input stage prevents the rotor from settling at the true magnetic center under static DC pull alone. Dithering breaks stiction and lets the rotor fall into the center of the potential well.

### 3. Velocity Profiling & Max Velocity Search
- **Decision**: In the automated test harness, step commanded output velocity from 10 rad/s upwards in 10 rad/s increments until either velocity saturates or motor rotor speed tops out near its 4300KV limit ($\approx 21,500\text{ RPM} = 2251\text{ rad/s}$ rotor $\approx 106\text{ rad/s}$ output horn).
- **Rationale**: Stepping velocity incrementally allows recording torque effort ($V_q$), electrical frequency, and detecting any commutation lag gracefully.

## Risks / Trade-offs

- **[Risk 1: High Stall Current at 4.5V]** $\rightarrow$ DRV8311H has internal OCP and thermal shutdown. The test harness keeps high-effort pulses bounded to $\le 1.5$ seconds and monitors telemetry.
- **[Risk 2: Sudden Reversal Shock on Gearbox Teeth]** $\rightarrow$ Always use trapezoidal acceleration limits or velocity ramps when reversing high-speed rotation.
