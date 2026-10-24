#include "comm_uart.h"
#include "control_table.h"
#include "flash_config.h"
#include "bootloader_trap.h"
#include "enc_bus.h"
#include "trapezoid.h"
#include <SimpleFOC.h>
#include "uart.h"
#include <stddef.h>
#include <string.h>
#include <stdlib.h>

extern BLDCMotor motor;
extern BLDCDriver3PWM driver;
extern TrapezoidTrajectory trapezoid;
extern FlashConfigData flashConfig;
extern void syncControlTableToConfig(FlashConfigData& cfg);
extern uint32_t g_loopIterations; // superloop counter, see motor_app.cpp

// Serial is defined by the Arduino core and aliased to DevSerial in comm_uart.h

static void emergency_rx_callback(serial_t *obj) {
  unsigned char c;
  if (uart_getc(obj, &c) == 0) {
    if (c == 0xF0) {
      enter_bootloader_emergency();
    }
    rx_buffer_index_t i = (unsigned int)(obj->rx_head + 1) % SERIAL_RX_BUFFER_SIZE;
    if (i != obj->rx_tail) {
      obj->rx_buff[obj->rx_head] = c;
      obj->rx_head = i;
    }
  }
}

static char rxBuf[64];
static uint8_t rxIdx = 0;
static bool telemetry_enabled = true;
static bool plotter_mode = false;
static uint32_t last_telemetry_ms = 0;
static uint32_t last_loop_iters = 0;

static float parse_float_token(const char*& s) {
  while (*s == ' ') s++;
  float val = 0.0f;
  bool neg = false;
  if (*s == '-') { neg = true; s++; }
  else if (*s == '+') { s++; }
  while (*s >= '0' && *s <= '9') {
    val = val * 10.0f + (*s - '0');
    s++;
  }
  if (*s == '.') {
    s++;
    float d = 10.0f;
    while (*s >= '0' && *s <= '9') {
      val += (float)(*s - '0') / d;
      d *= 10.0f;
      s++;
    }
  }
  return neg ? -val : val;
}

static void handleCommand(char* cmd) {
  // Trim leading whitespace
  while (*cmd == ' ') cmd++;
  if (*cmd == '\0') return;

  // Immediate Katapult bootloader reset trigger
  if (strcmp(cmd, "r") == 0 || strcmp(cmd, "0xF0") == 0 || cmd[0] == '~') {
    DevSerial.println("Rebooting to Katapult bootloader...");
    DevSerial.flush();
    controlTable.data.system_cmd = CMD_REBOOT_BOOTLOADER;
    return;
  }

  if (strcmp(cmd, "arm") == 0) {
    controlTable.data.arm_state = 1;
    digitalWrite(DRV_SLEEP, HIGH);
    motor.enable();
    DevSerial.println("ok: armed");
    return;
  }

  if (strcmp(cmd, "disarm") == 0) {
    controlTable.data.arm_state = 0;
    digitalWrite(DRV_SLEEP, LOW);
    motor.disable();
    trapezoid.reset(controlTable.getUnwrappedOutAngle(), 0.0f);
    DevSerial.println("ok: disarmed");
    return;
  }

  if (strcmp(cmd, "zero") == 0) {
    controlTable.setZeroPosition();
    controlTable.data.target_pos = 0.0f;
    trapezoid.reset(0.0f, 0.0f);
    DevSerial.println("ok: zeroed");
    return;
  }

  if (strcmp(cmd, "home") == 0) {
    controlTable.data.control_mode = MODE_TRAP_POS;
    controlTable.data.target_pos = 0.0f;
    DevSerial.println("ok: homing to 0.0 rad");
    return;
  }

  if (strcmp(cmd, "s") == 0 || strcmp(cmd, "save") == 0) {
    controlTable.data.system_cmd = CMD_SAVE_CONFIG;
    DevSerial.println("ok: config save requested");
    return;
  }

  if (strcmp(cmd, "load") == 0) {
    controlTable.data.system_cmd = CMD_LOAD_CONFIG;
    DevSerial.println("ok: config load requested");
    return;
  }

  if (strcmp(cmd, "erase_config") == 0) {
    controlTable.data.system_cmd = CMD_ERASE_CONFIG;
    DevSerial.println("ok: config erase requested");
    return;
  }

  if (strncmp(cmd, "calib", 5) == 0) {
    const char* p = cmd + 5;
    float v = parse_float_token(p);
    float dir_in = parse_float_token(p);
    if (v < 0.20f || v > 4.5f) v = 0.80f;
    Direction dir = (dir_in < -0.5f) ? Direction::CCW : (dir_in > 0.5f ? Direction::CW : Direction::UNKNOWN);

    DevSerial.print("Align @ "); DevSerial.print(v, 2);
    DevSerial.print("V (dir="); DevSerial.print((int)dir); DevSerial.println(")");

    digitalWrite(DRV_SLEEP, HIGH);
    motor.enable();
    driver.enable();
    motor.voltage_sensor_align = v;
    motor.voltage_limit = v;
    driver.voltage_limit = 5.0f;

    // Friction dither to settle stiction around _3PI_2 alignment
    for (int d = 0; d < 30; d++) {
      float d_ang = (d % 2 == 0 ? 0.35f : -0.35f) * (1.0f - (float)d / 30.0f);
      motor.setPhaseVoltage(v, 0, _3PI_2 + d_ang);
      delay(10);
      motEnc.update();
      restoreSleepPin();
    }
    motor.setPhaseVoltage(v, 0, _3PI_2);
    delay(250);

    motor.sensor_direction = dir;
    motor.zero_electric_angle = NOT_SET;
    motor.controller = MotionControlType::velocity;
    int res = motor.initFOC();
    motor.voltage_limit = controlTable.data.limit_voltage;
    driver.voltage_limit = 5.0f;
    if (controlTable.data.arm_state == 1) {
      digitalWrite(DRV_SLEEP, HIGH);
      motor.enable();
    } else {
      digitalWrite(DRV_SLEEP, LOW);
      motor.disable();
    }

    DevSerial.print("res: "); DevSerial.println(res);
    DevSerial.print("zero_ang: "); DevSerial.println(motor.zero_electric_angle, 4);
    DevSerial.print("dir: "); DevSerial.println((int)motor.sensor_direction);

    if (res && (int)motor.sensor_direction != 0) {
      flashConfig.zero_electric_angle = motor.zero_electric_angle;
      flashConfig.sensor_direction = (int8_t)motor.sensor_direction;
      flashConfig.calibrated = 1;
      controlTable.data.calibrated = 1;
      syncControlTableToConfig(flashConfig);
      flashConfigSave(flashConfig);
      DevSerial.println("Align OK! Saved.");
    } else {
      DevSerial.println("Align FAIL.");
    }
    return;
  }

  // Exact Pole-Pair Measurement: pp [voltage]
  if (strncmp(cmd, "pp", 2) == 0) {
    const char* p = cmd + 2;
    float v = parse_float_token(p);
    if (v < 0.20f || v > 4.5f) v = 2.5f;

    DevSerial.print("Measuring pole pairs @ "); DevSerial.print(v, 2); DevSerial.println("V...");
    controlTable.data.arm_state = 1;
    restoreSleepPin();
    driver.enable();
    motor.voltage_limit = v;
    driver.voltage_limit = 5.0f;

    // 1. Initial lock at angle 0 with decaying dither to settle stiction
    for (int d = 0; d < 30; d++) {
      float d_ang = (d % 2 == 0 ? 0.3f : -0.3f) * (1.0f - (float)d / 30.0f);
      motor.setPhaseVoltage(v, 0, d_ang);
      delay(10);
      motEnc.update();
      restoreSleepPin();
    }
    motor.setPhaseVoltage(v, 0, 0);
    delay(400);
    motEnc.update();
    restoreSleepPin();
    float s_mot = motEnc.getMechanicalAngle();
    float last_m = s_mot;
    float total_moved = 0.0f;

    // 2. Rotate electrical angle through 4*PI (2 electrical turns) over 3.0s in 600 steps
    const int total_steps = 600;
    const float total_elec = 4.0f * (float)M_PI;
    for (int i = 0; i <= total_steps; i++) {
      float a = total_elec * (float)i / (float)total_steps;
      motor.setPhaseVoltage(v, 0, a);
      delay(5);
      motEnc.update();
      restoreSleepPin();
      float cur_m = motEnc.getMechanicalAngle();
      float dm = cur_m - last_m;
      if (dm > (float)M_PI) dm -= 2.0f * (float)M_PI;
      if (dm < -(float)M_PI) dm += 2.0f * (float)M_PI;
      total_moved += dm;
      last_m = cur_m;
      if (i % 100 == 0) {
        DevSerial.print("i="); DevSerial.print(i);
        DevSerial.print(" a="); DevSerial.print(a, 2);
        DevSerial.print(" m="); DevSerial.print(cur_m, 3);
        DevSerial.print(" C1="); DevSerial.print(TIM1->CCR1);
        DevSerial.print(" C2="); DevSerial.print(TIM1->CCR2);
        DevSerial.print(" C3="); DevSerial.println(TIM1->CCR3);
      }
    }

    motor.setPhaseVoltage(0, 0, 0);
    if (controlTable.data.arm_state == 1) {
      digitalWrite(DRV_SLEEP, HIGH);
      motor.enable();
    } else {
      digitalWrite(DRV_SLEEP, LOW);
      motor.disable();
    }
    motor.voltage_limit = controlTable.data.limit_voltage;
    driver.voltage_limit = 5.0f;

    float abs_moved = fabsf(total_moved);
    float est_pp = (abs_moved > 0.1f) ? (total_elec / abs_moved) : 0.0f;

    DevSerial.print("Start m: "); DevSerial.println(s_mot, 4);
    DevSerial.print("End m:   "); DevSerial.println(last_m, 4);
    DevSerial.print("Total dMot: "); DevSerial.print(total_moved, 4); DevSerial.println(" rad");
    DevSerial.print("Estimated Pole Pairs: "); DevSerial.println(est_pp, 2);
    DevSerial.print("Nearest Integer PP:   "); DevSerial.println((int)roundf(est_pp));
    return;
  }

  if (strncmp(cmd, "test", 4) == 0) {
    const char* p = cmd + 4;
    float v = parse_float_token(p);
    if (v < 0.10f || v > 4.5f) v = 2.0f;
    DevSerial.print("3-PWM test @ "); DevSerial.print(v, 2); DevSerial.println("V");
    digitalWrite(DRV_SLEEP, HIGH);
    motor.enable();
    driver.enable();
    motor.voltage_limit = v;
    driver.voltage_limit = 5.0f;
    for (int i = 0; i <= 20; i++) {
      float angle = _2PI * i / 20.0f;
      motor.setPhaseVoltage(v, 0, angle);
      delay(50);
      motEnc.update();
      DevSerial.print("s"); DevSerial.print(i);
      DevSerial.print(" m="); DevSerial.print(motEnc.getMechanicalAngle(), 4);
      DevSerial.print(" C1="); DevSerial.print(TIM1->CCR1);
      DevSerial.print(" C2="); DevSerial.print(TIM1->CCR2);
      DevSerial.print(" C3="); DevSerial.println(TIM1->CCR3);
    }
    motor.setPhaseVoltage(0, 0, 0);
    driver.disable();
    DevSerial.println("Done.");
    return;
  }

  if (strncmp(cmd, "open", 4) == 0) {
    const char* p = cmd + 4;
    float vel = parse_float_token(p);
    float v_req = parse_float_token(p);
    float dur_s = parse_float_token(p);

    if (fabsf(vel) < 0.01f) vel = 10.47f; // default 100 rpm = 10.47 rad/s
    float v_lim = (v_req >= 0.10f && v_req <= 4.5f) ? v_req : 2.5f;
    if (v_lim > 4.5f) v_lim = 4.5f;
    uint32_t dur_ms = (dur_s > 0.2f && dur_s <= 30.0f) ? (uint32_t)(dur_s * 1000.0f) : 3000;

    DevSerial.print("Open loop: vel="); DevSerial.print(vel, 1);
    DevSerial.print(" V="); DevSerial.print(v_lim, 2);
    DevSerial.print(" dur="); DevSerial.print(dur_ms); DevSerial.println("ms");

    digitalWrite(DRV_SLEEP, HIGH);
    motor.enable();
    driver.enable();
    motor.voltage_limit = v_lim;
    driver.voltage_limit = 5.0f;

    motEnc.update();
    outEnc.update();
    float s_mot = motEnc.getMechanicalAngle();
    float last_m = s_mot;
    float total_d_mot = 0.0f;

    uint32_t t0 = millis();
    uint32_t last_print = t0;
    float elec_angle = 0.0f;
    uint32_t last_loop = micros();

    while (millis() - t0 < dur_ms) {
      uint32_t now = micros();
      float dt = (now - last_loop) * 1e-6f;
      last_loop = now;
      if (dt > 0.01f) dt = 0.001f;

      uint32_t elapsed = millis() - t0;
      float cur_vel = (elapsed < 500) ? vel * ((float)elapsed / 500.0f) : vel;

      elec_angle = _normalizeAngle(elec_angle + cur_vel * (float)motor.pole_pairs * dt);
      motor.setPhaseVoltage(v_lim, 0, elec_angle);
      delayMicroseconds(500);

      motEnc.update();
      float cur_m = motEnc.getMechanicalAngle();
      float dm = cur_m - last_m;
      if (dm > (float)M_PI) dm -= 2.0f * (float)M_PI;
      if (dm < -(float)M_PI) dm += 2.0f * (float)M_PI;
      total_d_mot += dm;
      last_m = cur_m;

      uint32_t now_ms = millis();
      if (now_ms - last_print >= 100) {
        last_print = now_ms;
        DevSerial.print("t="); DevSerial.print(now_ms - t0);
        DevSerial.print(" mot="); DevSerial.print(cur_m, 3);
        DevSerial.print(" dTot="); DevSerial.print(total_d_mot, 2);
        DevSerial.print(" C1="); DevSerial.print(TIM1->CCR1);
        DevSerial.print(" C2="); DevSerial.print(TIM1->CCR2);
        DevSerial.print(" C3="); DevSerial.println(TIM1->CCR3);
      }
    }

    motor.setPhaseVoltage(0, 0, 0);
    if (controlTable.data.arm_state == 1) {
      digitalWrite(DRV_SLEEP, HIGH);
      motor.enable();
    } else {
      digitalWrite(DRV_SLEEP, LOW);
      motor.disable();
    }
    motor.voltage_limit = controlTable.data.limit_voltage;
    driver.voltage_limit = 5.0f;

    motEnc.update();
    outEnc.update();
    DevSerial.print("End mot="); DevSerial.print(motEnc.getMechanicalAngle(), 4);
    DevSerial.print(" dTot="); DevSerial.print(total_d_mot, 2);
    DevSerial.print(" out="); DevSerial.println(outEnc.getMechanicalAngle(), 4);
    return;
  }

  // Gearbox Stiction Sweep: slowly ramp torque voltage and measure breakaway
  if (strncmp(cmd, "stiction", 8) == 0) {
    const char* p = cmd + 8;
    float max_v = parse_float_token(p);
    if (max_v < 0.10f || max_v > 4.5f) max_v = 2.0f;

    DevSerial.print("Stiction sweep (max "); DevSerial.print(max_v, 2); DevSerial.println("V)");
    digitalWrite(DRV_SLEEP, HIGH);
    motor.enable();
    driver.enable();
    driver.voltage_limit = 5.0f;
    motor.controller = MotionControlType::torque;

    float fwd_v = 0.0f, rev_v = 0.0f;

    // 1. Forward sweep
    motEnc.update();
    float s_mot = motEnc.getMechanicalAngle();
    for (float v = 0.04f; v <= max_v; v += 0.02f) {
      motor.voltage_limit = v + 0.1f;
      motor.move(v);
      for (int t = 0; t < 60; t++) { motor.loopFOC(); delayMicroseconds(1000); }
      motEnc.update();
      float d = motEnc.getMechanicalAngle() - s_mot;
      if (d > (float)M_PI) d -= 2.0f * (float)M_PI;
      if (d < -(float)M_PI) d += 2.0f * (float)M_PI;
      DevSerial.print("V="); DevSerial.print(v, 2);
      DevSerial.print(" dMot="); DevSerial.println(d, 3);
      if (fabsf(d) >= 0.04f) { fwd_v = v; break; }
    }
    motor.move(0.0f);
    for (int t = 0; t < 50; t++) { motor.loopFOC(); delayMicroseconds(1000); }

    // 2. Reverse sweep
    motEnc.update();
    s_mot = motEnc.getMechanicalAngle();
    for (float v = -0.04f; v >= -max_v; v -= 0.02f) {
      motor.voltage_limit = fabsf(v) + 0.1f;
      motor.move(v);
      for (int t = 0; t < 60; t++) { motor.loopFOC(); delayMicroseconds(1000); }
      motEnc.update();
      float d = motEnc.getMechanicalAngle() - s_mot;
      if (d > (float)M_PI) d -= 2.0f * (float)M_PI;
      if (d < -(float)M_PI) d += 2.0f * (float)M_PI;
      DevSerial.print("V="); DevSerial.print(v, 2);
      DevSerial.print(" dMot="); DevSerial.println(d, 3);
      if (fabsf(d) >= 0.04f) { rev_v = v; break; }
    }
    motor.move(0.0f);
    for (int t = 0; t < 50; t++) { motor.loopFOC(); delayMicroseconds(1000); }

    motor.voltage_limit = controlTable.data.limit_voltage;
    driver.voltage_limit = 5.0f;
    motor.controller = MotionControlType::velocity;
    controlTable.data.control_mode = MODE_TRAP_POS;
    controlTable.data.target_pos = controlTable.getUnwrappedOutAngle();
    trapezoid.reset(controlTable.data.target_pos, 0.0f);

    DevSerial.print("Fwd break: "); DevSerial.print(fwd_v, 2);
    DevSerial.print(" V (est "); DevSerial.print((fwd_v / 0.6f) * 1000.0f, 0); DevSerial.println(" mA)");
    DevSerial.print("Rev break: "); DevSerial.print(rev_v, 2);
    DevSerial.print(" V (est "); DevSerial.print((fabsf(rev_v) / 0.6f) * 1000.0f, 0); DevSerial.println(" mA)");
    return;
  }

  // Trajectory position setpoint: q <pos> [vel_max] [acc_max]
  if (cmd[0] == 'q' && (cmd[1] == ' ' || cmd[1] == '\0')) {
    const char* p = cmd + 1;
    float pos = parse_float_token(p);
    float v_max = parse_float_token(p);
    float a_max = parse_float_token(p);

    if (controlTable.data.control_mode != MODE_TRAP_POS) {
      trapezoid.reset(controlTable.getUnwrappedOutAngle(), controlTable.data.present_out_vel);
    }
    controlTable.data.target_pos = pos;
    if (v_max > 0.01f) controlTable.data.vel_max = v_max;
    if (a_max > 0.01f) controlTable.data.acc_max = a_max;
    controlTable.data.control_mode = MODE_TRAP_POS;

    DevSerial.print("ok: q pos=");
    DevSerial.print(controlTable.data.target_pos, 3);
    DevSerial.print(" vmax=");
    DevSerial.print(controlTable.data.vel_max, 2);
    DevSerial.print(" amax=");
    DevSerial.println(controlTable.data.acc_max, 2);
    return;
  }

  // Direct position setpoint: p <pos>
  if (cmd[0] == 'p' && (cmd[1] == ' ' || cmd[1] == '\0')) {
    const char* p = cmd + 1;
    float pos = parse_float_token(p);
    controlTable.data.target_pos = pos;
    controlTable.data.control_mode = MODE_DIRECT_POS;

    DevSerial.print("ok: p direct_pos=");
    DevSerial.println(controlTable.data.target_pos, 3);
    return;
  }

  // Velocity setpoint: v <vel>
  if (cmd[0] == 'v' && (cmd[1] == ' ' || cmd[1] == '\0')) {
    const char* p = cmd + 1;
    float vel = parse_float_token(p);
    controlTable.data.target_vel = vel;
    controlTable.data.control_mode = MODE_VELOCITY;

    DevSerial.print("ok: v vel=");
    DevSerial.println(controlTable.data.target_vel, 3);
    return;
  }

  // Effort / torque setpoint: t <effort>
  if (cmd[0] == 't' && (cmd[1] == ' ' || cmd[1] == '\0')) {
    const char* p = cmd + 1;
    float eff = parse_float_token(p);
    controlTable.data.target_effort = eff;
    controlTable.data.control_mode = MODE_TORQUE;

    DevSerial.print("ok: t effort=");
    DevSerial.println(controlTable.data.target_effort, 3);
    return;
  }

  // Outer loop position gains: gain_pos <kp> [ki] [kd]
  if (strncmp(cmd, "gain_pos", 8) == 0) {
    const char* p = cmd + 8;
    float kp = parse_float_token(p);
    float ki = parse_float_token(p);
    float kd = parse_float_token(p);

    if (kp > 0.0f) controlTable.data.pos_kp = kp;
    if (ki >= 0.0f) controlTable.data.pos_ki = ki;
    if (kd >= 0.0f) controlTable.data.pos_kd = kd;

    DevSerial.print("ok: gain_pos kp=");
    DevSerial.print(controlTable.data.pos_kp, 3);
    DevSerial.print(" ki=");
    DevSerial.print(controlTable.data.pos_ki, 3);
    DevSerial.print(" kd=");
    DevSerial.println(controlTable.data.pos_kd, 3);
    return;
  }

  // Trajectory limits: lim_pos <vel_max> <acc_max>
  if (strncmp(cmd, "lim_pos", 7) == 0) {
    const char* p = cmd + 7;
    float v_max = parse_float_token(p);
    float a_max = parse_float_token(p);

    if (v_max > 0.01f) controlTable.data.vel_max = v_max;
    if (a_max > 0.01f) controlTable.data.acc_max = a_max;

    DevSerial.print("ok: lim_pos vel_max=");
    DevSerial.print(controlTable.data.vel_max, 2);
    DevSerial.print(" acc_max=");
    DevSerial.println(controlTable.data.acc_max, 2);
    return;
  }

  // Voltage limit: lim_volt <v_limit>
  if (strncmp(cmd, "lim_volt", 8) == 0) {
    const char* p = cmd + 8;
    float v_lim = parse_float_token(p);
    if (v_lim > 5.0f) v_lim = 5.0f;
    if (v_lim < 0.05f) v_lim = 0.05f;
    controlTable.data.limit_voltage = v_lim;
    motor.voltage_limit = v_lim;
    driver.voltage_limit = 5.0f;

    DevSerial.print("ok: lim_volt=");
    DevSerial.println(controlTable.data.limit_voltage, 3);
    return;
  }

  // Set pole pairs dynamically: pole_pairs <pp>
  if (strncmp(cmd, "pole_pairs", 10) == 0) {
    const char* p = cmd + 10;
    float pp = parse_float_token(p);
    if (pp >= 1.0f && pp <= 20.0f) {
      motor.pole_pairs = (int)pp;
      DevSerial.print("ok: pole_pairs=");
      DevSerial.println(motor.pole_pairs);
    }
    return;
  }

  // Set explicit zero electric angle: set_zero <angle> [dir]
  if (strncmp(cmd, "set_zero", 8) == 0) {
    const char* p = cmd + 8;
    float z_ang = parse_float_token(p);
    float dir_in = parse_float_token(p);
    Direction dir = (dir_in < -0.5f) ? Direction::CCW : (dir_in > 0.5f ? Direction::CW : Direction::UNKNOWN);
    if (dir != Direction::UNKNOWN) {
      motor.sensor_direction = dir;
    }
    motor.zero_electric_angle = z_ang;
    flashConfig.zero_electric_angle = z_ang;
    flashConfig.sensor_direction = (int8_t)motor.sensor_direction;
    flashConfig.calibrated = 1;
    controlTable.data.calibrated = 1;
    syncControlTableToConfig(flashConfig);
    flashConfigSave(flashConfig);
    if (controlTable.data.arm_state == 1) {
      digitalWrite(DRV_SLEEP, HIGH);
      motor.enable();
    }
    DevSerial.print("ok: zero_ang=");
    DevSerial.print(motor.zero_electric_angle, 4);
    DevSerial.print(" dir=");
    DevSerial.println((int)motor.sensor_direction);
    return;
  }

  // Toggle telemetry
  if (strncmp(cmd, "telem", 5) == 0) {
    const char* p = cmd + 5;
    float en = parse_float_token(p);
    telemetry_enabled = (en > 0.5f);
    DevSerial.print("ok: telemetry=");
    DevSerial.println(telemetry_enabled ? "1" : "0");
    return;
  }

  // Toggle plotter mode
  if (strncmp(cmd, "plotter", 7) == 0) {
    const char* p = cmd + 7;
    float en = parse_float_token(p);
    plotter_mode = (en > 0.5f);
    DevSerial.print("ok: plotter=");
    DevSerial.println(plotter_mode ? "1" : "0");
    return;
  }

  if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
    DevSerial.println("cmds: q,p,v,t,arm,disarm,zero,home,calib,gain_pos,lim_volt,open,test,stiction,save,r");
    return;
  }

  DevSerial.print("err: unknown command '");
  DevSerial.print(cmd);
  DevSerial.println("' (type 'help' for commands)");
}

void commUartInit() {
  Serial.setRx(PB7_ALT1);
  Serial.setTx(PB6_ALT1);
  Serial.begin(250000);

  UART_HandleTypeDef *huart = Serial.getHandle();
  if (huart) {
    serial_t *sobj = (serial_t *)((char *)huart - offsetof(serial_t, handle));
    uart_attach_rx_callback(sobj, emergency_rx_callback);
  }

  rxIdx = 0;
  last_telemetry_ms = millis();
}

void commUartUpdate(uint32_t now_ms) {
  // Read incoming characters non-blockingly
  while (DevSerial.available()) {
    char c = DevSerial.read();

    // Instant Katapult trigger byte detection
    if ((uint8_t)c == 0xF0) {
      DevSerial.println("Rebooting to Katapult bootloader...");
      DevSerial.flush();
      controlTable.data.system_cmd = CMD_REBOOT_BOOTLOADER;
      return;
    }

    if (c == '\r' || c == '\n') {
      if (rxIdx > 0) {
        rxBuf[rxIdx] = '\0';
        handleCommand(rxBuf);
        rxIdx = 0;
      }
    } else if (rxIdx < sizeof(rxBuf) - 1) {
      rxBuf[rxIdx++] = c;
    }
  }

  // Periodic Telemetry Streaming at 20 Hz (every 50 ms)
  if (telemetry_enabled && (now_ms - last_telemetry_ms >= 50)) {
    uint32_t telemetry_dt_ms = now_ms - last_telemetry_ms;
    last_telemetry_ms = now_ms;

    // Superloop rate over the telemetry window (integer Hz)
    uint32_t loop_delta = g_loopIterations - last_loop_iters;
    last_loop_iters = g_loopIterations;
    uint32_t loop_hz = (telemetry_dt_ms > 0) ? (loop_delta * 1000u) / telemetry_dt_ms : 0u;

    if (plotter_mode) {
      // Arduino Serial Plotter CSV format: out_pos, target_pos, out_vel, mot_vel
      DevSerial.print(controlTable.data.present_out_pos, 3);
      DevSerial.print(",");
      DevSerial.print(controlTable.data.target_pos, 3);
      DevSerial.print(",");
      DevSerial.print(controlTable.data.present_out_vel, 3);
      DevSerial.print(",");
      DevSerial.println(controlTable.data.present_mot_vel, 3);
    } else {
      // Lean key:value telemetry format
      DevSerial.print("pos:");
      DevSerial.print(controlTable.data.present_out_pos, 3);
      DevSerial.print(" vel:");
      DevSerial.print(controlTable.data.present_out_vel, 3);
      DevSerial.print(" iq:");
      DevSerial.print(controlTable.data.present_torque_iq, 3);
      DevSerial.print(" mot:");
      DevSerial.print(controlTable.data.present_mot_pos, 3);
      DevSerial.print(" mvel:");
      DevSerial.print(controlTable.data.present_mot_vel, 2);
      DevSerial.print(" arm:");
      DevSerial.print(controlTable.data.arm_state);
      DevSerial.print(" lhz:");
      DevSerial.println(loop_hz);
    }
  }
}
