#include "comm_uart.h"
#include "control_table.h"
#include "bootloader_trap.h"
#include "enc_bus.h"
#include <SimpleFOC.h>
#include "uart.h"
#include <stddef.h>
#include <string.h>
#include <stdlib.h>

extern BLDCMotor motor;
extern BLDCDriver6PWM driver;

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
    DevSerial.println("ok: armed");
    return;
  }

  if (strcmp(cmd, "disarm") == 0) {
    controlTable.data.arm_state = 0;
    DevSerial.println("ok: disarmed");
    return;
  }

  if (strcmp(cmd, "zero") == 0) {
    controlTable.setZeroPosition();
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

  if (strcmp(cmd, "test") == 0) {
    DevSerial.println("Starting electrical step test (0.30V)...");
    digitalWrite(DRV_SLEEP, HIGH);
    driver.enable();
    for (int i = 0; i <= 20; i++) {
      float angle = _2PI * i / 20.0f;
      motor.setPhaseVoltage(0.30f, 0, angle);
      delay(50);
      motEnc.update();
      DevSerial.print("step "); DevSerial.print(i);
      DevSerial.print(" ang="); DevSerial.print(angle, 2);
      DevSerial.print(" mot="); DevSerial.print(motEnc.getMechanicalAngle(), 4);
      DevSerial.print(" CCR1="); DevSerial.print(TIM1->CCR1);
      DevSerial.print(" CCR2="); DevSerial.print(TIM1->CCR2);
      DevSerial.print(" CCR3="); DevSerial.println(TIM1->CCR3);
    }
    motor.setPhaseVoltage(0, 0, 0);
    driver.disable();
    DevSerial.println("Test complete.");
    return;
  }

  if (strncmp(cmd, "open", 4) == 0) {
    const char* p = cmd + 4;
    float vel = parse_float_token(p);
    if (fabsf(vel) < 0.01f) vel = 5.0f;
    float v_lim = controlTable.data.limit_voltage;
    if (v_lim > 0.35f) v_lim = 0.35f;
    DevSerial.print("Starting open-loop spin: vel=");
    DevSerial.print(vel);
    DevSerial.print(" rad/s, V=");
    DevSerial.print(v_lim);
    DevSerial.println("V (2.0s duration)...");
    digitalWrite(DRV_SLEEP, HIGH);
    driver.enable();
    uint32_t t0 = millis();
    float elec_angle = 0.0f;
    uint32_t last_loop = micros();
    while (millis() - t0 < 2000) {
      uint32_t now = micros();
      float dt = (now - last_loop) * 1e-6f;
      last_loop = now;
      if (dt > 0.01f) dt = 0.001f;
      elec_angle += vel * 6.0f * dt; // 6 pole pairs
      motor.setPhaseVoltage(v_lim, 0, elec_angle);
      delayMicroseconds(500);
    }
    motor.setPhaseVoltage(0, 0, 0);
    driver.disable();
    motEnc.update();
    outEnc.update();
    DevSerial.print("Complete. motEnc: ");
    DevSerial.print(motEnc.getMechanicalAngle(), 4);
    DevSerial.print(" | outEnc: ");
    DevSerial.println(outEnc.getMechanicalAngle(), 4);
    return;
  }

  // Trajectory position setpoint: q <pos> [vel_max] [acc_max]
  if (cmd[0] == 'q' && (cmd[1] == ' ' || cmd[1] == '\0')) {
    const char* p = cmd + 1;
    float pos = parse_float_token(p);
    float v_max = parse_float_token(p);
    float a_max = parse_float_token(p);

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
    if (v_lim > 0.35f) v_lim = 0.35f; // Clamp for USB safety
    if (v_lim < 0.05f) v_lim = 0.05f;
    controlTable.data.limit_voltage = v_lim;

    DevSerial.print("ok: lim_volt=");
    DevSerial.println(controlTable.data.limit_voltage, 3);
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
    DevSerial.println("--- Miniata ODrive ASCII Commands ---");
    DevSerial.println("  q <pos> [vel] [acc] : Trajectory position (rad)");
    DevSerial.println("  p <pos>             : Direct position (rad)");
    DevSerial.println("  v <vel>             : Velocity (rad/s)");
    DevSerial.println("  t <effort>          : Torque/voltage (V)");
    DevSerial.println("  arm / disarm        : Enable / disable motor");
    DevSerial.println("  zero                : Zero current output position");
    DevSerial.println("  home                : Move to 0.0 rad");
    DevSerial.println("  gain_pos <kp> [ki] [kd] : Set outer loop gains");
    DevSerial.println("  lim_pos <vmax> <amax>   : Set trajectory limits");
    DevSerial.println("  lim_volt <vlim>         : Set voltage limit (max 0.35V)");
    DevSerial.println("  s / save / load / erase_config : Flash persistence");
    DevSerial.println("  telem <0|1> / plotter <0|1>    : Telemetry toggles");
    DevSerial.println("  r / 0xF0            : Reboot into Katapult bootloader");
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
    last_telemetry_ms = now_ms;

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
      DevSerial.print(" arm:");
      DevSerial.println(controlTable.data.arm_state);
    }
  }
}
