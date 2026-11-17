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
#include <ctype.h>

extern BLDCMotor motor;
extern BLDCDriver3PWM driver;
extern TrapezoidTrajectory trapezoid;
extern FlashConfigData flashConfig;
extern void syncControlTableToConfig(FlashConfigData& cfg);
extern uint32_t g_loopIterations;

static HardwareSerial devSerialInstance(LOG_TX);
#define DevSerial devSerialInstance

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

static float parse_float_token(const char* s) {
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
  while (*cmd == ' ') cmd++;
  if (*cmd == '\0') return;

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

  if (strcmp(cmd, "erase") == 0) {
    controlTable.data.system_cmd = CMD_ERASE_CONFIG;
    DevSerial.println("ok: config erase requested");
    return;
  }

  if (strncmp(cmd, "vel", 3) == 0) {
    float v = parse_float_token(cmd + 3);
    controlTable.data.vel_max = v;
    DevSerial.print("ok: vel_max=");
    DevSerial.println(v, 3);
    return;
  }

  if (strncmp(cmd, "acc", 3) == 0) {
    float a = parse_float_token(cmd + 3);
    controlTable.data.acc_max = a;
    DevSerial.print("ok: acc_max=");
    DevSerial.println(a, 3);
    return;
  }

  if (strncmp(cmd, "kp", 2) == 0) {
    float kp = parse_float_token(cmd + 2);
    controlTable.data.pos_kp = kp;
    DevSerial.print("ok: pos_kp=");
    DevSerial.println(kp, 3);
    return;
  }

  if (strncmp(cmd, "ki", 2) == 0) {
    float ki = parse_float_token(cmd + 2);
    controlTable.data.pos_ki = ki;
    DevSerial.print("ok: pos_ki=");
    DevSerial.println(ki, 3);
    return;
  }

  if (strncmp(cmd, "kd", 2) == 0) {
    float kd = parse_float_token(cmd + 2);
    controlTable.data.pos_kd = kd;
    DevSerial.print("ok: pos_kd=");
    DevSerial.println(kd, 3);
    return;
  }

  if (strncmp(cmd, "volt", 4) == 0) {
    float lim = parse_float_token(cmd + 4);
    controlTable.data.limit_voltage = lim;
    DevSerial.print("ok: limit_voltage=");
    DevSerial.println(lim, 3);
    return;
  }

  if (strncmp(cmd, "off", 3) == 0) {
    float off = parse_float_token(cmd + 3);
    controlTable.data.zero_offset = off;
    DevSerial.print("ok: zero_offset=");
    DevSerial.println(off, 3);
    return;
  }

  if (strncmp(cmd, "traj", 4) == 0) {
    float pos = parse_float_token(cmd + 4);
    controlTable.data.control_mode = MODE_TRAP_POS;
    controlTable.data.target_pos = pos;
    DevSerial.print("ok: traj target_pos=");
    DevSerial.println(pos, 3);
    return;
  }

  if (strncmp(cmd, "dpos", 4) == 0) {
    float pos = parse_float_token(cmd + 4);
    controlTable.data.control_mode = MODE_DIRECT_POS;
    controlTable.data.target_pos = pos;
    DevSerial.print("ok: dpos target_pos=");
    DevSerial.println(pos, 3);
    return;
  }

  if (strncmp(cmd, "velc", 4) == 0) {
    float v = parse_float_token(cmd + 4);
    controlTable.data.control_mode = MODE_VELOCITY;
    controlTable.data.target_vel = v;
    DevSerial.print("ok: velc target_vel=");
    DevSerial.println(v, 3);
    return;
  }

  if (strncmp(cmd, "trq", 3) == 0) {
    float t = parse_float_token(cmd + 3);
    controlTable.data.control_mode = MODE_TORQUE;
    controlTable.data.target_effort = t;
    DevSerial.print("ok: trq target_effort=");
    DevSerial.println(t, 3);
    return;
  }

  if (strncmp(cmd, "mode", 4) == 0) {
    DevSerial.print("control_mode=");
    switch (controlTable.data.control_mode) {
      case MODE_IDLE: DevSerial.println("IDLE"); break;
      case MODE_TRAP_POS: DevSerial.println("TRAP_POS"); break;
      case MODE_DIRECT_POS: DevSerial.println("DIRECT_POS"); break;
      case MODE_VELOCITY: DevSerial.println("VELOCITY"); break;
      case MODE_TORQUE: DevSerial.println("TORQUE"); break;
      default: DevSerial.println("UNKNOWN"); break;
    }
    return;
  }

  if (strcmp(cmd, "status") == 0) {
    DevSerial.print("arm_state=");
    DevSerial.println(controlTable.data.arm_state);
    DevSerial.print("calibrated=");
    DevSerial.println(controlTable.data.calibrated);
    DevSerial.print("error_code=");
    DevSerial.println(controlTable.data.error_code);
    return;
  }

  if (strcmp(cmd, "i2c") == 0) {
    DevSerial.print("i2c_addr=0x");
    if (controlTable.data.i2c_addr < 0x10) DevSerial.print("0");
    DevSerial.println(controlTable.data.i2c_addr, HEX);
    return;
  }

  if (strcmp(cmd, "flash") == 0) {
    DevSerial.print("flash_loaded=");
    DevSerial.println("no");
    DevSerial.print("flash calibrated=");
    DevSerial.println(flashConfig.calibrated);
    DevSerial.print("flash pos_kp=");
    DevSerial.println(flashConfig.pos_kp, 3);
    return;
  }

  if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
    DevSerial.println("Commands:");
    DevSerial.println("  arm / disarm / zero / home");
    DevSerial.println("  vel<val> acc<val> kp<val> ki<val> kd<val> volt<val> off<val>");
    DevSerial.println("  traj<pos> dpos<pos> velc<vel> trq<effort>");
    DevSerial.println("  mode / status / i2c / flash");
    DevSerial.println("  s / save / load / erase / ~ / r / 0xF0");
    return;
  }

  DevSerial.print("unknown command: ");
  DevSerial.println(cmd);
}

static void emitTelemetry() {
  uint32_t now_ms = millis();
  if (!telemetry_enabled) {
    last_telemetry_ms = now_ms;
    return;
  }

  uint32_t iters_since = g_loopIterations - last_loop_iters;
  uint32_t dt_ms = now_ms - last_telemetry_ms;
  float loop_hz = 0.0f;
  if (dt_ms > 0 && iters_since > 0) {
    loop_hz = (float)iters_since / ((float)dt_ms / 1000.0f);
  }
  last_telemetry_ms = now_ms;
  last_loop_iters = g_loopIterations;

  if (plotter_mode) {
    DevSerial.print("~{");
    DevSerial.print(controlTable.data.present_out_pos, 4);
    DevSerial.print(",");
    DevSerial.print(controlTable.data.present_out_vel, 4);
    DevSerial.print(",");
    DevSerial.print(controlTable.data.present_torque_iq, 4);
    DevSerial.print(",");
    DevSerial.print(controlTable.data.present_mot_pos, 4);
    DevSerial.print(",");
    DevSerial.print(controlTable.data.present_mot_vel, 4);
    DevSerial.print(",");
    DevSerial.print(controlTable.data.target_pos, 4);
    DevSerial.print(",");
    DevSerial.print(controlTable.data.target_vel, 4);
    DevSerial.print(",");
    DevSerial.print(controlTable.data.target_effort, 4);
    DevSerial.print(",");
    DevSerial.print(controlTable.data.error_code);
    DevSerial.print(",");
    DevSerial.print(controlTable.data.arm_state);
    DevSerial.print(",");
    DevSerial.print(controlTable.data.calibrated);
    DevSerial.print(",");
    DevSerial.print(loop_hz, 2);
    DevSerial.println("}");
    return;
  }

  DevSerial.print("out_pos=");
  DevSerial.print(controlTable.data.present_out_pos, 4);
  DevSerial.print(" out_vel=");
  DevSerial.print(controlTable.data.present_out_vel, 4);
  DevSerial.print(" Iq_est=");
  DevSerial.print(controlTable.data.present_torque_iq, 4);
  DevSerial.print(" mot_pos=");
  DevSerial.print(controlTable.data.present_mot_pos, 4);
  DevSerial.print(" mot_vel=");
  DevSerial.print(controlTable.data.present_mot_vel, 4);
  DevSerial.print(" target_pos=");
  DevSerial.print(controlTable.data.target_pos, 4);
  DevSerial.print(" target_vel=");
  DevSerial.print(controlTable.data.target_vel, 4);
  DevSerial.print(" target_effort=");
  DevSerial.print(controlTable.data.target_effort, 4);
  DevSerial.print(" err=");
  DevSerial.print(controlTable.data.error_code);
  DevSerial.print(" armed=");
  DevSerial.print(controlTable.data.arm_state);
  DevSerial.print(" cal=");
  DevSerial.print(controlTable.data.calibrated);
  DevSerial.print(" loop_hz=");
  DevSerial.println(loop_hz, 2);
}

static void processTextLine(char* line) {
  if (!line || !*line) return;
  char* end = line + strlen(line);
  while (end > line && isspace((unsigned char)*(end - 1))) end--;
  *end = '\0';
  if (!*line) return;
  if (line[0] == '#' || line[0] == '//') return;
  handleCommand(line);
}

static void processBinaryFrame(const uint8_t* payload, uint8_t len) {
  if (len < 2) return;
  uint8_t frame_type = payload[0];
  uint8_t payload_len = len - 1;

  if (frame_type == 0x42) {
    if (payload_len < 16) return;
    const uint8_t* p = payload + 1;
    float out_pos, out_vel, iq, mot_pos, mot_vel, vbus, temp;
    memcpy(&out_pos, p, 4); p += 4;
    memcpy(&out_vel, p, 4); p += 4;
    memcpy(&iq, p, 4); p += 4;
    memcpy(&mot_pos, p, 4); p += 4;
    memcpy(&mot_vel, p, 4); p += 4;
    memcpy(&vbus, p, 4); p += 4;
    memcpy(&temp, p, 4);
    controlTable.data.present_out_pos = out_pos;
    controlTable.data.present_out_vel = out_vel;
    controlTable.data.present_torque_iq = iq;
    controlTable.data.present_mot_pos = mot_pos;
    controlTable.data.present_mot_vel = mot_vel;
    controlTable.data.present_vbus = vbus;
    controlTable.data.present_temp = temp;
    return;
  }

  if (frame_type == 0x43) {
    if (payload_len < 4) return;
    const uint8_t* p = payload + 1;
    float vbus;
    memcpy(&vbus, p, 4);
    controlTable.data.present_vbus = vbus;
    return;
  }

  if (frame_type == 0x52) {
    if (payload_len < 4) return;
    const uint8_t* p = payload + 1;
    float value;
    memcpy(&value, p, 4);
    char varName[16];
    size_t nameLen = payload_len - 4;
    if (nameLen >= sizeof(varName)) nameLen = sizeof(varName) - 1;
    memcpy(varName, p + 4, nameLen);
    varName[nameLen] = '\0';
    if (strcmp(varName, "vbus") == 0) {
      controlTable.data.present_vbus = value;
    } else if (strcmp(varName, "out_pos") == 0) {
      controlTable.data.present_out_pos = value;
    } else if (strcmp(varName, "out_vel") == 0) {
      controlTable.data.present_out_vel = value;
    } else if (strcmp(varName, "iq") == 0) {
      controlTable.data.present_torque_iq = value;
    } else if (strcmp(varName, "mot_pos") == 0) {
      controlTable.data.present_mot_pos = value;
    } else if (strcmp(varName, "mot_vel") == 0) {
      controlTable.data.present_mot_vel = value;
    }
    return;
  }

  if (frame_type == 0x57) {
    if (payload_len < 5) return;
    const uint8_t* p = payload + 1;
    float value;
    memcpy(&value, p, 4);
    char varName[16];
    size_t nameLen = payload_len - 5;
    if (nameLen >= sizeof(varName)) nameLen = sizeof(varName) - 1;
    memcpy(varName, p + 5, nameLen);
    varName[nameLen] = '\0';
    if (strcmp(varName, "target_pos") == 0) {
      controlTable.data.target_pos = value;
      if (controlTable.data.control_mode == MODE_IDLE) {
        controlTable.data.control_mode = MODE_TRAP_POS;
      }
    } else if (strcmp(varName, "target_vel") == 0) {
      controlTable.data.target_vel = value;
      if (controlTable.data.control_mode == MODE_IDLE) {
        controlTable.data.control_mode = MODE_VELOCITY;
      }
    } else if (strcmp(varName, "target_effort") == 0) {
      controlTable.data.target_effort = value;
      if (controlTable.data.control_mode == MODE_IDLE) {
        controlTable.data.control_mode = MODE_TORQUE;
      }
    }
    return;
  }
}

void commUartInit() {
  uart_init((serial_t*)&devSerialInstance, LOG_TX, PIN_SERIAL_RX, PIN_SERIAL_TX, 250000, emergency_rx_callback, 1024, 64);
  DevSerial.println("\n=== Miniata Dual-Encoder Closed-Loop Servo ===");
  DevSerial.println("MCU: STM32H503KBU6 | Gearbox: 21.15:1 | Motor: 1104 4300KV");
  DevSerial.println("Power: 5V USB (Current <= 200 mA clamped)");
  DevSerial.println("TX-only debug on PB4 (USART2_TX, AF13)");
  DevSerial.println("Type 'help' for commands.");
}

void commUartTick() {
  uint32_t now = millis();

  size_t n = DevSerial.available();
  if (n > 0) {
    size_t read_now = DevSerial.readBytes(rxBuf, n < sizeof(rxBuf) ? n : sizeof(rxBuf));
    for (size_t i = 0; i < read_now; i++) {
      uint8_t c = (uint8_t)rxBuf[i];
      if (c == '\n' || c == '\r') {
        if (rxIdx > 0) {
          rxBuf[rxIdx] = '\0';
          processTextLine(rxBuf);
          rxIdx = 0;
        }
      } else if (!((c == '\t') || (c == ' '))) {
        if (rxIdx < sizeof(rxBuf) - 1) {
          rxBuf[rxIdx++] = (char)c;
        }
      }
    }
  }

  if (DevSerial.peek() == 0xA5) {
    uint8_t header[3];
    size_t r = DevSerial.readBytes(header, 3);
    if (r == 3) {
      uint8_t frame_len = header[1];
      if (frame_len > 0 && frame_len <= 255) {
        uint8_t* payload = (uint8_t*)malloc(frame_len + 2);
        if (payload) {
          size_t pr = DevSerial.readBytes(payload, frame_len + 2);
          if (pr == frame_len + 2) {
            uint16_t crc_computed = (uint16_t)payload[frame_len] | ((uint16_t)payload[frame_len + 1] << 8);
            uint16_t crc_expected = 0;
            for (size_t i = 0; i < frame_len; i++) {
              crc_expected ^= (uint16_t)payload[i] << 8;
              for (int bit = 0; bit < 8; bit++) {
                if (crc_expected & 0x8000) crc_expected = (crc_expected << 1) ^ 0x3D65;
                else crc_expected = crc_expected << 1;
              }
            }
            if (crc_computed == crc_expected) {
              processBinaryFrame(payload, (uint8_t)frame_len);
            }
          }
          free(payload);
        }
      }
      return;
    }
  }

  if (telemetry_enabled && now - last_telemetry_ms >= 100) {
    emitTelemetry();
  }
}

uint8_t commUartReadRegister(uint8_t reg, void* dest, uint8_t len) {
  return controlTable.readRegister(reg, dest, len) ? 0 : 1;
}

uint8_t commUartWriteRegister(uint8_t reg, const void* src, uint8_t len) {
  return controlTable.writeRegister(reg, src, len) ? 0 : 1;
}
