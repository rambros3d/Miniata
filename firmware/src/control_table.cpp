#include "control_table.h"
#include <string.h>
#include <math.h>

ControlTable controlTable;

ControlTable::ControlTable()
  : out_rotations(0),
    last_raw_out_angle(0.0f),
    out_initialized(false),
    last_out_timestamp_us(0),
    filtered_out_vel(0.0f) {
  initDefaults();
}

void ControlTable::initDefaults() {
  memset(&data, 0, sizeof(data));

  data.device_id      = 0x4D; // 'M'
  data.i2c_addr       = 0x30; // Default I2C target address
  data.control_mode   = MODE_TRAP_POS;
  data.error_code     = 0;
  data.arm_state      = 0;    // Disarmed on power up
  data.calibrated     = 0;

  data.target_pos     = 0.0f;
  data.target_vel     = 0.0f;
  data.target_effort  = 0.0f;
  data.vel_max        = 5.0f;  // rad/s on output horn (~48 RPM)
  data.acc_max        = 10.0f; // rad/s^2 on output horn

  data.present_out_pos   = 0.0f;
  data.present_out_vel   = 0.0f;
  data.present_torque_iq = 0.0f;
  data.present_mot_pos   = 0.0f;
  data.present_mot_vel   = 0.0f;
  data.present_vbus      = 5.0f; // USB 5V rail
  data.present_temp      = 25.0f;

  data.pos_kp         = 12.0f; // Outer position Kp
  data.pos_ki         = 0.0f;  // Outer position Ki
  data.pos_kd         = 0.05f; // Outer position Kd
  data.limit_voltage  = 0.30f; // Clamped <= 0.35V for USB power safety (300mV gives ~200mA coil current)
  data.zero_offset    = 0.0f;

  data.system_cmd     = CMD_NONE;
}

bool ControlTable::readRegister(uint8_t reg, void* dest, uint8_t len) {
  if (reg + len > sizeof(ControlTableData)) {
    return false;
  }
  const uint8_t* src = rawData() + reg;
  memcpy(dest, src, len);
  return true;
}

bool ControlTable::writeRegister(uint8_t reg, const void* src, uint8_t len) {
  if (reg + len > sizeof(ControlTableData)) {
    return false;
  }

  // Safety clamping for voltage limit
  if (reg <= REG_LIMIT_VOLTAGE && (reg + len) >= (REG_LIMIT_VOLTAGE + 4)) {
    float req_volt;
    memcpy(&req_volt, (const uint8_t*)src + (REG_LIMIT_VOLTAGE - reg), 4);
    if (req_volt > 0.35f) req_volt = 0.35f;
    if (req_volt < 0.0f) req_volt = 0.0f;
    // Copy all data, then enforce limit
    memcpy(rawData() + reg, src, len);
    data.limit_voltage = req_volt;
    return true;
  }

  memcpy(rawData() + reg, src, len);
  return true;
}

void ControlTable::updateOutEncoder(float raw_angle_rad, uint32_t timestamp_us) {
  // Normalize raw angle to [0, 2*PI)
  while (raw_angle_rad < 0.0f) raw_angle_rad += 2.0f * (float)M_PI;
  while (raw_angle_rad >= 2.0f * (float)M_PI) raw_angle_rad -= 2.0f * (float)M_PI;

  if (!out_initialized) {
    last_raw_out_angle = raw_angle_rad;
    out_rotations = 0;
    out_initialized = true;
    last_out_timestamp_us = timestamp_us;
    data.present_out_pos = raw_angle_rad - data.zero_offset;
    data.present_out_vel = 0.0f;
    filtered_out_vel = 0.0f;
    return;
  }

  float diff = raw_angle_rad - last_raw_out_angle;
  if (diff > (float)M_PI) {
    out_rotations--;
  } else if (diff < -(float)M_PI) {
    out_rotations++;
  }
  last_raw_out_angle = raw_angle_rad;

  float prev_pos = data.present_out_pos;
  float current_pos = ((float)out_rotations * 2.0f * (float)M_PI + raw_angle_rad) - data.zero_offset;
  data.present_out_pos = current_pos;

  // Output horn velocity calculation with LPF
  if (timestamp_us > last_out_timestamp_us) {
    float dt = (float)(timestamp_us - last_out_timestamp_us) * 1e-6f;
    if (dt >= 0.0005f && dt <= 0.1f) {
      float raw_vel = (current_pos - prev_pos) / dt;
      // Filter time constant ~ 10ms
      float tf = 0.010f;
      float alpha = dt / (tf + dt);
      filtered_out_vel += alpha * (raw_vel - filtered_out_vel);
      data.present_out_vel = filtered_out_vel;
    }
  }
  last_out_timestamp_us = timestamp_us;
}

void ControlTable::setZeroPosition() {
  // Sets current physical position as 0 rad
  data.zero_offset += data.present_out_pos;
  data.present_out_pos = 0.0f;
}

void ControlTable::updateMotorTelemetry(float mot_pos, float mot_vel, float vq) {
  data.present_mot_pos = mot_pos;
  data.present_mot_vel = mot_vel;
  // Coil resistance ~ 0.5 Ohm -> estimated current Iq = Vq / 0.5 = 2.0 * Vq
  data.present_torque_iq = vq * 2.0f;
}

uint8_t ControlTable::checkAndClearCommand() {
  uint8_t cmd = data.system_cmd;
  data.system_cmd = CMD_NONE;
  return cmd;
}
