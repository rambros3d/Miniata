#include "control_table.h"
#include <string.h>
#include <stdbool.h>

ControlTable::ControlTable() {
  data.device_id = 0x4D;
  data.i2c_addr = 0x30;
  data.control_mode = MODE_IDLE;
  data.error_code = 0;
  data.arm_state = 0;
  data.calibrated = 0;
  data.reserved_06[0] = 0;
  data.reserved_06[1] = 0;
  data.target_pos = 0.0f;
  data.target_vel = 0.0f;
  data.target_effort = 0.0f;
  data.vel_max = 2.0f;
  data.acc_max = 5.0f;
  data.reserved_1C = 0.0f;
  data.present_out_pos = 0.0f;
  data.present_out_vel = 0.0f;
  data.present_torque_iq = 0.0f;
  data.present_mot_pos = 0.0f;
  data.present_mot_vel = 0.0f;
  data.present_vbus = 0.0f;
  data.present_temp = 25.0f;
  data.pos_kp = 5.0f;
  data.pos_ki = 0.0f;
  data.pos_kd = 0.2f;
  data.limit_voltage = 0.2f;
  data.zero_offset = 0.0f;
  data.system_cmd = CMD_NONE;
  data.reserved_51[0] = 0;
  data.reserved_51[1] = 0;
  data.reserved_51[2] = 0;
  out_rotations = 0;
  last_raw_out_angle = 0.0f;
  out_initialized = false;
  last_out_timestamp_us = 0;
  filtered_out_vel = 0.0f;
}

void ControlTable::initDefaults() {
}

bool ControlTable::readRegister(uint8_t reg, void* dest, uint8_t len) {
  if (dest == nullptr || len == 0) return false;
  const uint8_t* raw = rawData();
  if (reg + len > CONTROL_TABLE_SIZE) return false;
  memcpy(dest, raw + reg, len);
  return true;
}

bool ControlTable::writeRegister(uint8_t reg, const void* src, uint8_t len) {
  if (src == nullptr || len == 0) return false;
  uint8_t* raw = rawData();
  if (reg + len > CONTROL_TABLE_SIZE) return false;
  memcpy(raw + reg, src, len);
  return true;
}

void ControlTable::updateOutEncoder(float raw_angle_rad, uint32_t timestamp_us) {
  if (!out_initialized) {
    out_initialized = true;
    last_raw_out_angle = raw_angle_rad;
    last_out_timestamp_us = timestamp_us;
    data.present_out_pos = raw_angle_rad - data.zero_offset;
    data.present_out_vel = 0.0f;
    return;
  }

  float dt_s = (timestamp_us - last_out_timestamp_us) / 1000000.0f;
  if (dt_s > 0.0f && dt_s < 0.5f) {
    float raw_delta = raw_angle_rad - last_raw_out_angle;
    float alpha = 0.25f;
    filtered_out_vel = (1.0f - alpha) * filtered_out_vel +
                       alpha * (raw_delta / dt_s);
    if (filtered_out_vel > 10.0f) filtered_out_vel = 10.0f;
    if (filtered_out_vel < -10.0f) filtered_out_vel = -10.0f;
  } else {
    filtered_out_vel = 0.0f;
  }

  if (raw_angle_rad < last_raw_out_angle - 3.0f) {
    out_rotations++;
  } else if (raw_angle_rad > last_raw_out_angle + 3.0f) {
    out_rotations--;
  }

  data.present_out_pos = raw_angle_rad - data.zero_offset +
                         (float)out_rotations * 2.0f * 3.14159265358979323846f;
  data.present_out_vel = filtered_out_vel;
  last_raw_out_angle = raw_angle_rad;
  last_out_timestamp_us = timestamp_us;
}

float ControlTable::getUnwrappedOutAngle() const {
  return data.present_out_pos;
}

void ControlTable::setZeroPosition() {
  float current = data.present_out_pos;
  out_rotations = 0;
  out_initialized = false;
  data.present_out_pos = 0.0f;
  data.zero_offset = current;
}

void ControlTable::updateMotorTelemetry(float mot_pos, float mot_vel, float vq) {
  data.present_mot_pos = mot_pos;
  data.present_mot_vel = mot_vel;
  data.present_torque_iq = vq;
}

uint8_t ControlTable::checkAndClearCommand() {
  uint8_t cmd = data.system_cmd;
  if (cmd != CMD_NONE) {
    data.system_cmd = CMD_NONE;
  }
  return cmd;
}

ControlTable controlTable;
