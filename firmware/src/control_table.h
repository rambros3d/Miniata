#ifndef __MINIATA_CONTROL_TABLE_H__
#define __MINIATA_CONTROL_TABLE_H__

#include <Arduino.h>
#include <stdint.h>

#define MINIATA_GEAR_RATIO 21.1538461f // 21.15:1 reduction gearbox

// Control Table Register Offsets (0x00 - 0x50)
#define REG_DEVICE_ID          0x00 // uint8_t: Device ID (0x4D)
#define REG_I2C_ADDR           0x01 // uint8_t: I2C Target Address (default 0x30)
#define REG_CONTROL_MODE       0x02 // uint8_t: 0=IDLE, 1=TRAP_POS, 2=DIRECT_POS, 3=VELOCITY, 4=TORQUE
#define REG_ERROR_CODE         0x03 // uint8_t: Error status flags
#define REG_ARM_STATE          0x04 // uint8_t: 0=DISARMED, 1=ARMED
#define REG_CALIBRATED         0x05 // uint8_t: 0=UNCALIBRATED, 1=CALIBRATED

#define REG_TARGET_POS         0x08 // float: Target output position (rad)
#define REG_TARGET_VEL         0x0C // float: Target output velocity (rad/s)
#define REG_TARGET_EFFORT      0x10 // float: Target effort/voltage (V)
#define REG_VEL_MAX            0x14 // float: Max profile velocity (rad/s)
#define REG_ACC_MAX            0x18 // float: Max profile acceleration (rad/s^2)
#define REG_RESERVED_1C        0x1C // float: reserved

// Burst Telemetry Block (16 bytes starting at 0x20)
#define REG_PRESENT_OUT_POS    0x20 // float: Unwrapped output horn angle (rad)
#define REG_PRESENT_OUT_VEL    0x24 // float: Output horn velocity (rad/s)
#define REG_PRESENT_TORQUE_IQ  0x28 // float: Estimated torque current / Vq (A / V)
#define REG_PRESENT_MOT_POS    0x2C // float: Motor rotor angle (rad)

// Additional Telemetry
#define REG_PRESENT_MOT_VEL    0x30 // float: Motor rotor velocity (rad/s)
#define REG_PRESENT_VBUS       0x34 // float: Power supply bus voltage (V)
#define REG_PRESENT_TEMP       0x38 // float: Estimated / measured temperature (deg C)

// Tuning Parameters & Limits
#define REG_POS_KP            0x3C // float: Outer loop position Kp
#define REG_POS_KI            0x40 // float: Outer loop position Ki
#define REG_POS_KD            0x44 // float: Outer loop position Kd
#define REG_LIMIT_VOLTAGE      0x48 // float: Voltage limit (clamped <= 0.35V)
#define REG_ZERO_OFFSET        0x4C // float: Zero offset for output horn (rad)

// System Command Register
#define REG_SYSTEM_CMD         0x50 // uint8_t: Action trigger

#define CONTROL_TABLE_SIZE     0x54

// Control Modes
enum ControlMode : uint8_t {
  MODE_IDLE = 0,
  MODE_TRAP_POS = 1,
  MODE_DIRECT_POS = 2,
  MODE_VELOCITY = 3,
  MODE_TORQUE = 4
};

// System Commands for REG_SYSTEM_CMD
enum SystemCmd : uint8_t {
  CMD_NONE = 0,
  CMD_SAVE_CONFIG = 1,
  CMD_LOAD_CONFIG = 2,
  CMD_ERASE_CONFIG = 3,
  CMD_ZERO_POS = 4,
  CMD_REBOOT_BOOTLOADER = 5,
  CMD_REBOOT_SYSTEM = 6
};

#pragma pack(push, 1)
struct ControlTableData {
  uint8_t  device_id;         // 0x00
  uint8_t  i2c_addr;          // 0x01
  uint8_t  control_mode;      // 0x02
  uint8_t  error_code;        // 0x03
  uint8_t  arm_state;         // 0x04
  uint8_t  calibrated;        // 0x05
  uint8_t  reserved_06[2];    // 0x06 - 0x07

  float    target_pos;        // 0x08
  float    target_vel;        // 0x0C
  float    target_effort;     // 0x10
  float    vel_max;           // 0x14
  float    acc_max;           // 0x18
  float    reserved_1C;       // 0x1C

  // 0x20: Burst telemetry block (16 bytes)
  float    present_out_pos;   // 0x20
  float    present_out_vel;   // 0x24
  float    present_torque_iq; // 0x28
  float    present_mot_pos;   // 0x2C

  float    present_mot_vel;   // 0x30
  float    present_vbus;      // 0x34
  float    present_temp;      // 0x38

  float    pos_kp;            // 0x3C
  float    pos_ki;            // 0x40
  float    pos_kd;            // 0x44
  float    limit_voltage;     // 0x48
  float    zero_offset;       // 0x4C

  uint8_t  system_cmd;        // 0x50
  uint8_t  reserved_51[3];    // 0x51 - 0x53
};
#pragma pack(pop)

class ControlTable {
public:
  ControlTable();

  void initDefaults();

  // Low-level register access
  bool readRegister(uint8_t reg, void* dest, uint8_t len);
  bool writeRegister(uint8_t reg, const void* src, uint8_t len);

  // Raw buffer access (for I2C DMA / burst transactions)
  const uint8_t* rawData() const { return reinterpret_cast<const uint8_t*>(&data); }
  uint8_t* rawData() { return reinterpret_cast<uint8_t*>(&data); }

  // High-level accessors
  ControlTableData data;

  // Multi-turn unwrapping for output encoder (Task 1.2)
  void updateOutEncoder(float raw_angle_rad, uint32_t timestamp_us);
  float getUnwrappedOutAngle() const;
  void setZeroPosition();

  // Telemetry updates (Task 1.3)
  void updateMotorTelemetry(float mot_pos, float mot_vel, float vq);

  // Pending system command processing
  uint8_t checkAndClearCommand();

private:
  int32_t out_rotations;
  float   last_raw_out_angle;
  bool    out_initialized;
  uint32_t last_out_timestamp_us;
  float   filtered_out_vel;
};

extern ControlTable controlTable;

#endif // __MINIATA_CONTROL_TABLE_H__
