#ifndef __MINIATA_FLASH_CONFIG_H__
#define __MINIATA_FLASH_CONFIG_H__

#include <Arduino.h>
#include <stdint.h>

#define FLASH_CONFIG_MAGIC       0x4D494E49 // 'MINI'
#define FLASH_CONFIG_VERSION     2
#define FLASH_CONFIG_SECTOR_ADDR 0x0801E000 // STM32H503 Sector 15 (8 KB)
#define FLASH_CONFIG_SECTOR_NUM  15

#pragma pack(push, 4)
struct FlashConfigData {
  uint32_t magic;               // 0x4D494E49
  uint16_t version;             // 1
  uint8_t  i2c_addr;            // Default 0x30
  uint8_t  calibrated;          // 1 if electrical calibration valid

  float    zero_offset;         // Output horn zero offset (rad)
  float    pos_kp;              // Outer loop position Kp
  float    pos_ki;              // Outer loop position Ki
  float    pos_kd;              // Outer loop position Kd
  float    vel_max;             // Profile max velocity (rad/s)
  float    acc_max;             // Profile max acceleration (rad/s^2)
  float    limit_voltage;       // Voltage limit (clamped <= 0.35V)

  float    zero_electric_angle; // SimpleFOC zero_electric_angle
  int8_t   sensor_direction;    // SimpleFOC sensor_direction (1: CW, -1: CCW, 0: UNKNOWN)
  uint8_t  reserved[19];

  uint32_t checksum;            // Simple checksum
};
#pragma pack(pop)

// Ensure struct is a multiple of 16 bytes (quadword programming)
static_assert((sizeof(FlashConfigData) % 16) == 0, "FlashConfigData must be 16-byte aligned");

bool flashConfigLoad(FlashConfigData &cfg);
bool flashConfigSave(const FlashConfigData &cfg);
bool flashConfigErase();

#endif // __MINIATA_FLASH_CONFIG_H__
