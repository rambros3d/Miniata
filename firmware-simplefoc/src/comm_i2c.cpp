#include "comm_i2c.h"
#include "control_table.h"
#include <Wire.h>
#include <string.h>

#define I2C_ADDR_BASE 0x08

static volatile bool i2c_poll_wake_requested = false;

static void onI2CReceive(int numBytes) {
  (void)numBytes;
  i2c_poll_wake_requested = true;
}

static void onI2CRequest() {
}

void commI2cInit(uint8_t i2c_addr) {
  Wire.begin(i2c_addr);
  Wire.onReceive(onI2CReceive);
  Wire.onRequest(onI2CRequest);
}

uint8_t commI2cReadRegister(uint8_t reg, void* dest, uint8_t len) {
  return controlTable.readRegister(reg, dest, len) ? 0 : 1;
}

uint8_t commI2cWriteRegister(uint8_t reg, const void* src, uint8_t len) {
  return controlTable.writeRegister(reg, src, len) ? 0 : 1;
}

uint8_t commI2cHandleBurstRead(uint8_t start_reg, uint8_t* regs, uint8_t reg_count, uint8_t* dest, uint8_t total_dest_len) {
  if (dest == nullptr || regs == nullptr || reg_count == 0 || total_dest_len == 0) return 1;
  if (start_reg + reg_count > CONTROL_TABLE_SIZE) return 1;

  uint8_t offset = 0;
  for (uint8_t i = 0; i < reg_count; i++) {
    uint8_t reg = regs[i];
    if (reg >= CONTROL_TABLE_SIZE) return 1;
    if (offset >= total_dest_len) return 1;

    uint8_t reg_size = 1;
    if (reg >= REG_TARGET_POS && reg <= REG_PRESENT_MOT_VEL) {
      reg_size = 4;
    }

    if (reg_size == 4) {
      if (offset + 4 > total_dest_len) return 1;
      float value = 0.0f;
      if (!controlTable.readRegister(reg, &value, 4)) return 1;
      memcpy(dest + offset, &value, 4);
      offset += 4;
    } else {
      uint8_t value = 0;
      if (!controlTable.readRegister(reg, &value, 1)) return 1;
      dest[offset++] = value;
    }
  }

  return (offset == total_dest_len) ? 0 : 1;
}

void commI2cTask() {
  if (!i2c_poll_wake_requested) return;
  i2c_poll_wake_requested = false;

  if (Wire.available() >= 1) {
    uint8_t reg = Wire.read();

    if (reg == 0xFF) {
      uint8_t count = Wire.available() ? Wire.read() : 0;
      if (count == 0 || count > 12) {
        Wire.beginTransmission(I2C_ADDR_BASE + controlTable.data.i2c_addr);
        Wire.write(0xFF);
        Wire.write(0);
        Wire.endTransmission();
        return;
      }
      uint8_t regs[12];
      for (uint8_t i = 0; i < count; i++) {
        if (Wire.available() < 1) return;
        regs[i] = Wire.read();
      }

      uint8_t total_len = 0;
      for (uint8_t i = 0; i < count; i++) {
        uint8_t r = regs[i];
        if (r >= CONTROL_TABLE_SIZE) {
          Wire.beginTransmission(I2C_ADDR_BASE + controlTable.data.i2c_addr);
          Wire.write(0xFF);
          Wire.write(0);
          Wire.endTransmission();
          return;
        }
        if (r >= REG_TARGET_POS && r <= REG_PRESENT_MOT_VEL) {
          total_len += 4;
        } else if (r == REG_DEVICE_ID || r == REG_I2C_ADDR || r == REG_CONTROL_MODE ||
                   r == REG_ERROR_CODE || r == REG_ARM_STATE || r == REG_CALIBRATED) {
          total_len += 1;
        } else {
          Wire.beginTransmission(I2C_ADDR_BASE + controlTable.data.i2c_addr);
          Wire.write(0xFF);
          Wire.write(0);
          Wire.endTransmission();
          return;
        }
      }

      Wire.beginTransmission(I2C_ADDR_BASE + controlTable.data.i2c_addr);
      Wire.write(0xFF);
      Wire.write(count);
      for (uint8_t i = 0; i < count; i++) {
        Wire.write(regs[i]);
      }
      Wire.endTransmission();

      uint8_t dest[48];
      uint8_t err = commI2cHandleBurstRead(0, regs, count, dest, total_len);
      if (err == 0) {
        Wire.beginTransmission(I2C_ADDR_BASE + controlTable.data.i2c_addr);
        Wire.write(0xFF);
        Wire.write(0x80);
        Wire.write(count);
        for (uint8_t i = 0; i < count; i++) {
          Wire.write(regs[i]);
        }
        Wire.endTransmission();

        uint8_t offset = 0;
        for (uint8_t i = 0; i < count; i++) {
          uint8_t r = regs[i];
          if (r >= REG_TARGET_POS && r <= REG_PRESENT_MOT_VEL) {
            Wire.write((uint8_t*)(dest + offset), 4);
            offset += 4;
          } else {
            Wire.write(dest[offset++]);
          }
        }
      }
      return;
    }

    if (reg >= CONTROL_TABLE_SIZE) {
      Wire.beginTransmission(I2C_ADDR_BASE + controlTable.data.i2c_addr);
      Wire.write(reg);
      uint8_t zero = 0;
      Wire.write(zero);
      Wire.endTransmission();
      return;
    }

    uint8_t reg_size = 1;
    if (reg >= REG_TARGET_POS && reg <= REG_PRESENT_MOT_VEL) {
      reg_size = 4;
    }

    if (reg_size == 4) {
      float value = 0.0f;
      if (!controlTable.readRegister(reg, &value, 4)) {
        Wire.beginTransmission(I2C_ADDR_BASE + controlTable.data.i2c_addr);
        Wire.write(reg);
        uint8_t zero = 0;
        Wire.write(zero);
        Wire.endTransmission();
        return;
      }
      Wire.beginTransmission(I2C_ADDR_BASE + controlTable.data.i2c_addr);
      Wire.write(reg);
      Wire.write((uint8_t*)&value, 4);
      Wire.endTransmission();
    } else {
      uint8_t value = 0;
      if (!controlTable.readRegister(reg, &value, 1)) {
        Wire.beginTransmission(I2C_ADDR_BASE + controlTable.data.i2c_addr);
        Wire.write(reg);
        uint8_t zero = 0;
        Wire.write(zero);
        Wire.endTransmission();
        return;
      }
      Wire.beginTransmission(I2C_ADDR_BASE + controlTable.data.i2c_addr);
      Wire.write(reg);
      Wire.write(value);
      Wire.endTransmission();
    }
  }
}
