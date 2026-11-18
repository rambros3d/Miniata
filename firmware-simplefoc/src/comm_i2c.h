#pragma once

#include <stdint.h>
#include <Arduino.h>

#ifdef __cplusplus
extern "C" {
#endif

void commI2cInit(uint8_t i2c_addr);
uint8_t commI2cReadRegister(uint8_t reg, void* dest, uint8_t len);
uint8_t commI2cWriteRegister(uint8_t reg, const void* src, uint8_t len);
uint8_t commI2cHandleBurstRead(uint8_t start_reg, uint8_t* regs, uint8_t reg_count, uint8_t* dest, uint8_t total_dest_len);

#ifdef __cplusplus
}
#endif
