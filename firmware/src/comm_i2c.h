#ifndef __MINIATA_COMM_I2C_H__
#define __MINIATA_COMM_I2C_H__

#include <Arduino.h>

void commI2cInit(uint8_t addr = 0x30);
void commI2cUpdate();

#endif // __MINIATA_COMM_I2C_H__
