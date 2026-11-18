#pragma once

#include <stdint.h>
#include <Arduino.h>

#ifdef __cplusplus
extern "C" {
#endif

void commUartInit(void);
void commUartTick(void);
uint8_t commUartReadRegister(uint8_t reg, void* dest, uint8_t len);
uint8_t commUartWriteRegister(uint8_t reg, const void* src, uint8_t len);

#ifdef __cplusplus
}
#endif
