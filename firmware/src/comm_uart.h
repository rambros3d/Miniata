#ifndef __MINIATA_COMM_UART_H__
#define __MINIATA_COMM_UART_H__

#include <Arduino.h>

#define DevSerial Serial

void commUartInit();
void commUartUpdate(uint32_t now_ms);

#endif // __MINIATA_COMM_UART_H__
