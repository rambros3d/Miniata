#ifndef __MINIATA_BOOTLOADER_TRAP_H__
#define __MINIATA_BOOTLOADER_TRAP_H__

#include <Arduino.h>

#define REQUEST_CANBOOT 0x5984E3FA6CA1589BULL
#define CANBOOT_MAGIC_ADDR 0x20007FF8

void bootloaderTrapInit();
void bootloaderTrapFeedWatchdog();

#ifdef __cplusplus
extern "C" {
#endif

void enter_bootloader_emergency();

#ifdef __cplusplus
}
#endif

#endif // __MINIATA_BOOTLOADER_TRAP_H__
