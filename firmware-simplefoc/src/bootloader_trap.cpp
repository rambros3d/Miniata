#include "bootloader_trap.h"
#include "stm32h5xx.h"

extern "C" {

static void raw_uart_print(const char *str) {
  if (RCC->APB2ENR & RCC_APB2ENR_USART1EN) {
    while (*str) {
      while (!(USART1->ISR & USART_ISR_TXE_TXFNF));
      USART1->TDR = (uint8_t)*str++;
    }
    while (!(USART1->ISR & USART_ISR_TC));
  }
}

void enter_bootloader_emergency(void) {
  // 1. Safe motor shutdown: assert driver sleep immediately
  #if defined(DRV_SLEEP)
  pinMode(DRV_SLEEP, OUTPUT);
  digitalWrite(DRV_SLEEP, LOW);
  #endif

  // 2. Disable interrupts
  __disable_irq();

  // 3. Write Katapult magic signature to RAM
  *(volatile uint64_t *)CANBOOT_MAGIC_ADDR = REQUEST_CANBOOT;

  // 4. Reset MCU into Katapult bootloader
  NVIC_SystemReset();
  while (1);
}

// Intercept all Cortex-M33 faults so any freeze/crash jumps straight to Katapult
void HardFault_Handler(void) {
  raw_uart_print("\n[FAULT: HardFault]\n");
  enter_bootloader_emergency();
}

void MemManage_Handler(void) {
  raw_uart_print("\n[FAULT: MemManage]\n");
  enter_bootloader_emergency();
}

void BusFault_Handler(void) {
  raw_uart_print("\n[FAULT: BusFault]\n");
  enter_bootloader_emergency();
}

void UsageFault_Handler(void) {
  raw_uart_print("\n[FAULT: UsageFault]\n");
  enter_bootloader_emergency();
}

}

void bootloaderTrapInit() {
  // Clear magic signature so next reboot is normal application run unless an error occurs
  *(volatile uint64_t *)CANBOOT_MAGIC_ADDR = 0;
}

void bootloaderTrapFeedWatchdog() {
}

