#include "comm_i2c.h"
#include "control_table.h"
#include <Wire.h>

#if defined(COMM_MODE_I2C)

// STM32H503 I2C1 on PB7 (SDA) and PB6 (SCL)
static TwoWire WireSlave(PB7, PB6);
static volatile uint8_t active_reg = 0x20; // Default read pointer to burst telemetry block

static void onI2CReceive(int num_bytes) {
  if (num_bytes <= 0) return;

  uint8_t first_byte = WireSlave.read();

  // Instant soft-reset detection
  if (first_byte == 0xF0) {
    controlTable.data.system_cmd = CMD_REBOOT_BOOTLOADER;
    return;
  }

  active_reg = first_byte;

  // If payload bytes follow, write into control table
  if (num_bytes > 1) {
    uint8_t write_buf[64];
    uint8_t count = 0;
    while (WireSlave.available() && count < sizeof(write_buf)) {
      write_buf[count++] = WireSlave.read();
    }
    controlTable.writeRegister(active_reg, write_buf, count);
  }
}

static void onI2CRequest() {
  if (active_reg >= sizeof(ControlTableData)) {
    WireSlave.write(0xFF);
    return;
  }

  // If burst telemetry block requested at 0x20, write 16 bytes:
  // PRESENT_OUT_POS, PRESENT_OUT_VEL, PRESENT_TORQUE_IQ, PRESENT_MOT_POS
  if (active_reg == REG_PRESENT_OUT_POS) {
    WireSlave.write(controlTable.rawData() + REG_PRESENT_OUT_POS, 16);
  } else {
    // Send single register or remaining data
    uint8_t remaining = sizeof(ControlTableData) - active_reg;
    uint8_t send_len = (remaining > 16) ? 16 : remaining;
    WireSlave.write(controlTable.rawData() + active_reg, send_len);
  }
}

void commI2cInit(uint8_t addr) {
  WireSlave.begin(addr);
  WireSlave.onReceive(onI2CReceive);
  WireSlave.onRequest(onI2CRequest);
}

void commI2cUpdate() {
  // TwoWire slave events are interrupt-driven in stm32duino
}

#else

// Stubs when building in UART mode
void commI2cInit(uint8_t addr) {
  (void)addr;
}

void commI2cUpdate() {
}

#endif
