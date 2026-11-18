/*
  Shared encoder-bus transport for the Miniata board (tasks 2.2 / 3.7 / 5.1).

  Board: Miniata (STM32H503KBU6 + DRV8311H, two MT6701QT encoders on ONE shared
  SPI2 SSI bus, pin map from hardware/PINOUT.md via -D build flags).

  Transport (design D4, mirrors references/microspora_simplefoc_firmware):
  there is no free SPI2_MOSI pad on this pinout (PA8/PB1/PB15 are motor-phase or
  SLEEP), so PB15 (DRV8311H SLEEP, a static level) doubles as the dummy MOSI pad
  required by the stm32duino SPIClass explicit-pin constructor:
      SPIClass SPI_2(ENC_NC, ENC_SDO, ENC_CLK);
  with ENC_NC = dummy MOSI, ENC_SDO = MISO, ENC_CLK = SCK.
  init() runs the stock begin(), which muxes PB15 to SPI2_MOSI AF; MOSI data
  shifts into an unused pad (the sensor has no MOSI pin — SSI is CLK + DO only).
  After the first SPI transaction (beginTransaction() re-runs spi_init whenever
  the settings differ from the last ones, re-muxing the pins), PB15 is re-muxed
  back to a GPIO output holding the SLEEP level — ordered before the motor
  driver is ever enabled. Any later setSettings() change repeats this dance
  (see restoreSleepPin()).
*/

#include "enc_bus.h"
#include "control_table.h"

// DRV8311H stays asleep until the motor app enables it; SPI init windows must
// never disturb SLEEP (design D4 / risk R10).
#define DRV_SLEEP_LEVEL LOW

#if !defined(MINIATA_MOTOR_APP)
HardwareSerial BenchLog(LOG_TX); // TX-only: (PinName rxtx) ctor -> RX=NC
#endif

SPIClass SPI_2(ENC_NC, ENC_SDO, ENC_CLK);

// Both MT6701 instances share SPI_2 (SCK/SDO common, no wired MOSI). CS pins are
// plain GPIO — the driver pinMode()s them itself and asserts exactly one CS low
// at a time inside readFrameSSI() (beginTransaction -> CS low -> transfer(s) ->
// CS high -> endTransaction), so alternating sequential reads can never overlap
// selects. Constructed with the ship-point defaults (MODE 1 at the
// sweep-selected clock, see enc_bus.h); the sweep switches {mode x clock} at
// runtime via setSettings(). The explicit spiMode argument matters: current
// stm32duino keeps SPISettings members private (friend SPIClass), so the driver
// cannot introspect the mode from the settings object alone.
MagneticSensorMT6701SSI motEnc(ENC_CS1, SPISettings(ENC_SHIP_CLOCK, MT6701_BITORDER, ENC_SHIP_MODE), ENC_SHIP_MODE);
MagneticSensorMT6701SSI outEnc(ENC_CS2, SPISettings(ENC_SHIP_CLOCK, MT6701_BITORDER, ENC_SHIP_MODE), ENC_SHIP_MODE);

void restoreSleepPin() {
  pinMode(ENC_NC, OUTPUT);
  digitalWrite(ENC_NC, (controlTable.data.arm_state == 1) ? HIGH : LOW);
}

void encBusInit() {
  pinMode(DRV_SLEEP, OUTPUT);
  digitalWrite(DRV_SLEEP, DRV_SLEEP_LEVEL); // motor driver asleep during bring-up

#if !defined(MINIATA_MOTOR_APP)
  BenchLog.begin(250000);
#endif
  // The motor app logs through DevSerial (USART1, PB6/PB7) and must not bring
  // up a second UART instance here.

  motEnc.init(&SPI_2);
  outEnc.init(&SPI_2);
  // First transaction of each instance re-inits SPI with the SSI settings;
  // only then can PB15 return to its SLEEP GPIO role.
  motEnc.getSensorAngle();
  outEnc.getSensorAngle();
  restoreSleepPin();
}
