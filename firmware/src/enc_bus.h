#ifndef __MINIATA_ENC_BUS_H__
#define __MINIATA_ENC_BUS_H__

#include "Arduino.h"
#include "SPI.h"
#include "encoders/mt6701/MagneticSensorMT6701SSI.h"

// ---- ship point (task 5.1) -------------------------------------------------
// MODE 1 at the sweep-selected clock — spec: "MODE 1 at a sweep-selected clock
// SHALL be the configuration used by this board". PLACEHOLDER until the
// acceptance sweep (tasks 4.1-4.4) has run: replace ENC_SHIP_CLOCK with the
// fastest PASS cell of the sweep table.
#define ENC_SHIP_MODE  SPI_MODE1
#define ENC_SHIP_CLOCK 15600000UL // requested rate; nearest-legal prescaler applies

// Shared SPI2 SSI bus with both MT6701 instances (see main.cpp history comment
// for the dummy-MOSI transport rationale; PB15 = DRV8311H SLEEP).
extern SPIClass SPI_2;
extern MagneticSensorMT6701SSI motEnc;  // motor-shaft encoder   (CS = ENC_CS1)
extern MagneticSensorMT6701SSI outEnc;  // output-shaft encoder  (CS = ENC_CS2)

// TX-only debug UART on PB4 (USART2_TX) for the encoder bring-up / sweep app.
// The motor app logs through DevSerial (USART1 on PB6/PB7) instead, so BenchLog
// is compiled out of that image entirely.
#if !defined(MINIATA_MOTOR_APP)
extern HardwareSerial BenchLog;
#endif

// PB15 back to GPIO output holding the SLEEP level. Call after init() + first
// transactions, and again after any settings change (spi_init re-muxes MOSI).
void restoreSleepPin();

// Initialise BenchLog (bring-up env only), keep the motor driver asleep, init
// both readers on SPI_2, absorb the one-time SPI re-init, restore PB15/SLEEP.
void encBusInit();

#endif
