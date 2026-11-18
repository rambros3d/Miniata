#ifndef __MINIATA_SWEEP_H__
#define __MINIATA_SWEEP_H__

#include "Arduino.h"
#include "SPI.h"
#include "encoders/mt6701/MagneticSensorMT6701SSI.h"
#include "enc_bus.h" // SPI_2, motEnc, outEnc, BenchLog, restoreSleepPin()

// Static-magnet pre-flight gate (task 4.2): <reads> CRC-verified reads must show
// zero CRC failures and a (nearly) constant angle. Returns true when the gate
// passes; dynamic sweep data must not be trusted until it does.
bool runStaticGate(HardwareSerial &log, MagneticSensorMT6701SSI &sensor, uint16_t reads);

// Full acceptance sweep (tasks 4.1/4.3/4.4): {MODE 1, MODE 2} x {1, 4, 8, 15.6} MHz
// via setSettings(), 10k logical reads per cell on motEnc while outEnc stays
// powered but deselected (CS high = I2C listener). Logs per-cell CRC counts,
// configured + estimated SCK, failure-vs-angle histograms, pass/fail verdicts,
// the ship point, and the 1 MHz vs >=8 MHz clock-rate hypothesis comparison.
void runEncoderSweep(HardwareSerial &log);

#endif
