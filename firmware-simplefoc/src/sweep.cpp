/*
  Shared-bus acceptance sweep harness (tasks 4.1-4.5 of add-mt6701-dual-sensor-ssi).

  Runs on the Miniata board over the TX-only debug UART (PB4). Sequence:
    1. static-magnet pre-flight gate  (task 4.2 / spec: sweep doubles as self-test)
    2. {MODE 1, MODE 2} x {1, 4, 8, 15.6} MHz matrix, 10k logical reads per cell,
       the other sensor powered but deselected          (tasks 4.1 + 4.3)
    3. per-cell pass/fail verdicts, ship-point selection and the 1 MHz vs >=8 MHz
       clock-rate hypothesis comparison                 (task 4.4)

  Operator procedure per session:
    - place the magnet on the sensor, hold it STILL for the gate (power-cycle
      to re-run a session; the gate aborts the sweep if it fails)
    - during each cell (progress printed every 2000 reads) rotate the magnet
      slowly through a full 360 deg so failures can be binned by angle
      (angle clustering = false-ACK signature of the deselected chip)
*/

#include "Arduino.h"

#if !defined(MINIATA_MOTOR_APP)

#include "common/foc_utils.h" // _2PI
#include "sweep.h"

// SPI2 kernel clock on this board: PLL1Q from the H503 generic clock config
// (CSI 4 MHz / 2 * 250 / 10 = 50 MHz). spi_init() quantizes the requested rate
// to the nearest-legal prescaler below it — replicate that ladder to predict
// the actual SCK; the scope-verified value (task 2.3) replaces the estimate.
static const uint32_t SPI_KERNEL_HZ = 50000000UL;
static const uint16_t SWEEP_READS = 10000; // per cell (spec minimum)
static const uint8_t  ANGLE_BINS  = 36;    // 10 deg failure histogram bins

struct SweepCell {
  uint8_t mode;          // SPI_MODE1 / SPI_MODE2
  uint32_t clock;        // requested rate [Hz]
  const char* label;
};

static const SweepCell SWEEP_MATRIX[] = {
  { SPI_MODE1,  1000000UL, "MODE1/1MHz"   }, // 1 MHz reproduces the upstream default under which interference was documented
  { SPI_MODE1,  4000000UL, "MODE1/4MHz"   },
  { SPI_MODE1,  8000000UL, "MODE1/8MHz"   },
  { SPI_MODE1, 15600000UL, "MODE1/15.6MHz"},
  { SPI_MODE2,  1000000UL, "MODE2/1MHz"   },
  { SPI_MODE2,  4000000UL, "MODE2/4MHz"   },
  { SPI_MODE2,  8000000UL, "MODE2/8MHz"   },
  { SPI_MODE2, 15600000UL, "MODE2/15.6MHz"},
};
static const uint8_t SWEEP_MATRIX_LEN = sizeof(SWEEP_MATRIX) / sizeof(SWEEP_MATRIX[0]);

// nearest-legal (largest prescaler output <= requested), as spi_init selects it
static uint32_t expectedSck(uint32_t requested) {
  static const uint32_t divs[] = {2, 4, 8, 16, 32, 64, 128, 256};
  for (uint8_t i = 0; i < 8; i++) {
    uint32_t f = SPI_KERNEL_HZ / divs[i];
    if (requested >= f) return f;
  }
  return SPI_KERNEL_HZ / 256;
}

static uint16_t angleCounts(float radians) {
  return (uint16_t)(radians * (float)MT6701_CPR / _2PI);
}

bool runStaticGate(HardwareSerial &log, MagneticSensorMT6701SSI &sensor, uint16_t reads) {
  log.println("== static-magnet pre-flight gate: hold the magnet STILL ==");
  uint32_t ok0 = sensor.crcOk, fail0 = sensor.crcFailed, exh0 = sensor.crcExhausted;
  float amin = 10.0f, amax = -10.0f;
  uint32_t t0 = micros();
  for (uint16_t i = 0; i < reads; i++) {
    sensor.update();
    float a = sensor.getMechanicalAngle();
    if (a < amin) amin = a;
    if (a > amax) amax = a;
    if ((i & 0xFF) == 0) log.print('.');
  }
  uint32_t us = micros() - t0;
  uint32_t fails = sensor.crcFailed - fail0;
  uint32_t exh = sensor.crcExhausted - exh0;
  uint16_t spread = (uint16_t)(angleCounts(amax) - angleCounts(amin));
  log.println();
  log.print("GATE reads="); log.print(reads);
  log.print(" crcOkDelta="); log.print(sensor.crcOk - ok0);
  log.print(" failedAttempts="); log.print(fails);
  log.print(" exhaustedReads="); log.print(exh);
  log.print(" angleSpreadCounts="); log.print(spread);
  log.print(" avgSck~="); log.print((uint32_t)((uint64_t)24 * reads * 1000000UL / us));
  log.println(" Hz");
  if (fails == 0 && exh == 0 && spread <= 4) {
    log.println("GATE PASS: zero CRC failures, constant angle, CRC init confirmed (0)");
    return true;
  }
  log.println("GATE FAIL: check magnet placement/airgap first; if constant angle but");
  log.println("CRC failures -> CRC init/polynom wrong (datasheet leaves init unspecified).");
  log.println("Dynamic sweep data must NOT be trusted until this gate passes.");
  return false;
}

// Switch {mode x clock} without recompiling, absorb the one-time spi_init that
// the settings change triggers (it re-muxes PB15 to SPI2_MOSI), restore SLEEP.
static void applyCell(HardwareSerial &log, const SweepCell &cell) {
  motEnc.setSettings(SPISettings(cell.clock, MT6701_BITORDER, cell.mode), cell.mode);
  motEnc.update();
  restoreSleepPin();
  (void)log;
}

static const char* verdictFor(uint16_t failsPer10k) {
  if (failsPer10k <= 1) return "PASS";   // <= 1 failure / 10k
  if (failsPer10k > 5)  return "FAIL";   // > 5 failures / 10k
  return "MARGINAL";                     // in between
}

void runEncoderSweep(HardwareSerial &log) {
  uint16_t failsPer10k[SWEEP_MATRIX_LEN];
  uint32_t expRate[SWEEP_MATRIX_LEN];
  float cellDurationS[SWEEP_MATRIX_LEN];

  log.println("== shared-bus acceptance sweep: 8 cells, 10k reads each ==");
  log.println("== rotate the magnet slowly through 360 deg during each cell ==");

  for (uint8_t c = 0; c < SWEEP_MATRIX_LEN; c++) {
    const SweepCell &cell = SWEEP_MATRIX[c];
    applyCell(log, cell);

    uint32_t ok0 = motEnc.crcOk, fail0 = motEnc.crcFailed, exh0 = motEnc.crcExhausted;
    uint16_t hist[ANGLE_BINS];
    for (uint8_t b = 0; b < ANGLE_BINS; b++) hist[b] = 0;

    log.print("CELL "); log.print(cell.label);
    log.print(" req="); log.print(cell.clock);
    log.print(" Hz exp="); log.print(expRate[c] = expectedSck(cell.clock));
    log.println(" Hz — go");

    uint32_t t0 = micros();
    for (uint16_t i = 0; i < SWEEP_READS; i++) {
      uint32_t exhBefore = motEnc.crcExhausted;
      motEnc.update();
      if (motEnc.crcExhausted > exhBefore) {
        uint8_t bin = (uint8_t)(motEnc.getMechanicalAngle() * (float)ANGLE_BINS / _2PI);
        if (bin >= ANGLE_BINS) bin = ANGLE_BINS - 1;
        hist[bin]++;
      }
      if ((i % 2000) == 1999) { log.print('.'); }
    }
    uint32_t us = micros() - t0;
    cellDurationS[c] = us / 1e6f;

    uint32_t attempts = (motEnc.crcOk - ok0) + (motEnc.crcFailed - fail0);
    uint32_t clocks = (cell.mode == SPI_MODE1) ? 24UL : 32UL;
    uint32_t sckEst = (uint32_t)((uint64_t)attempts * clocks * 1000000UL / us);
    uint16_t exhausted = (uint16_t)(motEnc.crcExhausted - exh0);
    failsPer10k[c] = exhausted; // exactly 10k logical reads per cell

    log.println();
    log.print("RESULT "); log.print(cell.label);
    log.print(" reads="); log.print(SWEEP_READS);
    log.print(" crcOk="); log.print(motEnc.crcOk - ok0);
    log.print(" failedAttempts="); log.print(motEnc.crcFailed - fail0);
    log.print(" exhaustedReads="); log.print(exhausted);
    log.print(" sckEst="); log.print(sckEst); log.print(" Hz");
    log.print(" dur_s="); log.print(cellDurationS[c], 2);
    log.print(" verdict="); log.println(verdictFor(exhausted));
    log.print("FAILHIST "); // failures per 10-deg bin, bin 0 = [0,10) deg
    for (uint8_t b = 0; b < ANGLE_BINS; b++) {
      if (b) log.print(',');
      log.print(hist[b]);
    }
    log.println();

    delay(500); // cell gap: re-position the magnet for the next cell
  }

  // ---- task 4.4: table, ship point, hypothesis comparison -------------------
  log.println();
  log.println("== SWEEP TABLE (paste-ready) ==");
  log.println("| cell | req SCK | exp SCK | fails/10k | verdict |");
  log.println("|---|---|---|---|---|");
  uint8_t ship = 0xFF;
  for (uint8_t c = 0; c < SWEEP_MATRIX_LEN; c++) {
    log.print("| "); log.print(SWEEP_MATRIX[c].label);
    log.print(" | "); log.print(SWEEP_MATRIX[c].clock / 1000000UL); log.print(" MHz");
    log.print(" | "); log.print(expRate[c] / 100000UL); log.print("."); log.print((expRate[c] / 10000UL) % 10); log.print(" MHz");
    log.print(" | "); log.print(failsPer10k[c]);
    log.print(" | "); log.print(verdictFor(failsPer10k[c])); log.println(" |");
    if (failsPer10k[c] <= 1 && (ship == 0xFF || expRate[c] > expRate[ship])) ship = c;
  }

  if (ship != 0xFF) {
    log.print("SHIP POINT: fastest passing cell = "); log.print(SWEEP_MATRIX[ship].label);
    log.print(" ("); log.print(expRate[ship]); log.println(" Hz actual)");
  } else {
    log.println("ALL CELLS FAIL (>5/10k): trigger the documented failure ladder —");
    log.println("  (1) CRC+retry already active; (2) per-sensor verdicts possible;");
    log.println("  (3) hardware contingency: CSNs tied low permanently + two external");
    log.println("      tri-state buffers gated by the real CS (no respin);");
    log.println("  (4) I2C fallback is OUT of scope by decision.");
  }

  // clock-rate hypothesis: failures at 1 MHz (documented-failure reproduction
  // point) vs the >=8 MHz cells (requested 8 / 15.6 MHz)
  uint32_t f1 = 0, fhi = 0; uint8_t n1 = 0, nhi = 0;
  for (uint8_t c = 0; c < SWEEP_MATRIX_LEN; c++) {
    if (SWEEP_MATRIX[c].clock == 1000000UL) { f1 += failsPer10k[c]; n1++; }
    if (SWEEP_MATRIX[c].clock >= 8000000UL) { fhi += failsPer10k[c]; nhi++; }
  }
  float avg1 = n1 ? (float)f1 / n1 : 0.0f;
  float avghi = nhi ? (float)fhi / nhi : 0.0f;
  log.print("HYPOTHESIS avg fails/10k @1MHz="); log.print(avg1, 2);
  log.print(" vs @>=8MHz="); log.print(avghi, 2); log.print(" -> ");
  if (avg1 == 0.0f && avghi == 0.0f) {
    log.println("no interference observed at any rate on this MCU (eavesdropper");
    log.println("false-ACK hypothesis NOT supported here; fast edges or quiet bus)");
  } else if (avg1 > avghi) {
    log.println("failures DECREASE with clock rate — supports the I2C-eavesdropper");
    log.println("clock-rate model (runger's cause confirmed, clock rate was the");
    log.println("missing variable)");
  } else {
    log.println("failures do NOT decrease with clock rate — eavesdropper model not");
    log.println("supported by this data; investigate other corruption sources");
  }
}

#endif // !MINIATA_MOTOR_APP
