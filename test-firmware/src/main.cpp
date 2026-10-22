#include <Arduino.h>
#include <SPI.h>
#include "encoders/mt6701/MagneticSensorMT6701SSI.h"

// Motor driver sleep pin level
#define DRV_SLEEP_LEVEL LOW

// 8 MHz SPI clock for SSI reading (fast enough to avoid MT6701 I2C false ACK)
#define ENC_SPI_MODE  SPI_MODE1
#define ENC_SPI_CLOCK 8000000UL

// Dummy MOSI pad for SPIClass ctor (PB15 is DRV_SLEEP)
SPIClass SPI_2(ENC_NC, ENC_SDO, ENC_CLK);

// Dual MT6701 encoders on shared SPI_2
// motEnc: Motor shaft encoder (CS = PA11)
// outEnc: Output shaft encoder (CS = PC15)
MagneticSensorMT6701SSI motEnc(ENC_CS1, SPISettings(ENC_SPI_CLOCK, MT6701_BITORDER, ENC_SPI_MODE), ENC_SPI_MODE);
MagneticSensorMT6701SSI outEnc(ENC_CS2, SPISettings(ENC_SPI_CLOCK, MT6701_BITORDER, ENC_SPI_MODE), ENC_SPI_MODE);

void restoreSleepPin() {
  pinMode(ENC_NC, OUTPUT);
  digitalWrite(ENC_NC, DRV_SLEEP_LEVEL);
}

// Duty cycles (0 to 1000) for software PWM
volatile uint16_t duty_r = 0; // Red LED (motEnc)
volatile uint16_t duty_b = 0; // Blue LED (outEnc)

void setup() {
  // Safe initial state for motor driver
  pinMode(DRV_SLEEP, OUTPUT);
  digitalWrite(DRV_SLEEP, DRV_SLEEP_LEVEL);

  // LED outputs
  pinMode(LED_R, OUTPUT);
  pinMode(LED_B, OUTPUT);
  digitalWrite(LED_R, LOW);
  digitalWrite(LED_B, LOW);

  // Serial UART on PB6 (TX) and PB7 (RX)
  Serial.setRx(PB7);
  Serial.setTx(PB6);
  Serial.begin(115200);

  // Initialize sensors on shared SPI bus
  motEnc.init(&SPI_2);
  outEnc.init(&SPI_2);

  // First transaction initializes SPI, then restore SLEEP pin
  motEnc.getSensorAngle();
  outEnc.getSensorAngle();
  restoreSleepPin();

  Serial.println("\n--- Miniata Dual MT6701 SSI & LED Test ---");
  Serial.println("UART active on PB6 (TX) / PB7 (RX) @ 115200 baud");
  Serial.println("LED_R (PC14) -> Motor Encoder position");
  Serial.println("LED_B (PB8)  -> Output Encoder position");
}

void loop() {
  static uint32_t last_sensor_read = 0;
  static uint32_t last_telemetry = 0;
  uint32_t now_us = micros();
  uint32_t now_ms = millis();

  // 1. High-frequency Software PWM for LED brightness (500 Hz period = 2000 us)
  uint32_t phase = now_us % 2000;
  uint32_t thresh_r = (duty_r * 2000) / 1000;
  uint32_t thresh_b = (duty_b * 2000) / 1000;

  digitalWrite(LED_R, (phase < thresh_r) ? HIGH : LOW);
  digitalWrite(LED_B, (phase < thresh_b) ? HIGH : LOW);

  // 2. Read sensors at 100 Hz (every 10 ms)
  if (now_ms - last_sensor_read >= 10) {
    last_sensor_read = now_ms;

    float angle_mot = motEnc.getSensorAngle(); // 0 to 2*PI radians
    float angle_out = outEnc.getSensorAngle(); // 0 to 2*PI radians

    // Restore sleep pin just in case SPI reconfigured
    restoreSleepPin();

    // Map 0 .. 2*PI to 0.0 .. 1.0
    float norm_mot = angle_mot / 6.2831853f;
    float norm_out = angle_out / 6.2831853f;
    if (norm_mot < 0.0f) norm_mot = 0.0f;
    if (norm_mot > 1.0f) norm_mot = 1.0f;
    if (norm_out < 0.0f) norm_out = 0.0f;
    if (norm_out > 1.0f) norm_out = 1.0f;

    // Perceptual brightness curve (quadratic)
    float bright_mot = norm_mot * norm_mot;
    float bright_out = norm_out * norm_out;

    // Minimum baseline (1%) so LED is never completely invisible
    duty_r = (uint16_t)(10 + bright_mot * 990.0f);
    duty_b = (uint16_t)(10 + bright_out * 990.0f);
  }

  // 3. Print Telemetry over UART at 10 Hz (every 100 ms)
  if (now_ms - last_telemetry >= 100) {
    last_telemetry = now_ms;

    float deg_mot = motEnc.getSensorAngle() * 180.0f / 3.14159265f;
    float deg_out = outEnc.getSensorAngle() * 180.0f / 3.14159265f;

    Serial.print("MOT: ");
    Serial.print(deg_mot, 1);
    Serial.print(" deg (Mg=");
    Serial.print(motEnc.getMgStatus());
    Serial.print(", ok=");
    Serial.print(motEnc.crcOk);
    Serial.print(", err=");
    Serial.print(motEnc.crcFailed);
    Serial.print(") | OUT: ");
    Serial.print(deg_out, 1);
    Serial.print(" deg (Mg=");
    Serial.print(outEnc.getMgStatus());
    Serial.print(", ok=");
    Serial.print(outEnc.crcOk);
    Serial.print(", err=");
    Serial.print(outEnc.crcFailed);
    Serial.println(")");
  }

  // 4. Handle incoming UART commands
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      motEnc.crcOk = 0;
      motEnc.crcFailed = 0;
      outEnc.crcOk = 0;
      outEnc.crcFailed = 0;
      Serial.println("[INFO] CRC counters reset.");
    } else if (c == 'b' || c == 'B') {
      Serial.println("[INFO] Rebooting into Katapult bootloader...");
      Serial.flush();
      delay(10);
      uint32_t *bl_vectors = (uint32_t *)0x08000000;
      uint64_t *req_sig = (uint64_t *)bl_vectors[0];
      *req_sig = 0x5984E3FA6CA1589BULL; // REQUEST_CANBOOT
      CoreDebug->DEMCR = 0; // Clear debug vector catch so CPU doesn't halt on reset
      NVIC_SystemReset();
    } else if (c == '?' || c == 'h' || c == 'H') {
      Serial.println("[HELP] Commands: 'r' to reset CRC counters, 'b' to enter bootloader, '?' for help.");
    }
  }
}
