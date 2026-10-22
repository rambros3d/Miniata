/*
  Miniata bring-up firmware — encoder bring-up + acceptance-sweep app
  (default env `miniata`; the motor skeleton is env `miniata_motor`).

  Shared bus/transport lives in enc_bus.cpp (task 2.2/3.7); the sweep matrix
  lives in sweep.cpp (tasks 4.1-4.4). Debug UART: TX-only on PB4 (free pin,
  USART2_TX AF13) at 250000 baud — PA1/PA2 (the H503 generic variant's default
  Serial pins) are BEMF inputs on this board.
*/

#include "Arduino.h"
#include "enc_bus.h"
#include "sweep.h"

#if !defined(MINIATA_MOTOR_APP)

static void logSensor(const char* name, MagneticSensorMT6701SSI &s) {
  BenchLog.print(name);
  BenchLog.print(" ang=");
  BenchLog.print(s.getMechanicalAngle(), 5);
  BenchLog.print(" Mg=");
  BenchLog.print(s.getMgStatus());
  BenchLog.print(" ok=");
  BenchLog.print(s.crcOk);
  BenchLog.print(" fail=");
  BenchLog.print(s.crcFailed);
  BenchLog.print(" exh=");
  BenchLog.print(s.crcExhausted);
  BenchLog.print(" fault=");
  BenchLog.println(s.getFault());
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  encBusInit();

  BenchLog.println("Miniata bring-up: dual MT6701 on shared SPI2 (tasks 3.7/4.x)");
  BenchLog.print("reader defaults: requested ");
  BenchLog.print(ENC_SHIP_CLOCK);
  BenchLog.print(" Hz, mode ");
  BenchLog.println(ENC_SHIP_MODE == SPI_MODE1 ? "1 (ship-point placeholder until sweep)" : "2");

  // ---- acceptance sweep session (tasks 4.1-4.4) ------------------------------
  // No UART RX on this board: the session is automatic. Power-cycle to re-run.
  BenchLog.println("placing the magnet: static pre-flight gate starts in 5 s");
  delay(5000);
  bool gate = runStaticGate(BenchLog, motEnc, 1000);
  if (gate) {
    BenchLog.println("get ready to rotate the magnet: sweep starts in 5 s");
    delay(5000);
    runEncoderSweep(BenchLog);
    BenchLog.println("sweep session complete — idle monitoring follows");
  } else {
    BenchLog.println("GATE FAILED — dynamic sweep aborted (see sweep.h for the");
    BenchLog.println("operator procedure); idle monitoring follows");
  }
}

void loop() {
  // alternating sequential reads — exactly one CS asserted at any time
  motEnc.update();
  outEnc.update();

  logSensor("mot", motEnc);
  logSensor("out", outEnc);

  digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  delay(250);
}

#endif // !MINIATA_MOTOR_APP
