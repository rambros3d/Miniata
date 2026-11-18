#!/usr/bin/env python3
import os
import sys
import time
import subprocess
import serial

PORT = "/dev/ttyACM0"
BAUD = 250000
FW_PATH = "firmware/.pio/build/miniata_uart/firmware.bin"
CONNECT_PKT = bytes.fromhex("01881100f17c9903")

print("==================================================")
print(" Miniata Katapult Bootloader Auto-Catcher & Flasher")
print("==================================================")
print(f"Target Firmware: {FW_PATH} ({os.path.getsize(FW_PATH)} bytes)")

# If port currently exists, wait for user to unplug
if os.path.exists(PORT):
    print(f"\n[STEP 1] Please UNPLUG the USB cable now...")
    while os.path.exists(PORT):
        time.sleep(0.05)
    print(">> USB cable unplugged successfully!")

print("\n[STEP 2] Ready! Please PLUG IN the USB cable now...")
t_wait = time.time()
while not os.path.exists(PORT):
    time.sleep(0.01)
    if time.time() - t_wait > 30.0:
        print("ERROR: Timed out waiting for USB reconnection.")
        sys.exit(1)

print(f">> Device node {PORT} detected! Catching bootloader...")

# Connect to Katapult within 250ms boot window
ser = None
for _ in range(50):
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.05)
        break
    except Exception:
        time.sleep(0.005)

if not ser:
    print("ERROR: Failed to open serial port.")
    sys.exit(1)

connected = False
t_catch = time.time()
while time.time() - t_catch < 2.0:
    ser.write(CONNECT_PKT)
    ser.flush()
    resp = ser.read(64)
    if resp and len(resp) >= 8:
        print(f">> SUCCESS! Katapult bootloader caught! (Response: {resp.hex()})")
        connected = True
        break
    time.sleep(0.005)

ser.close()

if not connected:
    print("WARNING: Direct catch packet did not get response, attempting flashtool directly...")

# Run flashtool to program the firmware
print("\n[STEP 3] Launching flashtool.py to program firmware...")
cmd = [
    sys.executable,
    "katapult/scripts/flashtool.py",
    "-d", PORT,
    "-b", str(BAUD),
    "-f", FW_PATH
]

res = subprocess.run(cmd)
if res.returncode == 0:
    print("\n==================================================")
    print(" FIRMWARE PROGRAMMED SUCCESSFULLY!")
    print("==================================================")
    sys.exit(0)
else:
    print(f"\nERROR: flashtool exited with code {res.returncode}")
    sys.exit(res.returncode)
