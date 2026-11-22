#!/usr/bin/env python3
import os
import sys
import time
import subprocess
import serial

PORT = "/dev/ttyACM0"
BAUD = 115200
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
FW_PATH = os.path.join(SCRIPT_DIR, "..", "target", "thumbv8m.main-none-eabihf", "release", "miniata_barefoc.bin")
CONNECT_PKT = bytes.fromhex("01881100f17c9903")

print("==================================================")
print(" Miniata BareFOC: Katapult Serial Flasher")
print("==================================================")
if not os.path.exists(FW_PATH):
    print(f"ERROR: Firmware binary not found at {FW_PATH}")
    sys.exit(1)

print(f"Firmware binary: {FW_PATH} ({os.path.getsize(FW_PATH)} bytes)")

# Step 1: Try in-app soft reset first
caught = False
if os.path.exists(PORT):
    print(f"\n[1/3] Trying in-app serial soft-reset on {PORT}...")
    try:
        s = serial.Serial(PORT, BAUD, timeout=0.1)
        s.write(b"\r\n~r\r\n\xf0\r\n")
        s.flush()
        time.sleep(0.05)
        # Check if already in bootloader or rebooted
        for _ in range(10):
            s.write(CONNECT_PKT)
            s.flush()
            resp = s.read(64)
            if resp and len(resp) >= 8:
                print(f">> Caught Katapult bootloader! (Response: {resp.hex()})")
                caught = True
                break
            time.sleep(0.01)
        s.close()
    except Exception as e:
        print(f"Serial attempt: {e}")

# Step 2: If not caught, prompt for quick USB power cycle
if not caught:
    print("\n[2/3] Board needs power-cycle reset into Katapult.")
    if os.path.exists(PORT):
        print(">> Please UNPLUG the USB cable now...")
        while os.path.exists(PORT):
            time.sleep(0.05)
        print(">> Disconnected! Now PLUG IN the USB cable...")

    t0 = time.time()
    while not os.path.exists(PORT):
        time.sleep(0.01)
        if time.time() - t0 > 30.0:
            print("ERROR: Timed out waiting for USB reconnection.")
            sys.exit(1)

    print(f">> Device {PORT} detected! Catching 250ms Katapult boot window...")
    for _ in range(60):
        try:
            s = serial.Serial(PORT, BAUD, timeout=0.04)
            for _ in range(10):
                s.write(CONNECT_PKT)
                s.flush()
                resp = s.read(64)
                if resp and len(resp) >= 8:
                    print(f">> SUCCESS! Katapult bootloader caught! ({resp.hex()})")
                    caught = True
                    break
                time.sleep(0.005)
            s.close()
            if caught:
                break
        except Exception:
            time.sleep(0.005)

# Step 3: Run flashtool.py
print(f"\n[3/3] Programming firmware via Katapult...")
cmd = [
    sys.executable,
    "ref/Miniata/katapult/scripts/flashtool.py",
    "-d", PORT,
    "-b", str(BAUD),
    "-f", FW_PATH,
]
res = subprocess.run(cmd)
if res.returncode == 0:
    print("\n==================================================")
    print(" FIRMWARE FLASHED SUCCESSFULLY!")
    print("==================================================")
else:
    print(f"\nERROR: flashtool failed with code {res.returncode}")
    sys.exit(res.returncode)
