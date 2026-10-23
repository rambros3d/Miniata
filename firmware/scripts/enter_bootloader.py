import sys
import time
import subprocess
import serial

def enter_bootloader(upload_port="/dev/ttyACM0"):
    # 1. First attempt: In-app UART soft-reset ('r' or 0xF0) over serial port
    try:
        s = serial.Serial(upload_port, 250000, timeout=0.2)
        s.write(b"\r\n~r\r\n\xf0\r\n")
        s.flush()
        time.sleep(0.15)
        s.close()
        print(f">>> In-app UART bootloader request sent to {upload_port} @ 250000 baud!")
        return
    except Exception as e:
        print(f">>> UART reset failed ({upload_port}): {e}")

    # 2. Second attempt: In-app I2C soft-reset command (0xF0) via flashtool.py over CH341
    try:
        res = subprocess.run(
            ["python3", "../katapult/scripts/flashtool.py", "--ch341", "-a", "0x30", "-r"],
            capture_output=True,
            timeout=1.5
        )
        if res.returncode == 0:
            print(">>> In-app I2C bootloader request delivered!")
            time.sleep(0.100)
            return
    except Exception as e:
        print(f">>> UART reset failed ({upload_port}): {e}")

    # 3. Fallback attempt: SWD reset via pyocd (if WCH-Link SWD is connected)
    try:
        import pyocd
        from pyocd.core.helpers import ConnectHelper
        session = ConnectHelper.session_with_chosen_probe(target_override="stm32h503kbux")
        with session:
            board = session.board
            target_mcu = board.target
            # Write Katapult magic signature REQUEST_CANBOOT (0x5984E3FA6CA1589B)
            target_mcu.write32(0x20007ff8, 0x6ca1589b)
            target_mcu.write32(0x20007ffc, 0x5984e3fa)
            target_mcu.reset()
        time.sleep(0.050)
        print(">>> Miniata reset into Katapult bootloader mode via SWD!")
        return
    except Exception as e:
        print(f">>> UART reset failed ({upload_port}): {e}")

    print(">>> Note: Ensure board is in Katapult bootloader mode before flashing.")

# When imported inside PlatformIO SCons build environment
try:
    Import("env")  # type: ignore
    def before_upload(source, target, env):
        print(">>> PlatformIO pre-upload: triggering Katapult bootloader...")
        port = env.subst("$UPLOAD_PORT")
        if not port or port.startswith("$"):
            port = env.get("UPLOAD_PORT", "/dev/ttyACM0")
        if not port or port.startswith("$"):
            port = "/dev/ttyACM0"
        enter_bootloader(port)
    env.AddPreAction("upload", before_upload)
except Exception:
    pass

if __name__ == "__main__":
    enter_bootloader()
