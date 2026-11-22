#!/usr/bin/env python3
import sys
import serial
import threading

PORT = "/dev/ttyACM0"
BAUD = 115200

def read_serial(ser):
    while True:
        try:
            line = ser.readline()
            if line:
                sys.stdout.write(line.decode("utf-8", errors="replace"))
                sys.stdout.flush()
        except Exception:
            break

def main():
    print(f"Connecting to {PORT} @ {BAUD} baud...")
    print("Commands: '+' (faster), '-' (slower), '0'/'s' (stop), 'r' (katapult reboot), Ctrl+C (exit)")
    print("-------------------------------------------------------------------------------------")
    ser = serial.Serial(PORT, BAUD, timeout=0.1)

    t = threading.Thread(target=read_serial, args=(ser,), daemon=True)
    t.start()

    try:
        import tty, termios
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        tty.setcbreak(fd)
        try:
            while True:
                ch = sys.stdin.read(1)
                if ch:
                    ser.write(ch.encode("utf-8"))
                    ser.flush()
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    except KeyboardInterrupt:
        print("\nExiting monitor...")
    finally:
        ser.close()

if __name__ == "__main__":
    main()
