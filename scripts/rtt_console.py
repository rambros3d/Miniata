#!/usr/bin/env python3
"""
Interactive RTT Console for Miniata bareFOC over SWD.

Connects via CMSIS-DAP (WCH-Link) without halting the STM32H503 Cortex-M33,
streams Up-buffer 0 (stdout / telemetry) in real-time, and sends Down-buffer 0
commands (stdin).

Usage:
    python3 rtt_console.py             # interactive console
    python3 rtt_console.py -c "c"      # send calibrate command and monitor
    python3 rtt_console.py -c "s"      # send stop command
    python3 rtt_console.py -c "P+30"   # send position move +30 deg
"""

import sys
import time
import struct
import select
import tty
import termios
import argparse

try:
    import pyocd
    from pyocd.core.helpers import ConnectHelper
except ImportError:
    print("Error: pyocd is not installed. Install with `pip install pyocd`.")
    sys.exit(1)


def find_rtt_control_block(target, start=0x20000000, size=0x8000):
    """Scan RAM for the 'SEGGER RTT' magic identifier."""
    step = 1024
    magic = b"SEGGER RTT"
    for addr in range(start, start + size, step):
        chunk = bytes(target.read_memory_block8(addr, min(step + 16, start + size - addr)))
        idx = chunk.find(magic)
        if idx != -1:
            return addr + idx
    return None


class RttChannel:
    def __init__(self, target, cb_addr):
        self.target = target
        self.cb_addr = cb_addr

        # Read control block header (24 bytes)
        hdr = bytes(target.read_memory_block8(cb_addr, 24))
        acID, self.max_up, self.max_down = struct.unpack('<16sII', hdr)
        if not acID.startswith(b"SEGGER RTT"):
            raise ValueError(f"Invalid RTT magic: {acID}")

        # Up descriptors precede down descriptors in the control block.
        self.up_desc_addrs = [cb_addr + 24 + 24 * i for i in range(self.max_up)]
        self.dn0_desc_addr = cb_addr + 24 + 24 * self.max_up

    def read_up(self, index=0):
        if index >= len(self.up_desc_addrs):
            return b""
        desc = bytes(self.target.read_memory_block8(self.up_desc_addrs[index], 24))
        _, pBuf, size, wr, rd, _ = struct.unpack('<IIIIII', desc)
        if wr == rd:
            return b""
        if wr > rd:
            data = bytes(self.target.read_memory_block8(pBuf + rd, wr - rd))
        else:
            data = bytes(self.target.read_memory_block8(pBuf + rd, size - rd)) + \
                   bytes(self.target.read_memory_block8(pBuf, wr))
        # Update rd offset
        self.target.write32(self.up_desc_addrs[index] + 16, wr)
        return data

    def write_down(self, data: bytes):
        if not data:
            return 0
        desc = bytes(self.target.read_memory_block8(self.dn0_desc_addr, 24))
        _, pBuf, size, wr, rd, _ = struct.unpack('<IIIIII', desc)
        
        # Calculate available free space
        if wr >= rd:
            avail = size - 1 - (wr - rd)
        else:
            avail = rd - wr - 1

        to_write = min(len(data), avail)
        if to_write == 0:
            return 0

        first_chunk = min(to_write, size - wr)
        self.target.write_memory_block8(pBuf + wr, list(data[:first_chunk]))
        if to_write > first_chunk:
            second_chunk = to_write - first_chunk
            self.target.write_memory_block8(pBuf, list(data[first_chunk:to_write]))
            new_wr = second_chunk
        else:
            new_wr = (wr + first_chunk) % size

        self.target.write32(self.dn0_desc_addr + 12, new_wr)
        return to_write


def main():
    parser = argparse.ArgumentParser(description="Miniata RTT SWD Console")
    parser.add_argument("-u", "--unique-id", default="A1A48F062680", help="Probe serial number")
    parser.add_argument("-t", "--target", default="stm32h503kbux", help="Target chip type")
    parser.add_argument("-c", "--cmd", help="Send command line and monitor output")
    args = parser.parse_args()

    session = ConnectHelper.session_with_chosen_probe(unique_id=args.unique_id, target_override=args.target)
    session.open()
    target = session.target
    target.resume()

    cb_addr = find_rtt_control_block(target)
    if not cb_addr:
        print("Error: Could not find SEGGER RTT control block in RAM.")
        session.close()
        sys.exit(1)

    rtt = RttChannel(target, cb_addr)

    def print_up():
        """Drain every up-channel; up0=telemetry, up1=command replies."""
        for idx in range(rtt.max_up):
            data = rtt.read_up(idx)
            if data:
                prefix = f"[up{idx}] " if rtt.max_up > 1 else ""
                sys.stdout.write(prefix + data.decode('utf-8', errors='replace'))
                sys.stdout.flush()

    # If single command mode
    if args.cmd:
        # Drain any backlog from Up buffers first
        print_up()
        cmd_bytes = (args.cmd.strip() + "\n").encode('utf-8')
        rtt.write_down(cmd_bytes)
        print(f"Sent: {args.cmd}")
        # Monitor for 2.5 seconds
        end_time = time.time() + 2.5
        while time.time() < end_time:
            print_up()
            time.sleep(0.05)
        session.close()
        return

    print(f"RTT Console connected at 0x{cb_addr:08X} "
          f"({rtt.max_up} up / {rtt.max_down} down channels). "
          "Press Ctrl+C or Ctrl+D to exit.\n")

    # Flush current buffer
    print_up()

    # Setup stdin for non-blocking single-character read
    old_settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())

    try:
        while True:
            # Check stdin
            r, _, _ = select.select([sys.stdin], [], [], 0.02)
            if r:
                char = sys.stdin.read(1)
                if char in ('\x03', '\x04'):  # Ctrl+C or Ctrl+D
                    break
                rtt.write_down(char.encode('utf-8'))

            # Check target RTT output
            print_up()

    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        session.close()
        print("\nRTT Console closed.")


if __name__ == "__main__":
    main()
