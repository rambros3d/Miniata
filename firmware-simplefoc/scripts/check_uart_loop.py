import sys
import time
import serial
from pyocd.core.helpers import ConnectHelper

def main():
    print("Connecting to target STM32H503 via SWD...")
    session = ConnectHelper.session_with_chosen_probe(unique_id='A1A48F062680', target_override='stm32h503kbux')
    with session:
        target = session.board.target
        s = serial.Serial('/dev/ttyACM1', 115200, timeout=0.1)
        
        print("Checking bidirectional link (WCH-LinkE <-> Miniata PB6/PB7)...")
        print("1. Host -> MCU (WCH-Link TX -> Miniata PB7):")
        s.write(b'\x55') # 'U'
        s.flush()
        time.sleep(0.01)
        rdr = target.read32(0x40013824)
        isr = target.read32(0x4001381c)
        print(f"   RDR: {hex(rdr)} ({chr(rdr) if 32 <= rdr < 127 else 'non-printable'}), ISR: {hex(isr)}")
        
        print("2. MCU -> Host (Miniata PB6 -> WCH-Link RX):")
        for _ in range(5):
            target.write32(0x40013828, ord('K'))
            time.sleep(0.01)
        incoming = s.read(100)
        print(f"   Received on host: {incoming}")
        
        if incoming:
            print(">>> SUCCESS: MCU -> Host return path is working!")
        else:
            print(">>> WAITING: MCU -> Host return path is silent.")
        s.close()

if __name__ == '__main__':
    main()
