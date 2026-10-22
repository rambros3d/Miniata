## 1. Automation Scripts

- [x] 1.1 Create `firmware/scripts/enter_bootloader.py` to write `REQUEST_CANBOOT` signature (`0x5984E3FA6CA1589BULL`) to `0x20007FF8` and trigger target reset via `pyocd`

## 2. PlatformIO Configuration

- [x] 2.1 Update `firmware/platformio.ini` to add `extra_scripts` and configure `upload_protocol = custom` with `upload_command` pointing to `flashtool.py` over CH341 at `0x30`

## 3. End-to-End Verification

- [x] 3.1 Execute `pio run -t upload` from `firmware/` and verify compilation, automatic bootloader entry, flashing, and checksum verification
