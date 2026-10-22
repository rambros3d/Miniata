## Context

Miniata lacks a hardware reset button. Katapult is installed in Sector 0 (`0x08000000`), and user firmware is linked starting at Sector 1 (`0x08002000`). If a valid application is present, Katapult will jump to the application after 250ms unless `REQUEST_CANBOOT` (`0x5984E3FA6CA1589BULL`) is written to RAM (`0x20007FF8`) before reset. The development bench has both WCH-Link CMSIS-DAP (SWD) and a CH341 USB-to-I2C adapter connected.

## Goals / Non-Goals

**Goals:**
- Provide automated single-command build and flash (`pio run -t upload`) for the `firmware/` project.
- Use a PlatformIO pre-upload script (`firmware/scripts/enter_bootloader.py`) that utilizes `pyocd` to write `REQUEST_CANBOOT` and reset the target MCU.
- Configure `upload_protocol = custom` in `firmware/platformio.ini` to run `katapult/scripts/flashtool.py --ch341 -a 0x30 -f $SOURCE`.

**Non-Goals:**
- Removing the bootloader or modifying Katapult source code (Katapult already supports `REQUEST_CANBOOT`).
- Modifying application code in this change (an in-app OTA I2C jump hook will be tracked as a subsequent enhancement when SWD is detached).

## Decisions

- **Decision 1: Use `pyocd` in Python pre-script rather than shell commands**
  - *Rationale*: `pyocd` provides a stable Python API to connect to the CMSIS-DAP probe, write 64-bit word to RAM, and trigger `target.reset()` in under 150ms without external dependencies.
- **Decision 2: Use `upload_protocol = custom` in PlatformIO**
  - *Rationale*: PlatformIO's custom upload mechanism allows invoking `katapult/scripts/flashtool.py` with arguments `--ch341 -a 0x30 -f $SOURCE`, ensuring seamless integration with `pio run -t upload`.

## Risks / Trade-offs

- **[Risk]** SWD probe probe contention if another tool is holding the CMSIS-DAP device open.
  - *Mitigation*: Ensure `enter_bootloader.py` closes the session cleanly immediately after reset.
- **[Risk]** Flash timing race between reset and `flashtool.py` startup.
  - *Mitigation*: Because `REQUEST_CANBOOT` is written to RAM, Katapult cancels its 250ms jump window and stays in bootloader mode permanently; timing races are eliminated.
