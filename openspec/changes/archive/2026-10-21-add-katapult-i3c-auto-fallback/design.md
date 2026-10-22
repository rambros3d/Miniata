## Context

The Miniata motor controller uses an STM32H503KBU6 MCU. Pins `PB6` and `PB7` connect to:
- Alternate Function 4 (AF4): `I2C1_SCL` / `I2C1_SDA`
- Alternate Function 3 (AF3): `I3C1_SCL` / `I3C1_SDA`

In hardware, the STM32H5 I3C target peripheral does not have an autonomous legacy I2C slave engine. It requires an I3C controller to run Dynamic Address Assignment (`ENTDAA`) before accepting private read/write cycles. 

Currently, Katapult only allows selecting either pure `I2C1` or pure `I3C1` at compile-time. We need to provide three clean menu options:
1. `I2C` (pure I2C1)
2. `I3C with I2C fallback` (dynamic auto-detect)
3. `I3C only` (pure I3C1)

## Goals / Non-Goals

**Goals:**
- Provide three distinct, mutually-exclusive communication interface choices in Katapult's `make menuconfig` for STM32 targets supporting I3C.
- Implement a dynamic auto-detect driver (`i3c_dynamic_target.c`) that:
  - Boots in I2C mode listening for `0x30` on `OAR1` and `0x7E` on `OAR2`.
  - Automatically switches to `I3C1` (AF3) upon detecting `0x7E` without user intervention.
  - Locks into `I2C1` (AF4) if standard I2C traffic (`0x30`) arrives.
- Ensure the compiled binary stays well under the 8 KB Sector 0 budget (~3.8 KB out of 8.0 KB).

**Non-Goals:**
- Emulating multi-master collision arbitration between simultaneous I2C and I3C masters (the physical bus is either an I2C bus or an I3C bus).
- Changing application vector offset (remains `0x08002000`).

## Decisions

### Decision 1: Dual Address Snooping (`OAR1=0x30`, `OAR2=0x7E`) on `I2C1`
- **Choice**: Start with `PB6`/`PB7` mapped to `I2C1` (AF4) with `OAR1 = 0x30` and `OAR2 = 0x7E`.
- **Rationale**: The I2C hardware autonomous comparator matches both addresses without CPU intervention. Because `0x7E` is the universal MIPI I3C broadcast address and is reserved in standard I2C, it provides a 100% deterministic trigger to detect an I3C controller.
- **Alternatives Considered**:
  - *Timer-based fallback*: Starting in I3C and falling back after 50 ms. Rejected because it causes initial NACKs for I2C flashtools.
  - *Hardware pin strapping*: Rejected because it requires external jumpers or board rework.

### Decision 2: Shared Buffer & Command Processor
- **Choice**: Both `I2C1` and `I3C1` event interrupt handlers feed into the same `receive_buf` and pull from `transmit_buf`.
- **Rationale**: Keeps code size minimal (~3.8 KB total), prevents duplicate symbol collisions, and allows `command_dispatch()` and `command_send_ack()` to work seamlessly across both physical interfaces.

### Decision 3: Three Menu Options in Kconfig
- **Choice**:
  - `CONFIG_STM32_I2C1_PB6_PB7` (selects `STM32_I2C_TARGET`)
  - `CONFIG_STM32_I3C1_DYNAMIC_PB6_PB7` (selects `STM32_I3C_DYNAMIC_TARGET`, default)
  - `CONFIG_STM32_I3C1_PB6_PB7` (selects `STM32_I3C_TARGET`)
- **Rationale**: Gives users full control for dedicated setups (e.g. pure I3C, pure I2C) while defaulting to the universal auto-fallback mode.

## Risks / Trade-offs

- **[Risk] Pin transition glitch during handover from AF4 to AF3**:
  - *Mitigation*: Both AF4 and AF3 use open-drain with internal pull-up (`GPIO_OPEN_DRAIN | 1`). The handover occurs inside the `ADDR` match interrupt before data phase clocks start, preserving line levels.
- **[Risk] First I3C broadcast frame timing**:
  - *Mitigation*: I3C controllers retry address assignment (`ENTDAA`) if all targets do not acknowledge the first iteration.

## Migration Plan

1. Update `katapult/src/stm32/Kconfig` with the 3 choices.
2. Update `katapult/src/stm32/Makefile` to compile `i3c_dynamic_target.c`.
3. Build the binary and verify binary size fits Sector 0.
4. Flash and verify with CH341 over I2C.
