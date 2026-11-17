# Miniata Pinout & Hardware Mapping

- **MCU**: STM32H503KBU6 (Cortex-M33 @ 250 MHz, UFQFPN-32)
- **Motor Driver**: DRV8311HRRWR (**3x PWM hardware mode**; `MODE` pin Hi-Z)
- **Position Sensors**: 2 × MT6701QT (14-bit absolute, shared SSI bus)
- **Gear Reduction Ratio**: **21.1538461 : 1** ($\frac{275}{13}$)

---

## 1. Host Communication & Debug

| Signal | MCU Pin | Alternate Functions | Function / Role |
|---|---|---|---|
| `SCL` / `UART_TX` | **PB6** | I2C1_SCL / I3C1_SCL / **USART1_TX** | Host I2C clock or debug UART TX (115200) |
| `SDA` / `UART_RX` | **PB7** | I2C1_SDA / I3C1_SDA / **USART1_RX** | Host I2C data or debug UART RX (115200) |
| `SWDIO` | **PA13** | SWDIO | SWD debug data |
| `SWCLK` | **PA14** | SWCLK | SWD debug clock |
| `SWO` | **PB3** | TRACESWO / JTDO | Optional trace output |

> **Note**: PB6 and PB7 serve dual purposes: standard I2C/I3C target interface, or high-speed hardware UART (`USART1`, default 115200 baud).

---

## 2. Status Indicators

| Indicator | MCU Pin | Drive Type | Role |
|---|---|---|---|
| `LED_R` (Red) | **PC14** | GPIO (Active High) | Motor shaft encoder status / soft-PWM indicator |
| `LED_B` (Blue) | **PB8** | GPIO (Active High) | Output shaft encoder status / soft-PWM indicator |

---

## 3. Motor Driver (DRV8311HRRWR in 3x PWM Mode)

In 3x PWM Mode (`MODE` pin floating / Hi-Z), each half-bridge is driven by one PWM input (`INH_x`) while the corresponding `INL_x` pin serves as the active-high bridge enable (`EN_x`):
- `INL_x = 0`: Half-bridge output is Hi-Z (disabled)
- `INL_x = 1, INH_x = 0`: Half-bridge output is LOW (L)
- `INL_x = 1, INH_x = 1`: Half-bridge output is HIGH (H)

| Signal | MCU Pin | Function / Alternate Function | DRV8311 Role |
|---|---|---|---|
| `INH_A` | **PB5** | `TIM1_CH3` (AF1) | Phase A PWM Input |
| `INL_A` | **PB1** | GPIO Output | Phase A Bridge Enable (`EN_A`, active HIGH) |
| `INH_B` | **PA9** | `TIM1_CH2` (AF1) | Phase B PWM Input |
| `INL_B` | **PB0** | GPIO Output | Phase B Bridge Enable (`EN_B`, active HIGH) |
| `INH_C` | **PA8** | `TIM1_CH1` (AF1) | Phase C PWM Input |
| `INL_C` | **PA7** | GPIO Output | Phase C Bridge Enable (`EN_C`, active HIGH) |
| `SLEEP` | **PB15** | GPIO Output | Global Driver Sleep (`nSLEEP`: drive HIGH to wake up, LOW to sleep; dummy MOSI during SPI2 init) |

---

## 4. Current Sense & BEMF

### Phase Current Shunts
| Signal | MCU Pin | ADC Channel | Function |
|---|---|---|---|
| `CS_A` | **PA4** | ADC1_INP18 | Phase A low-side current sense amplifier output |
| `CS_B` | **PA5** | ADC1_INP19 | Phase B low-side current sense amplifier output |
| `CS_C` | **PA6** | ADC1_INP3 | Phase C low-side current sense amplifier output |

### Phase BEMF Sense (AM32-style zero-crossing circuit)
| Signal | MCU Pin | ADC Channel | Function |
|---|---|---|---|
| `COMMON` | **PA0** | ADC1_INP0 | Phase virtual neutral point comparator / reference |
| `PH_A` | **PA1** | ADC1_INP1 | Phase A voltage divider sense |
| `PH_B` | **PA2** | ADC1_INP14 | Phase B voltage divider sense |
| `PH_C` | **PA3** | ADC1_INP15 | Phase C voltage divider sense |

---

## 5. Dual Encoders (MT6701QT Shared SSI Bus)

| Signal | MCU Pin | Bus / Peripheral | Role |
|---|---|---|---|
| `CLK` | **PA12** | SPI2_SCK | Shared SSI clock line (8 MHz, SPI MODE 1) |
| `SDO` | **PA15** | SPI2_MISO | Shared SSI serial data output from encoders |
| `SS1` | **PA11** | GPIO (CS1) | Chip Select: **Motor Shaft Encoder** |
| `SS2` | **PC15** | GPIO (CS2) | Chip Select: **Servo Output Shaft Encoder** |

---

## 6. Gearbox Kinematics

* **Gear Reduction Ratio**: **`21.1538461 : 1`** ($\frac{275}{13} : 1$)
* **Rotation Direction**: Inverted ($\theta_{\text{out}} = -\frac{\theta_{\text{mot}}}{21.1538461} + \text{offset}$)
* **Motor Shaft Encoder (`SS1`)**: Commutation and velocity loop.
* **Output Shaft Encoder (`SS2`)**: True servo horn position and homing.
