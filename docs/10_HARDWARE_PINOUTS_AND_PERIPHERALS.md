# Hardware Pinouts, Peripherals & Interfacing Guide
## IMU-Based Indoor Navigation System with Sensor Fusion

---

## 1. Document Scope & Overview

This engineering reference provides the definitive physical, electrical, and register-level documentation for all hardware components, microcontrollers, communication buses, and external peripherals comprising the **IMU-Based Indoor Navigation System**.

The platform is partitioned into two physically decoupled embedded nodes communicating over an RF link:
1. **Handheld Navigation Node:** Built on the **Espressif ESP32-WROOM-32D**, interfaced to an **InvenSense MPU-6050 6-DOF IMU** via I2C Standard-Mode ($100\text{ kHz}$, crosstalk-hardened) and a `240×320` **ST7789** SPI DMA display (`20 MHz`), executing 200 Hz Madgwick AHRS, hysteresis ZUPT, 2D planar dead-reckoning, and streaming **52-byte v2 frames at 20 Hz** via onboard **Bluetooth Classic 2.1+EDR SPP**.
2. **Base Telemetry & Analysis Node:** Built on the **STMicroelectronics STM32F446RE Nucleo-64**, interfaced to an **HC-05 Bluetooth Classic module** via `UART4` ($38,400\text{ bps}$, register-level interrupt driven), decoding 52B v2 CRC-8 telemetry, printing 1 Hz dashboards or `rx_ms`-timestamped 20 Hz CSV streams over ST-Link `USART2`, and relaying remote commands (`t`/`e`/`p`/`r`).

```

┌────────────────────────────────────────────────────────────────────────────────────────┐
│                                SYSTEM HARDWARE TOPOLOGY                                │
└────────────────────────────────────────────────────────────────────────────────────────┘

    [HANDHELD SENSOR NODE]                                [NAVIGATION PROCESSING NODE]
 ┌───────────────────────────┐                         ┌────────────────────────────────┐
 │     ESP32-WROOM-32        │                         │      STM32F446RE Nucleo-64     │
 │  (Dual-Core Xtensa LX6)   │                         │     (ARM Cortex-M4F @ 90MHz)   │
 │                           │                         │                                │
 │   GPIO 21 (SDA) ◄──────┐  │                         │  PA1 (UART4_RX) ◄──────────┐   │
 │   GPIO 22 (SCL) ◄────┐ │  │                         │  PA0 (UART4_TX) ─────────┐ │   │
 │   GPIO 18/23/5 (SPI)─┼─┼──► ST7789 LCD (20 MHz DMA) │  PA4 (LATENCY)  ──► Trig │ │   │
 │   GPIO 25/33/32      │ │  │  (DC / RST / BLK)       │  PC13 (B1 TARE) ◄── Blue │ │   │
 │   GPIO 26 (SW1) ◄──┐ │ │  │                         │  PA5 (LD2 LED)  ──► Grn  │ │   │
 │   GPIO 14 (LED) ──►│ │ │  │                         │  PA2 (VCP_TX)   ──► PC   │ │   │
 │   GPIO 27 (TRIG)──►│ │ │  │                         │  PA3 (VCP_RX)   ◄── PC   │ │   │
 └─────────┬──────────┴─┼─┼──┘                         └───────────────┬──────────┼─┼───┘
           │            │ │                                            │          │ │
      2.4 GHz RF        │ │ I2C Bus                                    │          │ │ UART
    Bluetooth SPP       │ │ (100 kHz)                                  │          │ │ (38400)
           │            │ │                                            │          │ │
           ▼            │ │                                            ▼          │ │
 ┌───────────────────┐  │ │                                  ┌──────────────────┐ │ │
 │ Bluetooth Classic │  │ │                                  │ HC-05 Slave Node │ │ │
 │ RFCOMM Stream     │  │ │                                  │  (ZS-040 Module) │ │ │
 │ 20 Hz 52B v2 Rate  │  │ │                                  │                  │ │ │
 └─────────┬─────────┘  │ │                                  │ TXD ─────────────┼─┘ │
           │            │ │                                  │ RXD ◄────────────┘   │
           │            │ │                                  │ VCC ◄── 5V Rail      │
           ▼            ▼ ▼                                  │ GND ◄── Common GND   │
     (Paired with)   ┌─────────────┐                         └──────────────────┘
     HC-05 Module    │  MPU-6050   │
                     │  (GY-521)   │
                     │ 6-DOF IMU   │
                     └─────────────┘
```

---

## 2. Hardware Bill of Materials (BOM) & Specifications

| # | Subsystem / Component | Manufacturer / Part # | Functional Role in System | Key Operational Parameters |
|---|---|---|---|---|
| **1** | **Handheld Microcontroller** | Espressif `ESP32-WROOM-32D` (DevKit v1) | IMU burst sampling, Madgwick attitude estimation, gravity vector projection, ZUPT stationary detection, Bluetooth SPP master | Dual Tensilica Xtensa LX6 @ $240\text{ MHz}$, $520\text{ KB}$ SRAM, $4\text{ MB}$ SPI Flash, $3.3\text{V}$ CMOS IO. |
| **2** | **Primary Navigation MCU** | STMicroelectronics `NUCLEO-F446RE` | Zero-copy UART stream parsing, sliding-window CRC-8 validation, kinematic double integration, zero-velocity updating (ZUPT) | ARM Cortex-M4F with FPU @ $90\text{ MHz}$ ($180\text{ MHz}$ max), $512\text{ KB}$ Flash, $128\text{ KB}$ SRAM, 3x USART, 2x UART. |
| **3** | **Inertial Measurement Unit** | InvenSense `MPU-6050` (GY-521 Breakout) | Dynamic linear acceleration & angular rate sensing | 3-axis gyro ($\pm 500^\circ/\text{s}$, $65.5\text{ LSB/dps}$), 3-axis accel ($\pm 2\text{g}$), 16-bit ADCs, $42\text{ Hz}$ DLPF, I2C ($100\text{ kHz}$). |
| **4** | **Wireless Transceiver** | HC-05 / Itead Studio (ZS-040 Baseboard) | Transparent RFCOMM Bluetooth slave receiving binary frames from ESP32, routing to STM32 UART | Bluetooth 2.1+EDR, $2.4\text{ GHz}$ ISM band, CSR BC417 chip, 38,400 baud default transparent SPP UART. |
| **5** | **User Controls & Triggers** | Tactile Push Buttons & 0805 LEDs | Mode toggles (Tare, Reset) and oscilloscope/logic analyzer timing markers | Active-low debounced inputs with pull-ups, active-high visual status indicators. |
| **6** | **Interconnect & Power** | Solderless Breadboards & Solid-Core Wire | Power distribution rails, shared signal grounds, bus interconnects | Low-resistance star-ground wiring, $0.1\ \mu\text{F}$ bypass ceramic capacitors. |

---

## 3. Master System Interconnection Matrix

The following table documents every electrical connection in the dual-microcontroller setup, including logic levels, target physical pin numbers, and operational descriptions:

| Signal Function | Source Device & Pin | Target Device & Pin | Protocol / Signal Standard | Direction | Electrical Domain | Firmware Identifier / Symbol |
|---|---|---|---|---|---|---|
| **I2C Serial Clock** | ESP32 `GPIO 22` | MPU-6050 `SCL` | I2C Standard-Mode ($100\text{ kHz}$) | ESP32 $\rightarrow$ MPU | 3.3V Open-Drain ($4.7\text{ k}\Omega$ pull-up) | `Wire` (`IMU_SCL_PIN=22`) |
| **I2C Serial Data** | ESP32 `GPIO 21` | MPU-6050 `SDA` | I2C Standard-Mode ($100\text{ kHz}$) | Bi-directional | 3.3V Open-Drain ($4.7\text{ k}\Omega$ pull-up) | `Wire` (`IMU_SDA_PIN=21`) |
| **IMU Power Supply** | ESP32 `3V3` Pin | MPU-6050 `VCC` | DC Regulated Power | ESP32 $\rightarrow$ MPU | 3.3V DC Rail ($\approx 3.9\text{ mA}$) | Direct 3.3V rail |
| **IMU Ground** | ESP32 `GND` Pin | MPU-6050 `GND` | Power Return / Ground | Common | $0\text{V}$ Reference | Ground Plane |
| **IMU Address Select**| MPU-6050 `AD0` | MPU-6050 `GND` | Static Bias | Fixed Level | Tied to GND ($0\text{V}$) | Selects I2C Address `0x68` |
| **ESP32 Push Button** | Push Button SW1 | ESP32 `GPIO 26` | Discrete Digital Input | SW1 $\rightarrow$ ESP32 | 3.3V Logic (Internal Pull-Up) | `BUTTON_PIN` (Active LOW) |
| **ESP32 Status LED** | ESP32 `GPIO 14` | LED Anode (via $330\ \Omega$) | Push-Pull Output | ESP32 $\rightarrow$ LED | 3.3V CMOS ($\approx 8\text{ mA}$) | `STATUS_LED` (Active HIGH) |
| **ESP32 $\leftrightarrow$ ST7789** | `GPIO 18 / 23 / 5` | ST7789 `SCK / MOSI / CS` | VSPI (`SPI3_HOST`, 20 MHz) | ESP32 $\rightarrow$ LCD | 3.3V CMOS DMA | `TFT_SCK/MOSI/CS_PIN` |
| **ESP32 $\leftrightarrow$ ST7789 Ctrl** | `GPIO 25 / 33 / 32` | ST7789 `DC / RST / BLK` | Discrete Digital Control | ESP32 $\rightarrow$ LCD | 3.3V CMOS | `TFT_DC/RST/BLK_PIN` |
| **ESP32 Scope Trigger**| ESP32 `GPIO 27` | Logic Analyzer Ch 0 | High-Speed Digital Pulse | ESP32 $\rightarrow$ Analyzer | 3.3V Push-Pull (active loop window) | `TRIGGER_PIN` |
| **Wireless Link** | ESP32 Baseband Radio | HC-05 Internal Antenna | 2.4 GHz Bluetooth 2.1+EDR | ESP32 $\leftrightarrow$ HC-05 | RF ($+4\text{ dBm}$ EIRP) | `BluetoothSerial SerialBT` |
| **HC-05 Serial TX** | HC-05 `TXD` Pin | STM32 `PA1` (Morpho CN7-30) | Asynchronous Serial UART | HC-05 $\rightarrow$ STM32 | 3.3V CMOS ($38,400\text{ bps}$, 8N1)| `UART4_RX` (`GPIO_AF8_UART4`) |
| **HC-05 Serial RX** | STM32 `PA0` (Morpho CN7-28) | HC-05 `RXD` Pin | Asynchronous Serial UART | STM32 $\rightarrow$ HC-05 | 3.3V CMOS ($38,400\text{ bps}$, 8N1)| `UART4_TX` (`GPIO_AF8_UART4`) |
| **HC-05 Power Supply**| STM32 `5V` (CN6-5 / CN7-18)| HC-05 `VCC` Pin | DC Power Rail | STM32 $\rightarrow$ HC-05 | 5.0V DC Rail ($\approx 40\text{ mA}$) | Powered from USB VBUS |
| **HC-05 Ground** | STM32 `GND` (CN6-6,7) | HC-05 `GND` Pin | Power Return / Ground | Common | $0\text{V}$ Reference | Ground Plane |
| **STM32 Latency Marker**| STM32 `PA4` (Morpho CN7-32)| Logic Analyzer Ch 1 | High-Speed Digital Pulse | STM32 $\rightarrow$ Analyzer | 3.3V Push-Pull | `LATENCY_MARKER_Pin` |
| **STM32 User Button** | Onboard Button B1 | STM32 `PC13` | Discrete Digital Input | B1 $\rightarrow$ STM32 | 3.3V Logic (External Filter) | `B1_Pin` (Active LOW) |
| **STM32 User LED** | STM32 `PA5` | Onboard Green LED LD2 | Push-Pull Output | STM32 $\rightarrow$ LED | 3.3V CMOS | `LD2_Pin` |
| **Host Telemetry TX** | STM32 `PA2` (Internal) | ST-Link Virtual COM Port | Asynchronous Serial UART | STM32 $\rightarrow$ PC | 3.3V CMOS ($115,200\text{ bps}$, 8N1)| `USART2_TX` (`GPIO_AF7_USART2`)|
| **Host Command RX** | ST-Link Virtual COM Port | STM32 `PA3` (Internal) | Asynchronous Serial UART | PC $\rightarrow$ STM32 | 3.3V CMOS ($115,200\text{ bps}$, 8N1)| `USART2_RX` (`GPIO_AF7_USART2`)|

---

## 4. Microcontroller Pinout Diagrams & Header Mapping

### 4.1 ESP32-WROOM-32 DevKit v1 Pinout Architecture

The ESP32 DevKit exposes two 15-pin headers (30-pin package) or 19-pin headers (38-pin package). Our implementation utilizes only verified general-purpose I/O lines that avoid boot-strapping conflicts:

```
                          ┌──────────────────────────┐
                          │     ESP32 DEVKIT V1      │
                          │        TOP VIEW          │
                     EN  ─┤ [ ]                  [ ] ├─  GPIO 23  ──► ST7789 MOSI (VSPI)
                GPI 36   ─┤ [ ]                  [ ] ├─  GPIO 22  ◄── MPU-6050 SCL (I2C Clock)
                GPI 39   ─┤ [ ]                  [ ] ├─  GPIO 1   (TX0 / Programming)
                GPI 34   ─┤ [ ] (Opt DRDY INT)   [ ] ├─  GPIO 3   (RX0 / Programming)
                GPI 35   ─┤ [ ]                  [ ] ├─  GPIO 21  ◄── MPU-6050 SDA (I2C Data)
   ST7789 BLK──► GPIO 32 ─┤ [X]                  [ ] ├─  GPIO 19
   ST7789 RST──► GPIO 33 ─┤ [X]                  [X] ├─  GPIO 18  ──► ST7789 SCK (VSPI)
   ST7789 DC ──► GPIO 25 ─┤ [X]                  [X] ├─  GPIO 5   ──► ST7789 CS  (VSPI)
   Push SW1  ──► GPIO 26 ─┤ [X]                  [ ] ├─  GPIO 17
   Scope Trig──► GPIO 27 ─┤ [X]                  [ ] ├─  GPIO 16
   Status LED──► GPIO 14 ─┤ [X]                  [ ] ├─  GPIO 4
                 GPIO 12 ─┤ [ ] (Strapping Pin!) [ ] ├─  GPIO 0   (BOOT Button)
                 GPIO 13 ─┤ [ ]                  [ ] ├─  GPIO 2   (Onboard Blue LED)
                 GPIO 9  ─┤ [ ] (Internal Flash) [ ] ├─  GPIO 15  (Strapping Pin!)
                 GPIO 10 ─┤ [ ] (Internal Flash) [ ] ├─  GPIO 8   (Internal Flash)
                 GPIO 11 ─┤ [ ] (Internal Flash) [ ] ├─  GPIO 7   (Internal Flash)
                 VIN (5V)─┤ [ ]                  [ ] ├─  GPIO 6   (Internal Flash)
                 GND     ─┤ [X]                  [X] ├─  GND      ◄── Common System GND
                 3V3     ─┤ [X]                  [ ] ├─  3V3      ◄── MPU-6050 VCC Supply
                          └──────────────────────────┘
```

#### Detailed Pin Analysis for ESP32:

1. **`GPIO 21` (I2C SDA) & `GPIO 22` (I2C SCL):**
   * Primary hardware I2C0 peripheral connected to MPU-6050 (`0x68`), lowered from `400 kHz` to **`100 kHz` Standard-Mode** with `Wire.setTimeOut(10)` and burst integrity validation (`TEMP_OUT` + all-zero checks) because adjacent `GPIO 23` (`20 MHz` SPI `MOSI`) crosstalk caused bus glitches on breadboard jumpers.
2. **`GPIO 18` (SCK), `GPIO 23` (MOSI), `GPIO 5` (CS), `GPIO 25` (DC), `GPIO 33` (RST), `GPIO 32` (BLK) — ST7789 240×320 SPI DMA:**
   * Native `SPI3_HOST` (`VSPI`) IOMUX pins driven at **`20 MHz`** (reliable over breadboard jumpers without white-screen corruption observed at 40 MHz).
   * Note: Disconnect LCD `VCC`/`LED` during USB firmware upload if display power loads the ESP32 supply rail.
3. **`GPIO 26` (User Push Button SW1):**
   * Configured as `INPUT_PULLUP` (Active LOW): `1x Click` = Tare, `2x Click` = LCD Page Toggle, `Hold > 1s` = Pause/Resume.
4. **`GPIO 14` (Status LED):**
   * Driven by `vLedTask` (Core 1, Priority 3, `50 Hz`) via a $330\ \Omega$ resistor: Settling (`400 ms` blink), Calibrating (`75 ms` blink), Pause (`500 ms` blink), Active (solid ON; brief OFF on `SW1` press).
5. **`GPIO 27` (Logic Analyzer Loop Trigger):**
   * Relocated from `GPIO 18` (now VSPI `SCK`) to **`GPIO 27`** (`TRIGGER_PIN`). Pulses `HIGH` across each 200 Hz IMU+NavEngine iteration.

> [!CAUTION]
> **Engineering Warning — ESP32 Strapping Pins:**
> `GPIO 0`, `GPIO 2`, `GPIO 12`, and `GPIO 15` are hardware strapping pins sampled by the internal ROM bootloader during power-on reset. 
> * Pulling `GPIO 12` `HIGH` during boot forces the internal flash voltage to $1.8\text{V}$ instead of $3.3\text{V}$, resulting in immediate flash corruption and boot loops (`brownout detector triggered`).
> * Pulling `GPIO 0` `LOW` forces the chip into UART download flashing mode.
> * For this reason, all sensors, buttons, and debug outputs were deliberately mapped to non-strapping pins (`GPIO 14, 18, 21, 22, 26`).

---

### 4.2 STM32F446RE Nucleo-64 Pinout & Peripheral Mapping

The STM32F446RE Nucleo-64 board provides two distinct connector types:
1. **Arduino Uno V3 Headers (Inner Headers: CN5, CN6, CN8, CN9):** Compatible with standard shields.
2. **ST Morpho Headers (Outer Dual-Row Headers: CN7 and CN10):** Expose all 64 pins of the STM32F446RE LQFP64 package.

```
                         STM32 NUCLEO-F446RE EXPANSION HEADERS
                       
                    LEFT HEADERS                           RIGHT HEADERS
                CN7 (Morpho)   CN6 (Power)             CN5 (Power)   CN10 (Morpho)
               ┌────────────┐ ┌───────────┐           ┌───────────┐ ┌────────────┐
       PC10 ───┤ 1        2 ├──   VIN     │           │   D15/PB8 ├──┤ 1        2 ├─── PC9
       PC11 ───┤ 3        4 ├──   GND     │           │   D14/PB9 ├──┤ 3        4 ├─── PC8
       PC12 ───┤ 5        6 ├──   GND     │           │      AVDD ├──┤ 5        6 ├─── PB10
       PD2  ───┤ 7        8 ├──   5V  ◄───┼─[5V Rail]─┼──►    GND ├──┤ 7        8 ├─── PB4
       VDD  ───┤ 9       10 ├──   3V3     │ (HC05 VCC)│    D13/PA5├──┤ 9       10 ├─── PB5
       E5V  ───┤ 11      12 ├──   RESET   │           │    D12/PA6├──┤ 11  [X] 12 ├─── PA5 (LD2 LED)
       GND  ───┤ 13      14 ├──   IOREF   │           │    D11/PA7├──┤ 13      14 ├─── PA6
       BOOT0───┤ 15      16 ├──   NC      │           │    D10/PB6├──┤ 15      16 ├─── PA7
       NC   ───┤ 17      18 ├──           │           │     D9/PC7├──┤ 17      18 ├─── PB6
       NC   ───┤ 19      20 ├──   CN8     │           │     D8/PA9├──┤ 19      20 ├─── PC7
   B1 ◄─ PC13 ─┤ 23 [X]  22 ├──  (Analog) │           │     D7/PA8├──┤ 21      22 ├─── PA9
       PC14 ───┤ 25      24 ├──   A0 ◄────┼───────────┼──►  D6/PB10├──┤ 23      24 ├─── PA8
       PC15 ───┤ 27      26 ├──   A1 ◄────┼───────────┼──►   D5/PB4├──┤ 25      26 ├─── PB10
   HC ◄─ PA0 ──┤ 28 [X]  30 ├──   A2 ◄────┼───────────┼──►   D4/PB5├──┤ 27      28 ├─── PB4
   HC ◄─ PA1 ──┤ 30 [X]  32 ├──   A3      │           │    D3/PB3├──┤ 29      30 ├─── PB5
  TRIG◄─ PA4 ──┤ 32 [X]  34 ├──   A4      │           │    D2/PA10├──┤ 31      32 ├─── PB3
       PC1  ───┤ 36      38 ├──   A5      │           │     D1/PA2├──┤ 35 [X]  34 ├─── PA2 (VCP TX)
       PC0  ───┤ 38      40 ├──           │           │     D0/PA3├──┤ 37 [X]  36 ├─── PA3 (VCP RX)
               └────────────┘ └───────────┘           └───────────┘ └────────────┘
```

#### Detailed Pin Analysis for STM32:

1. **`PA1` (Morpho CN7-30 / Arduino A1) — `UART4_RX`:**
   * Alternate Function: `GPIO_AF8_UART4`.
   * Receives asynchronous serial data transmitted from the HC-05 `TXD` pin.
   * Configured as input with internal pull-up (`GPIO_PULLUP`).
   * Triggers the `UART4_IRQHandler` on every received byte (`RXNE` interrupt).
2. **`PA0` (Morpho CN7-28 / Arduino A0) — `UART4_TX`:**
   * Alternate Function: `GPIO_AF8_UART4`.
   * Transmits serial commands or handshakes to HC-05 `RXD`.
   * Configured as Alternate Function Push-Pull (`GPIO_MODE_AF_PP`), high-speed slew rate.
3. **`PA2` (Morpho CN10-35) — `USART2_TX` (ST-Link Virtual COM Port):**
   * Alternate Function: `GPIO_AF7_USART2`.
   * Hardwired through the Nucleo PCB to the onboard ST-LINK/V2-1 debug processor.
   * Transmits human-readable telemetry, diagnostics, and formatted floating-point navigation states to the host PC at $115,200\text{ bps}$.
4. **`PA3` (Morpho CN10-37) — `USART2_RX` (ST-Link Virtual COM Port):**
   * Alternate Function: `GPIO_AF7_USART2`.
   * Receives real-time user keystrokes from the PC serial console (e.g. `'t'` for origin tare, `'e'` for navigation enable/disable).
   * Monitored via `PC_UART_IRQHandler` into a $256\text{-byte}$ circular buffer.
5. **`PA4` (Morpho CN7-32 / Arduino A2) — `LATENCY_MARKER`:**
   * Configured as `GPIO_MODE_OUTPUT_PP`, Very High Frequency (`GPIO_SPEED_FREQ_VERY_HIGH`).
   * Pulses `HIGH` inside `main.c` immediately after each valid `52-byte` v2 packet passes `version == 0x02` and CRC-8 validation.
6. **`PC13` (Morpho CN7-23) — User Button B1 (Blue):**
   * Connected to the onboard blue push button with external RC debouncing (`GPIO_MODE_IT_FALLING`).
   * Single click sends remote Tare (`'t'`) over HC-05 to ESP32; Hold `>1s` sends Pause/Resume (`'e'`); Double click resets local parser/UART stats and sends `'r'`.
7. **`PA5` (Morpho CN10-11 / Arduino D13) — User LED LD2 (Green):**
   * Onboard green indicator LED configured as `GPIO_Output` (`LD2_Pin`).
   * Blinks rapidly (`100 ms`) while live HC-05 packets are arriving, or slowly (`500 ms`) when waiting for link.

---

## 5. Peripheral Architecture & Register-Level Configuration

### 5.1 STM32 Clock Tree & Bus Distribution Architecture

The STM32F446RE operates from an $8\text{ MHz}$ high-stability clock source bypassed from the ST-Link MCO (Master Clock Output). The internal Phase-Locked Loop (PLL) synthesizes the system and peripheral clocks:

```
  [ 8 MHz HSE Clock ]
          │
          ▼  / PLLM (4)
     [ 2 MHz ]
          │
          ▼  * PLLN (180)
    [ 360 MHz VCO ]
          │
          ├─────────────────────────────────────────────────┐
          ▼  / PLLP (4)                                     ▼  / PLLQ (2)
   [ 90 MHz SYSCLK ]                                  [ 180 MHz PLL48CLK ]
          │
          ▼  / HPRE (1)
    [ 90 MHz HCLK (Core, AHB1, AHB2, SRAM, DMA) ]
          │
          ├───────────────────────────────┐
          ▼  / PPRE1 (2)                  ▼  / PPRE2 (1)
   [ 45 MHz APB1 Bus ]             [ 90 MHz APB2 Bus ]
   ├── UART4   (Peripheral)        ├── USART1, USART6
   ├── USART2  (Peripheral)        ├── SPI1, SPI4
   ├── TIM2    (Timer x2 = 90MHz)  └── ADC1, ADC2, ADC3
   └── I2C1, I2C2, I2C3
```

#### Bus Clock Derivation Equations:
$$\text{VCO}_{\text{IN}} = \frac{f_{\text{HSE}}}{\text{PLLM}} = \frac{8\,000\,000}{4} = 2\,000\,000\text{ Hz} \quad (2\text{ MHz})$$

$$f_{\text{VCO}} = \text{VCO}_{\text{IN}} \times \text{PLLN} = 2\,000\,000 \times 180 = 360\,000\,000\text{ Hz} \quad (360\text{ MHz})$$

$$f_{\text{SYSCLK}} = \frac{f_{\text{VCO}}}{\text{PLLP}} = \frac{360\,000\,000}{4} = 90\,000\,000\text{ Hz} \quad (90\text{ MHz})$$

$$f_{\text{PCLK1}} (\text{APB1}) = \frac{f_{\text{HCLK}}}{\text{PPRE1}} = \frac{90\,000\,000}{2} = 45\,000\,000\text{ Hz} \quad (45\text{ MHz})$$

$$f_{\text{PCLK2}} (\text{APB2}) = \frac{f_{\text{HCLK}}}{\text{PPRE2}} = \frac{90\,000\,000}{1} = 90\,000\,000\text{ Hz} \quad (90\text{ MHz})$$

---

### 5.2 STM32 `UART4` Configuration & Baud Rate Register Math

`UART4` resides on the **APB1 peripheral bus** running at $f_{\text{PCLK1}} = 45\text{ MHz}$.

The STM32 Baud Rate Register (`BRR`) determines the division factor:
$$\text{USARTDIV} = \frac{f_{\text{PCLK1}}}{16 \times \text{BaudRate}} \quad (\text{with } 16\times \text{ oversampling})$$

For the HC-05 default baud rate of $38,400\text{ bps}$:
$$\text{USARTDIV} = \frac{45\,000\,000}{16 \times 38\,400} = \frac{45\,000\,000}{614\,400} \approx 73.2421875$$

Breaking into Mantissa and Fraction:
$$\text{DIV\_Mantissa} = \lfloor 73.2421875 \rfloor = 73 = 0\text{x}49$$

$$\text{DIV\_Fraction} = \text{round}(0.2421875 \times 16) = \text{round}(3.875) = 4 = 0\text{x}4$$

$$\text{UART4->BRR} = (\text{DIV\_Mantissa} \ll 4) \,|\, \text{DIV\_Fraction} = (0\text{x}49 \ll 4) \,|\, 0\text{x}4 = 0\text{x}0494$$

#### Real Baud Rate and Timing Error:
$$\text{Baud}_{\text{Actual}} = \frac{45\,000\,000}{16 \times (73 + \frac{4}{16})} = \frac{45\,000\,000}{16 \times 73.25} = \frac{45\,000\,000}{1172} \approx 38\,395.90\text{ bps}$$

$$\text{Error} = \frac{38\,395.90 - 38\,400}{38\,400} \times 100\% = -0.0106\%$$

An error of **$-0.01\%$** is well within the acceptable $\pm 2.5\%$ UART asynchronous margin, guaranteeing zero bit-drift across packet frames.

#### Register-Level Interrupt Configuration:
In `Core/Src/hc05_uart.c`:
```c
/* Enable RXNE (Receive Data Register Not Empty) interrupt directly */
__HAL_UART_ENABLE_IT(&huart4, UART_IT_RXNE);

/* NVIC Priority Configuration: Priority 1, Subpriority 0 */
HAL_NVIC_SetPriority(UART4_IRQn, 1, 0);
HAL_NVIC_EnableIRQ(UART4_IRQn);
```

---

### 5.3 STM32 `USART2` Configuration (ST-Link Virtual COM Port)

`USART2` also resides on the APB1 bus ($f_{\text{PCLK1}} = 45\text{ MHz}$) and runs at $115,200\text{ bps}$:
$$\text{USARTDIV} = \frac{45\,000\,000}{16 \times 115\,200} = \frac{45\,000\,000}{1\,843\,200} \approx 24.4140625$$

$$\text{DIV\_Mantissa} = 24 = 0\text{x}18$$

$$\text{DIV\_Fraction} = \text{round}(0.4140625 \times 16) = \text{round}(6.625) = 7 = 0\text{x}7$$

$$\text{USART2->BRR} = (0\text{x}18 \ll 4) \,|\, 0\text{x}7 = 0\text{x}0187$$

$$\text{Baud}_{\text{Actual}} = \frac{45\,000\,000}{16 \times 24.4375} = \frac{45\,000\,000}{391} \approx 115\,089.51\text{ bps} \quad (\text{Error} = -0.096\%)$$

---

### 5.4 ESP32 Hardware I2C0 Controller Details

The ESP32 I2C peripheral is configured in master mode communicating with the MPU-6050:
* **Peripheral Instance:** `I2C_NUM_0` (`Wire`, `Wire.setTimeOut(10)`)
* **Active Bus Speed:** $100\text{ kHz}$ Standard-Mode ($T_{\text{SCL}} = 10.0\ \mu\text{s}$), lowered from $400\text{ kHz}$ for breadboard `GPIO 23` SPI crosstalk immunity (`walking_2.txt` Boot 3 achieved **`0` I2C errors @ `200.0 Hz`** at $100\text{ kHz}$; custom PCB layout targets restoring $400\text{ kHz}$ Fast-Mode).
* **Addressing:** 7-bit addressing, target address `0x68` (`0b1101000`)
* **Burst Read Sequence:** 14 contiguous bytes read in a single I2C transaction starting at register `0x3B` (`ACCEL_XOUT_H`):
  ```text
  Byte 0..1:   ACCEL_XOUT_H / ACCEL_XOUT_L
  Byte 2..3:   ACCEL_YOUT_H / ACCEL_YOUT_L
  Byte 4..5:   ACCEL_ZOUT_H / ACCEL_ZOUT_L
  Byte 6..7:   TEMP_OUT_H   / TEMP_OUT_L
  Byte 8..9:   GYRO_XOUT_H  / GYRO_XOUT_L
  Byte 10..11: GYRO_YOUT_H  / GYRO_YOUT_L
  Byte 12..13: GYRO_ZOUT_H  / GYRO_ZOUT_L
  ```
* **Transaction Duration ($100\text{ kHz}$ Standard-Mode):**
  $$\text{Bits} = 1\text{ (Start)} + 8\text{ (Addr+W)} + 1\text{ (ACK)} + 8\text{ (Reg)} + 1\text{ (ACK)} + 1\text{ (ReStart)} + 8\text{ (Addr+R)} + 1\text{ (ACK)} + [14 \times (8 + 1)] + 1\text{ (Stop)} = 155\text{ bits}$$
  $$T_{\text{Transaction}} \approx 155 \times 10.0\ \mu\text{s} \approx \mathbf{1.55\text{ ms}}$$
  At a $200\text{ Hz}$ loop rate ($5000\ \mu\text{s}$ period), the $100\text{ kHz}$ I2C transfer occupies $\approx 31\%$ of the $5\text{ ms}$ slot, still leaving $\approx 3.45\text{ ms}$ per cycle for Madgwick fusion, ZUPT, and 2D kinematics. (At $400\text{ kHz}$ on a PCB, $T_{\text{Transaction}}$ drops back to $\approx 387.5\ \mu\text{s}$.)

---

## 6. Electrical Interfacing & Signal Integrity

### 6.1 Logic Level Compatibility & Tolerance Analysis

One of the most critical aspects of mixed-microcontroller systems is voltage domain compatibility:

```
    [ESP32 / STM32 Domain]                              [HC-05 Domain]
        (3.3V CMOS)                                    (5V Base / 3.3V Core)
 ┌───────────────────────┐                           ┌────────────────────────┐
 │ STM32 PA0 (UART4_TX)  │──► 3.3V CMOS High ───────►│ HC-05 RXD (3.3V Logic) │  [SAFE]
 └───────────────────────┘    (VOH = 3.3V > VIH=2.0V)└────────────────────────┘
 ┌───────────────────────┐                           ┌────────────────────────┐
 │ STM32 PA1 (UART4_RX)  │◄── 3.3V CMOS High ◄───────│ HC-05 TXD (3.3V Output)│  [SAFE]
 └───────────────────────┘    (VOH = 3.3V > VIH=1.7V)└────────────────────────┘
```

1. **HC-05 Signal Levels:**
   * The HC-05 transceiver baseboard contains a Cambridge Silicon Radio BC417 chip whose native silicon operates at $3.3\text{V}$.
   * The breakout module's `TXD` pin emits pure **$3.3\text{V}$ CMOS levels** ($V_{OH} \approx 3.0\text{V} - 3.3\text{V}$). This is directly compatible with the STM32 `PA1` input.
   * The breakout module's `RXD` pin is connected directly to the BC417 UART input. While some baseboards lack a level shifter, STM32 `PA0` outputs $3.3\text{V}$, which matches the BC417 input rating without requiring a resistive voltage divider.
2. **5V Power Rail vs. 3.3V Logic Rail:**
   * The HC-05 board requires $5\text{V}$ connected to its `VCC` pin because it utilizes an onboard linear dropout regulator (typically an RT9193 or XC6206) to generate its clean $3.3\text{V}$ radio rail. Supplying $3.3\text{V}$ directly to `VCC` can cause RF dropouts when the LDO enters dropout voltage conditions.
   * The MPU-6050 (GY-521) breakout features an onboard 662K $3.3\text{V}$ regulator. However, connecting it to the ESP32 $3.3\text{V}$ rail provides stable operation because the regulator has a very low dropout voltage ($\approx 100\text{ mV}$ at $4\text{ mA}$).

---

### 6.2 I2C Bus Pull-Up Resistor Calculation

I2C lines are open-drain and rely on pull-up resistors to return the line to logic `HIGH`:

```
                           +3.3V Rail
                              │
                    ┌─────────┴─────────┐
                    │                   │
                   [Rp]                [Rp]
                    │                   │
  ESP32 GPIO 22 ────┼──────── SCL ──────┼──── MPU-6050 SCL
                    │                   │
  ESP32 GPIO 21 ────┼──────── SDA ──────┼──── MPU-6050 SDA
                    │                   │
                   ─┴─ Cbus            ─┴─ Cbus
```

#### Minimum Pull-Up Resistance ($R_{p(\min)}$):
Constrained by the sink current capability of the MPU-6050 open-drain output drivers ($I_{OL} = 3\text{ mA}$ max at $V_{OL} = 0.4\text{V}$):
$$R_{p(\min)} = \frac{V_{DD} - V_{OL}}{I_{OL}} = \frac{3.3\text{V} - 0.4\text{V}}{3\text{ mA}} = \frac{2.9\text{V}}{0.003\text{ A}} \approx 966.7\ \Omega$$

#### Maximum Pull-Up Resistance ($R_{p(\max)}$):
Constrained by the maximum allowable rise time for I2C Fast-Mode ($t_r = 300\text{ ns}$) and bus capacitance ($C_b \approx 50\text{ pF}$ for short breadboard jumpers):
$$t_r = 0.8473 \times R_p \times C_b$$

$$R_{p(\max)} = \frac{t_r}{0.8473 \times C_b} = \frac{300 \times 10^{-9}\text{ s}}{0.8473 \times 50 \times 10^{-12}\text{ F}} = \frac{300 \times 10^{-9}}{4.2365 \times 10^{-11}} \approx 7\,081\ \Omega \quad (7.08\text{ k}\Omega)$$

The GY-521 breakout includes **$4.7\text{ k}\Omega$ pull-up resistors** populated on the PCB. Because $967\ \Omega < 4.7\text{ k}\Omega < 7.08\text{ k}\Omega$, the bus achieves a rise time of:
$$t_r = 0.8473 \times 4700 \times 50 \times 10^{-12} \approx 199\text{ ns} \quad (< 300\text{ ns specification})$$

This confirms the physical bus parameters support $400\text{ kHz}$ Fast-Mode without distortion.

---

### 6.3 Power Distribution & Current Consumption Profile

```
┌──────────────────────────────────────────────────────────────────────────────────┐
│                           POWER DISTRIBUTION ARCHITECTURE                        │
└──────────────────────────────────────────────────────────────────────────────────┘

 [USB 5V Supply @ 500mA] ──────────┐
                                   ▼
                   ┌───────────────────────────────┐
                   │    ESP32 AMS1117-3.3 LDO      │
                   └───────────────┬───────────────┘
                                   │
               ┌───────────────────┴───────────────────┐
               ▼                                       ▼
     [ESP32 Base MCU]                        [MPU-6050 6-DOF IMU]
      Idle:  ~80 mA                           Typical: ~3.9 mA
      BT TX: ~240 mA Peak (RF Bursts)


 [ST-LINK USB 5V @ 500mA] ─────────┐
                                   ├───────────────────┐
                                   ▼                   ▼
                   ┌───────────────────────────┐ ┌───────────────┐
                   │   Nucleo LD39050 3.3V     │ │ HC-05 ZS-040  │
                   └─────────────┬─────────────┘ │ 3.3V Reg      │
                                 │               └───────┬───────┘
                                 ▼                       ▼
                     [STM32F446RE Processing]     [CSR BC417 RF]
                      Running @ 90MHz: ~45 mA      Pairing: ~35 mA
                      All peripherals: ~55 mA      Connected: ~12 mA
```

#### Ground Loop Prevention & Star-Ground Rules:
* **Common Ground Reference:** The ground of the HC-05 module must be tied directly to the STM32 ground rail. Without this shared reference, floating potential differences between the two power sources can corrupt serial data and cause parity or framing errors.
* **Decoupling Capacitors:** Place a $10\ \mu\text{F}$ tantalum or electrolytic capacitor in parallel with a $100\text{ nF}$ ceramic capacitor directly across the breadboard power rails adjacent to the MPU-6050 to suppress high-frequency noise induced by ESP32 Bluetooth RF transmissions.

---

## 7. Complete System Breadboard Wiring Guide

```
┌────────────────────────────────────────────────────────────────────────────────────────┐
│                          STEP-BY-STEP PHYSICAL WIRING HOOKUP                           │
└────────────────────────────────────────────────────────────────────────────────────────┘

 [1. Handheld Standalone Node (ESP32 + MPU-6050 + ST7789 + Controls)]
 ───────────────────────────────────────────────────────────────────────
   ESP32 Pin         Target Component & Pin          Wire Color Recommendation
   ─────────         ──────────────────────          ─────────────────────────
   3V3        ───►   MPU-6050 VCC / ST7789 VCC*      Red (*Use 5V for ST7789 if module has LDO)
   GND        ───►   MPU-6050 & ST7789 GND           Black
   GPIO 21    ───►   MPU-6050 SDA                    Green
   GPIO 22    ───►   MPU-6050 SCL                    Yellow
   GND        ───►   MPU-6050 AD0                    Black (Tied to GND -> 0x68)
   GPIO 18    ───►   ST7789 SCK (SCL)                Orange (VSPI SCK)
   GPIO 23    ───►   ST7789 MOSI (SDA)               Blue (VSPI MOSI)
   GPIO 5     ───►   ST7789 CS                       White (VSPI CS0)
   GPIO 25    ───►   ST7789 DC                       Gray
   GPIO 33    ───►   ST7789 RST                      Purple
   GPIO 32    ───►   ST7789 BLK                      Brown (Backlight Enable)
   GPIO 26    ───►   Tactile SW1 Pin 1               White (Other pin to GND)
   GPIO 14    ───►   330-Ohm Resistor ──► LED Anode  Orange (LED Cathode to GND)
   GPIO 27    ───►   Logic Analyzer Channel 0        Blue (200 Hz Loop Trigger)

 [2. Wireless Receiver & Analysis Bridge (STM32 Nucleo-64 + HC-05 + Host)]
 ─────────────────────────────────────────────────────────────────────────
   STM32 Pin         Target Component & Pin          Wire Color Recommendation
   ─────────         ──────────────────────          ─────────────────────────
   CN7-18 (5V)───►   HC-05 VCC                       Red
   CN7-20 (GND)──►   HC-05 GND                       Black
   CN7-28 (PA0)──►   HC-05 RXD                       Green (UART4_TX -> HC_RX)
   CN7-30 (PA1)◄──   HC-05 TXD                       Yellow (UART4_RX <- HC_TX)
   CN7-32 (PA4)──►   Logic Analyzer Channel 1        Blue (Packet Decoded Marker)
   CN7-23 (PC13)──   Onboard Blue Button B1          Internal PCB Trace (Remote Cmds)
   CN10-11(PA5)───   Onboard Green LED LD2           Internal PCB Trace (Link Heartbeat)
   USB Micro-B ──►   Host PC USB 2.0/3.0 Port        Standard Shielded USB Cable
```

---

## 8. Logic Analyzer 4-Channel Verification Setup

To verify packet reception, transport latency, and clock integrity, configure a 4-channel USB logic analyzer as follows:

```
 Channel 0 ──── ESP32 GPIO 27 (200 Hz IMU Loop Trigger)
 Channel 1 ──── STM32 PA4     (Packet Decoded Marker)
 Channel 2 ──── STM32 PA1     (UART4_RX Byte Stream)
 Channel 3 ──── ESP32 GPIO 22 (I2C Clock SCL)
```

```
           LOGIC ANALYZER TIMING CAPTURE & ROUND-TRIP LATENCY TRACE

 Ch 0: ESP32 Trig  ____┌─────┐_________________________________________________
                       │~550us│
                       └─────┘
                               ◄────────────── ~25 ms Latency ─────────────►
 Ch 2: UART4_RX    _________________________________________┌─┐─┌─┐─┌─┐─┌─┐____
                                                            │52-Byte v2 Bin│
                                                            └─┘─└─┘─└─┘─└─┘
 Ch 1: STM32 Marker________________________________________________________┌──┐_
                                                                           │  │
                                                                           └──┘
```

* **Channel 0 Rising Edge:** Marks each 200 Hz IMU + Madgwick + `NavEngine` iteration (`GPIO 27`).
* **Channel 2 Activity:** Captures the 52 asynchronous UART bytes arriving over the Bluetooth RF link at $38,400\text{ baud}$ (`~13.5 ms` wire time at 20 Hz).
* **Channel 1 Rising Edge:** Marks the instant the STM32 ISR and sliding-window parser validate the `0x02` version + CRC-8 checksum in `NavParser_ProcessByte()`.
* **Delta Measurement ($\Delta T$):** Measures wireless link + framing latency end-to-end.

---

## 9. Hardware Troubleshooting & Diagnostic Reference

| Symptom / Failure Mode | Root Electrical Cause | Diagnostic Test | Remediation Procedure |
|---|---|---|---|
| **ST7789 White Screen / Boot Upload Fail** | SPI clock too high over breadboard jumpers (`40 MHz`) or LCD rail loading ESP32 during upload | Screen stays solid white or `esptool` fails to sync | Keep `ST7789_SPI_FREQ_HZ` at `20 MHz` on `SPI3_HOST` (`VSPI`), and disconnect LCD `VCC`/`LED` while flashing. |
| **I2C Bus Lockup / SPI Crosstalk (`I2C Err` climbing, `Z = -9.9 m/s^2`)** | `GPIO 23` (`20 MHz` SPI `MOSI`) next to `GPIO 22` (`SCL`) coupling glitches into `400 kHz` I2C jumpers | STM32 `I2C Err` climbs 6–10/s and `[LIN-A] Z` spikes near `-9.9 m/s^2` | Lowered I2C to **`100 kHz`**, added `Wire.setTimeOut(10)` + `TEMP_OUT`/all-zero burst check in `mpu6050_imu.h`, and physically separate `21/22` wires from `18/23`. |
| **Garbage / Framing Errors on UART4** | Baud rate mismatch or ground reference missing | Inspect `UART4->SR` register: `FE` (Framing Error) or `NE` (Noise Error) bits set | Verify baud rate math ($38,400\text{ bps} \implies \text{BRR}=0\text{x}0494$); confirm common ground between HC-05 and Nucleo board. |
| **HC-05 Fails to Pair (Fast Blink Continuous)** | Device not configured as slave or incorrect PIN | HC-05 LED blinks rapidly ($5\text{ Hz}$) | Send `AT+ROLE=0` via serial terminal; verify pin is `"1234"` and MAC address matches `00:00:13:01:AF:06`. |
| **Brownout Reset on ESP32 During RF TX** | Current spike on $3.3\text{V}$ rail exceeds supply limit | Serial monitor outputs `Brownout detector was triggered` | Power ESP32 from a dedicated $5\text{V} \ge 1\text{A}$ supply; install a $100\ \mu\text{F}$ capacitor across power rails. |
| **Palm Calibration Drift (`Z = -1.2m`, `Yaw` creep)** | Holding device in hand during the 2s boot `CALIBRATING` window | `1g-Norm` skewed or steady Yaw drift while idle | Boot flat on a rigid table; motion gate in `esp32_nav_standalone.ino` restarts calibration if hand wobble is detected. |
| **No Virtual COM Port Output on PC** | Solder bridge SB62/SB63 missing or wrong COM baud rate | Host PC terminal shows blank screen | Confirm serial monitor is set to $115,200\text{ baud}$, 8N1; verify STM32 green ST-Link LED is active and drivers are loaded. |
