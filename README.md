# IMU-Based Indoor Navigation System with Sensor Fusion
## Comprehensive Engineering Documentation & Learning Guide

Welcome to the engineering documentation and learning guide for the **IMU-Based Indoor Navigation System with Sensor Fusion**.

The active architecture runs a **standalone real-time navigation computer** on an **ESP32-WROOM-32D** (200 Hz MPU-6050 sampling, adaptive Madgwick AHRS, 200 Hz trapezoidal dead-reckoning + ZUPT, and a live 240×320 ST7789 SPI DMA trajectory display) paired with an optional **wireless HC-05 → STM32F446RE Nucleo-64** telemetry receiver and CSV analyzer for untethered battery testing.

> [!NOTE]
> Looking for the full timeline of how we built this from Day 1 (`Arduino Nano + 433 MHz` → `ESP32 SPP v1` → `ST7789 DMA` → `Standalone ESP32 + 52B v2 Wireless Telemetry`)? See [**Module 11: Project Evolution & Progress Log**](docs/11_PROJECT_EVOLUTION_AND_PROGRESS_LOG.md).

---

## 1. System High-Level Overview

Inertial navigation without external references (e.g., GPS, optical tracking, or UWB beacons) requires double integration of linear acceleration:
$$\mathbf{p}(t) = \mathbf{p}(0) + \int_{0}^{t} \mathbf{v}(\tau)\, d\tau = \mathbf{p}(0) + \int_{0}^{t} \left( \mathbf{v}(0) + \int_{0}^{\tau} \mathbf{a}(t')\, dt' \right) d\tau$$

Because residual acceleration bias drifts position quadratically ($p \propto \frac{1}{2} b_a t^2$), the system relies on **200 Hz quaternion attitude tracking**, **acceleration-gated Madgwick feedback**, and **Zero-Velocity Updates (ZUPT)** during pauses:

```mermaid
flowchart LR
    subgraph Handheld_Node["ESP32-WROOM-32D Standalone Node (Battery / USB)"]
        MPU["MPU-6050 IMU\n42 Hz DLPF | 200 Hz"] -- "I2C0 (21,22) @ 100 kHz" --> Core1["Core 1 (Pri 5, 200 Hz)\nMadgwick + NavEngine + ZUPT"]
        Core1 -- "portMUX Snapshot\n+ TrailSPSCQueue" --> Core0_UI["Core 0 (Pri 2, ~25 FPS)\nNavUI + Ping-Pong SPI DMA"]
        Core0_UI -- "SPI3_HOST (VSPI @ 20 MHz)" --> TFT["ST7789 240x320 LCD\n2D Map + Telemetry"]
        Core1 -- "portMUX Snapshot" --> Core0_BT["Core 0 (Pri 1, 20 Hz)\nBluetoothSerial Master"]
    end

    subgraph Wireless_Link["Wireless Bluetooth Classic SPP"]
        Core0_BT <-- "52-Byte v2 Binary (CRC-8)\n+ Remote Cmds (t/e/p/r)" --> HC05["HC-05 Slave\n00:00:13:01:AF:06"]
    end

    subgraph Base_Analyzer["STM32F446RE Debug & Analysis Bridge"]
        HC05 <-- "UART4 (PA0/PA1)\n38400 bps 8N1" --> ISR["UART4_IRQHandler\n512B Ring Buffer"]
        ISR --> Parser["52B v2 Sliding Parser\nCRC-8 + Seq Gap Check"]
        Parser -- "USART2 (PA2/PA3)\n115200 bps" --> PC["PC Serial Monitor\n1 Hz Dashboard / 20 Hz CSV ('c')"]
    end
```

---

## 2. Hardware Architecture & Pinout Reference

| Subsystem | Target Pin | Function / Description | Electrical Properties |
|---|---|---|---|
| **ESP32 ↔ MPU-6050** | `GPIO 21` / `GPIO 22` | I2C0 `SDA` / `SCL` (`0x68`) | 3.3 V Open-Drain, `100 kHz` (SPI-crosstalk safe) |
| **ESP32 ↔ ST7789 LCD** | `GPIO 18` / `23` / `5` | VSPI (`SPI3_HOST`) `SCK` / `MOSI` / `CS` | 3.3 V CMOS, 20 MHz DMA |
| **ESP32 ↔ ST7789 Ctrl** | `GPIO 25` / `33` / `32` | `DC` / `RST` / `BLK` (Backlight) | 3.3 V Push-Pull Output |
| **ESP32 User Control** | `GPIO 26` | Push Button `SW1` (1x Tare, 2x Page, Hold Pause) | Internal Pull-Up, Active LOW |
| **ESP32 Diagnostics** | `GPIO 14` / `GPIO 27` | Status LED / Scope Timing Trigger (`TRIGGER_PIN`) | 3.3 V Push-Pull |
| **ESP32 ↔ HC-05** | Internal BT Radio | Bluetooth 2.1+EDR SPP Master | MAC `00:00:13:01:AF:06`, PIN `1234` |
| **HC-05 ↔ STM32** | `PA0` (`A0`) / `PA1` (`A1`) | `UART4_TX` → `RXD` / `UART4_RX` ← `TXD` | 3.3 V UART (`38400` baud, 8N1) |
| **STM32 Indicators** | `PA5` (`LD2`) / `PA4` (`A2`) | Green Link LED / Packet Decode Marker | 3.3 V Push-Pull |
| **STM32 User Button** | `PC13` (`B1`) | Blue Button (1x Tare, 2x Reset, Hold Pause) | Active LOW, forwarded to ESP32 |
| **STM32 ↔ PC Host** | `PA2` / `PA3` | `USART2` ST-Link Virtual COM Port | `115200` baud (`'t'`, `'e'`, `'p'`, `'r'`, `'c'`) |

### User Controls (Onboard `SW1`, STM32 `B1`, and Serial / ST-Link Keys)
* **ESP32 `SW1` (`GPIO 26`):** `1x Click` = Tare Origin | `2x Click` = Toggle Navigation/Diagnostics LCD Page | `Hold > 1s` = Pause/Resume Integration.
* **STM32 `B1` (`PC13`):** Forwards remote `'t'` (`1x`), `'e'` (`Hold > 1s`), and `'r'` (`2x` + local stats reset) over HC-05 to ESP32.
* **PC Terminal (`115200` baud on ESP32 USB or STM32 ST-Link):** `'t'`/`'0'` = Tare, `'e'` = Pause/Resume, `'p'` = LCD Page Toggle, `'r'` = Reset Stats, and **`'c'`** (STM32 only) = Toggle between `1 Hz` Dashboard and `20 Hz` CSV Analysis Stream.

---

## 3. Division of Engineering Responsibilities

### A. ESP32-WROOM-32D Handheld Node ([esp32_nav_standalone](ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino))
* **Core 1 (`200 Hz`, Priority 5):** Verified contiguous 14-byte I2C0 burst read (`±2g`, `±500 dps` / `65.5 LSB/dps`, `100 kHz`, `42 Hz` DLPF, `Wire.setTimeOut(10)`, register readback verification, burst sanity checks), continuous stillness-gated 400-sample gyro bias & `1g` norm calibration, `lastSampleUs` anchored strictly to valid reads, IMU stale outage heartbeat (`NAV_STATUS_IMU_STALE`), acceleration-gated Madgwick AHRS, NWU DCM rotation + gravity removal, entry/exit hysteresis ZUPT detector (`4.5 °/s`, `0.45 m/s²`, `125 ms` enter / `35 ms` exit), **200 Hz 2D Planar integration** (`NAV_PLANAR_2D_MODE = 1` in [nav_engine.h](ardiuno/esp32_nav_standalone/nav_engine.h#L18)), and epoch-tagged `TrailSPSCQueue` updates.
* **Core 0 (`~25 FPS`, Priority 2):** `ST7789_DMA` ping-pong `15,360 B` strip blitter (`SPI3_HOST @ 20 MHz`), `224×160` 8-bit indexed 2D trajectory map (`NAV-2D`), cached dirty-string HUD with `STALE` warning badge, and atomic `SW1` controls.
* **Core 0 (`20 Hz`, Priority 1):** `vBtTelemetryTask` packs the **52-byte v2 frame** (`NavPacket_t`) with CRC-8 and transmits over Bluetooth SPP to HC-05 while forwarding incoming control bytes back to Core 1 via `cmdMux`.

### B. STM32F446RE Wireless Bridge & Analyzer ([Core/Src/main.c](Core/Src/main.c))
* Direct register-level `UART4` ISR ([hc05_uart.c](Core/Src/hc05_uart.c)) filling a `512-byte` ring buffer.
* Sliding-window 52-byte v2 frame parser ([nav_parser.c](Core/Src/nav_parser.c)) checking `0xAA` magic, `0x02` version (with dedicated `version_errors` tracking), CRC-8 (`0x07`), and reboot-safe idle sequence resync (`NavParser_ResetSequence`).
* Fixed-point `nano.specs`-safe formatting for `1 Hz` dashboards (`|STALE` badge) or `20 Hz` timestamped CSV logging (`rx_ms` column 1) over `USART2` (`115200` baud), with `4 KB` stack headroom (`_Min_Stack_Size = 0x1000`), CubeMX `USER CODE` guards, and checked remote command relay.

### C. Latest Field Validation Snapshot ([walking_2.txt](ardiuno/esp32_nav_standalone/walking_2.txt) vs. [walking.txt](ardiuno/esp32_nav_standalone/walking.txt))
* **Link & Protocol Stability:** `3,936` packets (`204,672 B`) with **`0` CRC errors, `0` version errors, `0` fake sequence Gaps** across ESP32 reboots (down from `306` fake gaps), and `0` UART4 hardware/overflow errors.
* **ZUPT, Planar Z & U-Turns:** Desk idle held **`24/24 s` (`100%`) `ZUPT` lock** (`0.000 m` drift vs `29` flickers previously), World `Z` stayed strictly **`0.000 m`**, and 180° U-turn yaw delta improved from `-156°..-160°` skew to **`170.5°–178.8°`** (`~1°` round-trip error in Boot 3).
* **I²C Health & Remaining Distance Gap:** Boot 3 (`t=162..205s`, Walks 6–8) ran with **`0` I²C errors at steady `200.0 Hz`** (`max dt = 5,042 µs`), whereas Boots 1–2 still saw breadboard stalls (`185` / `1,158` errors). Straight `4.00–4.20 m` walks measured `P2D = 1.52–3.02 m` (`Path = 2.19–3.38 m`; best Walk 8 `3.018 m / 3.380 m`) due to an initial `-0.12 m` to `-0.55 m` launch dip (`Pitch` shifting `+2.5°..+4.6°` under `effBeta` throttling) and single-scalar `1g-Norm` calibration (`14,683–14,696 LSB`) leaving per-axis accel bias unsubtracted (see [**Module 08**](docs/08_DEBUGGING_AND_VALIDATION.md) & [**Module 11**](docs/11_PROJECT_EVOLUTION_AND_PROGRESS_LOG.md)).

---

## 4. Master Table of Contents

This documentation suite is organized into 11 technical modules:

| Module | Technical Document | Core Focus Area | Key Engineering Knowledge Delivered |
| :---: | :--- | :--- | :--- |
| **01** | [**01_SYSTEM_ARCHITECTURE.md**](docs/01_SYSTEM_ARCHITECTURE.md) | **System Architecture & Data Journey** | Active standalone + wireless v2 pipeline, core mapping, timing trace, and implementation status matrix. |
| **02** | [**02_FIRMWARE_CODE_WALKTHROUGH.md**](docs/02_FIRMWARE_CODE_WALKTHROUGH.md) | **Function-by-Function Reference** | Deep walkthrough of `esp32_nav_standalone` drivers, `ST7789_DMA`, `NavEngine`, `NavUI`, and STM32 v2 bridge. |
| **03** | [**03_MATHEMATICS_AND_SENSOR_FUSION.md**](docs/03_MATHEMATICS_AND_SENSOR_FUSION.md) | **First-Principles Sensor Fusion & Math** | NWU coordinates, quaternions, Madgwick gradient descent, DCM rotation, and gravity removal. |
| **04** | [**04_NAVIGATION_AND_ZUPT.md**](docs/04_NAVIGATION_AND_ZUPT.md) | **Dead-Reckoning & Kinematics** | Trapezoidal velocity/position double integration, drift mechanics, ZUPT clamping, and deadband filtering. |
| **05** | [**05_REAL_TIME_SYSTEMS_AND_FREERTOS.md**](docs/05_REAL_TIME_SYSTEMS_AND_FREERTOS.md) | **Real-Time Embedded Systems** | FreeRTOS dual-core scheduling, priorities, `portMUX` snapshots, `TrailSPSCQueue`, and jitter control. |
| **06** | [**06_STM32_PROCESSING_AND_DATA_FLOW.md**](docs/06_STM32_PROCESSING_AND_DATA_FLOW.md) | **STM32 UART & Stream Parsing** | Register-level `UART4` ISR, 512B circular ring buffer, 52-byte v2 sliding-window parser, CRC-8, and CSV mode. |
| **07** | [**07_ENGINEERING_DECISIONS_AND_TRADEOFFS.md**](docs/07_ENGINEERING_DECISIONS_AND_TRADEOFFS.md) | **Design Choices & Trade-Offs** | Standalone + analyzer split, Madgwick vs EKF, 52-byte binary vs ASCII, SPI DMA at 20 MHz, and ZUPT trade-offs. |
| **08** | [**08_DEBUGGING_AND_VALIDATION.md**](docs/08_DEBUGGING_AND_VALIDATION.md) | **Practical Experiments & Debugging** | Step-by-step tabletop calibration, tilt/gravity checks, logic analyzer probes, and CSV analysis experiments. |
| **09** | [**09_GLOSSARY_AND_FORMULA_REFERENCE.md**](docs/09_GLOSSARY_AND_FORMULA_REFERENCE.md) | **Formulas & Terminology Reference** | Equations, units, 52-byte v2 packet memory map, status bitfields, and pinout quick-reference. |
| **10** | [**10_HARDWARE_PINOUTS_AND_PERIPHERALS.md**](docs/10_HARDWARE_PINOUTS_AND_PERIPHERALS.md) | **Hardware Pinouts & Peripherals Guide** | Complete BOM, ESP32 + ST7789 + HC-05 + STM32 pinouts, 90 MHz STM32 clocks, UART4 math, and wiring schematics. |
| **11** | [**11_PROJECT_EVOLUTION_AND_PROGRESS_LOG.md**](docs/11_PROJECT_EVOLUTION_AND_PROGRESS_LOG.md) | **Chronological Progress Tracker** | Complete build history from Day 1 (`Nano + 433 MHz`) through `esp32_spp_test`, `ST7789 DMA`, `esp32_nav_standalone`, and `52B v2`. |

---

## 5. How to Study This Documentation

```
[Phase 1: Big Picture]  ──> Start with 11_PROJECT_EVOLUTION_AND_PROGRESS_LOG.md & 01_SYSTEM_ARCHITECTURE.md
                             Understand how the architecture evolved and how the active pipeline runs.

[Phase 2: Code & Math]  ──> Study 02_FIRMWARE_CODE_WALKTHROUGH.md, 03_MATHEMATICS_AND_SENSOR_FUSION.md, & 04_NAVIGATION_AND_ZUPT.md
                             Trace every module from I2C registers and quaternions to 200 Hz kinematics and LCD rendering.

[Phase 3: Real-Time HW] ──> Study 05_REAL_TIME_SYSTEMS_AND_FREERTOS.md, 06_STM32_PROCESSING_AND_DATA_FLOW.md,
                             and 10_HARDWARE_PINOUTS_AND_PERIPHERALS.md
                             Master FreeRTOS priorities, SPI DMA ping-pong buffers, UART4 ISRs, and wiring.

[Phase 4: Defense]      ──> Study 07_ENGINEERING_DECISIONS_AND_TRADEOFFS.md & 08_DEBUGGING_AND_VALIDATION.md
                             Review trade-offs, hardware bug resolutions, and validation benchmarks.
```

---

## 6. Hardware Bench Prototype

| Handheld ESP32 + MPU-6050 + ST7789 (`ZUPT` Active) | Handheld Breadboard + UPS Battery Pack (`PAUSED`) |
| :---: | :---: |
| <img src="images/20261130_052008.jpg.jpeg" alt="ESP32 MPU-6050 ST7789 ZUPT screen" width="420"/> | <img src="images/20261130_051514.jpg.jpeg" alt="ESP32 standalone node with battery UPS" width="420"/> |
| *Live `NAV-2D` map (`X: +3.830 m, Y: +1.164 m, Z: +0.000 m, D: 5.146 m`, `25 FPS`) with green `ZUPT` lock* | *Untethered breadboard build with `HW-465ABC` UPS supply, `SW1` button (`GPIO 26`), and `200.0 Hz` IMU timing* |

| STM32F446RE Nucleo + HC-05 Receiver Bridge | Breadboard Power & Sensor Assembly View |
| :---: | :---: |
| <img src="images/20261130_051901.jpg.jpeg" alt="STM32F446RE Nucleo with HC-05 module" width="420"/> | <img src="images/20261130_051519.jpg.jpeg" alt="MPU-6050 and UPS module wiring close-up" width="420"/> |
| *STM32 Nucleo-64 (`MB1136`) wired to HC-05 (`UART4` `PA0/PA1` @ `38400` baud) for `20 Hz` wireless logging* | *GY-521 MPU-6050 (`GPIO 21/22`), ST7789 (`SPI3` `20 MHz`), and battery UPS board* |

---

## 7. Build & Flash Instructions

### A. ESP32 Handheld Node (`ardiuno/esp32_nav_standalone/`)
1. Open [esp32_nav_standalone.ino](ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino) in **Arduino IDE** (with `arduino-esp32` v3.x) or compile via `arduino-cli`:
   * **Board:** `ESP32 Dev Module` (`esp32:esp32:esp32`)
   * **Partition Scheme:** `Huge APP (3MB No OTA/1MB SPIFFS)` *(required for Bluetooth Classic SPP + ST7789)*
   ```bash
   arduino-cli compile --fqbn esp32:esp32:esp32:PartitionScheme=huge_app ardiuno/esp32_nav_standalone
   ```
2. If powered from USB while flashing, disconnect ST7789 `VCC`/`LED` temporarily if the display rails load the USB port.

### B. STM32F446RE Wireless Bridge (`Core/`)
* Import as an existing STM32CubeIDE project (`.project` / `.cproject`) and build **Debug**, **or** build cleanly with `arm-none-eabi-gcc` + GNU `make` (STM32CubeCLT).
* Flash `Debug/mpu6050_001.elf` over ST-Link and open a `115200` baud serial monitor (`USART2`). Press `'c'` to toggle `20 Hz` CSV capture.

---

## 8. Reports & License
* Academic Mini Project deliverables: [Mini Project Report (PDF)](docs/Jayant_Chopra_24UEC114_Mini_Project_Report.pdf) · [Presentation (PPTX)](docs/Jayant_Chopra_24UEC114_Mini_Project_Presentation.pptx).
* Released under the [MIT License](LICENSE).
