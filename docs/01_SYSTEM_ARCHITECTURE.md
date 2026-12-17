# Module 01: System Architecture & Execution Flow
## IMU-Based Indoor Navigation System with Sensor Fusion

---

## 1. System Responsibility Division

The active architecture runs full real-time navigation and visualization locally on the **ESP32-WROOM-32D**, while the **STM32F446RE** acts as a dedicated wireless HC-05 telemetry receiver, CRC-8 frame analyzer, and USB-to-PC debug/command bridge:

```
┌──────────────────────────────────────────────────────────────────────────────────────────┐
│                        ESP32-WROOM-32D Standalone Navigation Node                        │
│                                                                                          │
│  [Core 1 (Pri 5, 200 Hz)]      [Core 0 UI (Pri 2, ~25 FPS)]    [Core 0 BT (Pri 1, 20 Hz)]│
│  • I2C0 (21,22) @ 100 kHz      • SPI3_HOST (VSPI) @ 20 MHz     • BluetoothSerial Master  │
│  • ±2g / ±500 dps, 42 Hz DLPF  • Dual 15,360B DMA Strip Buf    • 52-Byte v2 Frame + CRC8 │
│  • Verified Reg + Still Calib  • 224x160 8-Bit 2D Map (NAV-2D) • IMU_STALE + Cmd (t/e/p/r)│
│  • Adaptive Madgwick + ZUPT    • SW1 (26): 1x/2x/Hold Controls                           │
│  • 200 Hz 2D Planar NavEngine  • portMUX Snapshot (<2 us)                                │
└────────────────────────────────────────────┬─────────────────────────────────────────────┘
                                             │ Wireless Bluetooth 2.1+EDR SPP
                                             │ Packet Stream (20 Hz / 52 Bytes = 1,040 B/s)
                                             ▼
┌──────────────────────────────────────────────────────────────────────────────────────────┐
│                       STM32F446RE Wireless Debug & Analysis Bridge                       │
│                                                                                          │
│  [Interrupt Stream Ingest]     [v2 Stream Validator]           [Host Telemetry / Cmds]   │
│  • UART4 (PA0/PA1) @ 38400     • 52-Byte Sliding-Window Parser • 1 Hz Dashboard Mode     │
│  • Register-Level ISR (<0.8us) • 0xAA Magic + 0x02 Ver + CRC-8 • 20 Hz CSV Stream ('c')  │
│  • 512-Byte Circular Buffer    • Sequence Gap & Resync Stats   • B1 / USART2 Cmd Relay   │
└──────────────────────────────────────────────────────────────────────────────────────────┘
```

### Why This Division Was Chosen
1. **Deterministic 200 Hz Kinematics + Instant Local UI**:
   Running `MadgwickAHRS`, `NavEngine`, and `ZUPT` on ESP32 Core 1 (`Priority 5`) with `ST7789_DMA` rendering on Core 0 (`Priority 2`) ensures untethered operation with zero wireless latency on the handheld display.
2. **Non-Blocking Wireless Debug Link**:
   Running `vBtTelemetryTask` on Core 0 at `Priority 1` (lower than `vDisplayTask`) guarantees that Bluetooth pairing/reconnection attempts to HC-05 never freeze the LCD or the 200 Hz IMU loop.
3. **Stable USB Console via STM32 ST-Link**:
   Routing 52-byte binary v2 frames through HC-05 → STM32 `UART4` → ST-Link `USART2` (`115200` baud) keeps the laptop COM port permanently open even when power-cycling the battery-powered ESP32, while offering both human-readable `1 Hz` dashboards and full-rate `20 Hz` CSV capture (`'c'`).

---

## 2. End-to-End Execution Flow

The diagram below traces the pipeline from the MPU-6050 MEMS registers to the ST7789 LCD and the STM32 wireless analysis console:

```mermaid
flowchart TD
    subgraph SENSOR_HW["Physical Sensor Hardware"]
        MPU_REG["MPU-6050 Internal Registers<br/>0x3B..0x48 (14 Bytes)"]
    end

    subgraph ESP32_CORE1["ESP32 Core 1 (Priority 5 — 200 Hz / 5 ms)"]
        direction TB
        E1["imu.readSensor()<br/>I2C0 100 kHz Burst + Sanity Check"]
        E2["Calibration & Scaling<br/>Motion-Gated Bias & 1g Norm"]
        E3["ahrs.update()<br/>Adaptive Madgwick Filter (200 Hz)"]
        E4["ahrs.transformLinearAccelerationFloat()<br/>NWU Rotation & Gravity Removal"]
        E5["statDetector.update()<br/>Dual-Threshold ZUPT Trigger"]
        E6["navEngine.update()<br/>200 Hz Trapezoidal Integration + TrailSPSCQueue"]
        E7["portMUX Snapshot Copy (<2 us)<br/>Update sharedSnapshot"]

        E1 --> E2 --> E3 --> E4 --> E5 --> E6 --> E7
    end

    subgraph ESP32_CORE0_UI["ESP32 Core 0 UI (Priority 2 — ~25 FPS)"]
        direction TB
        U_UI["navUi.syncTrail() & render()<br/>224x160 Map + Cached Text Strips"]
        U_DMA["ST7789_DMA (SPI3_HOST @ 20 MHz)<br/>Ping-Pong 15,360B Strip DMA"]
        U_UI --> U_DMA
    end

    subgraph ESP32_CORE0_BT["ESP32 Core 0 BT (Priority 1 — 20 Hz / 50 ms)"]
        direction TB
        B2["NavProtocol_Serialize()<br/>Pack 52-Byte v2 Frame & CRC-8"]
        B3["SerialBT.write(txBuffer, 52)<br/>Transmit via RFCOMM SPP"]
        B2 --> B3
    end

    subgraph RF_TRANSMISSION["Wireless Over-the-Air Link"]
        BT_AIR["Bluetooth Classic SPP (2.4 GHz -> HC-05)"]
    end

    subgraph STM32_ISR["STM32 Interrupt Context (UART4_IRQHandler)"]
        direction TB
        U1["UART4->SR & DR Read<br/>Direct Hardware Register Access"]
        U2["hc05_rx_buf[hc05_rx_head] = byte<br/>512B Circular Buffer Insert"]
        U1 --> U2
    end

    subgraph STM32_MAIN["STM32 Main Loop (90 MHz Cortex-M4)"]
        direction TB
        M1["HC05_RingBuffer_Get()<br/>Pop Byte from Ring Buffer"]
        M2["NavParser_ProcessByte()<br/>52B Sync, Version & CRC-8 Check"]
        M4["format_fixed() & UART_Print()<br/>1 Hz Dashboard / 20 Hz CSV ('c')"]
        M1 --> M2 --> M4
    end

    MPU_REG -- "I2C0 (100 kHz)" --> E1
    E7 -- "Lock-Free / portMUX" --> U_UI
    E7 -- "portMUX Snapshot" --> B2
    B3 -- "Wireless RFCOMM" --> BT_AIR
    BT_AIR -- "UART4 RX (38400 baud)" --> U1
    U2 -- "Circular RAM Buffer" --> M1
```

---

## 3. Execution Context Mapping

| Execution Context | CPU Core / Hardware | Scheduling Mechanism | Typical Execution Time | Priority Level | Allowed Operations |
|---|---|---|---|---|---|
| **`vImuNavTask`** | ESP32 Core 1 | `vTaskDelayUntil(5 ms)` (or DRDY ISR) | $\approx 1.6\text{ ms}$ (incl. `100 kHz` I2C) | 5 (Highest App Task) | I2C read, FPU fusion + kinematics, SPSC trail push, `<2 us` `portMUX` copy. |
| **`vLedTask`** | ESP32 Core 1 | `vTaskDelayUntil(20 ms)` | $< 10\ \mu\text{s}$ | 3 (Low) | Deterministic status LED blink patterns (`GPIO 14`). |
| **`vDisplayTask`** | ESP32 Core 0 | `vTaskDelayUntil(40 ms)` | $\approx 3\text{–}8\text{ ms}$ CPU + DMA wait | 2 (Medium) | `SW1` debounce, map canvas draw, SPI3 ping-pong DMA blit. |
| **`vBtTelemetryTask`** | ESP32 Core 0 | `vTaskDelayUntil(50 ms)` | $< 0.5\text{ ms}$ TX (connect blocks safely) | 1 (Background) | HC-05 SPP reconnect, 52B v2 serialization, remote command poll. |
| **ESP32 `loop()`** | ESP32 Core 1 | `vTaskDelay(50 ms)` | $< 50\ \mu\text{s}$ (1 Hz print) | 1 (Lowest) | USB CLI command polling & 1 Hz Serial diagnostic summary. |
| **`UART4_IRQHandler`** | STM32 Cortex-M4 | Hardware Peripheral Interrupt | **$< 0.8\ \mu\text{s}$** | NVIC Priority 1, Sub 0 | Direct `UART4->SR`/`DR` read, 512B ring buffer push. Zero HAL overhead. |
| **STM32 `while(1)`** | STM32 Cortex-M4 | Foreground Super-Loop | $\approx 15\ \mu\text{s}$/packet | Main thread | Drain ring buffer, parse 52B v2 packets, output dashboard/CSV, relay commands. |

---

## 4. Stage-by-Stage Architectural Breakdown

The system decomposes the navigation challenge into 13 discrete stages. Every stage is detailed below according to the 6 mandatory architectural questions:

### Stage 1: Verified Register Init & Contiguous Sensor Burst Acquisition
1. **Input**: MPU-6050 registers starting at `0x3B` (`ACCEL_XOUT_H`), **`100 kHz` I2C0**, `42 Hz` DLPF (`DLPF_CFG=3`), `±2g / ±500 dps`, `10 ms` `Wire.setTimeOut(10)` guard.
2. **Processing**: `begin()` verifies every config register write via readback; `readSensor()` runs a 14-byte burst with `STOP` bus recovery and rejects `0x0000`/`0xFFFF` stuck reads and `> 5 °C` single-sample `TEMP_OUT` glitches. If reads fail for `> 100 ms`, Core 1 publishes `NAV_STATUS_IMU_STALE` and `0.0 Hz` rate so outages are never hidden.
3. **Output**: Seven `int16_t` readings (`raw_ax..raw_gz`) or explicit stale health update.
4. **Function**: `MPU6050_IMU::begin(...)` & `readSensor(...)` in [mpu6050_imu.h](../ardiuno/esp32_nav_standalone/mpu6050_imu.h#L56-L175).
5. **Why Necessary**: Avoids inter-axis skew, guarantees `±500 dps` scaling latched on I2C, mitigates `GPIO 23` `20 MHz` SPI `MOSI` crosstalk into `GPIO 22` (`SCL`), and flags loose-wire sensor drops.
6. **Removal Consequence**: Timing skew, silent `2×` gyro scale mismatch if `GYRO_CONFIG` NACKs, SPI crosstalk spikes (`-9.9 m/s^2`), and frozen dashboard metrics during sensor loss.

### Stage 2: Stillness-Gated Startup Calibration
1. **Input**: `400` consecutive stationary samples after a `2.0 s` physical settling window.
2. **Processing**: Rejects any sample exceeding `|raw_g| > 1638 LSB` (`~25 °/s` continuous rotation) or sample-to-sample steps (`dAcc > 1500`, `dGyr > 262`), resetting indefinitely until a quiet window completes before locking `gyroBiasX/Y/Z`, `accelScaleLSB = initNorm`, and `ahrs.initFromGravity(...)`.
3. **Output**: Static gyro biases, calibrated `1g` norm scale, and initial leveled quaternion $\mathbf{q}_0$.
4. **Function**: `vImuNavTask()` in [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L180-L245).
5. **Why Necessary**: Calibrating while moving bakes large yaw bias and skewed `1g` norm into the integrator.
6. **Removal Consequence**: Steady yaw/vertical drift even when stationary.

### Stage 3: Units Conversion & True-dt Loop Timing Guard
1. **Input**: Raw `int16_t` counts and `esp_timer_get_time()` microsecond timestamps (`getMonotonicUs()`).
2. **Processing**: Keeps `lastSampleUs` anchored strictly to **successful** `readSensor()` calls so dropped I2C packets do not erase integration `dt` during turns/walks. Resets integrator history (`navEngine.resetHistory()`) on long gaps (`dtSec > 0.05f`), scales accel by `accelScaleLSB` and gyro by `65.5 LSB/(deg/s)` (`±500 dps`), and converts to `rad/s`.
3. **Output**: Physical SI inputs and jitter bounds (`min_dt_us`, `max_dt_us`).
4. **Function**: `vImuNavTask()` in [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L268-L320).
5. **Why Necessary**: Preserving true `dt` across skipped I2C reads stops ~10% U-turn Yaw under-integration; resetting history across `> 50 ms` gaps prevents stale velocity carry-over.
6. **Removal Consequence**: Systematic turn angle loss (`~18°` per 180° turn) and pre-outage velocity spikes.

### Stage 4: Acceleration-Gated Madgwick Attitude Estimation (200 Hz)
1. **Input**: Calibrated body rates, body specific force, and `dtSec`.
2. **Processing**: Computes quaternion rate $\dot{\mathbf{q}}_\omega$, attenuates accelerometer gradient gain (`effBeta`) smoothly whenever $|\|\mathbf{a}\| - 9.80665| > 0.35\text{ m/s}^2$, integrates, and normalizes $\mathbf{q}$.
3. **Output**: Unit quaternion $\mathbf{q}$ (Sensor $\rightarrow$ NWU World).
4. **Function**: `MadgwickAHRS::update(...)` in [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L70-L155).
5. **Why Necessary**: Dynamic linear acceleration tilts the apparent gravity vector; gating `effBeta` prevents horizontal acceleration from corrupting Roll/Pitch and leaking gravity into X/Y.
6. **Removal Consequence**: Multi-meter runaway drift after 5–10 seconds of continuous motion.

### Stage 5: DCM Rotation, Gravity Removal & Hysteresis Stationary Detector
1. **Input**: Body acceleration $\mathbf{a}_S$ and quaternion $\mathbf{q}$.
2. **Processing**: `transformLinearAccelerationFloat()` rotates $\mathbf{a}_S$ into NWU World and subtracts $9.80665\text{ m/s}^2$ from World Z; `StationaryDetector::update()` checks $\|\boldsymbol{\omega}\| < 4.5^\circ/\text{s}$ and $\|\mathbf{a}_{lin}\| < 0.45\text{ m/s}^2$ for `25` samples (`125 ms`) to enter `ZUPT`, and requires `7` active samples (`35 ms`, accelerated `3×` on strong steps) to exit `ZUPT`.
3. **Output**: World linear acceleration (`lin_ax/ay/az`) and `isStat` ZUPT flag.
4. **Function**: [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h).
5. **Why Necessary**: Separates Earth's $1\text{g}$ field from motion while preventing micro-twitches or single-sample I2C gyro glitches from dropping `ZUPT` at rest.
6. **Removal Consequence**: Immediate $9.81\text{ m/s}^2$ vertical runaway or `ZUPT` flickering while standing still.

### Stage 6: 200 Hz 2D Planar Navigation Engine & UI Snapshot
1. **Input**: World linear acceleration, Euler angles, `isStat`, `SW1` state, and `dtUs`.
2. **Processing**: Applies `0.04 m/s^2` deadband, clamps velocity to zero when `isStat == true` (ZUPT), runs 200 Hz **2D planar trapezoidal integration** (`NAV_PLANAR_2D_MODE = 1`: freezes `vz = 0, pz = 0`, accumulates 2D `path_length = sqrt(dp_x^2 + dp_y^2)` while preserving `raw_lin_az` diagnostics), pushes epoch-tagged trail points (`>= 1.5 cm` apart) into `TrailSPSCQueue`, and copies `sharedSnapshot` inside a `< 2 µs` `portMUX` critical section.
3. **Output**: Live `NavSnapshot` + lock-free 2D trajectory vertices.
4. **Function**: `NavEngine::update(...)` in [nav_engine.h](../ardiuno/esp32_nav_standalone/nav_engine.h#L168-L270).
5. **Why Necessary**: Computing kinematics directly at 200 Hz maximizes trapezoidal accuracy while keeping Core 0 display and Bluetooth strictly non-blocking.
6. **Removal Consequence**: No standalone navigation or live trail plotting.

### Stage 7: Dual-Page ST7789 SPI DMA Rendering (~25 FPS, Core 0)
1. **Input**: `NavSnapshot` and `TrailSPSCQueue` vertices.
2. **Processing**: Renders an auto-scaling `224 × 160` 8-bit indexed trajectory canvas (with `NAV_MAP_SIGN_X = +1`, `NAV_MAP_SIGN_Y = -1` axis alignment) and dirty-checked HUD text strips via `ST7789_DMA` ping-pong `15,360 B` strip buffers over `SPI3_HOST` (`VSPI @ 20 MHz`).
3. **Output**: Real-time 240×320 LCD dashboard (Page 0: Map & Position; Page 1: Diagnostics).
4. **Function**: `NavUI::render(...)` in [nav_ui.h](../ardiuno/esp32_nav_standalone/nav_ui.h) & [st7789_dma.cpp](../ardiuno/esp32_nav_standalone/st7789_dma.cpp).
5. **Why Necessary**: DMA transfer lets Core 0 sleep during SPI shifting and keeps Core 1 uninterrupted.
6. **Removal Consequence**: No visual handheld display.

### Stage 8: Wireless 52-Byte v2 Telemetry & STM32 Analysis Bridge (20 Hz)
1. **Input**: `sharedSnapshot` on Core 0 (`vBtTelemetryTask`, Priority 1).
2. **Processing**: Packs the 52-byte v2 frame (`0xAA`, `seq`, `status`, `0x02`, timing, R/P/Y, lin-accel, vel, `int32` pos, path, `accel_scale_lsb`, `i2c_errors`, `ui_fps`, `crc8`), streams via Bluetooth SPP to HC-05 (`38400` baud), where STM32 `UART4_IRQHandler` buffers bytes into a 512B ring buffer and `NavParser_ProcessByte()` validates frames for `1 Hz` dashboard or `20 Hz` CSV output (`'c'`).
3. **Output**: Untethered laptop telemetry & CSV logs + bidirectional `'t'/'e'/'p'/'r'` control.
4. **Function**: `vBtTelemetryTask` in [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino) and [Core/Src/main.c](../Core/Src/main.c).
5. **Why Necessary**: Enables full-fidelity battery walk tests without a long USB cable or Windows BT COM-port hangs.
6. **Removal Consequence**: Debugging requires a tethered USB cable to the handheld ESP32.

---

## 5. Complete Cycle Timing Overview

```
Time             Subsystem / Core Execution
───────────────────────────────────────────────────────────────────────────────────────────────
0.000 ms         Core 1 (vImuNavTask, Pri 5): 14-byte I2C burst @ 100 kHz (~1.5 ms) +
                 Adaptive Madgwick + ZUPT + 200 Hz NavEngine + <2 us portMUX copy.
0.000..40.0 ms   Core 0 (vDisplayTask, Pri 2): Draws 224x160 8-bit map + dirty strings (~5 ms CPU)
                 and streams 71.68 KB via SPI3_HOST 20 MHz ping-pong DMA (~28.7 ms wire time).
Every 50.0 ms    Core 0 (vBtTelemetryTask, Pri 1): Packs 52-byte v2 CRC-8 frame -> HC-05 (13.5 ms
                 on 38400 baud UART4) -> STM32 UART4_IRQHandler (<0.8 us/byte) -> NavParser ->
                 1 Hz Dashboard or immediate 20 Hz CSV row over ST-Link USART2 (115200 baud).
```

---

## 6. Implementation Status Matrix

| System Component | Status | Location in Codebase | Verification / Notes |
|---|---|---|---|
| **MPU-6050 Driver + `100 kHz` Hardening & Readback** | **Verified on HW** | [mpu6050_imu.h](../ardiuno/esp32_nav_standalone/mpu6050_imu.h) | `100 kHz` burst, `±2g / ±500 dps`, `42 Hz` DLPF, verified config readback, `0` I²C errs achieved in Boot 3 of `walking_2.txt`. |
| **Stillness-Gated Startup Calibration** | **Verified on HW** | [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L182-L258) | Continuous stillness gate (`|raw_g| <= 1638 LSB`, `dAcc <= 1500`, `dGyr <= 262`) resetting indefinitely until 400 quiet samples pass. |
| **Adaptive Madgwick + DCM Gravity Removal** | **Verified on HW** | [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h) | Attenuates `effBeta` under linear acceleration; NWU rotation + `9.80665` subtraction (`170.5°–178.8°` U-turn retention). |
| **200 Hz 2D NavEngine + Hysteresis ZUPT + SPSC Trail** | **Verified on HW** | [nav_engine.h](../ardiuno/esp32_nav_standalone/nav_engine.h) | `NAV_PLANAR_2D_MODE = 1` (`pz = vz = 0`), `35 ms` ZUPT exit hysteresis (`24/24 s` desk lock), epoch-tagged `TrailSPSCQueue`. |
| **ST7789 Ping-Pong SPI DMA & Dual-Page UI** | **Verified on HW** | [st7789_dma.cpp](../ardiuno/esp32_nav_standalone/st7789_dma.cpp), [nav_ui.h](../ardiuno/esp32_nav_standalone/nav_ui.h) | `SPI3_HOST @ 20 MHz`, `fillRect` clip guard, SPI DMA return check, `STALE` badge, `NAV_MAP_SIGN_X = +1`. |
| **52-Byte v2 Wireless HC-05 Bridge** | **Verified on HW** | [nav_protocol.h](../Core/Inc/nav_protocol.h), [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L552-L641) | `20 Hz` Core 0 Pri 1 task, `IMU_STALE` flag, and atomic `cmdMux` remote `'t'/'e'/'p'/'r'` command receive. |
| **STM32 UART4 ISR, 52B Parser & CSV Analyzer** | **Verified on HW** | [hc05_uart.c](../Core/Src/hc05_uart.c), [nav_parser.c](../Core/Src/nav_parser.c), [main.c](../Core/Src/main.c) | Phase 6.2 ELF (`20,500 B` text / `7,364 B` bss); decoded `3,936` packets (`0` CRC/Ver/Gaps) in `walking_2.txt`. |
| **Extended Kalman Filter / Per-Axis Accel Bias / 9-DOF Mag** | **Planned** | Documented in Module 07 | Single `1g-Norm` scalar leaves per-axis zero-g asymmetry during `+3–5°` launch pitch shifts; EKF/6-face bias deferred. |
