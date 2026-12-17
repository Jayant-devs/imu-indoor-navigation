# Module 11: Project Evolution & Chronological Progress Log
## From Initial 433 MHz Prototype to Standalone ESP32 + ST7789 + Wireless v2 Telemetry

This document tracks the complete engineering evolution of the **IMU-Based Indoor Navigation System**, preserving every architectural milestone, hardware discovery, firmware bug fix, and verification result from the beginning of the project to the current working build.

---

## 1. Architecture Evolution Overview

```mermaid
flowchart LR
    S1["Phase 1: Arduino Nano + 433 MHz ASK\n(tx_modue -> STM32 vw_rx)\n4-5 Hz | 95% Sample Loss"]
    S2["Phase 2: HC-05 Bluetooth Link\n(hc05_config + STM32 UART4)\n38400 bps | 512B Ring Buffer"]
    S3["Phase 3: ESP32 Dual-Core + 18B v1\n(esp32_spp_test -> STM32 Nav_Update)\n200 Hz AHRS -> 50 Hz Binary"]
    S4["Phase 4: ST7789 SPI DMA Bring-Up\n(esp32_st7789_test)\nSPI3_HOST VSPI @ 20 MHz"]
    S5["Phase 5: Standalone ESP32 Node\n(esp32_nav_standalone)\n200 Hz NavEngine + Live 2D Map"]
    S6["Phase 6: Wireless 52B v2 & Cleanup\n(ESP32 -> HC-05 -> STM32 Analyzer)\n20 Hz Full Telemetry + CSV + Cleaned IOC"]

    S1 --> S2 --> S3 --> S4 --> S5 --> S6
```

---

## 2. Chronological Engineering Log

### Phase 1 (Oct 19 – Oct 28, 2026): Arduino Nano + 433 MHz ASK Prototype
* **What We Built:**
  * ATmega328P transmitter ([tx_modue.ino](../ardiuno/tx_modue/tx_modue.ino)) bursting 14 raw bytes from the MPU-6050 (`0x3B..0x48`) at 400 kHz I2C and packing a 17-byte `ImuPacket_t` over 433.92 MHz ASK (`VirtualWire` @ 2000 bps).
  * STM32F446RE receiver (`vw_rx.c`, `Drivers/MPU6050/`) decoding VirtualWire frames via timer capture (`PB4`), 6-face calibration, temperature drift compensation, and adaptive EMA filtering.
* **Key Discovery ("95% Sample Loss"):**
  * VirtualWire 4b/6b DC-balanced encoding expanded each frame to `288 bits` on-air (`144 ms` TX time at 2000 bps), capping updates at **4–5 Hz** while the MPU-6050 updated at 100–200 Hz (~95% motion loss). Verified physically with `Pin D11` oscilloscope timing pulses.
* **Historical Archive:** [PROJECT_DOCUMENTATION.md](../PROJECT_DOCUMENTATION.md).

---

### Phase 2 (Nov 5 – Nov 13, 2026): HC-05 Bluetooth Classic & Register-Level `UART4`
* **What We Built:**
  * Configured the HC-05 module ([ardiuno/hc05_config/](../ardiuno/hc05_config)) as a transparent slave (`MAC 00:00:13:01:AF:06`, PIN `"1234"`, `38400` baud).
  * Built [Core/Inc/hc05_uart.h](../Core/Inc/hc05_uart.h) and [Core/Src/hc05_uart.c](../Core/Src/hc05_uart.c) using direct `UART4->SR`/`DR` register reads on `PA0` (`UART4_TX`) / `PA1` (`UART4_RX`) into a lock-free `512-byte` SPSC circular buffer, bypassing HAL overhead and preventing `ORE` drops.

---

### Phase 3 (Nov 14 – Nov 24, 2026): Distributed Dual-MCU (`esp32_spp_test` → STM32 18-Byte v1)
* **What We Built:**
  * Replaced the 8-bit Arduino Nano with an **ESP32-WROOM-32D** ([esp32_mpu6050_raw](../ardiuno/esp32_mpu6050_raw) → [esp32_mpu6050_tx](../ardiuno/esp32_mpu6050_tx) → [esp32_spp_test.ino](../ardiuno/esp32_spp_test/esp32_spp_test.ino)).
  * **Core 1 (200 Hz, Priority 5):** I2C 400 kHz burst read (`±2g`, `±250 dps`), 2.0s physical settling + 400-sample gyro bias & `1g` magnitude scale calibration (`initNorm`), Madgwick quaternion AHRS (`beta = 0.05f`), NWU DCM gravity removal, dual-threshold ZUPT stationary detector, and 4:1 boxcar decimation to `50 Hz`.
  * **Core 0 (`vBtTask`):** Bluetooth Classic SPP master streaming an **18-byte `NavPacket_t`** (`0xAA`, `seq`, `status`, `lin_ax/ay/az`, `roll/pitch/yaw`, `dt_ms`, `crc8`) to HC-05 → STM32 sliding-window parser (`nav_parser.c`) → STM32 dead-reckoning engine (`navigation.c`).
  * **Core 1 (`vLedTask`, Priority 3):** Decoupled the `GPIO 14` LED state machine onto Core 1 so blocking `SerialBT.connect()` calls on Core 0 never froze LED feedback.

---

### Phase 4 (Nov 25 Morning): ST7789 240×320 Ping-Pong SPI DMA Display Bring-Up
* **What We Built:**
  * Ported the STM32 ST7789 ping-pong DMA concept into ESP-IDF native `driver/spi_master` (`st7789_dma.h`, `st7789_dma.cpp`, `st7789_fonts.h`, `st7789_fonts.cpp`) inside [esp32_st7789_test](../ardiuno/esp32_st7789_test/esp32_st7789_test.ino).
  * Dual `15,360-byte` (`30.72 KB` total) DMA strip buffers (`240 × 32` RGB565 rows) with `pre_cb` DC GPIO control and strict descriptor draining before command transitions.
* **Real Hardware Issues Diagnosed & Solved:**
  1. **SPI Host Mismatch (`SPI2_HOST` vs `SPI3_HOST`):** On classic ESP32, `SPI2_HOST` (`HSPI`) rejected native `VSPI` pins (`SCK=18, MOSI=23, CS=5`) above 26.6 MHz; switching to **`SPI3_HOST` (`VSPI`)** aligned with native IOMUX pins.
  2. **Breadboard Clock Limit (`40 MHz` White Screen → `20 MHz` Stable):** At 40 MHz over breadboard jumper wires, transfers succeeded in software (`31.5 ms` / `31.7 FPS`), but the LCD showed a white screen due to signal integrity/panel limits. Reducing `ST7789_SPI_FREQ_HZ` to **`20 MHz`** produced crisp graphics.
  3. **Pin Relocation & Power:** Relocated `TRIGGER_PIN` from `GPIO 18` to **`GPIO 27`** to eliminate collision with VSPI `SCK=18`; wired LCD `LED`/`VCC` cleanly (disconnecting display `VCC`/`LED` during USB flashing to avoid power-rail load).

---

### Phase 5 (Nov 25 Afternoon): Standalone ESP32 Navigation Node (`esp32_nav_standalone`)
* **What We Built:**
  * Consolidated full navigation onto the handheld **ESP32-WROOM** inside [ardiuno/esp32_nav_standalone/](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino):
    * **Core 1 (`vImuNavTask`, Priority 5, `200 Hz`):** Reads MPU-6050 (`DLPF 42 Hz`), runs Madgwick AHRS + ZUPT + full 200 Hz trapezoidal kinematics ([nav_engine.h](../ardiuno/esp32_nav_standalone/nav_engine.h)), pushes map points (`≥ 1.5 cm` apart) into a lock-free `TrailSPSCQueue`, and updates a `portMUX` snapshot in `< 2 µs`.
    * **Core 0 (`vDisplayTask`, Priority 2, `~25 FPS`):** Renders the dual-page 240×320 dashboard ([nav_ui.h](../ardiuno/esp32_nav_standalone/nav_ui.h)) featuring an auto-scaling `224 × 160` 8-bit indexed trajectory map blitted via ping-pong SPI DMA, cached dirty-string telemetry, and multi-click `SW1` controls (`1x` Tare, `2x` Page Toggle, `Hold > 1s` Pause/Resume).
* **CPU Compute Budget Analysis:**
  * Core 1 active duty cycle measured from catch-up timing (`547 µs` per `5,000 µs` slot) is **~11% total** (~1–3% pure FPU math, remainder 400 kHz I2C transfer).
  * Core 0 CPU rendering is **~10–20%** (SPI DMA hardware shifts out the `71,680-byte` map canvas in `~28.7 ms` while the task yields).
* **Bugs Diagnosed from Live Serial Logs & Fixed:**
  1. **Left ↔ Right Map Inversion:** Fixed `toScreenX` in [nav_ui.h](../ardiuno/esp32_nav_standalone/nav_ui.h#L294-L303) with configurable `NAV_MAP_SIGN_X (+1)` and `NAV_MAP_SIGN_Y (-1)`.
  2. **50 ms I2C Stall & `547 µs` Catch-Up Bursts:** Added `Wire.setTimeOut(5)` in [mpu6050_imu.h](../ardiuno/esp32_nav_standalone/mpu6050_imu.h#L53) and resynced `xLastWakeTime` when `dtUs > 15000U`.
  3. **Tilt Corruption During 5–10 s Movement:** Added acceleration-magnitude-gated adaptive Madgwick gain (`effBeta`) in [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L99-L104) so linear acceleration no longer pulls Roll/Pitch off vertical.
  4. **Palm-Hold Calibration Corruption (`Z = -1.242 m`, `Yaw` creep):** Added motion gating inside startup calibration ([esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L152-L185)) so movement during boot restarts the 400-sample calibration window.

---

### Phase 6 (Nov 25 Evening — Current State): Wireless 52-Byte v2 Link & STM32 Cleanup
* **What We Built:**
  * **Upgraded Protocol to 52-Byte v2 (`NAV_PROTOCOL_VERSION = 0x02`):** Carries `imu_rate_dhz`, `last/min/max_dt_us`, `roll/pitch/yaw`, `lin_ax/ay/az`, `vel_x/y/z`, `int32 pos_x/y/z`, `uint32 path_mm`, `accel_scale_lsb`, `i2c_errors`, `ui_fps`, full status bitmask, and CRC-8 ([Core/Inc/nav_protocol.h](../Core/Inc/nav_protocol.h)).
  * **Core 0 Priority 1 Bluetooth Bridge on ESP32:** `vBtTelemetryTask` streams v2 frames at **20 Hz** (`1,040 B/s` over `38400` baud HC-05) without blocking the 25 FPS ST7789 UI, and consumes remote `'t'`/`'e'`/`'p'`/`'r'` commands.
  * **Cleaned STM32 Firmware & CubeMX `.ioc`:**
    * Removed deprecated `vw_rx.*`, `raw_imu_packet.h`, `app_callback.c`, and duplicate `navigation.*` from `Core/`.
    * Cleaned [mpu6050_001.ioc](../mpu6050_001.ioc) (removed unused `I2C1`, `TIM2` PWM, `PB4 RX_DATA`; assigned `PA5` to `LD2` link heartbeat; synced `RCC` to `90 MHz`).
    * Rewrote [Core/Src/main.c](../Core/Src/main.c) as a wireless debug analyzer supporting both **1 Hz Human Dashboard** and **20 Hz CSV Stream (`'c'` key)** plus bidirectional command forwarding over HC-05 via PC terminal or Nucleo Button `B1`.
    * Verified STM32 build cleanly with `arm-none-eabi-gcc` → `Debug/mpu6050_001.elf` (`text=20620, data=92, bss=2940`, 0 warnings).

### Phase 6.1 (Nov 25 Night): I2C Crosstalk & Burst Integrity Hardening
* **What We Observed in the Wireless v2 Telemetry:**
  * Wireless link held `20.0 Hz` with `0 CRC Err` / `0 HW Err` across `925` packets, and Yaw drift dropped to `< 0.1°/min`, **but** `I2C Err` climbed from `14` to `355` (~7–8 errors/sec) while resting untouched on a table, alongside intermittent `[LIN-A]` Z spikes (`-9.90` to `-10.06 m/s^2`) that drove `Pos Z` to `-0.141 m`.
  * **Root Cause:** On the ESP32 DevKit header, `GPIO 23` (ST7789 `MOSI` at `20 MHz`) is physically adjacent to `GPIO 22` (`I2C SCL`), coupling SPI switching edges into `400 kHz` breadboard jumpers and corrupting `ACCEL_Z` mid-burst.
* **What We Changed & Why:**
  1. Lowered MPU-6050 I2C clock from `400 kHz` → **`100 kHz`** ([esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L596)) and raised `Wire.setTimeOut(10)` in [mpu6050_imu.h](../ardiuno/esp32_nav_standalone/mpu6050_imu.h#L59) so 14-byte reads (`~1.5 ms`) gain 4× noise margin against breadboard capacitance and SPI crosstalk.
  2. Added I2C RX flush + `STOP` bus recovery and burst sanity checks (rejects `0x0000`/`0xFFFF` stuck reads and `> 5°C` single-sample `TEMP_OUT` jumps) so corrupted reads never trigger false calibration restarts or `Z = -10 m/s^2` spikes.

### Phase 6.2 (Nov 26 — Current Build): Real Walk Diagnostics (`walking.txt`), 2D Planar Mode & Reliability Audit Hardening
* **Empirical Findings from First Untethered Walk Test ([walking.txt](../ardiuno/esp32_nav_standalone/walking.txt), `373` 1 Hz Blocks):**
  1. **Standing Micro-Movements Breaking `ZUPT`:** Even flat on the table (`t=0..32s`), `MOVING ↔ ZUPT` toggled 13 times (`I2C Err` climbing ~11/s), and standing still after Walk 1 (`t=314..317s`) dropped `ZUPT` on single-sample `SW1`/hand twitches because `StationaryDetector` had zero exit hysteresis.
  2. **Systematic `-17°` to `-22°` Yaw Loss per 180° U-Turn:** Static yaw drift was small (`-1.34°/min`), **but** every 180° U-turn measured `-158.3°`, `-160.0°`, `-163.5°` (accumulating `+37°` skew per round-trip) because `lastSampleUs` was updated *before* `if (imu.readSensor(...))` — silently discarding `~6–9%` of integration `dt` on failed I²C reads (`~187 Hz`) — combined with `±250 dps` gyro clipping during fast `>112°/s` turns.
  3. **World `Z` Drift Dominated Walk Error:** `4.20 m` straight walks accumulated `Z = -0.63 m` to `-3.57 m` vertical drift (`Path3D` inflated up to `6.14 m`).
  4. **STM32 Reboot Gap Inflation:** `306` reported `Gaps` came from two idle ESP32 reboots (`21→0` = `234`, `183→0` = `72`), not radio packet loss.
* **What We Changed & Verified (`make` + `arduino-cli` Exit 0):**
  1. **2D Planar Mode (`NAV_PLANAR_2D_MODE = 1`):** Locked `pz = 0, vz = 0` and computed horizontal `path_length = sqrt(dp_x^2 + dp_y^2)` in [nav_engine.h](../ardiuno/esp32_nav_standalone/nav_engine.h#L18-L250) while preserving 3D gravity removal and `raw_lin_az` telemetry (`NAV-2D` screen banner).
  2. **True `dt` Preservation & `±500 dps` Gyro:** Anchored `lastSampleUs` strictly inside successful `readSensor()` calls, reset `NavEngine` history across `> 50 ms` gaps, switched MPU-6050 gyro to **`±500 dps` (`0x08`, `65.5 LSB/dps`)**, and added **verified register write/readback checks** in [mpu6050_imu.h](../ardiuno/esp32_nav_standalone/mpu6050_imu.h#L62-L103).
  3. **Entry/Exit Hysteresis ZUPT & Stillness Calibration:** Upgraded `StationaryDetector(4.5f, 0.45f, 25, 7)` (`125 ms` enter / `35 ms` exit, `3×` strong-step bypass), removed the 5-retry calibration bypass, and added raw `|gyro|` magnitude checking.
  4. **Outage Transparency, Queue/DMA Safety & STM32 Polish:** Added `NAV_STATUS_IMU_STALE` (`1 << 6`) + red `STALE` LCD/STM32 alerts when reads fail `> 100 ms`, `cmdMux` atomic command counters, epoch-tagged `TrailSPSCQueue`, clipped `fillRect` + DMA return checks in [st7789_dma.cpp](../ardiuno/esp32_nav_standalone/st7789_dma.cpp), STM32 reboot sequence resync (`NavParser_ResetSequence`) + `version_errors` tracking, `rx_ms` first CSV column + `#` event prefixing, `4 KB` stack (`main = 640 B`, `emit_csv_row = 344 B`), and CubeMX `USER CODE` guards in [Core/Src/main.c](../Core/Src/main.c).
  5. **Verified Clean Builds:** ESP32 (`1,136,338 B` flash `36%` / `51,656 B` RAM `15%`), STM32 (`20,500 B` text / `92 B` data / `7,364 B` bss, 0 warnings), and byte-identical `nav_protocol.h`.

### Phase 6.2 Field Validation (`walking_2.txt` — Nov 26 Evening, `206` 1 Hz Blocks / `3,936` Packets)
* **What Improved vs. [walking.txt](../ardiuno/esp32_nav_standalone/walking.txt):**
  1. **Zero Fake Gaps & Clean Link:** `3,936` packets (`204,672 B`) received with **`0` CRC errors, `0` version errors, `0` UART HW/overflow errors, and `0` Gaps** across two ESP32 reboots (down from `306` fake gaps).
  2. **Rock-Solid `ZUPT` Lock:** Desk rest (`t=9..32s`) held **`24/24 s` (`100%`) `ZUPT`** (`P2D = 0.000 m`, `Path = 0.000 m`, static Yaw drift `-1.51 °/min`), down from `29` `ZUPT ↔ MOVING` transitions in `walking.txt`.
  3. **2D Planar `Z` & Accurate 180° U-Turns:** `Z` remained strictly **`0.000 m`**, and paused 180° turn deltas measured **`-172.2°, -178.7°, -176.1°, -170.5°, -175.7°, +178.8°`** (Boot 3 round-trip returned from `0° → -178.9° → +0.43°`).
  4. **Zero-Error I²C Proof in Boot 3:** While Boots 1–2 still saw breadboard stalls (`185` / `1,158` errors, `max dt = 30,040 µs`) causing lateral XY skew on Walks 1–5, **Boot 3 (`t=162..205s`, Walks 6–8) ran with `0` I²C errors at steady `200.0 Hz` (`dt = [4886..5042] µs`)**.
* **Remaining Distance Under-Read & Next Milestones:**
  * Across `4.00–4.20 m` straight legs, Walk 1–8 reported `P2D = 1.52–3.02 m` (`Path = 2.19–3.38 m`; best **Walk 8 = `3.018 m` P2D / `3.380 m` Path**).
  * **Root Causes Observed:** (1) All 8 walks launched backwards `-0.12 m` to `-0.55 m` over the first `1–2.5 s` as `Pitch` shifted `+2.5°..+4.6°` under `effBeta` throttling, cancelling initial forward momentum; (2) resting `1g-Norm` (`14,683–14,696 LSB` vs nominal `16,384`) scaled uniformly without per-axis zero-g bias subtraction (`X`/`Z` asymmetry leaks during pitch change); and (3) pressing `SW1` Pause before `ZUPT` settled on early turns (e.g. Walk 7).
  * **Planned Next Steps:** Wait `~1 s` before stepping and wait for LCD `ZUPT` before pausing; implement per-axis accelerometer zero-g offset calibration; build a **custom PCB** isolating `GPIO 21/22` (`I2C`) from `GPIO 18/23` (`SPI`) so Boot 3's `0`-error I²C performance becomes permanent.

---

## 3. Major Changes Summary & Rationale ("Why We Did Each Change")

| Change | Before | After | Why We Did It |
|---|---|---|---|
| **RF Transport** | Arduino Nano + 433 MHz ASK (`2000 bps`) | ESP32 Bluetooth Classic SPP → HC-05 (`38400 bps`) | Eliminated `144 ms` VirtualWire air time that dropped ~95% of 200 Hz IMU samples. |
| **IMU Range & DLPF** | `±250 dps`, `98 Hz` DLPF, unchecked writes | **`±2g`, `±500 dps`, `42 Hz` DLPF, verified register readback** | Prevented U-turn gyro clipping (`> 112°/s`), removed aliasing, and ensured config writes latch over noisy I²C. |
| **Kinematics & ZUPT** | `3D` path (`Z` drift `-3.6 m`), single-sample ZUPT exit | **`NAV_PLANAR_2D_MODE = 1` + hysteresis ZUPT (`35 ms` exit)** | Eliminated World Z floor-walk drift while blocking `SW1` / micro-sway & I²C spikes from dropping `ZUPT`. |
| **True `dt` & Outage Health** | `lastSampleUs` updated on failed reads; frozen on outage | **`lastSampleUs` anchored to valid reads + `IMU_STALE` (`0x40`)** | Stopped dropped I²C reads from erasing ~10% of turn `dt` and flagged loose-wire outages on LCD/STM32. |
| **STM32 Analyzer Hardening** | `234/72` fake gaps on reboot, no CSV time, `1 KB` stack | **Idle resync, `version_errors`, `rx_ms` CSV, `4 KB` stack, `USER CODE`** | Separated real RF gaps from ESP32 reboots, timestamped 20 Hz CSV, and protected CubeMX regeneration. |
| **Display Host & Clock** | `SPI2_HOST` (`HSPI`) @ `40 MHz` | **`SPI3_HOST` (`VSPI`) @ `20 MHz`** | `SPI2_HOST` rejected VSPI IOMUX pins (`18/23/5`), and `40 MHz` caused white-screen failures over breadboard jumpers. |
| **Scope Trigger Pin** | `GPIO 18` | **`GPIO 27`** | Freed `GPIO 18` for hardware VSPI `SCK` without GPIO matrix overhead. |
| **Navigation Placement** | Split (ESP32 50 Hz TX → STM32 `Nav_Update`) | **Standalone 200 Hz `NavEngine` on ESP32 Core 1** | Higher-rate `200 Hz` trapezoidal integration + live 240×320 ST7789 trajectory map with zero wireless latency. |
| **Map Projection Sign** | `cx - wy * scale` | `NAV_MAP_SIGN_X (+1)`, `NAV_MAP_SIGN_Y (-1)` | Fixed Left ↔ Right inversion observed on hardware testing. |
| **Adaptive Madgwick `effBeta`** | Fixed `beta_ = 0.05` | Attenuated `effBeta` when `\|a_norm - g\| > 0.35` | Stopped sustained linear acceleration (5–10s movement) from tilting Roll/Pitch and leaking gravity into X/Y. |
| **Motion-Gated Boot Calib** | Unconditional `400`-sample average | Restarts indefinitely until `\|raw_g\| <= 1638`, `dAcc <= 1500`, `dGyr <= 262` | Prevented hand/palm wobble during startup from biasing Yaw (`0.3°/s` creep) and `1g` norm. |
| **Wireless Debug Bridge** | 18-Byte v1 frame (`esp32_spp_test`) | **52-Byte v2 frame @ `20 Hz` + STM32 CSV (`'c'`)** | Enabled untethered battery walk analysis (`dt [min..max]`, `I2C Err`, `1g-Norm`, `Pos/Vel/Acc`) without Windows BT COM-port hangs; cleaned unused STM32 `I2C1`/`TIM2`/`navigation.c`/`.ioc`. |
| **I2C Clock & Burst Filter** | `400 kHz` I2C, `5 ms` timeout, no sanity check | **`100 kHz` I2C**, `10 ms` timeout, `STOP` recovery + `TEMP_OUT` check | Eliminated `GPIO 23` `20 MHz` SPI `MOSI` crosstalk into `GPIO 22` `SCL` (`355` errors & `-9.9 m/s^2` Z spikes). |

---

## 4. Repository Sketch & Firmware Inventory

| Component / Folder | Role | Current Status |
|---|---|---|
| [ardiuno/esp32_nav_standalone/](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino) | Standalone ESP32 (`200 Hz` AHRS + NavEngine + ST7789 DMA UI + `20 Hz` HC-05 v2 TX) | **Active Primary Firmware** |
| [Core/](../Core/Src/main.c) + [mpu6050_001.ioc](../mpu6050_001.ioc) | STM32F446RE HC-05 Receiver, 52B v2 Parser, 1 Hz Dashboard / 20 Hz CSV Analyzer | **Active Receiver Firmware** |
| [ardiuno/esp32_st7789_test/](../ardiuno/esp32_st7789_test/esp32_st7789_test.ino) | Standalone ST7789 SPI DMA color/font benchmark | Verification Utility |
| [ardiuno/hc05_config/](../ardiuno/hc05_config) | HC-05 AT-mode setup & loopback sketches | Configuration Utility |
| [ardiuno/esp32_spp_test/](../ardiuno/esp32_spp_test/esp32_spp_test.ino) | Phase 3 dual-MCU transmitter (18B v1 @ 50 Hz) | Legacy Reference |
| [ardiuno/esp32_mpu6050_tx/](../ardiuno/esp32_mpu6050_tx) & [esp32_mpu6050_raw/](../ardiuno/esp32_mpu6050_raw) | Early ESP32 IMU prototypes | Legacy Reference |
| [ardiuno/tx_modue/](../ardiuno/tx_modue/tx_modue.ino) & [archive_rf/](../ardiuno/archive_rf) | Phase 1 Arduino Nano + 433 MHz VirtualWire TX | Archived |
