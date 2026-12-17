# IMU-Based Indoor Navigation System & Sensor Fusion
## Phase 1 Historical Engineering Log (Oct 2026: Arduino Nano + 433 MHz Prototype)

> [!NOTE]
> **Active System & Historical Archive:** Sections 1–4 below preserve the original **Phase 1 (Oct 2026)** prototype engineering log (`Arduino Nano` + `VirtualWire 433 MHz ASK` → `STM32`).
> Sections 5–6 reflect the **active Phase 6.2 build** (`ESP32 Standalone 200 Hz 2D Planar NavEngine + ST7789 DMA + 52-byte v2 Wireless HC-05 → STM32 Analyzer`). For the full step-by-step timeline across all 6 phases, see [**README.md**](README.md) and [**docs/11_PROJECT_EVOLUTION_AND_PROGRESS_LOG.md**](docs/11_PROJECT_EVOLUTION_AND_PROGRESS_LOG.md).

---

## 1. Project Overview & Objectives

The goal of this project is to develop an **Inertial Measurement Unit (IMU) Indoor Navigation Node** capable of tracking 2D/3D orientation, motion dynamics, step detection, and linear distance traversed in GPS-denied indoor environments.

### Core Hardware Specifications
* **Transmitter (TX Node):** Arduino Nano (ATmega328P @ 16 MHz, 5V).
* **Processing / Receiver (RX Node):** STM32F446RE Nucleo-64 (ARM Cortex-M4F @ 90 MHz with hardware single-precision FPU).
* **Inertial Sensor:** InvenSense MPU-6050 (6-DOF: 3-Axis Accelerometer + 3-Axis Gyroscope + Die Temperature).
* **RF Link:** 433.92 MHz ASK / OOK (WS-TX01 Transmitter & WS-RX21 Receiver) driven by VirtualWire protocol.
* **Display / Mobile Target:** SPI TFT LCD with Direct Memory Access (DMA) on STM32.

```mermaid
flowchart LR
    subgraph Phase 1: Distributed RF Telemetry Link
        A["MPU-6050\n(I2C @ 400 kHz)"] --> B["Arduino Nano TX\n(ATmega328P)"]
        B --> C["WS-TX01 433MHz\n(VirtualWire @ 2000 bps)"]
        C -. "RF ASK Pulses\n(4-5 Hz)" .-> D["WS-RX21 433MHz\n(PB4 / TIM3)"]
        D --> E["STM32F446RE RX\n(Cortex-M4F FPU)"]
        E --> F["Laptop Terminal\n(USART2 @ 115200)"]
    end

    subgraph Phase 2: Autonomous Mobile Node Architecture
        M["MPU-6050\n(Direct I2C1)"] ==> N["STM32F446RE Mobile Unit\n(100 Hz FPU Fusion + ZUPT)"]
        N ==> O["SPI LCD Display\n(Non-blocking DMA)"]
        N ==> P["Gated Pushbutton\n(PC13 / B1)"]
    end
```

---

## 2. Hardware Wiring & Pin Assignments

### A. Arduino Nano Transmitter (TX Node)
| Arduino Nano Pin | Peripheral / Component | Function / Notes |
| :--- | :--- | :--- |
| **A4 (SDA)** | MPU-6050 SDA | I2C Data (400 kHz Fast Mode) |
| **A5 (SCL)** | MPU-6050 SCL | I2C Clock (400 kHz Fast Mode) |
| **D12** | WS-TX01 DATA | VirtualWire RF Modulator Output |
| **D11** | Oscilloscope / Probe | **Debug Timing Pin:** LOW during transmission, HIGH when idle |
| **D13** | Onboard LED | Visual blink on RF transmit / Solid when button pressed |
| **D2** | Switch 1 (SW1) | Active-LOW button: 6-Face Calibration step advance |
| **D3** | Switch 2 (SW2) | Active-LOW button: Tare / Zero orientation reset |
| **5V / GND** | MPU-6050 & WS-TX01 | System Power Rails |

### B. STM32F446RE Receiver & Processing Node
| STM32 Pin | Peripheral Function | Function / Notes |
| :--- | :--- | :--- |
| **PB4 (D5)** | GPIO Input / EXTI | WS-RX21 433 MHz RF Data input |
| **PA2 (D1)** | USART2_TX | USB Virtual COM Port (115200 baud to laptop) |
| **PA3 (D0)** | USART2_RX | USB Virtual COM Port receiver |
| **PC13** | GPIO Input (EXTI13) | Onboard Blue Button B1 (Tare / Reset / Calibration) |
| **PA5 / PB10** | TIM2 CH1 / CH3 | Hardware PWM / System Timing |
| **PB8 / PB9** | I2C1 (SCL / SDA) | Dedicated for Direct MPU-6050 connection (Phase 2) |

---

## 3. Chronological Development & Milestones

### Milestone 1: Distributed RF Architecture Setup
* **Implementation:** The Arduino Nano was programmed to burst-read 14 raw bytes from the MPU-6050 (`0x3B` to `0x48`) via I2C at 400 kHz.
* **Framing Structure:** Created a 17-byte packed binary struct [`ImuPacket_t`](ardiuno/tx_modue/tx_modue.ino#L68-L80):
  ```c
  #pragma pack(push, 1)
  typedef struct {
      uint8_t  magic;     // 0xAA (Packet sync header)
      uint8_t  seq;       // Rolling counter (0-255) for packet drop tracking
      uint8_t  buttons;   // Bit 0: SW1 (Calib), Bit 1: SW2 (Tare/Zero)
      int16_t  ax, ay, az;// Raw 16-bit Accelerometer readings
      int16_t  temp;      // Raw 16-bit Die Temperature
      int16_t  gx, gy, gz;// Raw 16-bit Gyroscope readings
  } ImuPacket_t;          // Total = 17 bytes
  #pragma pack(pop)
  ```
* **VirtualWire Layer:** Data broadcasted over 433.92 MHz ASK at 2000 bps.

---

### Milestone 2: Advanced Mathematical Driver Engine on STM32
Rather than overburdening the 8-bit Arduino Nano with floating-point calculations, the heavy signal processing was assigned to the STM32F446RE Cortex-M4F in [`mpu6050.h`](Drivers/MPU6050/Inc/mpu6050.h) and [`mpu6050.c`](Drivers/MPU6050/Src/mpu6050.c):

1. **Unit Scaling:** Raw $16\text{-bit}$ integers converted to engineering units ($g, \text{m/s}^2, \text{deg/s}, ^\circ\text{C}$).
2. **6-Parameter Accelerometer Calibration:**
   $$a_{\text{cal}} = (a_{\text{raw}} - \text{Bias}) \cdot \text{Scale}$$
   Implemented an interactive 6-face calibration state machine (Z+, Z-, X+, X-, Y+, Y-) triggered wirelessly via SW1.
3. **Linear Temperature Drift Compensation:**
   $$\omega_{\text{comp}} = (\omega_{\text{raw}} - \text{Bias}_{\text{gyro}}) - \left[ \text{Coeff}_{\text{temp}} \cdot (T - T_{\text{ref}}) \right]$$
4. **Adaptive Exponential Moving Average (EMA) Software Filter:**
   $$y[n] = \alpha \cdot x[n] + (1 - \alpha) \cdot y[n-1]$$
   * When stationary ($|\Delta a| < 0.04\text{g}$): $\alpha_{\text{static}} = 0.08$ for smooth, noise-free zeroing.
   * When in motion ($|\Delta a| \ge 0.04\text{g}$): $\alpha_{\text{dynamic}} = 0.75$ to preserve responsiveness without phase lag.

---

### Milestone 3: RF Throughput Analysis & The "95% Data Loss" Discovery
During live testing, telemetry arrived at the STM32 at only **4 to 5 packets per second (4–5 Hz)** despite the MPU-6050 internal ADC running at 100 Hz / 200 Hz.

#### A. Mathematical Derivation of the 433 MHz Bottleneck
VirtualWire does not send raw bytes directly; it formats packets to ensure DC-balance across ASK radio:
1. **Framing:** 17-byte payload $+$ 1-byte length $+$ 2-byte CRC-16 $= 20\text{ bytes}$ ($160\text{ bits}$).
2. **4-to-6 Bit Symbol Encoding:** Every 4-bit nibble is converted into a 6-bit DC-balanced symbol:
   $$\text{Encoded bits} = 20 \text{ bytes} \times 2 \times 6 = 240\text{ bits}$$
3. **Header:** 8 symbols (36-bit preamble + 12-bit sync word `0xB38`) $= 48\text{ bits}$.
4. **Total On-Air Size:**
   $$\text{Bits on Air} = 48\text{ (header)} + 240\text{ (data + CRC)} = \mathbf{288\text{ bits}}$$
5. **Air Time ($T_{\text{tx}}$) at 2000 bps:**
   $$T_{\text{tx}} = \frac{288\text{ bits}}{2000\text{ bps}} = \mathbf{144\text{ ms}}$$
6. **Total Loop Cycle:**
   $$T_{\text{loop}} = 144\text{ ms (RF TX)} + 20\text{ ms (delay)} + 5\text{ ms (I2C/UART)} \approx 170 - 200\text{ ms} \implies \mathbf{4.5\text{ to }5\text{ Hz}}$$

#### B. The 95% Sensor Loss Reality
Because the Arduino was blocked inside `vw_wait_tx()` for $144\text{ ms}$, it only polled the MPU-6050 5 times per second. During each $200\text{ ms}$ interval, the MPU-6050 updated its internal registers 20 to 40 times. **~95% of all motion samples were overwritten and discarded before they could be read.**

---

### Milestone 4: Hardware Timing Instrumentation (Pin D11 & Scope Debugging)
To measure and prove this timing physically on an oscilloscope or logic analyzer:
* **Pin D11** was repurposed as a dedicated timing probe.
* **Critical Library Nuance:** `vw_setup()` defaults Pin 11 to input for the receiver. The probe was explicitly initialized as an output *after* `vw_setup()`:
  ```cpp
  vw_set_tx_pin(TX_PIN);
  vw_setup(RF_BAUDRATE);

  // Override VirtualWire default
  pinMode(DEBUG_PIN, OUTPUT);
  digitalWrite(DEBUG_PIN, HIGH); // Idle state: 5V
  ```
* **Active-LOW Measurement:** In [`tx_modue.ino`](ardiuno/tx_modue/tx_modue.ino#L222-L230):
  ```cpp
  digitalWrite(DEBUG_PIN, LOW);   // Drop to 0V at TX start
  vw_send((uint8_t *)&tx_packet, sizeof(tx_packet));
  vw_wait_tx();
  digitalWrite(DEBUG_PIN, HIGH);  // Return to 5V at TX end
  ```
* **Verification:** The oscilloscope displays a negative pulse of **$144\text{ ms}$**, confirming the on-air packet duration.

---

### Milestone 5: Inertial Navigation Reality Check & Double Integration
When discussing linear distance estimation ($s = \iint a \, dt$), we evaluated the limits of consumer MEMS IMUs:

> [!WARNING]
> #### Why Pure Double Integration Fails Without Drift Mitigation
> 1. **Tilt Error Leaks Gravity:** A tilt error of just **$1^\circ$** causes horizontal gravity contamination:
>    $$a_{\text{err}} = 9.81 \cdot \sin(1^\circ) \approx 0.171\text{ m/s}^2$$
>    Integrating over 5 seconds yields over **$2.14\text{ meters}$ of phantom displacement**:
>    $$s_{\text{err}} = \frac{1}{2} (0.171) (5^2) \approx 2.14\text{ m}$$
> 2. **Velocity Runaway:** When movement stops, tiny accelerometer noise offsets prevent velocity from reaching $0$. The calculated position drifts indefinitely while stationary.

#### The Solutions Implemented & Planned:
1. **For Walking Motion:** **Pedestrian Dead Reckoning (PDR)**.
   * Step detection via acceleration norm peaks ($\|a\| = \sqrt{a_x^2 + a_y^2 + a_z^2}$).
   * Step length estimation ($L \approx 0.7\text{ m}$ or Weinberg formula).
   * Heading propagation: $X_{k+1} = X_k + L\cos\theta$, $Y_{k+1} = Y_k + L\sin\theta$.
2. **For Controlled Sliding on a Table:** **Gated Integration with ZUPT**.
   * Pushbutton (PC13 / Blue Button) marks start and end of sliding.
   * Bounding active motion to $1 - 2\text{ seconds}$ prevents $t^2$ error growth.
   * At button stop: clamp $v = 0$ immediately to eliminate runaway.

---

### Milestone 6: Architectural Evolution to Autonomous Mobile Node
To overcome the 433 MHz 5 Hz bottleneck and achieve **100 Hz continuous IMU processing**, the project transitioned to an **autonomous mobile node**:

```
[ MPU-6050 IMU ]
       │  I2C1 @ 400 kHz (PB8/PB9) - 100 Hz Continuous Sampling
       ▼
[ STM32F446RE Processing Core ]
       ├─► Hardware FPU (Single-cycle float math)
       ├─► High-Precision Timer dt (DWT / TIM2)
       ├─► Adaptive EMA + ZUPT Gated Integration
       │
       ▼  SPI DMA (Zero CPU overhead)
[ SPI TFT LCD Display ]
   (Real-time distance, speed, step count, orientation)
```

---

## 4. Key Questions & Engineering Insights Resolved

### Q1: What is `magic` and `seq` in the packet structure?
* **`magic` (`0xAA`):** A fixed identifier byte used by the receiver to verify that incoming data is a valid IMU frame rather than ambient RF noise.
* **`seq`:** A rolling counter ($0 \to 255$) used to detect dropped packets and track frame order.

### Q2: Do we need to read all 16 bits per axis?
* **Yes.** On the $\pm 2\text{g}$ range, 16 bits provides **$0.061\text{ mg}$ ($0.0006\text{ m/s}^2$)** resolution. Dropping to 8 bits worsens resolution to **$15.6\text{ mg}$ ($0.15\text{ m/s}^2$)**, which causes massive integration error.

### Q3: How many decimal places are physically meaningful?
* **Acceleration:** **3 decimal places** (`0.001 g` or `1 mg`). The sensor's noise floor is $\approx \pm 3 - 5\text{ mg}$; further digits represent electrical noise.
* **Gyroscope:** **1 to 2 decimal places** (`0.1 dps`).
* **Distance:** **2 to 3 decimal places** (`0.01 m` = centimeters).

### Q4: Can we shorten the 288-bit RF packet?
* **Yes, partially:** Dropping `temp` (saves 24 bits) and `magic` (saves 12 bits) reduces the packet from 288 to 252 bits ($126\text{ ms}$).
* **Limit:** The 84-bit fixed VirtualWire overhead (preamble, sync, length, CRC) cannot be removed. 433 MHz ASK cannot exceed $\approx 15 - 20\text{ Hz}$, which is why direct I2C or 2.4 GHz NRF24L01+ is necessary for 100 Hz navigation.

---

## 5. Current Active Architecture & File Directory (Phase 6.2)

Rather than stopping at STM32 `I2C1` (the original Phase 2 idea), the project evolved into a **standalone handheld ESP32-WROOM-32D navigation computer** paired with a **wireless HC-05 → STM32F446RE telemetry analyzer**:

* **Handheld ESP32 (`ardiuno/esp32_nav_standalone/`):**
  * **Core 1 (`200 Hz`, Priority 5):** `MPU6050_IMU` (`100 kHz` I2C, `±2g / ±500 dps`, `42 Hz` DLPF, verified register readback, `TEMP_OUT` + stuck-bus sanity checks), continuous stillness-gated `400`-sample calibration, `lastSampleUs` anchored to valid reads, `IMU_STALE` outage reporting, acceleration-gated `MadgwickAHRS`, entry/exit hysteresis `StationaryDetector` (`4.5 °/s`, `0.45 m/s²`, `125 ms` enter / `35 ms` exit), and **2D Planar `NavEngine`** (`NAV_PLANAR_2D_MODE = 1`, `vz = 0, pz = 0`, 2D path length).
  * **Core 0 (`~25 FPS` UI + `20 Hz` BT):** `ST7789_DMA` (`SPI3_HOST @ 20 MHz`, dual `15,360 B` DMA strip buffers) rendering `NAV-2D` map & `IMU-DIAG` pages (`NavUI`), plus `vBtTelemetryTask` streaming **52-byte v2 frames (`NavPacket_t`)** with CRC-8 over Bluetooth SPP to HC-05 (`00:00:13:01:AF:06`).
* **Base Analyzer STM32 (`Core/` + `mpu6050_001.ioc`):**
  * Direct-register `UART4` ISR (`PA0`/`PA1` @ `38400` bps) → 512-byte ring buffer → sliding-window 52B v2 parser (`nav_parser.c` with `version_errors` and idle-timeout sequence resync) → `1 Hz` dashboard or `20 Hz` timestamped CSV (`rx_ms`, `'c'` toggle) over ST-Link `USART2` (`115200` bps), with `4 KB` stack reservation and CubeMX `USER CODE` blocks.

```text
mpu6050_001/
├── Core\
│   ├── Inc\ (main.h, hc05_uart.h, nav_protocol.h, nav_parser.h, stm32f4xx_it.h)
│   └── Src\ (main.c, hc05_uart.c, nav_parser.c, stm32f4xx_it.c, stm32f4xx_hal_msp.c)
├── ardiuno\
│   ├── esp32_nav_standalone\   # Active handheld firmware (.ino, imu, ahrs, engine, ui, dma, protocol)
│   ├── esp32_st7789_test\      # ST7789 SPI DMA verification utility
│   ├── hc05_config\            # HC-05 AT setup & loopback utilities
│   ├── esp32_spp_test\         # Legacy Phase 3 dual-MCU 18-byte v1 reference
│   └── tx_modue\ / archive_rf\ # Archived Phase 1 Nano + 433 MHz prototype
└── docs\                       # Modular engineering suite (Modules 01–11)
```

---

## 6. Current Status & Roadmap Next Steps

1. **Completed Hardware/Firmware Hardening (Nov 26, 2026):**
   * Verified both builds cleanly: ESP32 (`1,136,338 B` flash / `51,656 B` RAM) and STM32 (`20,500 B` text / `92 B` data / `7,364 B` bss, 0 warnings).
   * Enabled **2D Planar mode**, **`±500 dps` gyro**, **ZUPT exit hysteresis**, **true `dt` across dropped I2C reads**, **IMU config readback + `NAV_STATUS_IMU_STALE` outage reporting**, **reboot-safe STM32 sequence resync**, and **CSV `rx_ms` timestamps**.
2. **Completed Field Walk Validation ([walking_2.txt](ardiuno/esp32_nav_standalone/walking_2.txt), `206` 1 Hz Blocks / `3,936` Packets):**
   * **Verified Fixes vs. [walking.txt](ardiuno/esp32_nav_standalone/walking.txt):** Zero CRC/version/UART errors and **`0` fake sequence gaps** across reboots (vs `306` prior); **`24/24 s` (`100%`) desk `ZUPT` lock** (`0.000 m` drift, Yaw drift `-1.51 °/min`); strict **`Z = 0.000 m`**; and **180° U-turn Yaw accuracy of `170.5°–178.8°`** (vs `-156°..-160°` skew previously).
   * **Bus Stability Contrast:** Boot 3 (`t=162..205s`, Walks 6–8) ran completely error-free (**`0` I²C errors at steady `200.0 Hz`**, `dt = [4886..5042] µs`), whereas Boots 1–2 still experienced breadboard I²C stalls (`185` / `1,158` errors, `max dt = 30,040 µs`).
   * **Remaining Under-Read (`4.00–4.20 m` actual → `1.52–3.02 m` P2D / `2.19–3.38 m` Path; best Walk 8 `3.018 m` / `3.380 m`):** Driven by (a) a consistent **`-0.12 m` to `-0.55 m` initial backward launch dip** across all 8 walks as `Pitch` shifts `+2.5°..+4.6°` under `effBeta` throttling, (b) single-scalar `1g-Norm` calibration (`14,683–14,696 LSB` vs `16,384`) leaving per-axis zero-g offsets unsubtracted, and (c) pressing `SW1` Pause slightly before `ZUPT` settles on early turns (e.g. Walk 7).
3. **Next Software & Hardware Milestones:**
   * **Operational / Software:** Hold `~0.5–1 s` steady after unpausing and wait for LCD `ZUPT` before pausing; upgrade startup/factory calibration to subtract **per-axis accelerometer zero-g biases** (instead of normalizing solely by scalar `1g-Norm`).
   * **Custom PCB Layout:** Route dedicated ground plane and physically separate `GPIO 21/22` (`I2C`) from `GPIO 18/23` (`20 MHz` SPI) with short traces and `4.7 kΩ` I2C pull-ups to make Boot 3's `0`-error `200.0 Hz` I²C performance permanent and restore `400 kHz` I2C cleanly.
