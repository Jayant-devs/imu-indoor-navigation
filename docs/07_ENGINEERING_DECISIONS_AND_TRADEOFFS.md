# Module 07: Engineering Decisions & Design Trade-Offs
## Rigorous Architectural Rationale, Rejected Alternatives & System Limits

In professional embedded engineering, there is no such thing as an "ideal" algorithm or architecture—only **trade-offs**. Every design decision balances CPU utilization, memory footprint, numerical precision, power consumption, and development complexity.

This module details the engineering decisions made in this system, the alternatives evaluated, why they were rejected, and the trade-offs accepted.

---

## 1. Historical Phase 3 Dual-MCU Split vs. Single-MCU Design *(Superseded in Phase 5–6 — see Section 8)*

*(Note: During Phase 3 [`esp32_spp_test`], the STM32 computed dead-reckoning at 50 Hz over HC-05. In Phase 5–6 [`esp32_nav_standalone`], 200 Hz kinematics moved onto ESP32 Core 1 with the STM32 serving as the wireless telemetry & CSV bridge, while keeping full Core 1 vs. Core 0 RTOS isolation.)*

| Metric | Phase 3 Historical Split (ESP32 → STM32) | Phase 5–6 Active: Standalone ESP32 + STM32 Analyzer | Alternative: Naive Single-Core MCU |
|---|---|---|---|
| **Separation of Hard vs. Soft Real-Time** | Split across chips: ESP32 sampled; STM32 integrated at 50 Hz. | **Dual-Core ESP32**: Core 1 Pri-5 (`200 Hz` IMU + Nav); Core 0 Pri-2/1 (`ST7789 DMA` + `20 Hz` BT). | Poor: Radio/UI stalls directly jitter I2C sampling. |
| **Wireless Impact on Integration** | 50 Hz RF drops degraded position integration on STM32. | **Decoupled**: Core 1 integrates locally at `200 Hz`; HC-05 link drops never affect navigation. | Blocking BT/USB stalls kinematic loop. |
| **System Modularity** | STM32 required for kinematics. | **Standalone Handheld + Base Bridge**: ST7789 shows live 2D map untethered; STM32 logs 20 Hz CSV. | Requires long USB tether for logging. |

* **Original Problem**: Bluetooth Classic SPP has non-deterministic latency and protocol stack overhead that conflicts with hard real-time sensor integration on a single-core MCU.
* **Why Initially Split (Phase 3)**: Offloading kinematics to the STM32 isolated 400 kHz I2C and AHRS on ESP32 from desktop serial printing.
* **Why Unified onto Dual-Core ESP32 (Phase 5–6)**: Pinning `vImuNavTask` (`Priority 5`) to ESP32 **Core 1** and `vDisplayTask` (`Priority 2`) + `vBtTelemetryTask` (`Priority 1`) to **Core 0** gives zero-latency **200 Hz** navigation and local 2D graphics while retaining untethered HC-05 → STM32 logging (see Section 8).

---

## 2. Madgwick IMU Filter vs. Complementary Filter vs. Extended Kalman Filter (EKF)

| Property | Complementary Filter | Selected: Madgwick IMU Filter | Extended Kalman Filter (EKF) |
|---|---|---|---|
| **Mathematical Basis** | Linear blend of frequency domains ($\alpha \cdot \text{Gyro} + (1-\alpha) \cdot \text{Accel}$) | Analytically derived gradient descent on $S(3)$ quaternion manifold | Recursive state estimation with dynamic covariance updating |
| **Computational Cost** | $\approx 20$ FLOPs (Extremely low) | **$\approx 85$ FLOPs (Low)** | $> 800$ FLOPs ($n \times n$ matrix inversions) |
| **Attitude Representation** | Euler angles (Gimbal lock prone) | **Unit Quaternion (Singularity-free)** | Quaternion or State Error Vector |
| **Dynamic Accuracy** | Poor during rapid multidimensional turns | **High**: Accounts for non-linear coupling of angular rates | Optimal in minimum-mean-square-error sense |
| **Tuning Parameters** | Single cutoff filter parameter $\alpha$ | **Single physical parameter $\beta$ (Gyro error)** | Tuning covariance matrices $\mathbf{Q}$ and $\mathbf{R}$ ($> 16$ variables) |

* **Original Problem**: Fusing 3-axis accelerometer and 3-axis gyroscope data to track 3D orientation without gimbal lock or explosive drift.
* **Why Selected**: Madgwick's algorithm achieves orientation accuracy comparable to an EKF at a fraction of the computational burden. It directly minimizes the non-linear gravity error function on the quaternion sphere using analytical gradient descent.
* **Rejected Alternative (Complementary Filter)**: A simple complementary filter cannot handle the cross-axis Coriolis coupling that occurs during simultaneous roll, pitch, and yaw rotations.
* **Rejected Alternative (EKF)**: An EKF requires calculating and inverting $7 \times 7$ covariance matrices at 200 Hz. While possible on an ARM Cortex-M4, it would consume $> 60\%$ of CPU time with negligible accuracy improvement over Madgwick for a 6-DOF sensor.
* **Remaining Limitation**: In a 6-DOF configuration without a magnetometer, Madgwick cannot observe or correct heading (Yaw). Yaw drifts over time.

---

## 3. Sensor Full-Scale Ranges ($\pm 2\text{g} / \pm 500^\circ/\text{s}$ vs. $\pm 250^\circ/\text{s}$ & $\pm 16\text{g}$)

| Range Setting | Accelerometer Sensitivity | Gyroscope Sensitivity | Quantization Noise ($a$) | Quantization Noise ($\omega$) |
|---|---|---|---|---|
| **Selected: $\pm 2\text{g} / \pm 500^\circ/\text{s}$** | **$16,384\text{ LSB/g}$** | **$65.5\text{ LSB}/(^\circ/\text{s})$** | **$0.0006\text{ m/s}^2/\text{LSB}$** | **$0.0153^\circ/\text{s}/\text{LSB}$** |
| Previous: $\pm 2\text{g} / \pm 250^\circ/\text{s}$ | $16,384\text{ LSB/g}$ | $131.0\text{ LSB}/(^\circ/\text{s})$ | $0.0006\text{ m/s}^2/\text{LSB}$ | $0.0076^\circ/\text{s}/\text{LSB}$ |
| High-g: $\pm 16\text{g} / \pm 2000^\circ/\text{s}$ | $2,048\text{ LSB/g}$ | $16.4\text{ LSB}/(^\circ/\text{s})$ | $0.0048\text{ m/s}^2/\text{LSB}$ | $0.0610^\circ/\text{s}/\text{LSB}$ |

* **Original Problem**: Earlier bench tests used $\pm 250^\circ/\text{s}$ for maximum gyro resolution, while keeping $\pm 2\text{g}$ for fine linear acceleration sensitivity.
* **Why Updated to $\pm 500^\circ/\text{s}$ ([mpu6050_imu.h](../ardiuno/esp32_nav_standalone/mpu6050_imu.h#L38-L82))**: Real back-and-forth walking captures (`walking.txt`) showed handheld U-turns hitting 1-second averages over `112°/s` (where brief wrist twists can peak above `250°/s` and clip yaw). Raising gyro full scale to $\pm 500^\circ/\text{s}$ prevents turn saturation with only a negligible `0.0077°/s` LSB step increase, while keeping $\pm 2\text{g}$ acceleration resolution untouched. Register write/readback verification in `begin()` ensures the chip never silently stays at its `±250°/s` power-on default.
* **Rejected Alternative ($\pm 16\text{g}$)**: Designed for crashes/drones; degrades acceleration resolution $8\times$, hurting dead-reckoning.

---

## 4. Sampling Strategy: 200 Hz Standalone Kinematics + 20 Hz Full Telemetry

* **Active Architecture (`esp32_nav_standalone`)**:
  1. `vImuNavTask` samples, fuses (`MadgwickAHRS`), and integrates (`NavEngine`) locally on ESP32 Core 1 at **$200\text{ Hz}$** ($T = 5.0\text{ ms}$), keeping `lastSampleUs` anchored strictly to valid I²C reads so dropped packets do not erase elapsed `dt`.
  2. `vBtTelemetryTask` broadcasts the full **52-byte v2 diagnostic packet at `20 Hz`** (`1,040 bytes/s` = `27%` of 38,400 baud UART capacity), giving the STM32 bridge full-rate CSV capture without affecting Core 1 integration rate or ST7789 DMA FPS.
* *(Historical Note: Phase 3 `esp32_spp_test` previously decimated 4:1 to send 18-byte packets at 50 Hz = `900 B/s` before kinematics moved directly onto the ESP32.)*

---

## 5. Binary 52-Byte v2 Packet Protocol vs. ASCII JSON/CSV

| Metric | ASCII CSV / JSON Stream | Selected: 52-Byte Packed Binary v2 Protocol |
|---|---|---|
| **Frame Size** | $\approx 110$ to $160$ bytes per sample | **Exactly 52 bytes (Fixed)** |
| **Bandwidth @ 20 Hz** | $\approx 2,600\text{ B/s}$ ($68\%$ of 38400 baud, zero margin) | **$1,040\text{ bytes/s}$ ($27\%$ of 38400 baud — $73\%$ idle margin)** |
| **Parsing Overhead** | High: Requires CPU-heavy string parsing (`atof`, `strtok`) | **Minimal: Fixed-offset LE unpacking (`NavProtocol_Deserialize`)** |
| **Data Integrity** | None: No checksum (relies on newline termination) | **Magic (`0xAA`) + Version (`0x02`) + CRC-8 (`0x07`)** |
| **Framing Ambiguity** | Prone to desync on dropped comma or newline | **Sliding-window `memmove()` resynchronization** |

* **Original Problem**: Reliable wireless transmission of full standalone navigation & health state (`Pos`, `Vel`, `Lin-Acc`, `R/P/Y`, `Path`, `IMU Hz`, `dt [min..max]`, `1g Norm`, `I2C Err`, `UI FPS`) over the `38400` baud HC-05 link for battery walk analysis.
* **Why Selected**: Packing all 22 diagnostic fields into 52 binary bytes at `20 Hz` fits comfortably on `38400` baud while allowing the STM32 bridge to output either clean `1 Hz` dashboards or full-rate `20 Hz` CSV streams (`'c'`) over `115200` baud USB ST-Link.
* **Remaining Limitation**: Binary frames are not directly human-readable without the STM32 `NavParser` bridge.

---

## 6. Hard Zero-Velocity Update (ZUPT) vs. Continuous Integration

* **Original Problem**: Low-cost MEMS accelerometers exhibit constant thermal zero-g bias drift ($\approx 0.02$ to $0.05\text{ m/s}^2$). In continuous integration, velocity drifts linearly and position drifts quadratically ($p(t) = \frac{1}{2} b_a t^2$).
* **Why Selected**: Hard ZUPT completely clamps velocity to $0.000\text{ m/s}$ whenever the device is stationary. This breaks the error integration chain during every resting interval, preventing infinite drift.
* **Rejected Alternative (High-Pass Velocity Filter)**: Filtering velocity through a high-pass filter attenuates constant drift, but distorts true constant-velocity movement (e.g., riding an elevator or walking at constant speed).
* **Remaining Limitation**: ZUPT prevents drift *while stationary*, but does not retroactively remove position errors that accumulated during the preceding movement window.

---

## 7. 6-DOF IMU (MPU-6050) vs. 9-DOF MARG Sensor (With Magnetometer)

* **Original Problem**: Earth's gravity vector has zero horizontal projection. An IMU without a magnetic compass cannot observe absolute heading (Yaw).
* **Trade-Off Acknowledgment**:
  * **Roll & Pitch**: Fully observed and stabilized by Earth's gravity vector.
  * **Yaw**: Relative to startup heading only; subject to slow gyroscope thermal drift (bench captures measured **`-1.34°` to `-1.51°` per minute** stationary after calibration).
* **Why MPU-6050 Was Selected for This Project**:
  1. Low cost, wide availability, and simple I2C interface.
  2. Magnetometers in indoor environments are notoriously unreliable due to **magnetic anomalies** (steel rebar in floors, computer power supplies, electrical conduits), which distort absolute heading readings far worse than gyro drift.
* **Future Upgrade Path**: Adding an external I2C magnetometer (e.g. QMC5883L or BMM150) to the ESP32 and extending Madgwick from 6-DOF IMU to 9-DOF MARG (Magnetic, Angular Rate, Gravity) fusion.

---

## 8. Standalone ESP32 (`esp32_nav_standalone`) + STM32 Analyzer vs. Split Kinematics

* **What Changed:** Moved `NavEngine` (200 Hz trapezoidal integration + ZUPT + `TrailSPSCQueue`) onto ESP32 Core 1 (`Priority 5`), added the local `ST7789_DMA` 240×320 display on Core 0 (`Priority 2`), and converted the STM32 into a wireless 52-byte v2 bridge + `'c'` CSV analyzer (`Core/Src/main.c`).
* **Why We Did It:**
  1. **Higher Kinematic Rate (`200 Hz` vs `50 Hz`):** Integrating locally at `200 Hz` eliminates wireless packet-loss gaps from affecting position/path math and updates the handheld trajectory map instantaneously.
  2. **Untethered Battery Testing:** Streaming 52-byte v2 frames over HC-05 → STM32 `USART2` gives full internal diagnostics (`dt [min..max]`, `1g-Norm`, `I2C Err`, `UI FPS`, `Pos/Vel/Lin-A`) on a laptop without a long USB cable or Windows Bluetooth COM-port freezes.

---

## 9. `100 kHz` I2C + Burst Validation vs. `400 kHz` Next to `20 MHz` SPI

* **What Changed:** Lowered MPU-6050 I2C from `400 kHz` to **`100 kHz`**, increased `Wire.setTimeOut(10)`, added `STOP` bus recovery, and rejected `0x0000`/`0xFFFF` or `> 5°C` single-sample `TEMP_OUT` jumps in [mpu6050_imu.h](../ardiuno/esp32_nav_standalone/mpu6050_imu.h#L117-L175).
* **Why We Did It:**
  1. On the ESP32 DevKit header, **`GPIO 23` (ST7789 `MOSI` @ `20 MHz`) is physically next to `GPIO 22` (`I2C SCL`)**. Live STM32 logs caught ~7–8 I2C errors/sec (`I2C Err: 14 -> 355`) and mid-burst `ACCEL_Z` corruption (`-9.90 m/s^2` spikes) at `400 kHz`.
  2. At `100 kHz`, a 14-byte burst takes `~1.55 ms` — still comfortably inside our `5.0 ms` (`200 Hz`) sample period — and achieved **`0` I²C errors at steady `200.0 Hz`** during Boot 3 of `walking_2.txt`.

---

## 10. ST7789 `SPI3_HOST` (`VSPI`) @ `20 MHz` vs. `40 MHz` & Pin Relocation

* **What Changed:** Switched display SPI host from `SPI2_HOST` (`HSPI`) to **`SPI3_HOST` (`VSPI`)** on `SCK=18, MOSI=23, CS=5`, capped SPI clock at **`20 MHz`**, and relocated `TRIGGER_PIN` from `GPIO 18` → **`GPIO 27`**.
* **Why We Did It:** `SPI2_HOST` rejected VSPI IOMUX pins (`18/23/5`), `40 MHz` over breadboard jumper wires produced a white screen due to signal integrity limits, and `GPIO 18` was reassigned to hardware VSPI `SCK`.

---

## 11. 2D Planar Kinematics (`NAV_PLANAR_2D_MODE`), Hysteresis ZUPT & True-dt Preservation

* **What Changed:**
  1. Added `#define NAV_PLANAR_2D_MODE 1` in [nav_engine.h](../ardiuno/esp32_nav_standalone/nav_engine.h#L18) (`pz = vz = 0`, 2D Euclidean `path_length = sqrt(dp_x^2 + dp_y^2)` while keeping 3D quaternion gravity removal and `raw_lin_az` diagnostics).
  2. Added symmetric entry/exit hysteresis (`4.5 dps`, `0.45 m/s^2`, `25` enter = `125 ms`, `7` exit = `35 ms` with `3×` strong-step bypass) in `StationaryDetector` ([madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L216-L280)).
  3. Anchored `lastSampleUs = nowUs` inside `if (imu.readSensor(...))` in [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L311-L318).
* **Why We Did It:** Analysis of the 373-block `walking.txt` field capture revealed three root flaws: World `Z` drifted `-0.63` to `-3.57 m` on flat floor walks, single-sample exit dropped `ZUPT` on `SW1` clicks and gyro I²C glitches while standing still, and overwriting `lastSampleUs` on failed I²C reads (~10/s) threw away ~6–9% of elapsed `dt`—causing 180° U-turns to under-rotate (`-158°` to `-163.5°`).
* **Field Verification ([walking_2.txt](../ardiuno/esp32_nav_standalone/walking_2.txt)) & Remaining Trade-Off:** The second walk test (`3,936` packets, `0` Gaps/CRC) confirmed `24/24 s` (`100%`) desk `ZUPT` lock, strict `Z = 0.000 m`, and `170.5°–178.8°` U-turn yaw accuracy. Remaining `25–50%` distance under-read (`1.52–3.02 m` vs `4.00–4.20 m`) traces to dividing all axes by one scalar `1g-Norm` (`14,683–14,696 LSB` vs nominal `16,384 LSB/g`) without subtracting per-axis accelerometer zero-g biases: when hand `Pitch` shifts `+2.5°..+4.6°` at step-off under `effBeta` throttling, residual bias leaks backwards (`-0.12 m` to `-0.55 m`) before forward stride acceleration builds.
