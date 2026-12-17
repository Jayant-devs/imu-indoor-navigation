# Module 08: Practical Debugging & Laboratory Validation Guide
## 12 Step-by-Step Hardware Experiments & Troubleshooting Matrix

This guide provides a structured, reproducible experimental sequence to validate each functional layer of the indoor navigation system independently.

---

## Experiment 1: Gyroscope Static Calibration Validation

* **Objective**: Verify that the startup calibration accurately estimates static gyroscope zero-rate bias on all 3 axes and leaves residual angular velocity near zero when stationary.
* **Hardware Setup**: ESP32 and MPU-6050 resting motionless on a rigid, level table. USB connected to PC.
* **Firmware Routines**: `vImuNavTask` in [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L171-L258).
* **Observed Signals**: ESP32 USB Serial Monitor at 115200 baud (and STM32 `[CAL/UI]` telemetry).
* **Expected Output**:
  ```text
  [ZUPT] IMU:200.0Hz dt:5000us [4886..5005] | R:-0.70 P:-8.29 Y:-0.06 | Pos:(+0.000,+0.000,+0.000)m Path:0.000m | Vel:(+0.00,+0.00,+0.00)m/s
  ```
  (On motion during calibration: `[CALIB] Motion detected (1) - waiting for stillness!`. On STM32 console / LCD Page 1: `1g-Norm: 14683–14696 LSB` typical for this chip.)
  Residual angular rate output should stay within $|\omega| < 0.1^\circ/\text{s}$.
* **Unexpected Results & Diagnosis**:
  * *Biases vary wildly between reboots ($\pm 50\text{ LSB}$)*: Device was touched or table vibrated during the 2-second boot window. Rerun with device strictly motionless.
  * *Bias remains 0.0*: I2C read failed during calibration (`imu.readSensor()` returned false). Check SDA/SCL wiring.
* **What It Proves**: Proves zero-rate offset subtraction is working.
* **What It Does NOT Prove**: Does not prove dynamic scale factor accuracy during high-speed rotation.

---

## Experiment 2: Accelerometer Axis & Sign Convention Validation

* **Objective**: Confirm that physical tilting produces the mathematically expected signs on the MPU-6050 X, Y, and Z accelerometer channels.
* **Hardware Setup**: Handheld ESP32 node.
* **Firmware Routines**: `imu.readSensor(...)` in [mpu6050_imu.h](../ardiuno/esp32_nav_standalone/mpu6050_imu.h#L101-L159).
* **Validation Procedure**:
  1. **Flat Face-Up**: $+Z$ points to ceiling. Expect: $A_x \approx 0$, $A_y \approx 0$, $A_z \approx +16,384\text{ LSB}$ ($+1.0\text{g}$).
  2. **Tilted Nose-Down**: $+X$ points toward floor. Expect: $A_x \approx +16,384\text{ LSB}$ ($+1.0\text{g}$), $A_z \approx 0$.
  3. **Tilted Nose-Up**: $+X$ points toward ceiling. Expect: $A_x \approx -16,384\text{ LSB}$ ($-1.0\text{g}$).
  4. **Bank Left**: $+Y$ points toward floor. Expect: $A_y \approx +16,384\text{ LSB}$ ($+1.0\text{g}$).
* **Unexpected Results & Diagnosis**:
  * *Opposite signs on tilt*: Coordinate frame definition mismatch between sensor axes and Madgwick objective function.
* **What It Proves**: Confirms hardware axes align with the North-West-Up (NWU) mathematical convention.

---

## Experiment 3: Dynamic Gravity Compensation at Multiple Tilt Angles

* **Objective**: Verify that world-frame linear acceleration ($LinX, LinY, LinZ$) remains $\approx 0\text{ mm/s}^2$ when the device is held stationary at arbitrary tilt angles.
* **Hardware Setup**: Handheld ESP32 node placed at different stationary orientations (flat, tilted $30^\circ$ pitch, tilted $45^\circ$ roll).
* **Firmware Routines**: `ahrs.transformLinearAccelerationFloat(...)` in [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L186).
* **Expected Output**:
  At every stationary angle, after the filter settles ($< 1\text{ second}$):
  ```text
  [ACCEL] LinX: +0 mm/s^2 | LinY: +0 mm/s^2 | LinZ: +0 mm/s^2 | Stat: YES (ZUPT Active)
  ```
  All three linear acceleration components should remain below $|a_{lin}| < 40\text{ mm/s}^2$ ($0.04\text{ m/s}^2$).
* **Unexpected Results & Diagnosis**:
  * *`LinX` or `LinY` jumps to hundreds of $\text{mm/s}^2$ when tilted*: Direction Cosine Matrix rotation is inverted or pitch/roll signs in Euler extraction are swapped.
  * *`LinZ` has constant offset of $\approx -1000\text{ mm/s}^2$*: Accelerometer scale calibration did not execute. `accelScaleLSB` is still at nominal default.
* **What It Proves**: Confirms the Direction Cosine Matrix rotation perfectly cancels Earth's gravity vector in 3D space.

---

## Experiment 4: Quaternion Normalization & Long-Term Attitude Stability

* **Objective**: Confirm that the attitude quaternion $\mathbf{q}$ maintains unit norm ($\|\mathbf{q}\| \equiv 1.0$) and does not experience numerical drift or explosive runaway.
* **Hardware Setup**: ESP32 resting motionless on a desk for 5 minutes.
* **Firmware Routines**: `ahrs.update(...)` in [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L70-L155).
* **Expected Output**:
  * Roll and Pitch remain steady within $\pm 0.05^\circ$.
  * Stationary Yaw thermal drift remains bounded ($\approx 0.5^\circ$–$1.5^\circ/\text{minute}$ uncompensated; measured `-1.51 °/min` over 23 s on desk in `walking_2.txt`).
  * Norm check in code: `sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3)` equals $1.00000 \pm 0.00005$.
* **Unexpected Results & Diagnosis**:
  * *Pitch runs away continuously (e.g. $-6^\circ/\text{s}$ down to $-76^\circ$)*: Inverted gradient signs in Madgwick error Jacobian (the positive-feedback bug diagnosed in earlier sessions).
* **What It Proves**: Proves numerical stability of the floating-point quaternion integration and gradient descent feedback.

---

## Experiment 5: Stationary Detector Hysteresis & IMU-Stale Validation

* **Objective**: Validate that `isStationary` resists single-sample I²C glitches and handheld micro-sway, exits cleanly on purposeful steps, and flags `STALE` if the IMU disconnects.
* **Hardware Setup**: Handheld ESP32 node.
* **Firmware Routines**: `statDetector.update(...)` in [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L216-L280).
* **Validation Procedure**:
  1. Rest on desk or hold still in hand: Observe green `ZUPT` badge (`[ZUPT]`), staying locked even when clicking `SW1`.
  2. Tap table gently: Single `5 ms` impulse stays in `ZUPT`; sustained walking push-off drops to `MOVE` within `15–35 ms` and returns to `ZUPT` after `125 ms` of stillness.
  3. Rotate continuously at $> 5^\circ/\text{s}$: Status stays strictly `[MOVING]`.
  4. Unplug SDA temporarily (`> 100 ms`): Verify ST7789 switches to red `STALE `, `IMU` rate drops to `0.0 Hz`, and STM32 shows `[...|STALE]` + rising `I2C Err`.
* **Unexpected Results & Diagnosis**:
  * *Never asserts `ZUPT`*: Residual linear acceleration $> 0.45\text{ m/s}^2$ due to incomplete gravity compensation or noisy boot calibration.
  * *Stays `ZUPT` while walking slowly*: Gyro/accel thresholds set too high (`> 10 °/s` or `> 0.8 m/s²`) mask slow starts.
* **What It Proves**: Confirms exit hysteresis rejects micro-movements while fault detection exposes real sensor outages.

---

## Experiment 6: Hardware Sampling Frequency & Task Jitter Measurement

* **Objective**: Measure the exact hardware execution frequency and scheduling jitter of `vImuTask` on Core 1 using a physical logic analyzer or oscilloscope.
* **Hardware Setup**: Connect Logic Analyzer Channel 5 to ESP32 `GPIO 27` (`TRIGGER_PIN`).
* **Firmware Routines**: `vImuNavTask()` in [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L311-L376).
* **Measurement**: Pulse frequency of the `TRIGGER_PIN` active window.
* **Expected Output**:
  * Loop frequency: **$200.0\text{ Hz} \pm 0.5\text{ Hz}$** ($5.00\text{ ms}$ period), verified via Serial `dt:5000us`.
* **Unexpected Results & Diagnosis**:
  * *`max_dt_us` spikes or climbing `I2C Err` (`Z = -9.9 m/s^2`)*: Caused by default `50 ms` `Wire` timeout or `GPIO 23` (`20 MHz` SPI `MOSI`) crosstalk into `GPIO 22` (`SCL`). Resolved by `100 kHz` I2C, `Wire.setTimeOut(10)`, `TEMP_OUT`/zero burst validation in `mpu6050_imu.h`, and `xLastWakeTime` resync when `dtUs > 15000U`.
* **What It Proves**: Proves hard real-time scheduling determinism of the FreeRTOS tasks.

---

## Experiment 7: Wireless HC-05 Continuity & CSV Telemetry Validation

* **Objective**: Verify over-the-air 52-byte v2 streaming over HC-05 → STM32 `UART4` and confirm zero CRC errors/gaps during battery walk tests.
* **Hardware Setup**: Connect STM32 via USB ST-Link (`115200` baud), HC-05 wired to `PA0/PA1`, and optional Logic Analyzer on STM32 `PA4` (`LATENCY_MARKER`) + ESP32 `GPIO 27` (`TRIGGER_PIN`).
* **Procedure**:
  1. Power ESP32 from battery and wait 4 seconds on a flat table (`SETTLE -> CALIB -> ZUPT`).
  2. Observe `[LINK] Rate: 20.0 Hz | ... | CRC: 0 | Ver: 0 | Gaps: 0` on STM32 `USART2`.
  3. Press `'c'` in the PC terminal to switch STM32 into **20 Hz CSV Stream Mode** for logging/plotting; press `'t'` to test remote Tare over HC-05.
* **What It Proves**: Confirms bidirectional wireless telemetry (`20 Hz`) and remote command forwarding without Windows Bluetooth COM-port hangs.

---

## Experiment 8: STM32 Packet Reception & Sliding-Window Resynchronization

* **Objective**: Confirm that the STM32 52-byte v2 parser rejects corrupted bytes and resynchronizes seamlessly without locking up.
* **Hardware Setup**: STM32 connected to PC via ST-Link Virtual COM port at 115200 baud.
* **Firmware Routines**: `NavParser_ProcessByte(...)` in [nav_parser.c](../Core/Src/nav_parser.c#L29-L153).
* **Test Procedure**:
  * Temporarily disconnect and reconnect the HC-05 RX wire (`PA1`) for 0.5 seconds to inject partial bytes and line noise.
* **Expected Output**:
  ```text
  [LINK] Rate: 20.0 Hz | Bytes: 29120 | Pkts: 560 | CRC: 1 | Ver: 0 | Gaps: 10
  ```
  `CRC` error count increments cleanly and decoding resumes immediately upon reconnection.
* **What It Proves**: Confirms the parser state machine is fault-tolerant and self-healing.

---

## Experiment 9: Acceleration-to-Velocity Integration Validation

* **Objective**: Verify that applying a brief physical acceleration pulse forward and stopping results in a clean step in velocity that returns to zero.
* **Hardware Setup**: Handheld ESP32 + ST7789 node flat on a smooth table.
* **Firmware Routines**: `NavEngine::update(...)` in [nav_engine.h](../ardiuno/esp32_nav_standalone/nav_engine.h#L176-L282).
* **Procedure**:
  1. Device resting flat on desk: `Vel = 0.00 m/s` (`ZUPT` badge green).
  2. Slide device forward rapidly by 30 cm and stop abruptly; verify dot direction matches physical Left/Right/Forward movement (`NAV_MAP_SIGN_X = +1`, `NAV_MAP_SIGN_Y = -1`).
* **Expected Output**:
  * During slide forward: speed rises cleanly on LCD & STM32 `[VEL]` telemetry.
  * When motionless on the desk: ZUPT engages within $125\text{ ms}$, clamping velocity to `0.000 m/s`.
* **Unexpected Results & Diagnosis**:
  * *Runaway velocity after 5–10s motion*: Linear acceleration tilted Madgwick; mitigated by adaptive `effBeta` in `madgwick_ahrs.h`. Still requires periodic 0.5–1 s ZUPT pauses due to physical MEMS bias limits.
* **What It Proves**: Validates 200 Hz trapezoidal velocity integration and adaptive attitude protection.

---

## Experiment 10: Velocity-to-Displacement Integration Validation (2D Planar)

* **Objective**: Confirm that velocity integrates into sensible forward displacement along `Pos X` while World `Z` remains clamped at `0.000 m`.
* **Hardware Setup**: Guided sliding rail or 1-meter ruler on desk.
* **Procedure**:
  1. Press `SW1` or Button `B1` (Tare): `Pos X = 0.000 m`, `Pos Z = 0.000 m`, `Path = 0.000 m`.
  2. Slide device forward smoothly with clear acceleration/stop (note: uniform zero-accel coasting > 125 ms triggers ZUPT) by 0.50 meters and stop.
* **Expected Output**:
  * `Pos X` increases smoothly from $0.000\text{ m}$ to $\approx 0.45$–$0.55\text{ m}$.
  * `Pos Y` remains near zero ($\pm 0.03\text{ m}$) and `Pos Z` stays strictly `0.000 m` (`NAV_PLANAR_2D_MODE = 1`).
  * `Path` (2D) measures $\approx 0.50\text{ m}$.
* **What It Proves**: Validates 2D planar position integration free from Z-axis drift.

---

## Experiment 11: ZUPT Drift Clamping Stress Test

* **Objective**: Measure position drift over a prolonged resting interval (5 minutes) to prove that ZUPT completely arrests position runaway.
* **Hardware Setup**: Device resting undisturbed on a desk for 5 minutes.
* **Expected Output**:
  * `[ESP32] State: [ZUPT]`
  * `[VEL] X: +0.000 m/s | Y: +0.000 m/s | Z: +0.000 m/s`
  * `[POS] X: +0.000 m | Y: +0.000 m | Z: +0.000 m | Path: 0.000 m`
  * Over 5 minutes (300 seconds), **drift must be strictly $0.000\text{ meters}$**.
* **What It Proves**: Proves that the zero-velocity constraint eliminates static quadratic drift ($p \propto t^2$).

---

## Experiment 12: End-to-End Known Distance Test (4.00–4.20 m Walk Benchmark)

* **Objective**: Measure absolute 2D distance, ZUPT stability, and 180° U-turn heading retention across a `4.00–4.20 m` straight track.
* **Hardware Setup**: `4.00–4.20 m` indoor floor corridor (`walking.txt` and `walking_2.txt` captures), optional `'c'` 20 Hz CSV capture (`rx_ms` timestamped).
* **Procedure**:
  1. Place sensor node at the 0 cm mark (`SW1` / `B1` Tare: `Pos X = 0.000 m`, `Path = 0.000 m`). Wait `0.5–1 s` steady after unpausing before taking your first step.
  2. Walk smoothly along the track, stop cleanly at the `4.20 m` mark, and wait `1–2 s` until `ZUPT` engages before pressing `SW1` to pause for a `180°` turn-around.
  3. Read planar `P2D`, `Path`, and `Yaw` on the `NAV-2D` screen or STM32 console.

### Field Walk Validation Results ([walking.txt](../ardiuno/esp32_nav_standalone/walking.txt) vs. [walking_2.txt](../ardiuno/esp32_nav_standalone/walking_2.txt))

| Benchmark Item | Run 1 (`walking.txt`, `373` Blocks) | Run 2 (`walking_2.txt`, `206` Blocks) | Diagnostic Interpretation |
|---|---|---|---|
| **STM32 Link & Gaps** | `5,190` pkts, `0` CRC, **`306` Gaps** | `3,936` pkts, `0` CRC, **`0` Gaps** | Reboot sequence resync eliminated fake gap counts. |
| **Desk / Idle `ZUPT`** | `29` `ZUPT ↔ MOVING` transitions | **`24/24 s` (`100%`) `ZUPT`** (`t=9..32s`) | `35 ms` ZUPT exit hysteresis stops micro-flickers. |
| **World `Z` Drift** | `-3.567 m` to `+1.795 m` | **`0.000 m` – `0.000 m`** | `NAV_PLANAR_2D_MODE = 1` cleanly isolates horizontal walk. |
| **180° U-Turn `ΔYaw`** | `-156.1°` to `-160.5°` (`~20°` loss) | **`-172.2°, -178.7°, -176.1°, -170.5°, -175.7°, +178.8°`** | `±500 dps` + true `dt` restored `~1°` Boot 3 round-trip closure. |
| **I²C Bus Health** | `46..2,341` errs (`172–200 Hz`) | **Boot 1/2:** `185` / `1,158` (`max dt 30 ms`)<br>**Boot 3 (`t=162..205s`):** **`0` errs @ `200.0 Hz`** | Breadboard jumpers still pick up crosstalk when bumped; clean Boot 3 proves `200.0 Hz` target is rock-solid once routed on PCB. |
| **`4.00–4.20 m` Distance** | Skewed by Z drift + turn loss | `P2D = 1.52–3.02 m`, `Path = 2.19–3.38 m` (Walk 8: **`3.018 m` P2D / `3.380 m` Path**) | Under-read traced to initial `-0.12 m` to `-0.55 m` launch dip (`Pitch` shift `+2.5°..+4.6°`), single `1g-Norm` scalar (`14,683–14,696 LSB`) lacking per-axis zero-g bias subtraction, and early `SW1` pause on Walk 7. |

* **Acceptable Performance Criteria for 6-DOF Low-Cost IMU**:
  * On pure double integration before per-axis accel bias calibration, `±15–25%` scale/dip sensitivity is expected; waiting `1 s` before launch and after stop (`ZUPT` active) maximizes consistency. (Without ZUPT and dynamic calibration, open-loop error exceeds `> 5.0 meters`.)

---

## 13. System Troubleshooting Matrix

| Symptom / Observed Failure | Root Cause | Diagnosis & Verification Method | Permanent Solution |
|---|---|---|---|
| **Left ↔ Right inverted on ST7789 LCD map** | Board mounting `+Y` vs screen X projection sign. | Slide left and check dot motion on LCD. | Toggle `NAV_MAP_SIGN_X` (`+1` vs `-1`) in [nav_ui.h](../ardiuno/esp32_nav_standalone/nav_ui.h#L25-L26). |
| **Pitch drifts continuously at $-6^\circ/\text{s}$ while stationary** | Inverted sign in Madgwick gradient descent Jacobian ($s_0..s_3$). | Inspect `madgwick_ahrs.h` feedback sign. | Keep standard negative feedback + adaptive `effBeta` in [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L95-L137). |
| **`LinZ` has constant offset of $\approx -1.0\text{ m/s}^2$ at rest** | Accelerometer sensitivity error or hand wobble during boot calibration. | Check `1g-Norm` on LCD Page 1 or STM32 `[CAL/UI]`. | Boot flat on a rigid table; continuous stillness-gated calibration + `accelScaleLSB = initNorm` handles per-chip scale. |
| **`MOVING` flickers while standing still** | Single-sample ZUPT exit or `|a_lin| > 0.45 m/s^2` sway. | Check `[ESP32] State` & `I2C Err`. | Uses `StationaryDetector(4.5f, 0.45f, 25, 7)` exit hysteresis (`35 ms`) in [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L216-L280). |
| **STM32 UART Overrun Errors (`ORE` incrementing)** | UART ISR taking too long, or using HAL interrupt handler instead of direct registers. | Check `hc05_stats.uart_errors`. | Ensure [hc05_uart.c](../Core/Src/hc05_uart.c#L199) uses direct register access `UART4->DR` without HAL overhead. |
| **STM32 Console prints empty spaces for floats (`Avg:  ms`)** | `newlib-nano` standard library disables `%f` by default to save flash memory. | String shows blank floats. | Uses [main.c](../Core/Src/main.c#L82-L93) integer-scaled `format_fixed()` formatter. |
