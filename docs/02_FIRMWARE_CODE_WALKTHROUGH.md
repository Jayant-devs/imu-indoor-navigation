# Module 02: Firmware Code Walkthrough
## Comprehensive Function Reference & Implementation Analysis

This document provides a function-by-function analysis of every major routine in the firmware. Rather than an alphabetical index, it is organized into functional modules following the data pipeline.

---

## Module 1: MPU-6050 Hardware Driver (`mpu6050_imu.h`)

### 1.1 `MPU6050_IMU::begin(int sdaPin, int sclPin, uint32_t i2cClock, uint8_t dlpfCfg, bool enableDrdyInt)`
* **File & Lines**: [mpu6050_imu.h](../ardiuno/esp32_nav_standalone/mpu6050_imu.h#L58-L112)
* **Purpose**: Initializes I2C0 (`Wire.begin` + `Wire.setTimeOut(10)`), verifies `WHO_AM_I == 0x68`, wakes the sensor with PLL X-gyro reference, and programs DLPF, 200 Hz ODR, and measurement ranges.
* **Inputs**:
  * `sdaPin`: I2C Serial Data pin (default `GPIO 21`).
  * `sclPin`: I2C Serial Clock pin (default `GPIO 22`).
  * `i2cClock`: I2C bus speed in Hz (default `100000` = `100 kHz` Standard-Mode; reduced from `400 kHz` because adjacent `GPIO 23` `20 MHz` SPI `MOSI` crosstalk caused ~7–8 I2C glitches/sec on breadboard wires).
  * `dlpfCfg`: Hardware DLPF config (default `MPU6050_DLPF_42HZ` = `0x03`, `42 Hz` anti-aliasing).
* **Processing**:
  1. Calls `Wire.begin(sdaPin, sclPin, i2cClock)` followed by `Wire.setTimeOut(10)` (prevents ESP32 default `50 ms` bus stalls while safely allowing `~1.5 ms` `100 kHz` bursts).
  2. Reads `WHO_AM_I` (`0x75`) expecting `0x68` via `readRegisterChecked()`.
  3. Writes `0x01` to `PWR_MGMT_1` (`0x6B`) for X-gyro PLL clock reference and verifies readback.
  4. Programs & verifies via `writeRegisterVerified()`: `CONFIG` (`0x1A` → `42 Hz` DLPF), `SMPLRT_DIV` (`0x19` → `0x04` = `200 Hz`), `GYRO_CONFIG` (`0x1B` → `0x08` = `±500 °/s`, `65.5 LSB/(°/s)`), `ACCEL_CONFIG` (`0x1C` → `0x00` = `±2g`, `16384 LSB/g`), and `INT_ENABLE`.
* **Outputs**: Returns `bool` (`true` only if all register writes and readbacks pass; `false` on NACK/mismatch or invalid `WHO_AM_I`).
* **Calling Context**: `setup()` during system initialization. Runs on ESP32 Core 1.
* **Dependencies**: Arduino `Wire` library, MPU-6050 hardware on I2C bus `0x68`.
* **Engineering Reasoning**: Direct register configuration avoids third-party heap allocations. Selecting **`100 kHz`** I2C + **`42 Hz` DLPF** eliminates breadboard `20 MHz` SPI crosstalk and vibration aliasing while keeping `14-byte` burst duration (`~1.5 ms`) safely within the `5.0 ms` (`200 Hz`) sample budget.
* **Failure Scenarios**:
  * Missing pull-up resistors on SDA/SCL: `Wire.endTransmission()` hangs or returns error code 2 (NACK on address). Diagnosed via I2C scanner script.
  * MPU-6050 address pin `AD0` connected to VCC instead of GND: Device responds at `0x69` instead of `0x68`. `whoAmI != 0x68` fails.

---

### 1.2 `MPU6050_IMU::readSensor(int16_t &ax, int16_t &ay, int16_t &az, int16_t &temp, int16_t &gx, int16_t &gy, int16_t &gz)`
* **File & Lines**: [mpu6050_imu.h](../ardiuno/esp32_nav_standalone/mpu6050_imu.h#L117-L175)
* **Purpose**: Performs a contiguous 14-byte I2C burst read from `0x3B` with bus recovery and burst integrity validation.
* **Inputs**: Reference parameters for output values.
* **Processing**:
  1. Verifies `initialized == true`.
  2. Sends `0x3B` with Repeated Start (`Wire.endTransmission(false)`). On error, increments `i2cErrors`, sends a clean `STOP` (`Wire.endTransmission(true)`), and returns `false`.
  3. Requests 14 bytes (`Wire.requestFrom(..., 14)`). If `< 14` bytes arrive, flushes stray RX bytes, increments `i2cErrors`, and returns `false`.
  4. Rejects stuck-bus all-zero (`0x0000`) or all-`0xFF` (`-1`) bursts.
  5. Validates die temperature continuity (`|temp - prevTemp_| <= 1700 LSB`, i.e., `~5 °C` over `5 ms`, unless 3 consecutive samples agree) to catch mid-burst SPI/SCL bit-shifts before they inject `-9.9 m/s^2` spikes into `NavEngine`.
  6. Outputs signed 16-bit integers, increments `successfulReads`, and returns `true`.
* **Outputs**: Seven 16-bit signed integers via reference parameters; returns `bool` success flag.
* **Calling Context**: `vImuNavTask` periodic execution loop on ESP32 Core 1.
* **Dependencies**: I2C peripheral hardware, MPU-6050 internal address pointer auto-increment.
* **Engineering Reasoning**: Contiguous burst reading prevents inter-axis timing skew and completes 14 bytes in $\approx 1.5\text{ ms}$ at `100 kHz` (well inside the `5.0 ms` loop budget while staying immune to adjacent `20 MHz` SPI `MOSI` crosstalk).
* **Failure Scenarios**:
  * Bus noise causing missing ACK or mid-burst corruption: `readSensor()` recovers via clean `STOP`, rejects `0x0000`/`0xFFFF` and `> 5°C` single-sample `TEMP_OUT` jumps, increments `i2cErrors`, and returns `false`.

---

## Module 2: AHRS Sensor Fusion & Attitude Engine (`madgwick_ahrs.h`)

### 2.1 `MadgwickAHRS::initFromGravity(float ax, float ay, float az)`
* **File & Lines**: [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L55-L79)
* **Purpose**: Calculates the initial attitude quaternion directly from the static gravity vector measured during startup calibration, allowing the filter to boot instantly level.
* **Inputs**: Static acceleration components `ax`, `ay`, `az` in body coordinates.
* **Processing**:
  1. Computes vector norm: $\|\mathbf{a}\| = \sqrt{a_x^2 + a_y^2 + a_z^2}$. Returns if norm is near zero.
  2. Normalizes vector: $\hat{a}_x = a_x / \|\mathbf{a}\|$, etc.
  3. Calculates initial Roll ($\phi$) and Pitch ($\theta$) in the North-West-Up (NWU) frame:
     $$\phi = \text{atan2}(\hat{a}_y, \hat{a}_z), \quad \theta = \text{atan2}(-\hat{a}_x, \sqrt{\hat{a}_y^2 + \hat{a}_z^2})$$
  4. Sets initial Yaw $\psi = 0.0$ (relative forward heading).
  5. Converts Euler angles to quaternion $\mathbf{q} = [q_0, q_1, q_2, q_3]^T$:
     $$\begin{aligned}
     q_0 &= \cos(\phi/2)\cos(\theta/2)\cos(\psi/2) + \sin(\phi/2)\sin(\theta/2)\sin(\psi/2) \\
     q_1 &= \sin(\phi/2)\cos(\theta/2)\cos(\psi/2) - \cos(\phi/2)\sin(\theta/2)\sin(\psi/2) \\
     q_2 &= \cos(\phi/2)\sin(\theta/2)\cos(\psi/2) + \sin(\phi/2)\cos(\theta/2)\sin(\psi/2) \\
     q_3 &= \cos(\phi/2)\cos(\theta/2)\sin(\psi/2) - \sin(\phi/2)\sin(\theta/2)\cos(\psi/2)
     \end{aligned}$$
* **Outputs**: Stores pre-aligned unit quaternion in internal member variables `q0, q1, q2, q3`.
* **Calling Context**: `vImuNavTask` immediately upon completing startup calibration.
* **Engineering Reasoning**: Without this routine, the quaternion starts at $[1, 0, 0, 0]$ ($0^\circ$ roll, $0^\circ$ pitch). If the device is resting tilted on a desk, the gradient descent algorithm requires $2$–$3$ seconds to converge, during which uncompensated gravity generates large false linear accelerations.
* **Failure Scenarios**: Called while device is in violent motion: computes invalid initial tilt. Protected by requiring 400 stationary calibration samples prior to calling.

---

### 2.2 `MadgwickAHRS::update(float gx, float gy, float gz, float ax, float ay, float az, float dt)`
* **File & Lines**: [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L84-L146)
* **Purpose**: Executes one iteration of the acceleration-gated Madgwick IMU orientation filter at 200 Hz.
* **Inputs**:
  * `gx, gy, gz`: Angular velocities in radians/second (bias-corrected).
  * `ax, ay, az`: Specific force accelerations in $\text{m/s}^2$ (normalized internally).
  * `dt`: Measured time interval since last update in seconds.
* **Processing**:
  1. Validates inputs against `NaN` or `Inf`. Clamps $dt$ between $0.0001\text{ s}$ and $0.05\text{ s}$.
  2. Computes quaternion rate of change from gyroscope angular velocity:
     $$\dot{\mathbf{q}}_\omega = \frac{1}{2} \mathbf{q} \otimes [0, \boldsymbol{\omega}] = \frac{1}{2} \begin{bmatrix} -q_1\omega_x - q_2\omega_y - q_3\omega_z \\ q_0\omega_x + q_2\omega_z - q_3\omega_y \\ q_0\omega_y - q_1\omega_z + q_3\omega_x \\ q_0\omega_z + q_1\omega_y - q_2\omega_x \end{bmatrix}$$
  3. Computes acceleration norm $\|\mathbf{a}\|$ and scales feedback gain `effBeta`: full `beta_` when $|\|\mathbf{a}\| - 9.80665| \le 0.35\text{ m/s}^2$, smoothly attenuated during sustained linear acceleration (`beta_ / (1.0f + excess^2 * 6.0f)`).
  4. Normalizes $\mathbf{a}$, evaluates gravity error $\mathbf{f}_g$ and Jacobian step $\mathbf{s}$, normalizes $\hat{\mathbf{s}} = \mathbf{s} / \|\mathbf{s}\|$, applies $\dot{\mathbf{q}} = \dot{\mathbf{q}}_\omega - \text{effBeta}\,\hat{\mathbf{s}}$, integrates, and re-normalizes $\mathbf{q}$.
* **Outputs**: Updates internal unit quaternion members `q0, q1, q2, q3`.
* **Calling Context**: `vImuNavTask` on ESP32 Core 1 at 200 Hz.
* **Engineering Reasoning**: Gating `effBeta` down during dynamic acceleration prevents horizontal forces from pulling Roll/Pitch off vertical and leaking gravity into X/Y over 5–10s moves.

---

### 2.3 `MadgwickAHRS::transformLinearAccelerationFloat(float ax_s, float ay_s, float az_s, float &lin_ax, float &lin_ay, float &lin_az)`
* **File & Lines**: [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L172-L193)
* **Purpose**: Rotates measured body specific force into the North-West-Up (NWU) World Frame using the Direction Cosine Matrix and subtracts Earth gravity ($9.80665\text{ m/s}^2$ from World Z).
* **Outputs**: Floating-point world linear accelerations in $\text{m/s}^2$ for `NavEngine` (converted to `mm/s^2` inside the 52-byte v2 telemetry packet).

---

### 2.4 `StationaryDetector::update(float gx_dps, float gy_dps, float gz_dps, float ax_mps2, float ay_mps2, float az_mps2)`
* **File & Lines**: [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L216-L280)
* **Purpose**: Hysteresis ZUPT detector requiring $\|\boldsymbol{\omega}\| < 4.5^\circ/\text{s}$ and $\|\mathbf{a}_{lin}\| < 0.45\text{ m/s}^2$ for `25` consecutive samples (`125 ms`) to enter `ZUPT`, and `7` active samples (`35 ms`, with `3×` acceleration for `omega > 18 °/s` or `a_lin > 1.125 m/s²`) to exit `ZUPT`, blocking single-sample I2C glitches and standing micro-sway.

---

## Module 3: ESP32 Standalone Tasks (`esp32_nav_standalone.ino`)

### 3.1 `vImuNavTask(void *pvParameters)`
* **File & Lines**: [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L171-L397)
* **Purpose**: Core 1 (`Priority 5`, `200 Hz`) real-time acquisition, calibration, Madgwick fusion, ZUPT, outage detection, and trapezoidal kinematics loop.
* **Processing**:
  1. Executes a `2.0 s` settling delay followed by a continuous stillness-gated `400`-sample calibration (`|raw_g| <= 1638 LSB`, `dAcc <= 1500`, `dGyr <= 262`) that waits until motionless to compute static gyro bias and `accelScaleLSB = initNorm`, then seeds `ahrs.initFromGravity(...)`.
  2. Runs a deterministic `5 ms` `vTaskDelayUntil` loop and consumes atomic `cmdMux` command counters (`pendingTare`, `pendingToggleEnable`, `pendingResetStats`).
  3. Anchors `lastSampleUs` strictly inside `if (imu.readSensor(...))` so failed `100 kHz` I2C reads do not erase elapsed `dt`; resets `NavEngine` history if `dtSec > 0.05f`; if `readSensor()` fails for `> 100 ms`, sets `measuredRateHz = 0.0f` and publishes `imu_stale = true` (`NAV_STATUS_IMU_STALE`).
  4. Runs adaptive `ahrs.update(...)`, `transformLinearAccelerationFloat(...)`, `statDetector.update(...)`, and `navEngine.update(...)` at `200 Hz` (`±500 dps` scaling).
  5. Copies `sharedSnapshot` into `portMUX` critical section (`< 2 us`) for Core 0 UI and Bluetooth tasks.

---

### 3.2 `vDisplayTask(void *pvParameters)` & `NavUI`
* **File & Lines**: [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L439-L533), [nav_ui.h](../ardiuno/esp32_nav_standalone/nav_ui.h)
* **Purpose**: Core 0 (`Priority 2`, `~25 FPS`) ST7789 SPI DMA renderer (`SPI3_HOST @ 20 MHz`, dual `15,360 B` strip buffers) and `SW1` (`GPIO 26`) debouncer.
* **Processing**:
  1. Debounces `SW1` (`1x` Tare, `2x` Page toggle, `Hold > 1s` Pause/Resume).
  2. Drains `TrailSPSCQueue` vertices into a 512-point ring and renders the auto-scaling `224 × 160` 8-bit indexed trajectory canvas (`NAV_MAP_SIGN_X = +1`, `NAV_MAP_SIGN_Y = -1`) plus cached dirty-string telemetry.

---

### 3.3 `vBtTelemetryTask(void *pvParameters)`
* **File & Lines**: [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L552-L641)
* **Purpose**: Core 0 (`Priority 1`, `20 Hz`) background Bluetooth Classic SPP master streaming 52-byte v2 frames (`NavPacket_t`) to HC-05 (`00:00:13:01:AF:06`) and processing remote `'t'`/`'e'`/`'p'`/`'r'` commands without stalling the ST7789 display.

---

## Module 4: STM32 Low-Level UART Driver & Ring Buffer (`hc05_uart.c`)

### 4.1 `HC05_UART_IRQHandler(void)`
* **File & Lines**: [hc05_uart.c](../Core/Src/hc05_uart.c#L199-L240)
* **Purpose**: Direct register-level `UART4` ISR pushing incoming HC-05 bytes into the `512-byte` SPSC ring buffer (`hc05_rx_buf`) while clearing `ORE`/`FE`/`NE`/`PE` flags.

### 4.2 `HC05_RingBuffer_Get(uint8_t *ch)`
* **File & Lines**: [hc05_uart.c](../Core/Src/hc05_uart.c#L88-L98)
* **Purpose**: Lock-free consumer pop advancing `hc05_rx_tail` via `(tail + 1) & 511`.

---

## Module 5: Sliding-Window Protocol Parser (`nav_parser.c`)

### 5.1 `NavParser_ProcessByte(...)` & `NavParser_ResetSequence(...)`
* **File & Lines**: [nav_parser.c](../Core/Src/nav_parser.c#L10-L161)
* **Purpose**: Feeds bytes into the **52-byte v2** assembly window (`NAV_PACKET_SIZE = 52U`), verifies `0xAA` magic, `NAV_PROTOCOL_VERSION == 0x02` (tracked in `version_errors`), and CRC-8 (`0x07`) over bytes `0..50`, slides past false `0xAA` sync headers via `memmove()`, and resets sequence tracking across `> 1.5 s` ESP32 reboot gaps without inflating `missing_packets`.

---

## Module 6: Standalone 200 Hz Kinematics Engine (`nav_engine.h`)

### 6.1 `NavEngine::update(...)`, `resetOrigin()`, `resetHistory()` & `updateHealth()`
* **File & Lines**: [nav_engine.h](../ardiuno/esp32_nav_standalone/nav_engine.h#L130-L303)
* **Purpose**: Executes `0.04 m/s^2` acceleration deadband gating, hard `ZUPT` velocity clamping when `is_stationary == true`, 200 Hz **2D Planar** trapezoidal integration (`NAV_PLANAR_2D_MODE = 1`: locks `pz = vz = 0` and accumulates horizontal 2D `path_length = sqrt(dp_x^2 + dp_y^2)`), and emits `epoch`-tagged `1.5 cm` vertices into lock-free `TrailSPSCQueue` (strictly single-producer `head_` on Core 1, single-consumer `tail_` on Core 0).

---

## Module 7: STM32 Wireless Bridge & Analyzer (`main.c`)

### 7.1 `format_fixed(...)`, `emit_csv_row(...)` & `send_esp32_cmd(...)`
* **File & Lines**: [main.c](../Core/Src/main.c#L88-L151)
* **Purpose**: Integer-scaled fixed-point formatters safe under `newlib-nano` (`--specs=nano.specs`), using static `.bss` formatting buffers (`uart_buf[1024]`, `csv_line[320]`) with `_Min_Stack_Size = 0x1000`. Drives both the **1 Hz Dashboard** (`|STALE`, `Ver` counters) and **20 Hz Timestamped CSV Stream** (`rx_ms` column 1, `# `-prefixed event logs), wrapped inside CubeMX `USER CODE` guards with checked `HC05_UART_SendByte()` command relay.
