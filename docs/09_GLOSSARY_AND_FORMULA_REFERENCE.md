# Module 09: Glossary & Formula Reference Handbook
## Complete Engineering Cheat Sheet, Symbols, Units & Memory Maps

---

## 1. Technical Glossary

| Term | Technical Definition | Role in This Project |
|---|---|---|
| **AHRS** | *Attitude and Heading Reference System*. A 3D sensor fusion algorithm that estimates pitch, roll, and yaw from inertial (and optionally magnetic) sensors. | Implemented via the Madgwick IMU algorithm on ESP32 Core 1. |
| **Specific Force ($\mathbf{f}$)** | The non-gravitational force per unit mass exerted on a body ($\mathbf{f} = \mathbf{a} - \mathbf{g}$). Accelerometers measure specific force, not kinematic acceleration. | Raw accelerometer measurement converted to $\text{m/s}^2$ before gravity removal. |
| **DCM** | *Direction Cosine Matrix*. A $3 \times 3$ orthogonal matrix representing the relative rotation between two 3D coordinate frames. | Rotates measured body accelerations into the horizontal/vertical NWU world frame. |
| **Gimbal Lock** | The loss of one degree of freedom in a 3-axis mechanical gimbal or Euler angle representation when pitch reaches $\pm 90^\circ$. | Avoided by using unit quaternions for internal attitude integration. |
| **Quaternion ($\mathbf{q}$)** | A 4D hypercomplex number $[q_0, q_1, q_2, q_3]^T$ representing 3D spatial rotation without singularities. | Primary state variable of the Madgwick filter ($\|\mathbf{q}\| \equiv 1.0$). |
| **Hamilton Product ($\otimes$)** | The non-commutative multiplication operation for quaternions. | Evaluates the quaternion derivative from angular rates: $\dot{\mathbf{q}}_\omega = \frac{1}{2}\mathbf{q} \otimes \boldsymbol{\omega}$. |
| **DLPF** | *Digital Low-Pass Filter*. An onboard hardware DSP filter inside the MPU-6050 that band-limits raw MEMS outputs. | Configured to $42\text{ Hz}$ cutoff (`DLPF_CFG=3`) for anti-aliasing at $200\text{ Hz}$ sampling. |
| **ZUPT** | *Zero-Velocity Update*. A dead-reckoning technique that forcefully clamps velocity to zero whenever the device is stationary. | Halts the quadratic accumulation of position error ($p \propto t^2$) during resting intervals. |
| **Deadband Filter** | A non-linear filter that forces signals below a noise threshold to zero. | Suppresses low-level accelerometer thermal noise ($< 0.04\text{ m/s}^2$). |
| **Nyquist Criterion** | The sampling theorem stating that sample rate must exceed twice the highest frequency present in the physical signal ($f_s > 2 f_{max}$). | DLPF set to $42\text{ Hz}$ ($< 100\text{ Hz}$ Nyquist) for $200\text{ Hz}$ sampling rate. |
| **Ring Buffer** | A circular memory buffer with head (write) and tail (read) pointers that wraps around using modulo or bitmask arithmetic. | Decouples high-speed UART interrupt reception from foreground packet parsing on STM32. |
| **CRC-8** | *Cyclic Redundancy Check (8-bit)*. An error-detecting polynomial code that detects transmission bit flips. | Verifies the integrity of every 52-byte v2 wireless packet (Polynomial $0\text{x}07$). |
| **NWU** | *North-West-Up*. A right-handed local Cartesian tangent coordinate frame where $+X$ is North, $+Y$ is West, and $+Z$ is Upward Zenith. | The defined World Reference Frame for all position, velocity, and gravity vectors. |

---

## 2. Table of Mathematical Symbols

| Symbol | Physical / Mathematical Quantity | Standard SI Units | Typical Value Range in System |
|---|---|---|---|
| $\mathbf{a}_S$ | Specific force vector in Sensor Frame | $\text{m/s}^2$ | $[-19.6, +19.6]\text{ m/s}^2$ (at $\pm 2\text{g}$) |
| $\mathbf{a}_W$ | Specific force vector in World Frame | $\text{m/s}^2$ | $\approx [0, 0, 9.81]^T\text{ m/s}^2$ at rest |
| $\mathbf{a}_{lin, W}$ | True linear acceleration in World Frame | $\text{m/s}^2$ | $\approx [0, 0, 0]^T$ at rest; up to $\pm 15\text{ m/s}^2$ in motion |
| $\boldsymbol{\omega}$ | Angular velocity vector | $\text{rad/s}$ or $\text{deg/s}$ | $[-500, +500]^\circ/\text{s}$ |
| $\mathbf{b}_g$ | Gyroscope static zero-rate bias | $\text{LSB}$ or $\text{deg/s}$ | $\approx \pm 1$ to $\pm 5^\circ/\text{s}$ uncalibrated |
| $\mathbf{q}$ | Unit orientation quaternion | Dimensionless | $q_0^2 + q_1^2 + q_2^2 + q_3^2 = 1.000$ |
| $\mathbf{R}_{W \leftarrow S}$ | Direction Cosine Matrix | Dimensionless | $3 \times 3$ orthogonal matrix ($\mathbf{R}^T \mathbf{R} = \mathbf{I}$) |
| $\phi, \theta, \psi$ | Euler Roll, Pitch, and Yaw angles | Degrees ($^\circ$) | Roll: $\pm 180^\circ$, Pitch: $\pm 90^\circ$, Yaw: $\pm 180^\circ$ |
| $\beta$ | Madgwick filter divergence parameter | $\text{rad/s}$ | Configured to **$0.05$** |
| $dt$ | Sample interval | Seconds ($\text{s}$) | $0.005\text{ s}$ ($200\text{ Hz}$ ESP32 kinematics); $0.050\text{ s}$ ($20\text{ Hz}$ wireless telemetry) |
| $\mathbf{v}$ | Kinematic velocity vector | Meters/second ($\text{m/s}$) | Clamped to $[-10.0, +10.0]\text{ m/s}$ |
| $\mathbf{p}$ | Relative displacement vector | Meters ($\text{m}$) | Initialized to $[0, 0, 0]^T$ at tare |
| $d_{total}$ | Cumulative path length (`2D` planar active; `3D` optional) | Meters ($\text{m}$) | Non-decreasing scalar ($\sum \sqrt{\Delta p_x^2 + \Delta p_y^2}$) |

---

## 3. Physical Units & Scaling Factors

| Raw Measurement | Register Range | Sensitivity Scale Factor | Conversion Formula |
|---|---|---|---|
| **Raw Accel ($\pm 2\text{g}$)** | `int16_t` ($-32768$ to $+32767$) | $16,384\text{ LSB/g}$ (Nominal)<br>Dynamic `accelScaleLSB` | $a\ [\text{m/s}^2] = \frac{\text{raw\_a}}{\text{accelScaleLSB}} \times 9.80665$ |
| **Raw Gyro ($\pm 500^\circ/\text{s}$)** | `int16_t` ($-32768$ to $+32767$) | $65.5\text{ LSB}/(^\circ/\text{s})$ | $\omega\ [^\circ/\text{s}] = \frac{\text{raw\_g} - \text{bias}}{65.5}$ |
| **Linear Accel / Vel Packet** | `int16_t` | $1\text{ LSB} = 1\text{ mm/s}^2$ or $1\text{ mm/s}$ | $x\ [\text{SI}] = \text{val} \times 0.001$ |
| **Position / Path Packet** | `int32_t` / `uint32_t` | $1\text{ LSB} = 1\text{ mm}$ ($0.001\text{ m}$) | $p\ [\text{m}] = \text{pos\_mm} \times 0.001$ |
| **Euler Angle Packet** | `int16_t` | $1\text{ LSB} = 0.01^\circ$ ($1\text{ centidegree}$) | $\theta\ [^\circ] = \text{angle\_cdeg} \times 0.01$ |
| **IMU Rate / Loop Timing** | `uint16_t` | $0.1\text{ Hz}$ (`imu_rate_dhz`) / $1\ \mu\text{s}$ (`dt_us`) | $f = \text{imu\_rate\_dhz} \times 0.1\text{ Hz}$ |

---

## 4. Master Formula Reference Sheet

### 1. Specific Force
$$\mathbf{f} = \mathbf{a} - \mathbf{g}$$

### 2. Static Gyroscope Bias Estimation
$$\hat{\mathbf{b}}_g = \frac{1}{N} \sum_{k=1}^N \mathbf{y}_k$$

### 3. Dynamic Accelerometer Scale Factor Calibration
$$S_{calib} = \frac{\sqrt{\bar{A}_x^2 + \bar{A}_y^2 + \bar{A}_z^2}}{1.0\text{g}} \quad [\text{LSB/g}]$$

### 4. Quaternion Rate from Angular Rates
$$\dot{\mathbf{q}}_\omega = \frac{1}{2} \mathbf{q} \otimes [0, \boldsymbol{\omega}] = \frac{1}{2} \begin{bmatrix} 
-q_1 \omega_x - q_2 \omega_y - q_3 \omega_z \\
 q_0 \omega_x + q_2 \omega_z - q_3 \omega_y \\
 q_0 \omega_y - q_1 \omega_z + q_3 \omega_x \\
 q_0 \omega_z + q_1 \omega_y - q_2 \omega_x
\end{bmatrix}$$

### 5. Madgwick Gradient Descent Step
$$\begin{aligned}
s_0 &= -2q_2 (2(q_1 q_3 - q_0 q_2) - a_x) + 2q_1 (2(q_0 q_1 + q_2 q_3) - a_y) \\
s_1 &=  2q_3 (2(q_1 q_3 - q_0 q_2) - a_x) + 2q_0 (2(q_0 q_1 + q_2 q_3) - a_y) - 4q_1 (1 - 2(q_1^2 + q_2^2) - a_z) \\
s_2 &= -2q_0 (2(q_1 q_3 - q_0 q_2) - a_x) + 2q_3 (2(q_0 q_1 + q_2 q_3) - a_y) - 4q_2 (1 - 2(q_1^2 + q_2^2) - a_z) \\
s_3 &=  2q_1 (2(q_1 q_3 - q_0 q_2) - a_x) + 2q_2 (2(q_0 q_1 + q_2 q_3) - a_y)
\end{aligned}$$

$$\hat{\mathbf{s}} = \frac{\mathbf{s}}{\|\mathbf{s}\|}, \quad \dot{\mathbf{q}} = \dot{\mathbf{q}}_\omega - \beta_{\text{eff}} \hat{\mathbf{s}}, \quad \mathbf{q}_{k+1} = \frac{\mathbf{q}_k + \dot{\mathbf{q}} dt}{\|\mathbf{q}_k + \dot{\mathbf{q}} dt\|}$$

*(Note: $\beta_{\text{eff}} = \beta$ when $|\|\mathbf{a}\| - 9.80665| \le 0.35\text{ m/s}^2$, smoothly attenuated during dynamic linear acceleration in [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L99-L104).)*

### 6. Direction Cosine Matrix (DCM) Rotation
$$\mathbf{R}_{W \leftarrow S} = \begin{bmatrix}
q_0^2 + q_1^2 - q_2^2 - q_3^2 & 2(q_1 q_2 - q_0 q_3) & 2(q_1 q_3 + q_0 q_2) \\
2(q_1 q_2 + q_0 q_3) & q_0^2 - q_1^2 + q_2^2 - q_3^2 & 2(q_2 q_3 - q_0 q_1) \\
2(q_1 q_3 - q_0 q_2) & 2(q_2 q_3 + q_0 q_1) & q_0^2 - q_1^2 - q_2^2 + q_3^2
\end{bmatrix}$$

$$\mathbf{a}_W = \mathbf{R}_{W \leftarrow S} \mathbf{a}_S, \quad \mathbf{a}_{lin, W} = \begin{bmatrix} a_{W, x} \\ a_{W, y} \\ a_{W, z} - 9.80665 \end{bmatrix}$$

### 7. Euler Angles from Quaternion (NWU)
$$\phi = \text{atan2}(2(q_0 q_1 + q_2 q_3), 1 - 2(q_1^2 + q_2^2))$$
$$\theta = \text{asin}(2(q_0 q_2 - q_3 q_1))$$
$$\psi = \text{atan2}(2(q_0 q_3 + q_1 q_2), 1 - 2(q_2^2 + q_3^2))$$

### 8. Trapezoidal Kinematic Integration (`NAV_PLANAR_2D_MODE = 1`)
$$\mathbf{v}_k = \mathbf{v}_{k-1} + \frac{1}{2}(\mathbf{a}_k + \mathbf{a}_{k-1}) dt, \qquad \mathbf{p}_k = \mathbf{p}_{k-1} + \frac{1}{2}(\mathbf{v}_k + \mathbf{v}_{k-1}) dt$$
$$\Delta d_{2D,k} = \sqrt{\Delta p_{x,k}^2 + \Delta p_{y,k}^2}, \quad d_{total} = \sum \Delta d_{2D,k} \quad (v_z = p_z = 0 \text{ in 2D mode})$$

### 9. Tilt-Induced Acceleration Error
$$a_{error, X} \approx g \cdot \sin(\delta\theta) \approx g \cdot \delta\theta$$
$$\text{Drift}(t) = \frac{1}{2} (g \cdot \delta\theta) t^2$$

---

## 5. Packet Memory Map (52 Bytes Packed Binary v2)

| Byte Offset | Field | Type | Scale / Meaning |
|---|---|---|---|
| `0` | `magic` | `uint8_t` | Fixed `0xAA` frame sync header |
| `1` | `seq` | `uint8_t` | Rolling packet counter (`0..255`) |
| `2` | `status` | `uint8_t` | Bitmask (`SW1`, `NAV_EN`, `ZUPT`, `CALIB`, `SETTLE`, `CALIBRATING`, `IMU_STALE`) |
| `3` | `version` | `uint8_t` | Protocol version `0x02` |
| `4..5` | `imu_rate_dhz` | `uint16_t` | IMU loop rate in `0.1 Hz` (`2000` = `200.0 Hz`) |
| `6..11` | `last/min/max_dt_us` | `3 × uint16_t` | Loop interval telemetry in microseconds |
| `12..17` | `roll/pitch/yaw_cdeg` | `3 × int16_t` | Attitude in `0.01°` |
| `18..23` | `lin_ax/ay/az_mms2` | `3 × int16_t` | World-frame linear accel in `mm/s^2` |
| `24..29` | `vel_x/y/z_mms` | `3 × int16_t` | Velocity in `mm/s` |
| `30..41` | `pos_x/y/z_mm` | `3 × int32_t` | Displacement in `mm` |
| `42..45` | `path_mm` | `uint32_t` | Cumulative 2D planar (or 3D) path length in `mm` |
| `46..47` | `accel_scale_lsb` | `uint16_t` | Calibrated `1g` norm (nominal `16384 LSB`; empirical chip `14683–14717 LSB`) |
| `48..49` | `i2c_errors` | `uint16_t` | MPU-6050 I2C error count |
| `50` | `ui_fps` | `uint8_t` | ESP32 ST7789 display FPS |
| `51` | `crc8` | `uint8_t` | CRC-8 (Poly `0x07`, Init `0x00`) over bytes `0..50` |

### Status Byte Bitfield Layout:
* **Bit 0 (`0x01`)**: `NAV_STATUS_SW1_ACTIVE` (Hardware Button `SW1` pressed = 1)
* **Bit 1 (`0x02`)**: `NAV_STATUS_NAV_ENABLED` (Navigation integrator enabled = 1)
* **Bit 2 (`0x04`)**: `NAV_STATUS_STATIONARY` (`ZUPT` Active / Rest = 1)
* **Bit 3 (`0x08`)**: `NAV_STATUS_CALIB_COMPLETE` (Startup calibration finished = 1)
* **Bit 4 (`0x10`)**: `NAV_STATUS_SETTLING` (2.0s power-on settling window)
* **Bit 5 (`0x20`)**: `NAV_STATUS_CALIBRATING` (Stillness-gated 400-sample calibration active)
* **Bit 6 (`0x40`)**: `NAV_STATUS_IMU_STALE` (Sensor outage: no valid MPU-6050 read for `> 100 ms`)

---

## 6. Hardware Pinout Quick-Reference Matrix

```
                     ┌──────────────────────────┐
                     │    ESP32-WROOM Node      │
                     ├──────────────────────────┤
                     │ GPIO 21  ──> MPU SDA     │
                     │ GPIO 22  ──> MPU SCL     │
                     │ GPIO 18  ──> ST7789 SCK  │
                     │ GPIO 23  ──> ST7789 MOSI │
                     │ GPIO 5   ──> ST7789 CS   │
                     │ GPIO 25  ──> ST7789 DC   │
                     │ GPIO 33  ──> ST7789 RST  │
                     │ GPIO 32  ──> ST7789 BLK  │
                     │ GPIO 26  ──> Push SW1    │
                     │ GPIO 14  ──> Status LED  │
                     │ GPIO 27  ──> Scope Trig  │
                     │ (BT SPP Master Radio)    │
                     └────────────┬─────────────┘
                                  │
                    Wireless Bluetooth 2.1+EDR
                                  │
                     ┌────────────▼─────────────┐
                     │    HC-05 Slave Module    │
                     ├──────────────────────────┤
                     │ TXD ──> STM32 PA1 (RX)   │
                     │ RXD <── STM32 PA0 (TX)   │
                     │ VCC ──> 5V               │
                     │ GND ──> Ground           │
                     └────────────┬─────────────┘
                                  │
                     ┌────────────▼─────────────────────────────────┐
                     │          STM32F446RE Bridge & Analyzer       │
                     ├──────────────────────────────────────────────┤
                     │ PA1  [A1 / CN7-30]  ──> UART4_RX (HC-05 TX)  │
                     │ PA0  [A0 / CN7-28]  ──> UART4_TX (HC-05 RX)  │
                     │ PA4  [A2 / CN7-32]  ──> Marker (Scope Trig)  │
                     │ PC13 [B1 / CN7-23]  ──> Button B1 (Remote)   │
                     │ PA5  [D13/ CN10-11] ──> LD2 Green Heartbeat  │
                     │ PA2  [D1 / CN10-35] ──> USART2_TX (PC VCP)   │
                     │ PA3  [D0 / CN10-37] ──> USART2_RX (PC VCP)   │
                     └──────────────────────────────────────────────┘
```
