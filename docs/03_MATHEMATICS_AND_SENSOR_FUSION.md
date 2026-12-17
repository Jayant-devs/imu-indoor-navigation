# Module 03: Mathematics & Sensor Fusion from First Principles
## Theoretical Derivations, Coordinate Frames & Algorithm Mechanics

---

## 1. Coordinate Frames & Physical Measurement Mechanics

### 1.1 The Physical Problem: Specific Force vs. Linear Acceleration
A micro-electromechanical systems (MEMS) accelerometer does **not** measure kinematic acceleration ($\mathbf{a} = \frac{d^2\mathbf{p}}{dt^2}$). It measures **specific force** ($\mathbf{f}$), which is the net mechanical force per unit mass exerted on the proof mass by its suspension springs:

$$\mathbf{f} = \mathbf{a} - \mathbf{g}$$

Where:
* $\mathbf{f}$ = Specific force measured by the sensor ($\text{m/s}^2$).
* $\mathbf{a}$ = True kinematic acceleration of the body relative to an inertial frame ($\text{m/s}^2$).
* $\mathbf{g}$ = Earth's gravitational acceleration vector ($\approx 9.80665\text{ m/s}^2$ pointing straight downward toward Earth's center).

#### Why a Stationary Accelerometer Measures $+9.81\text{ m/s}^2$
When an MPU-6050 rests flat on a table, its kinematic acceleration is zero ($\mathbf{a} = \mathbf{0}$). Substituting into the specific force equation:
$$\mathbf{f}_{rest} = \mathbf{0} - \mathbf{g} = -\mathbf{g}$$

Because gravity pulls downward ($-Z$), the normal reaction force from the table pushes upward ($+Z$). The internal MEMS proof mass deflects downward against its capacitive silicon fingers, registering an upward mechanical reaction:
$$\mathbf{f}_{rest} = \begin{bmatrix} 0 \\ 0 \\ +9.80665 \end{bmatrix}\text{ m/s}^2$$

```
       Physical Reality                     MEMS Sensor Measurement
      ──────────────────                   ─────────────────────────
             ▲                                         ▲
             │ Normal Reaction Force                   │ Output: +1.0g (+9.81 m/s²)
             │ from Table                              │ (Proof mass deflects DOWN,
       ┌─────┴─────┐                                   │  capacitance senses UP)
       │ MPU-6050  │                                   │
       └─────┬─────┘                                   │
             │ Gravity (g)                             │
             ▼ (Pulls DOWN)                            ▼
```

If this raw measurement is integrated without removing gravity, the software assumes the device is accelerating toward the ceiling at $9.81\text{ m/s}^2$!

---

### 1.2 Coordinate Frame Definitions
To combine measurements from different sensors and navigate in physical space, we define two orthogonal right-handed Cartesian coordinate systems:

```
    Sensor / Body Frame (S)                      World / Navigation Frame (W)
  Fixed to the MPU-6050 PCB                     Local-Level Tangent Plane (NWU)
─────────────────────────────                   ───────────────────────────────
             +Z_S (Up from chip)                             +Z_W (Up / Zenith)
              ▲                                               ▲
              │                                               │
              │                                               │
              │   / +X_S (Forward)                            │   / +X_W (North / Initial Forward)
              │  /                                            │  /
              │ /                                             │ /
              └─────────► +Y_S (Left)                         └─────────► +Y_W (West / Initial Left)
```

#### Sensor Frame ($S$)
* Attached to the physical MPU-6050 silicon package.
* **$+X_S$**: Points forward along the PCB edge (toward Pin 1 dot).
* **$+Y_S$**: Points left across the PCB width.
* **$+Z_S$**: Points upward, perpendicular to the top surface of the IC package.

#### World / Navigation Frame ($W$)
* A local-level tangent plane fixed to the Earth at the starting location.
* Convention: **North-West-Up (NWU)**.
* **$+X_W$**: Aligned horizontally with the device's initial forward heading.
* **$+Y_W$**: Aligned horizontally $90^\circ$ counter-clockwise (West).
* **$+Z_W$**: Aligned vertically opposing the gravity vector (Upward Zenith).

---

## 2. Gyroscope Bias Calibration

### 2.1 The Physical Problem: Zero-Rate Offset
A MEMS vibrating-ring gyroscope measures angular velocity ($\boldsymbol{\omega}$) using the Coriolis effect. Imperfections in the micromachined silicon structure, asymmetric spring dampening, and packaging mechanical stress cause the sensor to output a non-zero voltage even when completely stationary. This error is called the **zero-rate bias** ($\mathbf{b}_g$).

If uncalibrated angular velocity $\tilde{\boldsymbol{\omega}} = \boldsymbol{\omega} + \mathbf{b}_g$ is integrated to track orientation:
$$\theta(t) = \int_0^t \tilde{\omega}(\tau) d\tau = \int_0^t \omega(\tau) d\tau + \mathbf{b}_g t$$

A static bias of only $2.0^\circ/\text{s}$ accumulates **$120^\circ$ of orientation error in just one minute**!

### 2.2 Mathematical Derivation of Bias Estimation
The raw output of the gyroscope $y_k$ at sample $k$ during a stationary interval can be modeled as:
$$y_k = b_g + \eta_k$$

Where:
* $b_g$ = True static bias (deterministic constant over short intervals).
* $\eta_k$ = Zero-mean Gaussian measurement noise ($\eta_k \sim \mathcal{N}(0, \sigma^2)$).

To estimate $b_g$, we take the arithmetic mean over $N$ stationary samples:
$$\hat{b}_g = \frac{1}{N} \sum_{k=1}^N y_k = \frac{1}{N} \sum_{k=1}^N (b_g + \eta_k) = b_g + \frac{1}{N} \sum_{k=1}^N \eta_k$$

By the **Law of Large Numbers**, as $N \rightarrow \infty$, the sample mean of the noise vanishes:
$$\lim_{N \to \infty} \frac{1}{N} \sum_{k=1}^N \eta_k = 0 \implies E[\hat{b}_g] = b_g$$

The variance of our estimate shrinks linearly with the sample count:
$$\text{Var}(\hat{b}_g) = \frac{\sigma^2}{N}$$

For $N = 400$ samples, the standard deviation of our bias estimate is reduced by:
$$\sqrt{400} = 20\times \text{ compared to a single raw reading!}$$

### 2.3 Firmware Implementation & Stillness-Gated Protection
In [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L183-L234), a stillness gate rejects sustained continuous rotation (`|raw_g| > 1638 LSB`, `~25 °/s`) as well as sample-to-sample steps (`dAcc > 1500` or `dGyr > 262`), resetting until `400` consecutive stationary samples complete so handheld motion never bakes a constant bias into Yaw or `accelScaleLSB`:

```cpp
const uint16_t REQUIRED_CALIB_SAMPLES = 400; // 400 samples @ 200 Hz = 2.0s
// Stillness gate resets sumGx/Gy/Gz and sumAx/Ay/Az whenever rotated/moved
gyroBiasX = sumGx / (float)REQUIRED_CALIB_SAMPLES;
gyroBiasY = sumGy / (float)REQUIRED_CALIB_SAMPLES;
gyroBiasZ = sumGz / (float)REQUIRED_CALIB_SAMPLES;
```

#### Numerical Example ($\pm 500^\circ/\text{s}$ Active Scaling):
During calibration at $\pm 500^\circ/\text{s}$ ($65.5\text{ LSB}/(^\circ/\text{s})$):
* Sum of 400 raw X-gyro samples: $\sum G_x = -84,000\text{ LSB}$.
* Calculated bias:
  $$\hat{b}_{gx} = \frac{-84,000}{400} = -210.0\text{ LSB}$$
* In physical angular velocity units:
  $$\omega_{bias} = \frac{-210.0\text{ LSB}}{65.5\text{ LSB}/(^\circ/\text{s})} = -3.206^\circ/\text{s}$$
* In the real-time loop, every raw sample is corrected:
  $$\omega_{corrected} = \frac{G_{x, raw} - (-210.0)}{65.5}$$
  If $G_{x, raw} = -209.5\text{ LSB}$, $\omega_{corrected} = \frac{-209.5 - (-210)}{65.5} = +0.0076^\circ/\text{s} \approx 0^\circ/\text{s}$.

---

## 3. Dynamic Accelerometer Scale Factor Calibration

### 3.1 The Sensitivity Error Problem
Datasheets specify nominal sensitivity (e.g., $16,384\text{ LSB/g}$ for $\pm 2\text{g}$). However, semiconductor manufacturing tolerances cause low-cost MPU-6050 breakout boards to exhibit factory sensitivity scale errors of up to $\pm 10\%$.

In our experimental log ([esp32_mpu6050_raw/data.txt](../ardiuno/esp32_mpu6050_raw/data.txt)), the stationary vector magnitude was:
$$\|\mathbf{A}_{raw}\| = \sqrt{2960^2 + (-690)^2 + 14400^2} = 14,717.3\text{ LSB}$$

If divided by the datasheet constant ($16,384\text{ LSB/g}$):
$$\|\mathbf{a}\| = \frac{14,717.3}{16,384} \times 9.80665 = 8.809\text{ m/s}^2$$
When standard gravity ($9.80665\text{ m/s}^2$) is removed, it leaves a permanent uncompensated offset:
$$a_{lin, Z} = 8.809 - 9.807 = \mathbf{-0.998\text{ m/s}^2}$$

### 3.2 Dynamic Scale Derivation & Code Mapping
When the sensor rests stationary on a desk, the physical net acceleration acting on it is **strictly $1.0\text{g} = 9.80665\text{ m/s}^2$**.

Therefore, the sample mean of the raw vector length during calibration represents the true physical sensitivity constant for that specific silicon chip:
$$S_{calib} = \|\bar{\mathbf{A}}\| = \sqrt{\bar{A}_x^2 + \bar{A}_y^2 + \bar{A}_z^2} \quad [\text{LSB per } 1.0\text{g}]$$

In [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L221-L230):
```cpp
float initNorm = sqrtf(initAx * initAx + initAy * initAy + initAz * initAz);
if (initNorm > 1000.0f) {
    accelScaleLSB = initNorm; // Measured LSB for 1.0g on this specific chip
}
```
And in the 200 Hz runtime loop:
```cpp
float ax_mps2 = ((float)raw_ax / accelScaleLSB) * GRAVITY_MSS;
float ay_mps2 = ((float)raw_ay / accelScaleLSB) * GRAVITY_MSS;
float az_mps2 = ((float)raw_az / accelScaleLSB) * GRAVITY_MSS;
```

#### Result:
$$\|\mathbf{a}_{rest}\| = \frac{14,717.3}{14,717.3} \times 9.80665 = 9.80665\text{ m/s}^2$$
$$a_{lin, Z} = 9.80665 - 9.80665 = \mathbf{0.000\text{ m/s}^2}$$
This calibration step eliminates the $1\text{ m/s}^2$ vertical error!

---

## 4. Madgwick IMU Orientation Filter

### 4.1 Why Quaternions? (Gimbal Lock & Efficiency)
Euler angles (Roll $\phi$, Pitch $\theta$, Yaw $\psi$) suffer from **Gimbal Lock**: when pitch reaches $\pm 90^\circ$, roll and yaw axes align, causing a mathematical singularity ($\cos\theta = 0$, dividing by zero in rate transformations).

A **unit quaternion** $\mathbf{q}$ represents orientation as a four-dimensional vector:
$$\mathbf{q} = \begin{bmatrix} q_0 \\ q_1 \\ q_2 \\ q_3 \end{bmatrix} = \begin{bmatrix} \cos(\alpha/2) \\ \mathbf{u} \sin(\alpha/2) \end{bmatrix}, \quad \|\mathbf{q}\| = \sqrt{q_0^2 + q_1^2 + q_2^2 + q_3^2} = 1$$
Where $\mathbf{u}$ is the unit rotation axis and $\alpha$ is the angle of rotation. Quaternions have no singularities, require no trigonometric functions during integration, and avoid numerical drift through simple normalization.

---

### 4.2 Step 1: Gyroscope Quaternion Derivative
Angular velocity measured in the body frame $\boldsymbol{\omega} = [\omega_x, \omega_y, \omega_z]^T$ drives the rate of change of the orientation quaternion via the quaternion product ($\otimes$):
$$\dot{\mathbf{q}}_\omega = \frac{1}{2} \mathbf{q} \otimes \boldsymbol{\omega}_q$$
Where $\boldsymbol{\omega}_q = [0, \omega_x, \omega_y, \omega_z]^T$. Expanding the Hamilton product:
$$\dot{\mathbf{q}}_\omega = \frac{1}{2} \begin{bmatrix} 
-q_1 \omega_x - q_2 \omega_y - q_3 \omega_z \\
 q_0 \omega_x + q_2 \omega_z - q_3 \omega_y \\
 q_0 \omega_y - q_1 \omega_z + q_3 \omega_x \\
 q_0 \omega_z + q_1 \omega_y - q_2 \omega_x
\end{bmatrix}$$

Mapped to [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L89-L93):
```cpp
float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);
```

---

### 4.3 Step 2: Accelerometer Gravity Error & Objective Function
Because gyroscope integration drifts over time, the accelerometer provides an absolute gravity reference to correct roll and pitch.

In the World Frame ($W$), gravity is defined as:
$$\hat{\mathbf{g}}_W = \begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix}$$
Rotating this world vector into the sensor frame using the conjugate quaternion $\mathbf{q}^*$:
$$\hat{\mathbf{g}}_S = \mathbf{q}^* \otimes \hat{\mathbf{g}}_W \otimes \mathbf{q} = \begin{bmatrix}
2(q_1 q_3 - q_0 q_2) \\
2(q_0 q_1 + q_2 q_3) \\
2(0.5 - q_1^2 - q_2^2)
\end{bmatrix} = \begin{bmatrix}
2(q_1 q_3 - q_0 q_2) \\
2(q_0 q_1 + q_2 q_3) \\
1 - 2(q_1^2 + q_2^2)
\end{bmatrix}$$

The objective error function $\mathbf{f}_g(\mathbf{q}, \hat{\mathbf{a}})$ is the difference between the rotated gravity vector and the normalized accelerometer measurement $\hat{\mathbf{a}} = [\hat{a}_x, \hat{a}_y, \hat{a}_z]^T$:
$$\mathbf{f}_g(\mathbf{q}, \hat{\mathbf{a}}) = \begin{bmatrix}
f_1 \\ f_2 \\ f_3
\end{bmatrix} = \begin{bmatrix}
2(q_1 q_3 - q_0 q_2) - \hat{a}_x \\
2(q_0 q_1 + q_2 q_3) - \hat{a}_y \\
2(0.5 - q_1^2 - q_2^2) - \hat{a}_z
\end{bmatrix}$$

---

### 4.4 Step 3: Jacobian Transpose & Gradient Descent Step
To find the orientation that minimizes the error $\mathbf{f}_g$, Madgwick applies gradient descent:
$$\nabla f = \mathbf{J}_g^T(\mathbf{q}) \mathbf{f}_g(\mathbf{q}, \hat{\mathbf{a}})$$

The Jacobian matrix $\mathbf{J}_g(\mathbf{q})$ is the $3 \times 4$ partial derivative of $\mathbf{f}_g$ with respect to each quaternion component:
$$\mathbf{J}_g(\mathbf{q}) = \begin{bmatrix}
\frac{\partial f_1}{\partial q_0} & \frac{\partial f_1}{\partial q_1} & \frac{\partial f_1}{\partial q_2} & \frac{\partial f_1}{\partial q_3} \\[4pt]
\frac{\partial f_2}{\partial q_0} & \frac{\partial f_2}{\partial q_1} & \frac{\partial f_2}{\partial q_2} & \frac{\partial f_2}{\partial q_3} \\[4pt]
\frac{\partial f_3}{\partial q_0} & \frac{\partial f_3}{\partial q_1} & \frac{\partial f_3}{\partial q_2} & \frac{\partial f_3}{\partial q_3}
\end{bmatrix} = \begin{bmatrix}
-2q_2 &  2q_3 & -2q_0 &  2q_1 \\
 2q_1 &  2q_0 &  2q_3 &  2q_2 \\
 0    & -4q_1 & -4q_2 &  0
\end{bmatrix}$$

Multiplying the transpose $\mathbf{J}_g^T$ ($4 \times 3$) by the error vector $\mathbf{f}_g$ ($3 \times 1$) yields the 4 gradient descent components $\mathbf{s} = [s_0, s_1, s_2, s_3]^T$:

$$\begin{aligned}
s_0 &= -2q_2 f_1 + 2q_1 f_2 \\
s_1 &=  2q_3 f_1 + 2q_0 f_2 - 4q_1 f_3 \\
s_2 &= -2q_0 f_1 + 2q_3 f_2 - 4q_2 f_3 \\
s_3 &=  2q_1 f_1 + 2q_2 f_2
\end{aligned}$$

Substituting $f_1, f_2, f_3$ into these equations yields the gradient update in [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L120-L128):

```cpp
float s0 = -_2q2 * (2.0f * (q1 * q3 - q0 * q2) - ax) + _2q1 * (2.0f * (q0 * q1 + q2 * q3) - ay);
float s1 =  _2q3 * (2.0f * (q1 * q3 - q0 * q2) - ax) + _2q0 * (2.0f * (q0 * q1 + q2 * q3) - ay) - _4q1 * (1.0f - 2.0f * (q1*q1 + q2*q2) - az);
float s2 = -_2q0 * (2.0f * (q1 * q3 - q0 * q2) - ax) + _2q3 * (2.0f * (q0 * q1 + q2 * q3) - ay) - _4q2 * (1.0f - 2.0f * (q1*q1 + q2*q2) - az);
float s3 =  _2q1 * (2.0f * (q1 * q3 - q0 * q2) - ax) + _2q2 * (2.0f * (q0 * q1 + q2 * q3) - ay);
```

---

### 4.5 Step 4: Fusion with Parameter $\beta$ & Integration
The gradient direction is normalized to a unit step:
$$\hat{\mathbf{s}} = \frac{\mathbf{s}}{\|\mathbf{s}\|}$$

The parameter $\beta$ represents the maximum expected gyroscope measurement error (expressed as a quaternion rate of change). The total filter update subtracts $\beta \hat{\mathbf{s}}$ from the gyroscope rate:
$$\dot{\mathbf{q}} = \dot{\mathbf{q}}_\omega - \beta \hat{\mathbf{s}}$$

Integration across sample time $dt$:
$$\mathbf{q}_{k+1} = \mathbf{q}_k + \dot{\mathbf{q}} \cdot dt$$

Followed by normalization:
$$\mathbf{q}_{k+1} = \frac{\mathbf{q}_{k+1}}{\|\mathbf{q}_{k+1}\|}$$

#### Role of the Tuning Parameter $\beta$ & Adaptive Motion Gating (`effBeta`):
* **If $\beta$ is too large**: The filter over-trusts the accelerometer. High-frequency vibration or dynamic linear acceleration pulls Roll/Pitch toward total force $\mathbf{g} + \mathbf{a}_{lin}$, leaking gravity ($g \sin\delta\theta$) into horizontal axes.
* **If $\beta$ is too small**: Gyroscope bias errors slowly drift attitude away from level.
* **Acceleration-Gated Adaptive $\beta$ (Active Firmware in [madgwick_ahrs.h](../ardiuno/esp32_nav_standalone/madgwick_ahrs.h#L97-L105)):**
  When stationary ($|\|\mathbf{a}\| - 9.80665| \le 0.35\text{ m/s}^2$), `effBeta` stays at full $\beta = 0.05$ for fast leveling. During dynamic motion ($|\|\mathbf{a}\| - 9.80665| > 0.35\text{ m/s}^2$), `effBeta` attenuates smoothly (`beta_ / (1.0f + excess^2 * 6.0f)`), locking short-term tilt onto the calibrated gyroscope so 5–10 s accelerations do not tilt the gravity frame.

---

### 4.6 Conversion to Euler Angles
While the internal filter integrates quaternions, humans and user interfaces require Euler angles:

```cpp
// Roll: rotation about X (Bank)
roll_deg = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * (180.0f / M_PI);

// Pitch: rotation about Y (Elevation)
float sinp = 2.0f * (q0 * q2 - q3 * q1);
if (fabsf(sinp) >= 1.0f) {
    pitch_deg = copysignf(90.0f, sinp); // Clamp to prevent asin NaN
} else {
    pitch_deg = asinf(sinp) * (180.0f / M_PI);
}

// Yaw: relative heading about Z
yaw_deg = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * (180.0f / M_PI);
```

#### Fundamental Limitation: 6-DOF Yaw Drift
In an IMU without a 3-axis magnetometer, Earth's gravity vector $[0, 0, 1]^T$ has **zero horizontal projection**. Gravity can observe and stabilize **Roll** and **Pitch**, but **Yaw is completely unobservable**. Yaw represents a pure numerical integration of the $Z$-axis gyroscope and is subject to slow thermal drift (typically $0.1^\circ$ to $0.5^\circ$ per minute).

---

## 5. Direction Cosine Matrix (DCM) & Gravity Removal

### 5.1 Rotating Specific Force to the World Frame
To subtract gravity, body acceleration must be mapped into the inertial World Frame. The rotation matrix $\mathbf{R}_{W \leftarrow S}(\mathbf{q})$ transforms any vector $\mathbf{v}_S$ to $\mathbf{v}_W$:

$$\mathbf{R}_{W \leftarrow S} = \begin{bmatrix}
q_0^2 + q_1^2 - q_2^2 - q_3^2 & 2(q_1 q_2 - q_0 q_3) & 2(q_1 q_3 + q_0 q_2) \\[4pt]
2(q_1 q_2 + q_0 q_3) & q_0^2 - q_1^2 + q_2^2 - q_3^2 & 2(q_2 q_3 - q_0 q_1) \\[4pt]
2(q_1 q_3 - q_0 q_2) & 2(q_2 q_3 + q_0 q_1) & q_0^2 - q_1^2 - q_2^2 + q_3^2
\end{bmatrix}$$

Multiplying by body acceleration $\mathbf{a}_S = [a_x, a_y, a_z]^T$:
$$\mathbf{a}_W = \mathbf{R}_{W \leftarrow S} \mathbf{a}_S$$

### 5.2 Gravity Subtraction
Because gravity acts along the negative $Z_W$ axis, the reaction force measured by the sensor at rest points along $+Z_W$. Linear acceleration is obtained by subtracting $g = 9.80665\text{ m/s}^2$ from the World $Z$ component:

$$\mathbf{a}_{lin, W} = \begin{bmatrix} a_{W, x} \\ a_{W, y} \\ a_{W, z} - 9.80665 \end{bmatrix}\text{ m/s}^2$$

---

### 5.3 Sensitivity Analysis: How Orientation Error Leaks Gravity
What happens if the Madgwick filter has a small orientation error $\delta\theta$?
If the device is stationary on a level desk, true gravity is $g$. If our estimated pitch angle is off by an error angle $\delta\theta$:

$$\begin{aligned}
a_{lin, X} &= g \sin(\delta\theta) \approx g \cdot \delta\theta \\
a_{lin, Z} &= g \cos(\delta\theta) - g = g(\cos\delta\theta - 1) \approx -\frac{1}{2} g \cdot \delta\theta^2
\end{aligned}$$

#### Numerical Example:
Suppose pitch has an error of **only $1.0^\circ$** ($0.01745\text{ rad}$):
$$a_{lin, X} = 9.80665 \times \sin(1.0^\circ) = \mathbf{0.171\text{ m/s}^2}$$

If this false acceleration is integrated for 10 seconds:
$$v_x(10) = 0.171 \times 10 = \mathbf{1.71\text{ m/s}}$$
$$p_x(10) = \frac{1}{2} \times 0.171 \times (10)^2 = \mathbf{8.55\text{ meters of false drift!}}$$

> [!IMPORTANT]
> A tiny tilt error of just $1^\circ$ causes nearly **9 meters of false movement** in 10 seconds! This mathematical reality proves why high-precision orientation estimation and Zero-Velocity Updates (ZUPT) are non-negotiable in inertial navigation.
