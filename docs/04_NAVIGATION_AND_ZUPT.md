# Module 04: Navigation & Zero-Velocity Updates (ZUPT)
## Kinematics, Double Integration Mechanics & Drift Management

---

## 1. Continuous to Discrete Kinematics

Inertial navigation computes position from acceleration using Newton's laws of motion. In continuous time:

$$\mathbf{a}(t) = \frac{d\mathbf{v}(t)}{dt} = \frac{d^2\mathbf{p}(t)}{dt^2}$$

Integrating acceleration once gives velocity:
$$\mathbf{v}(t) = \mathbf{v}(t_0) + \int_{t_0}^t \mathbf{a}(\tau) d\tau$$

Integrating velocity gives position displacement:
$$\mathbf{p}(t) = \mathbf{p}(t_0) + \int_{t_0}^t \mathbf{v}(\tau) d\tau = \mathbf{p}(t_0) + \mathbf{v}(t_0)(t - t_0) + \int_{t_0}^t \left( \int_{t_0}^\tau \mathbf{a}(t') dt' \right) d\tau$$

In embedded firmware running at discrete intervals ($dt = t_k - t_{k-1}$), these continuous integrals must be approximated using **numerical quadrature**.

---

## 2. Numerical Integration Methods: Euler vs. Trapezoidal

### 2.1 Forward Euler Method (First-Order)
The simplest approximation assumes acceleration remains constant across the entire interval $dt$:
$$\mathbf{v}_k = \mathbf{v}_{k-1} + \mathbf{a}_{k-1} \cdot dt$$
* **Truncation Error**: Local error is $\mathcal{O}(dt^2)$, global error is $\mathcal{O}(dt)$.
* **Drawback**: Significant phase lag and energy accumulation over time.

### 2.2 Trapezoidal Rule (Second-Order — Implemented in Firmware)
The trapezoidal method approximates the integral as the area of a trapezoid bounded by the previous sample $\mathbf{a}_{k-1}$ and current sample $\mathbf{a}_k$:

$$\mathbf{v}_k = \mathbf{v}_{k-1} + \frac{1}{2}\left( \mathbf{a}_k + \mathbf{a}_{k-1} \right) \cdot dt$$

$$\mathbf{p}_k = \mathbf{p}_{k-1} + \mathbf{v}_k \cdot dt$$

* **Truncation Error**: Local error is $\mathcal{O}(dt^3)$, global error is $\mathcal{O}(dt^2)$.
* **Advantage**: Second-order accuracy significantly reduces integration phase lag during dynamic acceleration transients without requiring extra computational resources.

Mapped to `NavEngine::update()` in [nav_engine.h](../ardiuno/esp32_nav_standalone/nav_engine.h#L228-L246) running at **200 Hz** on ESP32 Core 1 (both velocity and position use trapezoidal rule):
```cpp
// 1. Trapezoidal Velocity Integration: v_k = v_{k-1} + 0.5 * (a_k + a_{k-1}) * dt
float cur_vx = state_.vx + 0.5f * (cur_ax + prev_ax_) * dt;
float cur_vy = state_.vy + 0.5f * (cur_ay + prev_ay_) * dt;
float cur_vz = state_.vz + 0.5f * (cur_az + prev_az_) * dt;
// ... clamp to +/-10.0 m/s ...

// 2. Trapezoidal Position Integration: p_k = p_{k-1} + 0.5 * (v_k + v_{k-1}) * dt
float dp_x = 0.5f * (cur_vx + prev_vx_) * dt;
float dp_y = 0.5f * (cur_vy + prev_vy_) * dt;
float dp_z = 0.5f * (cur_vz + prev_vz_) * dt;

state_.px += dp_x;
state_.py += dp_y;
state_.pz += dp_z;
```

---

## 3. The Double Integration Problem: Error Propagation

Double integration is notoriously unforgiving. To understand why dead-reckoning without external aiding fails, consider how constant acceleration errors propagate over time.

Let the measured acceleration contain a constant bias $b_a$:
$$\tilde{a}(t) = a(t) + b_a$$

Integrating to velocity:
$$\tilde{v}(t) = \int_0^t (a(\tau) + b_a) d\tau = v(t) + b_a t$$
**Velocity error grows linearly with time ($t$).**

Integrating to position:
$$\tilde{p}(t) = \int_0^t (v(\tau) + b_a \tau) d\tau = p(t) + \mathbf{\frac{1}{2} b_a t^2}$$
**Position error grows quadratically ($t^2$) with time!**

### Numerical Impact Table:
Suppose the sensor has a small residual acceleration error of $b_a = 0.05\text{ m/s}^2$ ($0.5\%$ of gravity):

| Elapsed Time ($t$) | Velocity Error ($b_a t$) | Position Error ($\frac{1}{2} b_a t^2$) | Real-World Consequence |
|---|---|---|---|
| **1 second** | $0.05\text{ m/s}$ | **$0.025\text{ m}$ (2.5 cm)** | Tolerable for a single step. |
| **5 seconds** | $0.25\text{ m/s}$ | **$0.625\text{ m}$ (62 cm)** | Noticeable walking displacement. |
| **10 seconds** | $0.50\text{ m/s}$ | **$2.50\text{ m}$** | Off by the width of a room! |
| **30 seconds** | $1.50\text{ m/s}$ | **$22.5\text{ m}$** | Entire hallway distance error. |
| **60 seconds** | $3.00\text{ m/s}$ | **$90.0\text{ m}$** | Completely unusable without aiding! |

---

## 4. Zero-Velocity Updates (ZUPT)

### 4.1 Concept and Operating Principle
Because position error compounds as $t^2$, the only way to make low-cost IMU navigation viable is to **periodically reset velocity to zero**.

In human pedestrian navigation (or handheld movement between waypoints), motion consists of alternating phases:
1. **Dynamic Phase (Swing)**: The foot or hand moves through space ($v \ne 0$).
2. **Stationary Phase (Stance)**: The foot is planted on the floor, or the device rests on a desk ($v \equiv 0$).

During the stationary phase, we know with 100% physical certainty that true velocity is **identically zero**:
$$\mathbf{v}_{true} \equiv \begin{bmatrix} 0 \\ 0 \\ 0 \end{bmatrix}\text{ m/s}$$

Any non-zero velocity accumulated in our software registers at that moment is **pure integration error**.

### 4.2 ZUPT Implementation: Hard Reset vs. Probabilistic EKF

#### A. Hard Reset (Implemented in Current Firmware)
When the `NAV_STATUS_STATIONARY` flag is asserted by the ESP32 stationary detector:
```c
if (nav_state.is_stationary) {
    // Forcefully clamp velocities to zero
    nav_state.vx = 0.0f;
    nav_state.vy = 0.0f;
    nav_state.vz = 0.0f;
    nav_state.ax = 0.0f;
    nav_state.ay = 0.0f;
    nav_state.az = 0.0f;
    nav_state.zupt_count++;
    prev_ax = prev_ay = prev_az = 0.0f;
}
```

* **How it works**: Instantly resets $\mathbf{v} = \mathbf{0}$, stopping the accumulation of $b_a t^2$ error dead in its tracks.
* **Limitation**: While resetting velocity prevents *future* position drift from that velocity, it **does not retroactively correct** the position error that accumulated during the preceding swing phase.

#### B. Probabilistic EKF (Theoretical Extension)
In high-end tactical navigation systems, an Extended Kalman Filter uses the observation $\mathbf{z}_k = \mathbf{v}_{measured} - \mathbf{0}$ as a measurement update:
$$\delta\mathbf{x} = \mathbf{K}_k \mathbf{v}_{error}$$
The Kalman gain $\mathbf{K}_k$ distributes the velocity residual back into the position state and estimates the accelerometer bias online. (Not implemented in current code due to memory and computational simplicity constraints).

---

## 5. Acceleration Deadband & Velocity Clamping

### 5.1 Deadband Filtering
Low-cost MEMS accelerometers exhibit wideband white noise of $\approx 400\ \mu\text{g}/\sqrt{\text{Hz}}$. At $50\text{ Hz}$, peak-to-peak noise hovers around $\pm 0.02$ to $\pm 0.03\text{ m/s}^2$.

To prevent this thermal noise from generating fictitious creeping velocities during slow motion, [nav_engine.h](../ardiuno/esp32_nav_standalone/nav_engine.h#L197-L205) implements a deadband threshold:
```cpp
#define NAV_ACCEL_DEADBAND_MPS2 0.04f /* 40 mm/s^2 acceleration noise threshold */

float cur_ax = (fabsf(lin_ax_mps2) < NAV_ACCEL_DEADBAND_MPS2) ? 0.0f : lin_ax_mps2;
float cur_ay = (fabsf(lin_ay_mps2) < NAV_ACCEL_DEADBAND_MPS2) ? 0.0f : lin_ay_mps2;
float cur_az = (fabsf(lin_az_mps2) < NAV_ACCEL_DEADBAND_MPS2) ? 0.0f : lin_az_mps2;
```

* **Behavior**: Any acceleration magnitude below $0.04\text{ m/s}^2$ ($40\text{ mm/s}^2$) is snapped to zero. Real physical movements typically produce $0.5$ to $4.0\text{ m/s}^2$, easily passing through.

### 5.2 Velocity Clamping Safety Limits
If an extended stall occurs or the sensor is tilted beyond the filter's tracking speed, unconstrained numerical integration could theoretically drive velocity to hundreds of meters per second.

[nav_engine.h](../ardiuno/esp32_nav_standalone/nav_engine.h#L232-L237) clamps velocity to $\pm 10.0\text{ m/s}$ ($36\text{ km/h}$):
```cpp
#define NAV_MAX_VELOCITY_CLAMP_MPS 10.0f

if (cur_vx >  NAV_MAX_VELOCITY_CLAMP_MPS) cur_vx =  NAV_MAX_VELOCITY_CLAMP_MPS;
if (cur_vx < -NAV_MAX_VELOCITY_CLAMP_MPS) cur_vx = -NAV_MAX_VELOCITY_CLAMP_MPS;
// (Repeated for cur_vy and cur_vz)
```
This bounds the worst-case position error growth rate to a predictable linear ceiling.

---

## 6. Cumulative Path Length (`2D Planar Mode` vs. `3D`)

Displacement coordinates $\mathbf{p} = [P_x, P_y, P_z]^T$ represent the **vector displacement** from the tare origin. If a user walks in a closed loop and returns to the start, net vector displacement returns to $[0, 0, 0]^T$, whereas `path_length` measures total path traveled:

* **Active 2D Planar Mode (`NAV_PLANAR_2D_MODE = 1` in [nav_engine.h](../ardiuno/esp32_nav_standalone/nav_engine.h#L18)):** For flat-floor indoor walking, uncalibrated vertical offsets and dynamic pitch leakage contaminate World Z (`-0.6 m` to `-3.6 m` observed in early walk logs). Setting `NAV_PLANAR_2D_MODE = 1` keeps full 3D quaternion gravity removal in `MadgwickAHRS`, freezes kinematic `vz = 0, pz = 0`, and integrates **2D Euclidean horizontal path length**:
  $$d_{total,2D} = \sum_{k=1}^M \sqrt{\Delta p_{x,k}^2 + \Delta p_{y,k}^2}$$
* **Optional 3D Mode (`NAV_PLANAR_2D_MODE = 0`):** Re-enables vertical displacement integration ($\sum \sqrt{\Delta p_x^2 + \Delta p_y^2 + \Delta p_z^2}$).

```cpp
// Active 2D Planar step inside NavEngine::update():
state_.path_length += sqrtf(dp_x * dp_x + dp_y * dp_y);
```

---

## 7. Navigation Finite State Machine & User Controls

The navigation system operates as a formal Finite State Machine (FSM) driven by sensor telemetry, I²C health checks, and button/CLI events:

```mermaid
stateDiagram-v2
    [*] --> STATE_SETTLING: Power-On / Boot (2.0 s)
    STATE_SETTLING --> STATE_CALIBRATING: Settle Complete

    STATE_CALIBRATING --> STATE_STATIONARY: Stillness Calib Complete (400 samples)<br/>initFromGravity() seeded
    
    STATE_STATIONARY --> STATE_IN_MOTION: omega > 4.5 dps OR a_lin > 0.45 m/s²<br/>for 7 exit samples (35 ms, 3x step on strong push)
    
    STATE_IN_MOTION --> STATE_STATIONARY: omega < 4.5 dps AND a_lin < 0.45 m/s²<br/>for 25 consecutive samples (125 ms)<br/>[ZUPT Engages: v = 0]

    STATE_STATIONARY --> STATE_TARE: SW1 1x / B1 1x / 't' Command<br/>[Origin Reset: p = 0, dist = 0]
    STATE_TARE --> STATE_STATIONARY: Immediate return

    STATE_IN_MOTION --> STATE_PAUSED: SW1 Hold / B1 Hold / 'e'<br/>[Integration Paused]
    STATE_PAUSED --> STATE_IN_MOTION: SW1 Hold / B1 Hold / 'e'<br/>[Integration Resumed]
```

### State Definitions:
1. **`STATE_CALIBRATING`**:
   * ESP32 LED blinks fast (`75 ms`). MPU-6050 waits continuously until `400` consecutive still samples (`|raw_g| <= 1638 LSB`, `dAcc <= 1500`, `dGyr <= 262`) finish. Kinematic integration is held at zero.
2. **`STATE_STATIONARY` (`ZUPT`)**:
   * Device is resting or standing still. ST7789 shows green `ZUPT`, STM32 shows `[ZUPT]`.
   * **ZUPT is Active**: $\mathbf{v} = [0, 0, 0]^T$, $\mathbf{a} = [0, 0, 0]^T$. Requires `7` active samples (`35 ms`, or `3` samples on strong steps) to exit, preventing micro-twitches and single-sample I²C glitches from leaving `ZUPT`.
3. **`STATE_IN_MOTION` (`MOVING`)**:
   * Device is moving. ST7789 shows blue `MOVE`, STM32 shows `[MOVING]`.
   * Trapezoidal velocity integration and 2D planar position updates execute locally on ESP32 Core 1 at **200 Hz**.
   * `path_length` accumulates horizontal distance. (If MPU-6050 reads fail for `> 100 ms`, `NAV_STATUS_IMU_STALE` asserts and displays red `STALE` / `|STALE`.)
4. **`STATE_TARE`**:
   * Triggered by ESP32 `SW1` single-click, Nucleo `B1` single-click, or serial `'t'`. Resets $\mathbf{p} = [0, 0, 0]^T$, $\mathbf{v} = [0, 0, 0]^T$, `path_length = 0.000 m`, and bumps `tare_epoch`.
5. **`STATE_PAUSED`**:
   * Triggered by `SW1`/`B1` long-press ($> 1\text{ second}$) or serial `'e'`. Freezes numerical integration while keeping attitude and telemetry active.
