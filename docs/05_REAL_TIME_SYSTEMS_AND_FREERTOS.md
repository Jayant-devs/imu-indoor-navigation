# Module 05: Real-Time Systems & FreeRTOS Architecture
## Multicore Task Scheduling, Queue Concurrency & Determinism

---

## 1. Embedded Real-Time Constraints

In real-time systems, the **correctness** of a computation depends not only on its logical result, but on the **time instant** at which that result is delivered. 

The active standalone firmware ([esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino)) operates across three real-time execution domains:
1. **Hard Real-Time IMU & Kinematics (ESP32 Core 1, Priority 5):**
   * Period: $T = 5.0\text{ ms}$ (`200 Hz`, `vTaskDelayUntil`).
   * Deadlines: Acquires 14 bytes over `100 kHz` I²C (`~1.5 ms`), updates `MadgwickAHRS`, runs hysteresis ZUPT + 2D `NavEngine`, and publishes snapshots (`< 2 µs` `portMUX`). `lastSampleUs` stays anchored to successful reads so failed I²C transactions preserve exact elapsed `dt`.
2. **Soft Real-Time SPI DMA Display (ESP32 Core 0, Priority 2):**
   * Period: $T = 40.0\text{ ms}$ (`~25 FPS`). Renders the 2D trajectory canvas via `SPI3_HOST` (`20 MHz`) ping-pong DMA strips (`ST7789_DMA`) and polls `SW1`.
3. **Background Wireless Telemetry Bridge (ESP32 Core 0, Priority 1):**
   * Period: $T = 50.0\text{ ms}$ (`20 Hz`). Streams 52-byte v2 frames (`NavPacket_t`) over Bluetooth Classic SPP to the HC-05 (`1,040 B/s`) and relays incoming commands (`t`/`e`/`p`/`r`) via `cmdMux`.

*(Note: Phase 3 legacy sketch `esp32_spp_test` previously used a 10-frame `xImuQueue` of 18-byte packets at 50 Hz; the active standalone firmware uses `< 2 µs` `portMUX` state snapshots + epoch-tagged `TrailSPSCQueue` instead.)*

---

## 2. FreeRTOS Task Architecture & Core Pinning

The ESP32 features a dual-core **Tensilica Xtensa LX6** microprocessor running at 240 MHz. FreeRTOS is leveraged to physically pin tasks to distinct cores:

```mermaid
flowchart TD
    subgraph CORE_1["ESP32 Core 1 (Hard Real-Time Navigation Core)"]
        IMU_TASK["vImuNavTask<br/>Priority: 5 | Period: 5 ms (200 Hz)<br/>Stack: 4096 B"]
        LED_TASK["vLedTask<br/>Priority: 3 | Period: 20 ms (50 Hz)<br/>Stack: 2048 B"]
        IDLE_LOOP["loop()<br/>Priority: 1 | 1 Hz USB Summary & CLI"]
    end

    subgraph IPC["Lock-Free & Bounded Synchronization"]
        MUX["portMUX sharedSnapshot (<2 us)<br/>+ cmdMux Atomic Cmd Counters"]
        SPSC["TrailSPSCQueue (32 vertices)<br/>tare_epoch-tagged SPSC"]
    end

    subgraph CORE_0["ESP32 Core 0 (Display DMA + Wireless Core)"]
        DISP_TASK["vDisplayTask<br/>Priority: 2 | Period: 40 ms (~25 FPS)<br/>Stack: 6144 B | SPI3 DMA @ 20 MHz"]
        BT_TASK["vBtTelemetryTask<br/>Priority: 1 | Period: 50 ms (20 Hz)<br/>Stack: 4096 B | 52B v2 SPP"]
    end

    IMU_TASK -- "Snapshot Copy / Push" --> MUX
    IMU_TASK -- "push(x,y,epoch)" --> SPSC
    MUX -- "Read Snapshot" --> DISP_TASK
    SPSC -- "pop()" --> DISP_TASK
    MUX -- "Read Snapshot" --> BT_TASK
```

### Task Allocation Matrix (Active Standalone Firmware):

| Task Function | Assigned Core | Priority | Stack Size | Scheduling State | Primary Responsibility |
|---|---|---|---|---|---|
| **`vImuNavTask`** | **Core 1** | **5** (Highest) | 4096 Bytes | `vTaskDelayUntil(5 ms)` | 200 Hz I2C acquisition, true-dt tracking, Madgwick fusion, hysteresis ZUPT, 2D `NavEngine`, stale detection. |
| **`vLedTask`** | **Core 1** | **3** (Low) | 2048 Bytes | `vTaskDelayUntil(20 ms)` | Non-blocking visual status LED state machine (`GPIO 14`). |
| **`vDisplayTask`** | **Core 0** | **2** (Medium) | 6144 Bytes | `vTaskDelayUntil(40 ms)` | `SW1` debounce, `TrailSPSCQueue` drain, 2D map + ping-pong `SPI3_HOST` DMA blit. |
| **`vBtTelemetryTask`** | **Core 0** | **1** (Bg) | 4096 Bytes | `vTaskDelayUntil(50 ms)` | Non-blocking HC-05 connect, 52B v2 CRC-8 serialization (`20 Hz`), remote cmd relay. |
| **`loop()`** | **Core 1** | **1** (Lowest) | Default | `vTaskDelay(50 ms)` | USB Serial CLI (`t`/`e`/`p`/`r`) and 1 Hz diagnostic output. |

#### Why Core Isolation Matters:
The Bluetooth Classic stack (Bluedroid / NimBLE) is computationally heavy and interrupt-intensive. During connection handshakes, RF calibration, or channel hopping, the Bluetooth stack can consume several milliseconds of uninterrupted CPU time. By isolating the Bluetooth stack on **Core 0** and the IMU loop on **Core 1**, the sensor acquisition loop is completely immune to radio preemption!

---

## 3. Scheduling, Periodicity & Jitter Analysis

### 3.1 `vTaskDelay` vs. `vTaskDelayUntil`
In FreeRTOS, periodic execution can be achieved in two ways:

#### A. Relative Delay (`vTaskDelay(pdMS_TO_TICKS(5))`)
Suspends the task for 5 ms *from the moment the function is called*.
$$\text{Total Period} = T_{execution} + T_{delay} = 0.42\text{ ms} + 5.00\text{ ms} = 5.42\text{ ms}$$
* **Problem**: Execution time drifts and accumulates phase error over time.

#### B. Dynamic True-$dt$ Measurement (Implemented Solution)
Instead of blindly assuming an ideal 5 ms interval, the active standalone firmware measures elapsed microseconds using `esp_timer_get_time()` (`getMonotonicUs()`) and anchors `lastSampleUs` strictly to **successful** `imu.readSensor()` calls so dropped I2C packets do not erase turnaround integration time:

Mapped to [esp32_nav_standalone.ino](../ardiuno/esp32_nav_standalone/esp32_nav_standalone.ino#L311-L345):
```cpp
if (imu.readSensor(raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz)) {
    uint32_t dtUs = (nowUs > lastSampleUs) ? (uint32_t)(nowUs - lastSampleUs) : 5000U;
    lastSampleUs = nowUs;
    lastValidSampleUs = nowUs;

    float dtSec = (float)dtUs * 1e-6f;
    if (dtSec <= 0.0f) {
        dtSec = 0.005f;
    } else if (dtSec > 0.05f) {
        // Re-establish integrator baseline after a long IMU dropout (> 50 ms)
        navEngine.resetHistory();
        statDetector.reset();
        dtSec = 0.005f;
    }

    // Pass true measured dt into Madgwick AHRS and 2D NavEngine
    ahrs.update(gx_rad, gy_rad, gz_rad, ax_mps2, ay_mps2, az_mps2, dtSec);
}
```
*(Historical note: the earlier Phase 3 dual-MCU transmitter `esp32_spp_test.ino` used 32-bit `micros()` before true-`dt` I2C anchoring and 64-bit `getMonotonicUs()` were introduced.)*

* **Why this is superior**: Even if FreeRTOS experiences scheduling jitter or occasional I2C NACK drops (`163–199 Hz`), `ahrs.update()` integrates with the **exact elapsed time**, preserving 180° U-turn yaw accuracy (`170.5°–178.8°` in `walking_2.txt`).

---

## 4. Legacy Phase 3 Pattern: Producer-Consumer FreeRTOS Queue (`esp32_spp_test`)

*(Note: The active standalone firmware uses `< 2 µs` `portMUX` state snapshots + `TrailSPSCQueue` instead of `xImuQueue`. The Phase 3 `esp32_spp_test` queue pattern below is preserved as an educational RTOS reference.)*

The link between Core 1 and Core 0 is implemented as a FreeRTOS Queue (`xImuQueue`).

### 4.1 Queue Configuration
In [esp32_spp_test.ino](../ardiuno/esp32_spp_test/esp32_spp_test.ino#L60-L62):
```cpp
#define IMU_QUEUE_SIZE 10
static QueueHandle_t xImuQueue = NULL;

// In setup():
xImuQueue = xQueueCreate(IMU_QUEUE_SIZE, sizeof(NavPacket_t));
```
* **Queue Depth**: 10 frames.
* **Buffer Duration**: At 50 Hz ($20\text{ ms}$ per frame), 10 frames provide an elastic buffer of:
  $$10 \times 20\text{ ms} = \mathbf{200\text{ ms}}$$

### 4.2 Non-Blocking Enqueue Policy (Core 1 Producer)
When Core 1 finishes averaging 4 samples, it attempts to push the packet into `xImuQueue`:

```cpp
// Non-blocking push: timeout = 0 ticks
if (xQueueSend(xImuQueue, &packet, 0) != pdTRUE) {
    queueDroppedFrames++; // Track dropped frames for diagnostics
}
```

* **Timeout = 0**: If the queue is full, `xQueueSend()` **returns immediately** rather than blocking.
* **Why Core 1 Must Never Block**: If Core 1 blocked waiting for space in the queue, a Bluetooth disconnection or radio stall would freeze the 200 Hz I2C sampling loop, causing the MPU-6050 hardware FIFO to overflow and crashing the attitude filter.

### 4.3 Blocking Dequeue Policy (Core 0 Consumer)
On Core 0, `vBtTask` waits for incoming packets:

```cpp
// Blocking pop: waits indefinitely until a packet arrives
if (xQueueReceive(xImuQueue, &packet, portMAX_DELAY) == pdTRUE) {
    NavProtocol_Serialize(&packet, tx_buf);
    SerialBT.write(tx_buf, NAV_PACKET_SIZE);
}
```

* **`portMAX_DELAY`**: Puts `vBtTask` into the **Blocked State** with zero CPU consumption.
* The moment Core 1 pushes a packet, the FreeRTOS scheduler unblocks Core 0, which serializes and transmits the frame.

---

## 5. Queue Overflow & Bluetooth Connection Handshake

### 5.1 Why Dropped Frames Occur at Startup
In legacy dual-MCU test logs ([data.txt](../ardiuno/esp32_spp_test/data.txt)), the diagnostics reported startup frame drops during Bluetooth handshake (e.g., `Dropped: 46`):
```text
[BT] Link: CONNECTING | TX Rate: 0.0 Hz | Gen: 10 | Sent: 0 | Dropped: 46
```

#### The Explanation:
1. `vImuTask` boots and finishes calibration in 2 seconds. It immediately begins producing 50 Hz navigation frames ($1\text{ frame every } 20\text{ ms}$).
2. Meanwhile, Core 0 is executing the Bluetooth Classic RFCOMM service discovery and PIN handshake with the HC-05 module, which takes $\approx 1.5$ to $2.0\text{ seconds}$.
3. During this 2-second connection window, Core 0 cannot transmit.
4. The first 10 frames fill `xImuQueue` (200 ms).
5. For the remaining 1.8 seconds of connection handshake, `xQueueSend()` drops incoming frames ($1.8\text{ s} \times 50\text{ Hz} \approx 90\text{ frames}$).
6. The moment Bluetooth connects, Core 0 drains the queue at high speed, `Dropped` stops incrementing, and `TX Rate` locks onto a solid **50.0 Hz**.

> [!NOTE]
> This behavior is intentional. Dropping frames during the pre-connection phase prevents stale, outdated sensor data from flooding the STM32 the instant the radio link opens.

---

## 6. Shared Memory & Volatile State Synchronization

The ESP32 firmware shares diagnostic variables between Core 0, Core 1, and the idle loop:

```cpp
static volatile uint32_t packetsGenerated = 0;
static volatile uint32_t packetsTransmitted = 0;
static volatile uint32_t queueDroppedFrames = 0;
static volatile bool     btConnected = false;
static volatile float    currentRoll = 0.0f;
```

### The Role of `volatile`
In an optimizing C++ compiler (such as GCC for Xtensa), if a variable is read inside a loop without being modified *within that same function*, the compiler optimizes the read by caching the value in a CPU register.

If Core 1 updates `packetsGenerated` in RAM, but Core 0 has cached the old value in register `a3`, Core 0 will never see the update!

The `volatile` keyword tells the compiler:
> *"This variable can change at any time through hardware or another thread. Do not optimize or cache it in registers. Always reload its value directly from physical RAM on every access."*

---

## 7. Active Dual-Core Pipeline Timing Diagram (`esp32_nav_standalone`)

The diagram below illustrates the decoupled real-time timing of Core 1 (`200 Hz` IMU/Nav) and Core 0 (`~25 FPS` ST7789 DMA + `20 Hz` BT SPP) over a `20 ms` / `50 ms` window:

```
Core 1: vImuNavTask (200 Hz, Pri 5)
 0 ms      5 ms     10 ms     15 ms     20 ms
  │         │         │         │         │
  ▼         ▼         ▼         ▼         ▼
┌───┐     ┌───┐     ┌───┐     ┌───┐     ┌───┐
│I2C│     │I2C│     │I2C│     │I2C│     │I2C│  (100 kHz burst + Madgwick + ZUPT + 2D NavEngine)
└─┬─┘     └─┬─┘     └─┬─┘     └─┬─┘     └─┬─┘
  ▼         ▼         ▼         ▼         ▼
[portMUX Snapshot (<2 us) + epoch TrailSPSCQueue Push]
  │
──┼────────────────────────────────────────────────────────────────────────────────────
Core 0: vDisplayTask (~25 FPS / 40 ms, Pri 2) & vBtTelemetryTask (20 Hz / 50 ms, Pri 1)
  │
  ├──► Every 40 ms: drain TrailSPSCQueue -> blitIndexed8 via SPI3 DMA (20 MHz)
  │
  └──► Every 50 ms: read sharedSnapshot -> pack 52B v2 + CRC-8 -> SerialBT.write()
```
