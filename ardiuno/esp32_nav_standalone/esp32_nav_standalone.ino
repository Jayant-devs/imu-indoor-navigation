 /**
 * ============================================================================
 * @file    esp32_nav_standalone.ino
 * @brief   Standalone Dual-Core ESP32 Indoor Navigation System with Sensor Fusion,
 *          200 Hz Dead-Reckoning Kinematics, and Ping-Pong DMA ST7789 Display.
 *
 * Architecture Overview:
 * ----------------------
 * - Core 1 (vImuNavTask @ 200 Hz, Priority 5):
 *     1. 2.0s physical settling delay -> 2.0s 400-sample gyro bias + 1g norm calib.
 *     2. Monotonic esp_timer_get_time() timestamps & loop jitter tracking.
 *     3. MPU-6050 14-byte I2C burst read (+/-2g, +/-500 dps, 42 Hz DLPF).
 *     4. Madgwick AHRS -> NWU World Frame rotation -> Gravity removal.
 *     5. Entry/Exit hysteresis Stationary Detector -> 200 Hz 2D Planar NavEngine + ZUPT.
 *     6. Short (<2 us) portMUX snapshot copy + SPSC trail vertex emission.
 *
 * - Core 1 (vLedTask @ 50 Hz, Priority 3):
 *     Deterministic visual status LED (Settling, Calibrating, ZUPT/Ready, Paused).
 *
 * - Core 0 (vDisplayTask @ ~25 FPS, Priority 2):
 *     1. Initializes VSPI (SPI3_HOST @ 20 MHz) & ping-pong DMA buffers on Core 0.
 *     2. Debounces SW1 button (1x=Tare, 2x=Page Toggle, Hold>1s=Pause/Resume).
 *     3. Reads non-blocking NavSnapshot and blits 2D trajectory / telemetry via DMA.
 *
 * Clash-Free ESP32 Pinout:
 * -----------------------
 * - MPU-6050 SDA:      GPIO 21 (I2C0 @ 100 kHz)
 * - MPU-6050 SCL:      GPIO 22 (I2C0 @ 100 kHz)
 * - MPU-6050 INT:      GPIO 34 (Optional Input-Only DRDY if USE_MPU_DRDY_INT=1)
 * - ST7789 SCK (SCL):  GPIO 18 (Native VSPI IOMUX SCK)
 * - ST7789 MOSI (SDA): GPIO 23 (Native VSPI IOMUX MOSI)
 * - ST7789 CS:         GPIO 5  (Native VSPI IOMUX CS0)
 * - ST7789 DC:         GPIO 25 (Non-strapping Data/Command)
 * - ST7789 RST:        GPIO 33 (Non-strapping Hardware Reset)
 * - ST7789 BLK:        GPIO 32 (Non-strapping Backlight Enable)
 * - Push Button SW1:   GPIO 26 (INPUT_PULLUP -> GND, Active LOW)
 * - Status LED:        GPIO 14 (Active HIGH)
 * - Scope Trigger:     GPIO 27 (Relocated from GPIO 18 to avoid VSPI clash)
 * ============================================================================
 */

#if !defined(ESP32) && !defined(ARDUINO_ARCH_ESP32)
  #error "Please select an ESP32 board in Arduino IDE: Tools -> Board -> esp32 -> ESP32 Dev Module"
#endif

#include <Arduino.h>
#include <Wire.h>
#if __has_include(<esp_timer.h>)
  #include <esp_timer.h>
  static inline int64_t getMonotonicUs() { return esp_timer_get_time(); }
#else
  static inline int64_t getMonotonicUs() {
      static uint32_t last32 = 0;
      static uint64_t high32 = 0;
      uint32_t now32 = micros();
      if (now32 < last32) high32 += (1ULL << 32);
      last32 = now32;
      return (int64_t)(high32 | now32);
  }
#endif
#include "mpu6050_imu.h"
#include "madgwick_ahrs.h"
#include "nav_engine.h"
#include "nav_protocol.h"
#include "st7789_dma.h"
#include "nav_ui.h"

/* Wireless HC-05 Telemetry Bridge (Core 0, Priority 1 -> STM32 UART4) */
/* NOTE: In Arduino IDE, select Tools -> Partition Scheme -> Huge APP (3MB No OTA) */
#define ENABLE_BT_HC05      1
#define BT_TELEMETRY_HZ     20
#if ENABLE_BT_HC05
  #include "BluetoothSerial.h"
  static const uint8_t HC05_ADDR[6] = { 0x00, 0x00, 0x13, 0x01, 0xAF, 0x06 };
  static const char *HC05_PIN = "1234";
  BluetoothSerial SerialBT;
  static volatile bool btConnected = false;
#endif

/* Hardware Pin Assignments */
#define IMU_SDA_PIN         21
#define IMU_SCL_PIN         22
#define IMU_INT_PIN         34
#define USE_MPU_DRDY_INT    0   /* Set to 1 if MPU6050 INT pin is wired to GPIO 34 */
#define IMU_DLPF_SETTING    MPU6050_DLPF_42HZ /* 42 Hz BW anti-aliasing for 200 Hz ODR */

#define TFT_SCK_PIN         18
#define TFT_MOSI_PIN        23
#define TFT_CS_PIN          5
#define TFT_DC_PIN          25
#define TFT_RST_PIN         33
#define TFT_BLK_PIN         32

#define BUTTON_PIN          26
#define STATUS_LED          14
#define TRIGGER_PIN         27

/* Visual Status State Machine */
enum SystemState_t {
    STATE_SETTLING = 0,
    STATE_CALIBRATING,
    STATE_RUNNING
};
static volatile SystemState_t systemState = STATE_SETTLING;

/* Core Subsystems */
MPU6050_IMU imu;
MadgwickAHRS ahrs(0.05f);
StationaryDetector statDetector(4.5f, 0.45f, 25, 7); // 4.5 dps, 0.45 m/s^2, 125ms enter / 35ms exit
NavEngine navEngine;
ST7789_DMA tft;
NavUI navUi;

/* Inter-Core Thread-Safe Synchronization (Core 1 writes -> Core 0 reads) */
static portMUX_TYPE navMux = portMUX_INITIALIZER_UNLOCKED;
static NavSnapshot sharedSnapshot;

/* Single-Writer Command Counters (Set by Core 0 UI/BT or Serial CLI, consumed by Core 1/UI) */
static portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t pendingTare         = 0;
static volatile uint32_t pendingToggleEnable = 0;
static volatile uint32_t pendingResetStats   = 0;
static volatile uint32_t pendingTogglePage   = 0;
static volatile uint8_t sharedUiFps          = 0;

static inline void enqueueCommandFlags(bool tare, bool toggleEnable, bool togglePage, bool resetStats) {
    portENTER_CRITICAL(&cmdMux);
    if (tare)         pendingTare++;
    if (toggleEnable) pendingToggleEnable++;
    if (togglePage)   pendingTogglePage++;
    if (resetStats)   pendingResetStats++;
    portEXIT_CRITICAL(&cmdMux);
}

static inline void processCommandChar(char ch, const char *srcLabel) {
    if (ch == 't' || ch == 'T' || ch == '0') {
        enqueueCommandFlags(true, false, false, false);
        Serial.printf("[%s] TARE requested.\r\n", srcLabel);
    } else if (ch == 'e' || ch == 'E') {
        enqueueCommandFlags(false, true, false, false);
        Serial.printf("[%s] Navigation Enable/Pause toggle requested.\r\n", srcLabel);
    } else if (ch == 'p' || ch == 'P') {
        enqueueCommandFlags(false, false, true, false);
        Serial.printf("[%s] Display Page toggle requested.\r\n", srcLabel);
    } else if (ch == 'r' || ch == 'R') {
        enqueueCommandFlags(false, false, false, true);
        Serial.printf("[%s] Statistics reset requested.\r\n", srcLabel);
    }
}

/* Optional Hardware DRDY Interrupt Support */
static TaskHandle_t xImuTaskHandle = NULL;
static volatile int64_t isrDrdyTimeUs = 0;

void IRAM_ATTR onMpuDataReady() {
    isrDrdyTimeUs = getMonotonicUs();
    if (xImuTaskHandle != NULL) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(xImuTaskHandle, &xHigherPriorityTaskWoken);
        if (xHigherPriorityTaskWoken) {
            portYIELD_FROM_ISR();
        }
    }
}

/**
 * ============================================================================
 * Core 1: High-Priority 200 Hz IMU, Sensor Fusion & Navigation Engine
 * ============================================================================
 */
void vImuNavTask(void *pvParameters) {
    (void)pvParameters;

    // 0. Settling Window (2.0 seconds) before calibration
    systemState = STATE_SETTLING;
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 1. Stationary Calibration (400 samples @ 200 Hz = 2.0s)
    //    - Gyroscope Zero-Rate Bias: estimates per-axis static offset (gx, gy, gz)
    //    - Global 1g Norm Scale: estimates uniform sensitivity scalar for this chip
    //    - Motion gate: restarts window if held/moved (up to 5 restarts) so bias isn't corrupted
    systemState = STATE_CALIBRATING;
    const uint16_t REQUIRED_CALIB_SAMPLES = 400;
    uint16_t calibCount = 0;
    uint32_t calibRestarts = 0;
    uint32_t lastCalibWarnMs = 0;
    float sumGx = 0.0f, sumGy = 0.0f, sumGz = 0.0f;
    float sumAx = 0.0f, sumAy = 0.0f, sumAz = 0.0f;
    int16_t prevAx = 0, prevAy = 0, prevAz = 0;
    int16_t prevGx = 0, prevGy = 0, prevGz = 0;
    bool hasPrevCalib = false;

    while (calibCount < REQUIRED_CALIB_SAMPLES) {
        int16_t ax, ay, az, temp, gx, gy, gz;
        if (imu.readSensor(ax, ay, az, temp, gx, gy, gz)) {
            bool motionDetected = false;
            // Guard against sustained continuous spin (~25 dps = 1638 LSB @ +/-500 dps)
            if (abs((int32_t)gx) > 1638 || abs((int32_t)gy) > 1638 || abs((int32_t)gz) > 1638) {
                motionDetected = true;
            }
            if (!motionDetected && hasPrevCalib) {
                int32_t dAcc = abs((int32_t)ax - (int32_t)prevAx) +
                               abs((int32_t)ay - (int32_t)prevAy) +
                               abs((int32_t)az - (int32_t)prevAz);
                int32_t dGyr = abs((int32_t)gx - (int32_t)prevGx) +
                               abs((int32_t)gy - (int32_t)prevGy) +
                               abs((int32_t)gz - (int32_t)prevGz);
                // > ~0.09g accel step or > ~4 deg/s gyro step between 5 ms samples (@ +/-500 dps)
                if (dAcc > 1500 || dGyr > 262) {
                    motionDetected = true;
                }
            }
            prevAx = ax; prevAy = ay; prevAz = az;
            prevGx = gx; prevGy = gy; prevGz = gz;
            hasPrevCalib = true;

            if (motionDetected) {
                calibRestarts++;
                calibCount = 0;
                sumGx = sumGy = sumGz = 0.0f;
                sumAx = sumAy = sumAz = 0.0f;
                uint32_t nowMs = millis();
                if ((nowMs - lastCalibWarnMs) >= 2000U) {
                    lastCalibWarnMs = nowMs;
                    Serial.printf("[CALIB] Motion detected (%lu) - waiting for stillness!\n",
                                  (unsigned long)calibRestarts);
                }
            } else {
                sumGx += (float)gx;
                sumGy += (float)gy;
                sumGz += (float)gz;
                sumAx += (float)ax;
                sumAy += (float)ay;
                sumAz += (float)az;
                calibCount++;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    float gyroBiasX = sumGx / (float)REQUIRED_CALIB_SAMPLES;
    float gyroBiasY = sumGy / (float)REQUIRED_CALIB_SAMPLES;
    float gyroBiasZ = sumGz / (float)REQUIRED_CALIB_SAMPLES;

    float initAx = sumAx / (float)REQUIRED_CALIB_SAMPLES;
    float initAy = sumAy / (float)REQUIRED_CALIB_SAMPLES;
    float initAz = sumAz / (float)REQUIRED_CALIB_SAMPLES;
    ahrs.initFromGravity(initAx, initAy, initAz);

    float accelScaleLSB = MPU6050_ACCEL_SCALE_2G;
    float initNorm = sqrtf(initAx * initAx + initAy * initAy + initAz * initAz);
    if (initNorm > 1000.0f) {
        accelScaleLSB = initNorm;
    }

    navEngine.resetOrigin();
    navEngine.updateDiagnostics(gyroBiasX, gyroBiasY, gyroBiasZ, accelScaleLSB, 0.0f, 0, 0);
    systemState = STATE_RUNNING;

    // 2. Real-Time 200 Hz Loop
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriodTicks = pdMS_TO_TICKS(5);

    int64_t lastSampleUs = getMonotonicUs();
    int64_t lastValidSampleUs = lastSampleUs;
    int64_t lastHealthPublishUs = lastSampleUs;
    bool imuStale = false;
    uint32_t imuSamplesInSecond = 0;
    uint32_t lastRateCheckMs = millis();
    float measuredRateHz = 200.0f;

    for (;;) {
        #if USE_MPU_DRDY_INT
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(15));
            int64_t nowUs = isrDrdyTimeUs;
            if (nowUs <= lastSampleUs) nowUs = getMonotonicUs();
        #else
            vTaskDelayUntil(&xLastWakeTime, xPeriodTicks);
            int64_t nowUs = getMonotonicUs();
        #endif

        // Consume UI / Serial / BT command counters atomically on Core 1
        uint32_t doTare = 0, doToggleEnable = 0, doResetStats = 0;
        portENTER_CRITICAL(&cmdMux);
        if (pendingTare > 0)         { doTare = pendingTare; pendingTare = 0; }
        if (pendingToggleEnable > 0) { doToggleEnable = pendingToggleEnable; pendingToggleEnable = 0; }
        if (pendingResetStats > 0)   { doResetStats = pendingResetStats; pendingResetStats = 0; }
        portEXIT_CRITICAL(&cmdMux);

        if (doTare > 0) {
            navEngine.resetOrigin();
        }
        while (doToggleEnable > 0) {
            navEngine.setEnabled(!navEngine.isEnabled());
            doToggleEnable--;
        }
        if (doResetStats > 0) {
            navEngine.resetStats();
        }

        // Keep lastSampleUs anchored strictly to successful IMU reads so dropped
        // I2C packets never silently erase integration dt.
        if ((nowUs - lastSampleUs) > 15000LL) {
            #if !USE_MPU_DRDY_INT
                // Prevent vTaskDelayUntil from running rapid catch-up bursts after a stall
                xLastWakeTime = xTaskGetTickCount();
            #endif
        }

        int16_t raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz;
        if (imu.readSensor(raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz)) {
            digitalWrite(TRIGGER_PIN, HIGH);
            imuSamplesInSecond++;

            uint32_t dtUs = (nowUs > lastSampleUs) ? (uint32_t)(nowUs - lastSampleUs) : 5000U;
            lastSampleUs = nowUs;
            lastValidSampleUs = nowUs;
            imuStale = false;

            float dtSec = (float)dtUs * 1e-6f;
            if (dtSec <= 0.0f) {
                dtSec = 0.005f;
            } else if (dtSec > 0.05f) {
                // Re-establish integrator baseline after a long IMU dropout (> 50 ms)
                navEngine.resetHistory();
                statDetector.reset();
                dtSec = 0.005f;
            }

            // Physical Units Conversion (+/-2g, +/-500 dps)
            float ax_mps2 = ((float)raw_ax / accelScaleLSB) * GRAVITY_MSS;
            float ay_mps2 = ((float)raw_ay / accelScaleLSB) * GRAVITY_MSS;
            float az_mps2 = ((float)raw_az / accelScaleLSB) * GRAVITY_MSS;

            float gx_dps = ((float)raw_gx - gyroBiasX) / MPU6050_GYRO_SCALE_500;
            float gy_dps = ((float)raw_gy - gyroBiasY) / MPU6050_GYRO_SCALE_500;
            float gz_dps = ((float)raw_gz - gyroBiasZ) / MPU6050_GYRO_SCALE_500;

            float gx_rad = gx_dps * DEG_TO_RAD_F;
            float gy_rad = gy_dps * DEG_TO_RAD_F;
            float gz_rad = gz_dps * DEG_TO_RAD_F;

            // Sensor Fusion & World Frame Linear Acceleration
            ahrs.update(gx_rad, gy_rad, gz_rad, ax_mps2, ay_mps2, az_mps2, dtSec);

            float lin_ax = 0.0f, lin_ay = 0.0f, lin_az = 0.0f;
            ahrs.transformLinearAccelerationFloat(ax_mps2, ay_mps2, az_mps2, lin_ax, lin_ay, lin_az);

            float roll_deg = 0.0f, pitch_deg = 0.0f, yaw_deg = 0.0f;
            ahrs.getEuler(roll_deg, pitch_deg, yaw_deg);

            // Stationary Motion Detection (ZUPT Trigger)
            bool isStat = statDetector.update(gx_dps, gy_dps, gz_dps, lin_ax, lin_ay, lin_az);
            bool sw1Pressed = (digitalRead(BUTTON_PIN) == LOW);

            // 200 Hz Dead-Reckoning Integration (Trapezoidal Vel & Pos + ZUPT)
            navEngine.update(lin_ax, lin_ay, lin_az, roll_deg, pitch_deg, yaw_deg,
                             isStat, true, sw1Pressed, dtUs, dtSec);

            // Rate Telemetry
            uint32_t nowMs = millis();
            if (nowMs - lastRateCheckMs >= 1000) {
                measuredRateHz = (float)imuSamplesInSecond * 1000.0f / (float)(nowMs - lastRateCheckMs);
                imuSamplesInSecond = 0;
                lastRateCheckMs = nowMs;
            }
            navEngine.updateDiagnostics(gyroBiasX, gyroBiasY, gyroBiasZ, accelScaleLSB,
                                        measuredRateHz, imu.getSuccessfulReads(), imu.getI2CErrors(), false);

            // Bounded <2 us Critical Section Snapshot Copy for Core 0 Display/BT
            portENTER_CRITICAL(&navMux);
            sharedSnapshot = navEngine.getStateRef();
            portEXIT_CRITICAL(&navMux);
            lastHealthPublishUs = nowUs;

            digitalWrite(TRIGGER_PIN, LOW);
        } else {
            // Publish error count & stale status even during complete I2C sensor outages
            int64_t ageUs = nowUs - lastValidSampleUs;
            bool prevStale = imuStale;
            if (ageUs > 100000LL) {
                imuStale = true;
                measuredRateHz = 0.0f;
                imuSamplesInSecond = 0;
                lastRateCheckMs = millis();
                navEngine.resetHistory();
            }
            if ((imuStale != prevStale) || (nowUs - lastHealthPublishUs) >= 100000LL) {
                navEngine.updateHealth(measuredRateHz, imu.getSuccessfulReads(), imu.getI2CErrors(), imuStale);
                portENTER_CRITICAL(&navMux);
                sharedSnapshot = navEngine.getStateRef();
                portEXIT_CRITICAL(&navMux);
                lastHealthPublishUs = nowUs;
            }
        }
    }
}

/**
 * ============================================================================
 * Core 1: Visual Status LED State Machine (50 Hz, Priority 3)
 * ============================================================================
 */
void vLedTask(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(20);

    for (;;) {
        uint32_t now = millis();
        if (systemState == STATE_SETTLING) {
            digitalWrite(STATUS_LED, ((now / 400) % 2 == 0) ? HIGH : LOW);
        } else if (systemState == STATE_CALIBRATING) {
            digitalWrite(STATUS_LED, ((now / 75) % 2 == 0) ? HIGH : LOW);
        } else {
            bool navOn = true;
            portENTER_CRITICAL(&navMux);
            navOn = sharedSnapshot.nav_enabled;
            portEXIT_CRITICAL(&navMux);

            if (!navOn) {
                // Slow 1 Hz pulse when navigation integration is Paused
                digitalWrite(STATUS_LED, ((now / 500) % 2 == 0) ? HIGH : LOW);
            } else {
                // Solid ON while active; brief OFF blink on button press
                digitalWrite(STATUS_LED, (digitalRead(BUTTON_PIN) == LOW) ? LOW : HIGH);
            }
        }
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

/**
 * ============================================================================
 * Core 0: DMA ST7789 Graphics & Debounced Switch Handler (~25 FPS, Priority 2)
 * Note: SPI bus initialized here so SPI DMA ISRs stay pinned to Core 0!
 * ============================================================================
 */
void vDisplayTask(void *pvParameters) {
    (void)pvParameters;

    if (!tft.begin(TFT_SCK_PIN, TFT_MOSI_PIN, TFT_CS_PIN, TFT_DC_PIN, TFT_RST_PIN, TFT_BLK_PIN)) {
        Serial.println(F("[ERROR] ST7789 SPI DMA initialization failed!"));
        vTaskDelete(NULL);
    }
    if (!navUi.begin(&tft)) {
        Serial.println(F("[ERROR] NavUI map canvas allocation failed!"));
        vTaskDelete(NULL);
    }

    // Button SW1 Debouncer State
    bool btnWasPressed = false;
    uint32_t btnDownMs = 0;
    uint32_t lastReleaseMs = 0;
    uint8_t clickCount = 0;

    // Frame Timing
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(40); // Target 25 FPS UI cadence
    uint32_t framesInSec = 0;
    uint32_t lastFpsMs = millis();
    float measuredFps = 0.0f;

    for (;;) {
        uint32_t now = millis();

        // 1. Poll & Debounce SW1 (Click=Tare, Double-Click=Switch Page, Hold>1s=Pause)
        bool btnPressed = (digitalRead(BUTTON_PIN) == LOW);
        if (btnPressed && !btnWasPressed) {
            btnWasPressed = true;
            btnDownMs = now;
        } else if (!btnPressed && btnWasPressed) {
            btnWasPressed = false;
            uint32_t holdMs = now - btnDownMs;
            if (holdMs >= 35 && holdMs < 1000) {
                clickCount++;
                lastReleaseMs = now;
            } else if (holdMs >= 1000) {
                enqueueCommandFlags(false, true, false, false);
                clickCount = 0;
            }
        }

        if (clickCount > 0 && (now - lastReleaseMs) > 280) {
            if (clickCount == 1) {
                enqueueCommandFlags(true, false, false, false);
            } else if (clickCount >= 2) {
                navUi.togglePage();
            }
            clickCount = 0;
        }

        uint32_t doTogglePage = 0;
        portENTER_CRITICAL(&cmdMux);
        if (pendingTogglePage > 0) { doTogglePage = pendingTogglePage; pendingTogglePage = 0; }
        portEXIT_CRITICAL(&cmdMux);
        while (doTogglePage > 0) {
            navUi.togglePage();
            doTogglePage--;
        }

        // 2. Non-Blocking Snapshot Copy (Never hold lock during rendering!)
        NavSnapshot snap;
        portENTER_CRITICAL(&navMux);
        snap = sharedSnapshot;
        portEXIT_CRITICAL(&navMux);

        // 3. Drain Lock-Free Trajectory Vertices & Determine Badge State
        navUi.syncTrail(navEngine, snap);

        UiStatusBadge badge = BADGE_SETTLING;
        if (systemState == STATE_SETTLING)         badge = BADGE_SETTLING;
        else if (systemState == STATE_CALIBRATING) badge = BADGE_CALIBRATING;
        else if (!snap.nav_enabled)                badge = BADGE_PAUSED;
        else if (snap.imu_stale)                   badge = BADGE_STALE;
        else if (snap.is_stationary)               badge = BADGE_ZUPT;
        else                                       badge = BADGE_MOVE;

        // 4. Render Active UI Page via Ping-Pong SPI DMA
        navUi.render(snap, badge, measuredFps);

        framesInSec++;
        if (now - lastFpsMs >= 1000) {
            measuredFps = (float)framesInSec * 1000.0f / (float)(now - lastFpsMs);
            framesInSec = 0;
            lastFpsMs = now;
            int fpsInt = (int)lroundf(measuredFps);
            sharedUiFps = (uint8_t)((fpsInt < 0) ? 0 : ((fpsInt > 255) ? 255 : fpsInt));
        }

        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

#if ENABLE_BT_HC05
static inline int16_t clampI16(float val) {
    if (val >= 32767.0f) return 32767;
    if (val <= -32768.0f) return -32768;
    return (int16_t)lroundf(val);
}

static inline uint16_t clampU16U32(uint32_t val) {
    return (val > 65535UL) ? 65535U : (uint16_t)val;
}

/**
 * ============================================================================
 * Core 0: HC-05 Wireless Telemetry & Remote Command Bridge (20 Hz, Priority 1)
 * Lower priority than vDisplayTask (2) so BT connection retries never stall UI.
 * ============================================================================
 */
void vBtTelemetryTask(void *pvParameters) {
    (void)pvParameters;
    uint8_t txBuffer[NAV_PACKET_SIZE];
    uint8_t seq = 0;
    uint32_t lastConnectAttemptMs = 0;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(1000 / BT_TELEMETRY_HZ);

    for (;;) {
        uint32_t now = millis();

        if (!SerialBT.connected()) {
            btConnected = false;
            if (now - lastConnectAttemptMs >= 4000) {
                lastConnectAttemptMs = now;
                Serial.println(F("[BT] Connecting to HC-05 (00:00:13:01:AF:06)..."));
                if (SerialBT.connect(const_cast<uint8_t *>(HC05_ADDR))) {
                    btConnected = true;
                    Serial.println(F("[BT] HC-05 Connected! Streaming 20 Hz v2 telemetry."));
                }
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            xLastWakeTime = xTaskGetTickCount();
            continue;
        }
        btConnected = true;

        // 1. Consume remote commands forwarded from STM32 / PC ('t','e','p','r')
        while (SerialBT.available()) {
            char ch = (char)SerialBT.read();
            processCommandChar(ch, "BT-CMD");
        }

        // 2. Snapshot latest Core 1 navigation state (<2 us) and pack 52-byte v2 frame
        NavSnapshot snap;
        SystemState_t curSysState = systemState;
        portENTER_CRITICAL(&navMux);
        snap = sharedSnapshot;
        portEXIT_CRITICAL(&navMux);

        NavPacket_t pkt;
        memset(&pkt, 0, sizeof(pkt));
        pkt.magic   = NAV_PACKET_MAGIC;
        pkt.seq     = seq++;
        pkt.version = NAV_PROTOCOL_VERSION;

        uint8_t stFlags = 0;
        if (snap.sw1_active)    stFlags |= NAV_STATUS_SW1_ACTIVE;
        if (snap.nav_enabled)   stFlags |= NAV_STATUS_NAV_ENABLED;
        if (snap.is_stationary) stFlags |= NAV_STATUS_STATIONARY;
        if (snap.imu_stale)     stFlags |= NAV_STATUS_IMU_STALE;
        if (curSysState == STATE_SETTLING)         stFlags |= NAV_STATUS_SETTLING;
        else if (curSysState == STATE_CALIBRATING) stFlags |= NAV_STATUS_CALIBRATING;
        else if (snap.is_calibrated)               stFlags |= NAV_STATUS_CALIB_COMPLETE;
        pkt.status = stFlags;

        float rateDhz = snap.imu_rate_hz * 10.0f;
        pkt.imu_rate_dhz    = (rateDhz <= 0.0f) ? 0U : ((rateDhz >= 65535.0f) ? 65535U : (uint16_t)lroundf(rateDhz));
        pkt.last_dt_us      = clampU16U32(snap.last_dt_us);
        pkt.min_dt_us       = (snap.min_dt_us == 0xFFFFFFFFUL) ? 0U : clampU16U32(snap.min_dt_us);
        pkt.max_dt_us       = clampU16U32(snap.max_dt_us);

        pkt.roll_cdeg       = clampI16(snap.roll * 100.0f);
        pkt.pitch_cdeg      = clampI16(snap.pitch * 100.0f);
        pkt.yaw_cdeg        = clampI16(snap.yaw * 100.0f);

        pkt.lin_ax_mms2     = clampI16(snap.raw_lin_ax * 1000.0f);
        pkt.lin_ay_mms2     = clampI16(snap.raw_lin_ay * 1000.0f);
        pkt.lin_az_mms2     = clampI16(snap.raw_lin_az * 1000.0f);

        pkt.vel_x_mms       = clampI16(snap.vx * 1000.0f);
        pkt.vel_y_mms       = clampI16(snap.vy * 1000.0f);
        pkt.vel_z_mms       = clampI16(snap.vz * 1000.0f);

        pkt.pos_x_mm        = (int32_t)lroundf(snap.px * 1000.0f);
        pkt.pos_y_mm        = (int32_t)lroundf(snap.py * 1000.0f);
        pkt.pos_z_mm        = (int32_t)lroundf(snap.pz * 1000.0f);
        pkt.path_mm         = (snap.path_length <= 0.0f) ? 0UL : (uint32_t)lroundf(snap.path_length * 1000.0f);

        pkt.accel_scale_lsb = (snap.accel_scale_lsb <= 0.0f) ? 0U :
                              ((snap.accel_scale_lsb >= 65535.0f) ? 65535U : (uint16_t)lroundf(snap.accel_scale_lsb));
        pkt.i2c_errors      = clampU16U32(snap.i2c_errors);
        pkt.ui_fps          = sharedUiFps;

        NavProtocol_Serialize(&pkt, txBuffer);
        SerialBT.write(txBuffer, NAV_PACKET_SIZE);

        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}
#endif /* ENABLE_BT_HC05 */

void setup() {
    Serial.begin(115200);
    delay(400);

    pinMode(BUTTON_PIN, INPUT_PULLUP);
    pinMode(STATUS_LED, OUTPUT);
    digitalWrite(STATUS_LED, LOW);
    pinMode(TRIGGER_PIN, OUTPUT);
    digitalWrite(TRIGGER_PIN, LOW);

    Serial.println(F("\r\n======================================================="));
    Serial.println(F("   ESP32 Standalone Indoor Navigation + ST7789 DMA     "));
    Serial.println(F("======================================================="));
    Serial.println(F(" Core 1: IMU, Madgwick & 200 Hz 2D Planar NavEngine  "));
    Serial.println(F(" Core 0: ST7789 Display (20 MHz) + HC-05 BT Telemetry  "));
    Serial.println(F(" Pins: I2C(21,22) SPI(18,23,CS=5,DC=25,RST=33,BLK=32)  "));
    Serial.println(F(" SW1(26): 1x=Tare | 2x=Page | Hold=Pause | 't'/'e'/'p' "));
    Serial.println(F("=======================================================\r\n"));

    Serial.print(F("[INIT] Initializing MPU-6050 (+/-2g, +/-500 dps, DLPF 42 Hz, I2C 100 kHz)... "));
    if (!imu.begin(IMU_SDA_PIN, IMU_SCL_PIN, 100000, IMU_DLPF_SETTING, USE_MPU_DRDY_INT != 0)) {
        Serial.println(F("FAILED! Check I2C wiring."));
        while (1) {
            digitalWrite(STATUS_LED, !digitalRead(STATUS_LED));
            delay(100);
        }
    }
    Serial.println(F("SUCCESS!"));

    #if USE_MPU_DRDY_INT
        pinMode(IMU_INT_PIN, INPUT);
        attachInterrupt(digitalPinToInterrupt(IMU_INT_PIN), onMpuDataReady, RISING);
        Serial.println(F("[INIT] Hardware MPU-6050 DRDY Interrupt enabled on GPIO 34."));
    #endif

    bool btInitOk = false;
    #if ENABLE_BT_HC05
        Serial.print(F("[INIT] Starting Bluetooth Classic SPP Master (HC-05)... "));
        if (SerialBT.begin("ESP32_NavMaster", true)) {
            SerialBT.setPin(HC05_PIN, (uint8_t)strlen(HC05_PIN));
            btInitOk = true;
            Serial.println(F("SUCCESS!"));
        } else {
            Serial.println(F("FAILED (continuing without BT)!"));
        }
    #endif

    memset(&sharedSnapshot, 0, sizeof(sharedSnapshot));
    sharedSnapshot.nav_enabled = true;

    BaseType_t okLed  = xTaskCreatePinnedToCore(vLedTask, "LED_Task", 2048, NULL, 3, NULL, 1);
    BaseType_t okImu  = xTaskCreatePinnedToCore(vImuNavTask, "IMU_Nav_Task", 4096, NULL, 5, &xImuTaskHandle, 1);
    BaseType_t okDisp = xTaskCreatePinnedToCore(vDisplayTask, "Display_DMA_Task", 6144, NULL, 2, NULL, 0);
    BaseType_t okBt   = pdPASS;
    #if ENABLE_BT_HC05
        if (btInitOk) {
            okBt = xTaskCreatePinnedToCore(vBtTelemetryTask, "BT_HC05_Task", 4096, NULL, 1, NULL, 0);
        }
    #endif

    if (okLed != pdPASS)  Serial.println(F("[ERROR] Failed to create LED_Task!"));
    if (okImu != pdPASS)  Serial.println(F("[ERROR] Failed to create IMU_Nav_Task!"));
    if (okDisp != pdPASS) Serial.println(F("[ERROR] Failed to create Display_DMA_Task!"));
    if (okBt != pdPASS)   Serial.println(F("[ERROR] Failed to create BT_HC05_Task!"));

    if (okImu != pdPASS) {
        Serial.println(F("[FATAL] Core IMU task missing; halting."));
        while (1) {
            digitalWrite(STATUS_LED, !digitalRead(STATUS_LED));
            delay(150);
        }
    }

    Serial.println(F("[INIT] Tasks running. 2.0s settling -> stationary calibration..."));
}

void loop() {
    // Handle USB Serial CLI Commands ('t'=Tare, 'e'=Pause/Resume, 'p'=Page, 'r'=Reset Stats)
    while (Serial.available()) {
        processCommandChar((char)Serial.read(), "CMD");
    }

    // Periodic 1 Hz Serial Telemetry Summary
    static uint32_t lastPrintMs = 0;
    uint32_t now = millis();
    if (now - lastPrintMs >= 1000) {
        lastPrintMs = now;

        NavSnapshot snap;
        portENTER_CRITICAL(&navMux);
        snap = sharedSnapshot;
        portEXIT_CRITICAL(&navMux);

        const char *st = (systemState == STATE_SETTLING) ? "SETTLING" :
                         (systemState == STATE_CALIBRATING) ? "CALIBRATING" :
                         (!snap.nav_enabled) ? "PAUSED" :
                         (snap.imu_stale) ? "IMU_STALE" :
                         (snap.is_stationary) ? "ZUPT" : "MOVING";

        uint32_t minDt = (snap.min_dt_us == 0xFFFFFFFFUL) ? 0 : snap.min_dt_us;
        Serial.printf("[%s] IMU:%.1fHz dt:%luus [%lu..%lu] | R:%.2f P:%.2f Y:%.2f | "
                      "Pos:(%+.3f,%+.3f,%+.3f)m Path:%.3fm | Vel:(%+.2f,%+.2f,%+.2f)m/s\r\n",
                      st, snap.imu_rate_hz,
                      (unsigned long)snap.last_dt_us, (unsigned long)minDt, (unsigned long)snap.max_dt_us,
                      snap.roll, snap.pitch, snap.yaw,
                      snap.px, snap.py, snap.pz, snap.path_length,
                      snap.vx, snap.vy, snap.vz);
    }

    vTaskDelay(pdMS_TO_TICKS(50));
}
