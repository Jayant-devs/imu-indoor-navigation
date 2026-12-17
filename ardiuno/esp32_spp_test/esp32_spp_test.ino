/**
 * ============================================================================
 * Project: IMU-Based Indoor Navigation System with Sensor Fusion
 * Sketch:  esp32_spp_test.ino
 * Target:  ESP32-WROOM (Handheld Sensor Acquisition & Preprocessing Node)
 *
 * Architecture:
 * -------------
 * FreeRTOS Dual-Core Architecture:
 * - Core 1 (IMU & AHRS Task @ 200 Hz / 5 ms period):
 *     1. MPU-6050 14-byte contiguous burst read (0x3B).
 *     2. Gyroscope startup bias calibration (400 valid samples, ~2 seconds).
 *     3. Madgwick IMU Orientation Filter (NWU world-frame).
 *     4. Direction Cosine Matrix rotation & exact gravity removal.
 *     5. Linear acceleration calculation in mm/s^2.
 *     6. Multi-condition stationary motion detector with hysteresis.
 *     7. 4:1 sample averaging (200 Hz -> 50 Hz navigation frame).
 *     8. Non-blocking enqueue to FreeRTOS bounded packet queue.
 *
 * - Core 0 (Bluetooth Classic SPP Task @ 50 Hz):
 *     1. Non-blocking HC-05 master connection management.
 *     2. FreeRTOS queue consumption.
 *     3. Endian-safe 18-byte binary serialization with CRC-8.
 *     4. SerialBT.write(tx_buf, 18).
 *     5. Dropped-frame and transmission statistics tracking.
 *
 * Hardware Pin Connections:
 * -------------------------
 * - MPU-6050 SDA:      ESP32 GPIO 21 (I2C Data, 400 kHz)
 * - MPU-6050 SCL:      ESP32 GPIO 22 (I2C Clock, 400 kHz)
 * - Push Button (SW1): ESP32 GPIO 26 (Internal Pull-Up -> Active LOW)
 * - Status LED:        ESP32 GPIO 14 (Visual diagnostic indicator)
 * - Logic Analyser:    ESP32 GPIO 18 (Trigger / Scope timing pulse)
 * - Bluetooth HC-05:   MAC 00:00:13:01:AF:06 | PIN: "1234" (38400 baud)
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include "BluetoothSerial.h"
#include "nav_protocol.h"
#include "mpu6050_imu.h"
#include "madgwick_ahrs.h"

// Hardware Pin Definitions
#define BUTTON_PIN      26   // Push Button SW1 (Internal Pull-up -> GND)
#define STATUS_LED      14   // Status LED
#define TRIGGER_PIN     18   // Logic Analyser GPIO Trigger

// HC-05 Slave Configuration
static const uint8_t HC05_ADDR[6] = { 0x00, 0x00, 0x13, 0x01, 0xAF, 0x06 };
static const char *HC05_PIN = "1234";

// Objects
BluetoothSerial SerialBT;
MPU6050_IMU imu;
MadgwickAHRS ahrs(0.05f);               // Beta = 0.05 for smooth gyro-accel fusion
StationaryDetector statDetector(2.5f, 0.35f, 20); // 2.5 dps, 0.35 m/s^2, 20 samples (100ms)

// FreeRTOS Queue Handle (Bounded depth 10 frames = 200 ms buffer)
#define IMU_QUEUE_SIZE  10
static QueueHandle_t xImuQueue = NULL;

// Gyroscope Calibration Biases & Accelerometer Scale (+/-2g, +/-250 dps)
static float gyroBiasX = 0.0f;
static float gyroBiasY = 0.0f;
static float gyroBiasZ = 0.0f;
static float accelScaleLSB = MPU6050_ACCEL_SCALE_2G;
static volatile bool calibComplete = false;

// Visual Status LED State Machine
enum SystemLedState_t {
    LED_STATE_SETTLING,      // 0: Initial 2.0s settling window before calibration (Slow pulse: 400ms ON / 400ms OFF)
    LED_STATE_CALIBRATING,   // 1: Startup gyro/accel calibration (Fast rapid blink: 75ms ON / 75ms OFF)
    LED_STATE_BT_CONNECTING, // 2: Calibrated, searching/connecting to HC-05 (Medium blink: 250ms ON / 250ms OFF)
    LED_STATE_CONNECTED      // 3: Calibrated & Bluetooth connected (Solid ON; momentary OFF on button press)
};
static volatile SystemLedState_t systemLedState = LED_STATE_SETTLING;

// Statistics & Diagnostic Counters
static volatile uint32_t imuSuccessfulReads = 0;
static volatile uint32_t imuFailedReads = 0;
static volatile uint32_t packetsGenerated = 0;
static volatile uint32_t packetsTransmitted = 0;
static volatile uint32_t queueDroppedFrames = 0;
static volatile bool btConnected = false;
static volatile bool lastStationaryState = false;
static volatile float currentRoll = 0.0f;
static volatile float currentPitch = 0.0f;
static volatile float currentYaw = 0.0f;
static volatile int16_t latestLinAx = 0;
static volatile int16_t latestLinAy = 0;
static volatile int16_t latestLinAz = 0;
static volatile float actualImuRateHz = 0.0f;
static volatile float actualTxRateHz = 0.0f;

// Bluetooth SPP Event Callback
void btCallback(esp_spp_cb_event_t event, esp_spp_cb_param_t *param) {
    if (event == ESP_SPP_OPEN_EVT) {
        btConnected = true;
        if (calibComplete) {
            systemLedState = LED_STATE_CONNECTED;
        }
    } else if (event == ESP_SPP_CLOSE_EVT) {
        btConnected = false;
        if (calibComplete) {
            systemLedState = LED_STATE_BT_CONNECTING;
        }
    }
}

/**
 * ============================================================================
 * Core 1: High-Priority 200 Hz IMU & AHRS Sensor Processing Task
 * ============================================================================
 */
void vImuTask(void *pvParameters) {
    (void)pvParameters;

    // 0. Initial Settling Window (2.0 seconds)
    // Allows mechanical vibrations from pressing reset or releasing the sensor to damp out.
    systemLedState = LED_STATE_SETTLING;
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 1. Startup Gyroscope Calibration (Stationary for ~2 seconds)
    systemLedState = LED_STATE_CALIBRATING;
    const uint16_t REQUIRED_CALIB_SAMPLES = 400; // 400 samples @ 200 Hz = 2.0s
    uint16_t calibCount = 0;
    float sumGx = 0.0f, sumGy = 0.0f, sumGz = 0.0f;
    float sumAx = 0.0f, sumAy = 0.0f, sumAz = 0.0f;

    while (calibCount < REQUIRED_CALIB_SAMPLES) {
        int16_t ax, ay, az, temp, gx, gy, gz;
        if (imu.readSensor(ax, ay, az, temp, gx, gy, gz)) {
            sumGx += (float)gx;
            sumGy += (float)gy;
            sumGz += (float)gz;
            sumAx += (float)ax;
            sumAy += (float)ay;
            sumAz += (float)az;
            calibCount++;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    gyroBiasX = sumGx / (float)REQUIRED_CALIB_SAMPLES;
    gyroBiasY = sumGy / (float)REQUIRED_CALIB_SAMPLES;
    gyroBiasZ = sumGz / (float)REQUIRED_CALIB_SAMPLES;

    // Seed orientation filter with initial static gravity vector to eliminate convergence transient
    float initAx = sumAx / (float)REQUIRED_CALIB_SAMPLES;
    float initAy = sumAy / (float)REQUIRED_CALIB_SAMPLES;
    float initAz = sumAz / (float)REQUIRED_CALIB_SAMPLES;
    ahrs.initFromGravity(initAx, initAy, initAz);

    // Calibrate true accelerometer scale factor from measured 1g static gravity norm.
    // Compensates for factory sensitivity tolerance (+/-10%) and removes vertical LinZ offset.
    float initNorm = sqrtf(initAx * initAx + initAy * initAy + initAz * initAz);
    if (initNorm > 1000.0f) {
        accelScaleLSB = initNorm; // Measured LSB for 1.0g (9.80665 m/s^2) on this physical sensor
    }

    calibComplete = true;
    systemLedState = btConnected ? LED_STATE_CONNECTED : LED_STATE_BT_CONNECTING;

    // 2. Real-Time 200 Hz Loop Initialization
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriodTicks = pdMS_TO_TICKS(5); // 5 ms = 200 Hz

    uint32_t lastMicroTime = micros();
    uint32_t lastFrameGenMs = millis();
    uint8_t rollingSeq = 0;

    // 4:1 Sample Averaging Accumulators
    int32_t accumAx = 0;
    int32_t accumAy = 0;
    int32_t accumAz = 0;
    uint8_t avgSampleCount = 0;

    // Rate measurement counters
    uint32_t imuSamplesInSecond = 0;
    uint32_t lastRateCheckMs = millis();

    for (;;) {
        // Measure actual sample interval for Madgwick filter
        uint32_t nowMicros = micros();
        float dt = (nowMicros - lastMicroTime) * 1e-6f;
        lastMicroTime = nowMicros;
        if (dt <= 0.0f || dt > 0.05f) dt = 0.005f; // Fallback bound

        int16_t raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz;
        if (imu.readSensor(raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz)) {
            imuSuccessfulReads++;
            imuSamplesInSecond++;

            // Physical Units Conversion
            // Accelerometer (+/-2g): Calibrated LSB/g -> m/s^2 (Compensates factory scale tolerance)
            float ax_mps2 = ((float)raw_ax / accelScaleLSB) * GRAVITY_MSS;
            float ay_mps2 = ((float)raw_ay / accelScaleLSB) * GRAVITY_MSS;
            float az_mps2 = ((float)raw_az / accelScaleLSB) * GRAVITY_MSS;

            // Gyroscope (+/-250 dps): 131.0 LSB/(deg/s), bias corrected
            float gx_dps = ((float)raw_gx - gyroBiasX) / MPU6050_GYRO_SCALE_250;
            float gy_dps = ((float)raw_gy - gyroBiasY) / MPU6050_GYRO_SCALE_250;
            float gz_dps = ((float)raw_gz - gyroBiasZ) / MPU6050_GYRO_SCALE_250;

            float gx_rad = gx_dps * DEG_TO_RAD_F;
            float gy_rad = gy_dps * DEG_TO_RAD_F;
            float gz_rad = gz_dps * DEG_TO_RAD_F;

            // Update Madgwick AHRS
            ahrs.update(gx_rad, gy_rad, gz_rad, ax_mps2, ay_mps2, az_mps2, dt);

            // Transform linear acceleration into World Frame (NWU) and remove gravity
            int16_t lin_ax_w = 0, lin_ay_w = 0, lin_az_w = 0;
            ahrs.transformLinearAcceleration(ax_mps2, ay_mps2, az_mps2, lin_ax_w, lin_ay_w, lin_az_w);

            // Update Stationary Detector
            bool isStat = statDetector.update(gx_dps, gy_dps, gz_dps, lin_ax_w, lin_ay_w, lin_az_w);
            lastStationaryState = isStat;

            // 4:1 Sample Averaging (200 Hz -> 50 Hz)
            accumAx += lin_ax_w;
            accumAy += lin_ay_w;
            accumAz += lin_az_w;
            avgSampleCount++;

            if (avgSampleCount >= 4) {
                avgSampleCount = 0;

                uint32_t nowMs = millis();
                uint16_t frameDtMs = (uint16_t)(nowMs - lastFrameGenMs);
                lastFrameGenMs = nowMs;

                float roll_deg = 0.0f, pitch_deg = 0.0f, yaw_deg = 0.0f;
                ahrs.getEuler(roll_deg, pitch_deg, yaw_deg);

                currentRoll = roll_deg;
                currentPitch = pitch_deg;
                currentYaw = yaw_deg;

                latestLinAx = (int16_t)(accumAx / 4);
                latestLinAy = (int16_t)(accumAy / 4);
                latestLinAz = (int16_t)(accumAz / 4);
                accumAx = 0;
                accumAy = 0;
                accumAz = 0;

                // Build NavPacket
                NavPacket_t pkt;
                pkt.magic = NAV_PACKET_MAGIC;
                pkt.seq   = rollingSeq++;

                uint8_t status = 0;
                if (digitalRead(BUTTON_PIN) == LOW) status |= NAV_STATUS_SW1_ACTIVE;
                if (isStat)                         status |= NAV_STATUS_STATIONARY;
                if (calibComplete)                  status |= NAV_STATUS_CALIB_COMPLETE;
                pkt.status = status;

                pkt.lin_ax = latestLinAx;
                pkt.lin_ay = latestLinAy;
                pkt.lin_az = latestLinAz;

                pkt.roll  = (int16_t)roundf(roll_deg * 100.0f);
                pkt.pitch = (int16_t)roundf(pitch_deg * 100.0f);
                pkt.yaw   = (int16_t)roundf(yaw_deg * 100.0f);
                pkt.dt_ms = (frameDtMs > 0) ? frameDtMs : 20;
                pkt.crc8  = 0; // Filled during serialization

                // Non-blocking queue send (timeout = 0)
                if (xQueueSend(xImuQueue, &pkt, 0) != pdTRUE) {
                    queueDroppedFrames++;
                } else {
                    packetsGenerated++;
                }
            }
        } else {
            imuFailedReads++;
        }

        // Periodic rate computation
        uint32_t nowMs = millis();
        if (nowMs - lastRateCheckMs >= 1000) {
            actualImuRateHz = (float)imuSamplesInSecond * 1000.0f / (float)(nowMs - lastRateCheckMs);
            imuSamplesInSecond = 0;
            lastRateCheckMs = nowMs;
        }

        vTaskDelayUntil(&xLastWakeTime, xPeriodTicks);
    }
}

/**
 * ============================================================================
 * Core 0: 50 Hz Bluetooth Classic SPP Transmission & Link Manager Task
 * ============================================================================
 */
void vBtTask(void *pvParameters) {
    (void)pvParameters;

    uint8_t txBuffer[NAV_PACKET_SIZE];
    uint32_t lastConnectAttempt = 0;
    uint32_t packetsSentInSecond = 0;
    uint32_t lastTxRateCheckMs = millis();

    for (;;) {
        uint32_t now = millis();

        // 1. Maintain Connection to HC-05
        if (!SerialBT.connected()) {
            btConnected = false;
            if (calibComplete && systemLedState != LED_STATE_SETTLING && systemLedState != LED_STATE_CALIBRATING) {
                systemLedState = LED_STATE_BT_CONNECTING;
            }
            if (now - lastConnectAttempt >= 3500) {
                lastConnectAttempt = now;
                if (SerialBT.connect(const_cast<uint8_t*>(HC05_ADDR))) {
                    btConnected = true;
                    if (calibComplete) {
                        systemLedState = LED_STATE_CONNECTED;
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        } else {
            btConnected = true;
            if (calibComplete) {
                systemLedState = LED_STATE_CONNECTED;
            }
        }

        // 2. Consume from Queue and Transmit
        NavPacket_t pkt;
        if (xQueueReceive(xImuQueue, &pkt, pdMS_TO_TICKS(20)) == pdTRUE) {
            // Serialize packet into 18 bytes little-endian with CRC-8
            NavProtocol_Serialize(&pkt, txBuffer);

            // Optional GPIO Trigger pulse for logic analyser
            digitalWrite(TRIGGER_PIN, HIGH);
            size_t bytesWritten = SerialBT.write(txBuffer, NAV_PACKET_SIZE);
            digitalWrite(TRIGGER_PIN, LOW);

            if (bytesWritten == NAV_PACKET_SIZE) {
                packetsTransmitted++;
                packetsSentInSecond++;
            }
        }

        // Rate measurement
        if (now - lastTxRateCheckMs >= 1000) {
            actualTxRateHz = (float)packetsSentInSecond * 1000.0f / (float)(now - lastTxRateCheckMs);
            packetsSentInSecond = 0;
            lastTxRateCheckMs = now;
        }

        // 3. Drain any incoming data from STM32 / HC-05 to prevent buffer buildup
        while (SerialBT.available()) {
            SerialBT.read();
        }
    }
}

/**
 * ============================================================================
 * Core 1: Deterministic Visual LED State Machine Task (Priority 3)
 * Runs on Core 1 completely immune to Bluetooth RF connection blocking on Core 0.
 * ============================================================================
 */
void vLedTask(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(20); // 50 Hz update (20 ms period)

    for (;;) {
        uint32_t now = millis();

        switch (systemLedState) {
            case LED_STATE_SETTLING:
                // Slow distinct pulse (400 ms ON / 400 ms OFF) - 2s settling countdown before calib
                digitalWrite(STATUS_LED, ((now / 400) % 2 == 0) ? HIGH : LOW);
                break;

            case LED_STATE_CALIBRATING:
                // Fast rapid blink (75 ms ON / 75 ms OFF, ~6.7 Hz) - gyro calibration active
                digitalWrite(STATUS_LED, ((now / 75) % 2 == 0) ? HIGH : LOW);
                break;

            case LED_STATE_BT_CONNECTING:
                // Medium steady blink (250 ms ON / 250 ms OFF, 2.0 Hz) - searching & connecting to HC-05
                digitalWrite(STATUS_LED, ((now / 250) % 2 == 0) ? HIGH : LOW);
                break;

            case LED_STATE_CONNECTED:
            default:
                // Calibrated & Connected: Solid ON; momentary OFF toggle on button press
                if (digitalRead(BUTTON_PIN) == LOW) {
                    digitalWrite(STATUS_LED, LOW);
                } else {
                    digitalWrite(STATUS_LED, HIGH);
                }
                break;
        }

        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);

    // Initialize Push Button with Internal Pull-up (active LOW)
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    // Initialize Status LED
    pinMode(STATUS_LED, OUTPUT);
    digitalWrite(STATUS_LED, LOW);

    // Initialize Logic Analyser Trigger Pin
    pinMode(TRIGGER_PIN, OUTPUT);
    digitalWrite(TRIGGER_PIN, LOW);

    Serial.println(F("\r\n======================================================="));
    Serial.println(F("   ESP32 Indoor Navigation Dual-Core IMU & BT Node   "));
    Serial.println(F("======================================================="));
    Serial.println(F(" Core 1: IMU & AHRS Task @ 200 Hz (5 ms period)"));
    Serial.println(F(" Core 1: Visual Status LED Task @ 50 Hz (20 ms period)"));
    Serial.println(F(" Core 0: Bluetooth SPP Task @ 50 Hz (20 ms period)"));
    Serial.println(F(" Packet: 18 Bytes Little-Endian with CRC-8 (Poly 0x07)"));
    Serial.println(F(" MPU6050: I2C (SDA 21, SCL 22 @ 400 kHz)"));
    Serial.println(F(" Button: GPIO 26 | Status LED: GPIO 14 | Trigger: GPIO 18"));
    Serial.println(F(" Target HC-05: 00:00:13:01:AF:06 | PIN: 1234"));
    Serial.println(F("=======================================================\r\n"));

    // Initialize MPU-6050
    Serial.print(F("[INIT] Initializing MPU-6050 (±2g, ±250 dps, DLPF 98 Hz)... "));
    if (!imu.begin(21, 22, 400000)) {
        Serial.println(F("FAILED! Check wiring (SDA 21, SCL 22, VCC, GND)."));
        while (1) {
            digitalWrite(STATUS_LED, !digitalRead(STATUS_LED));
            delay(100);
        }
    }
    Serial.println(F("SUCCESS!"));

    // Initialize Bluetooth Classic SPP in Master Mode
    Serial.print(F("[INIT] Initializing Bluetooth Classic SPP Master... "));
    SerialBT.register_callback(btCallback);
    if (!SerialBT.begin("ESP32_NavMaster", true)) {
        Serial.println(F("FAILED!"));
        while (1) {
            digitalWrite(STATUS_LED, !digitalRead(STATUS_LED));
            delay(200);
        }
    }
    SerialBT.setPin(HC05_PIN, (uint8_t)strlen(HC05_PIN));
    Serial.println(F("SUCCESS!"));

    // Create FreeRTOS Queue for 18-byte navigation frames
    xImuQueue = xQueueCreate(IMU_QUEUE_SIZE, sizeof(NavPacket_t));
    if (xImuQueue == NULL) {
        Serial.println(F("[ERROR] Failed to create FreeRTOS IMU Queue!"));
        while (1);
    }

    // Launch Core 1 Visual Status LED Task (Priority 3)
    xTaskCreatePinnedToCore(
        vLedTask,
        "LED_Task",
        2048,
        NULL,
        3,
        NULL,
        1 // Core 1
    );

    // Launch Core 1 IMU & AHRS Task (High Priority 5)
    xTaskCreatePinnedToCore(
        vImuTask,
        "IMU_Task",
        4096,
        NULL,
        5,
        NULL,
        1 // Core 1
    );

    // Launch Core 0 Bluetooth Task (Priority 2)
    xTaskCreatePinnedToCore(
        vBtTask,
        "BT_Task",
        4096,
        NULL,
        2,
        NULL,
        0 // Core 0
    );

    Serial.println(F("[INIT] All tasks launched. Settling for 2.0s then calibrating (keep stationary)..."));
}

void loop() {
    // Periodic 1-Second Diagnostic Console Output (Core 1, lowest priority idle task)
    static unsigned long lastDiagMs = 0;
    unsigned long now = millis();

    if (now - lastDiagMs >= 1000) {
        lastDiagMs = now;

        const char *stateStr = "SETTLING";
        if (systemLedState == LED_STATE_CALIBRATING) stateStr = "CALIBRATING";
        else if (systemLedState == LED_STATE_BT_CONNECTING) stateStr = "BT_CONNECTING";
        else if (systemLedState == LED_STATE_CONNECTED) stateStr = "CONNECTED";

        Serial.println(F("-------------------- [ESP32 IMU SENSOR NODE] --------------------"));
        Serial.printf("[IMU] Rate: %.1f Hz | Reads OK: %u | I2C Err: %u | State: %s (G-Bias: %.1f, %.1f, %.1f | A-Scale: %.0f LSB/g, %+.1f%%)\r\n",
                      actualImuRateHz, imuSuccessfulReads, imuFailedReads,
                      stateStr,
                      gyroBiasX, gyroBiasY, gyroBiasZ,
                      accelScaleLSB, ((accelScaleLSB - MPU6050_ACCEL_SCALE_2G) / MPU6050_ACCEL_SCALE_2G) * 100.0f);

        Serial.printf("[BT]  Link: %s | TX Rate: %.1f Hz | Gen: %u | Sent: %u | Dropped: %u\r\n",
                      btConnected ? "CONNECTED" : "CONNECTING",
                      actualTxRateHz, packetsGenerated, packetsTransmitted, queueDroppedFrames);

        Serial.printf("[AHRS] Roll: %6.2f deg | Pitch: %6.2f deg | Yaw: %6.2f deg (Relative Drift)\r\n",
                      currentRoll, currentPitch, currentYaw);

        Serial.printf("[ACCEL] LinX: %+5d mm/s^2 | LinY: %+5d mm/s^2 | LinZ: %+5d mm/s^2 | Stat: %s\r\n",
                      latestLinAx, latestLinAy, latestLinAz,
                      lastStationaryState ? "YES (ZUPT Active)" : "NO (Motion)");
        Serial.println(F("-----------------------------------------------------------------"));
    }

    vTaskDelay(pdMS_TO_TICKS(100));
}
