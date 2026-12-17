/**
 * ============================================================================
 * Project: IMU-Based Indoor Navigation System
 * Sketch:  esp32_mpu6050_raw.ino
 * Target:  ESP32-WROOM (Direct MPU-6050 to STM32 Serial Monitor Streamer)
 *
 * Description:
 *   1. Performs startup calibration for ~1.5s while stationary:
 *      - Computes and eliminates Gyroscope zero-rate offsets (Gx, Gy, Gz -> 0).
 *      - Measures resting baseline for Accelerometer.
 *   2. Reads Accelerometer (X, Y, Z), Gyroscope (X, Y, Z), and Temperature.
 *   3. Transmits clean ASCII text lines over Bluetooth SPP to STM32 at 10 Hz.
 *   4. Since STM32 runs the transparent forwarder, it displays directly on
 *      the STM32's PC Serial Monitor!
 * ============================================================================
 *
 * Hardware Wiring:
 * ----------------
 * 1. MPU-6050:
 *    - VCC  -> ESP32 3V3 (or 5V if module has 3.3V regulator)
 *    - GND  -> ESP32 GND
 *    - SDA  -> ESP32 GPIO 21
 *    - SCL  -> ESP32 GPIO 22
 *
 * 2. Status LED:
 *    - GPIO 14 (or onboard LED)
 *      - Rapid strobe: Calibrating sensor at startup (keep still!)
 *      - Slow blink:   Searching & connecting to HC-05
 *      - Solid ON:     Connected & streaming calibrated data to STM32!
 *
 * 3. Target HC-05 (STM32 Receiver):
 *    - Bluetooth MAC: 00:00:13:01:AF:06
 *    - Pairing PIN:   "1234"
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include "BluetoothSerial.h"

// ----------------------------------------------------------------------------
// Configuration
// ----------------------------------------------------------------------------
#define PIN_SDA             21
#define PIN_SCL             22
#define PIN_STATUS_LED      14

// Target HC-05 Bluetooth MAC Address & PIN
static const uint8_t HC05_MAC[6] = { 0x00, 0x00, 0x13, 0x01, 0xAF, 0x06 };
static const char *HC05_PIN = "1234";

// Transmission Rate: 10 Hz (every 100 ms)
#define TX_INTERVAL_MS      100

// Calibration Samples (200 samples * 6 ms ≈ 1.2 seconds)
#define CALIB_SAMPLES       200

// Display Modes:
// 0 = Clean Raw Counts:   "Ax:   2960 | Ay:   -685 | Az:  14390 | Gx:      0 | Gy:      0 | Gz:      0 | Temp: 28.8 C"
// 1 = Engineering Units:  "Ax: +0.18g | Ay: -0.04g | Az: +0.88g | Gx: +0.0 | Gy: -0.0 | Gz: +0.0 dps | 28.8 C"
// 2 = CSV Plotter:        "2960,-685,14390,0,0,0,28.8"
static uint8_t displayMode = 0;

// Set to true if you also want Accelerometer zeroed to (0, 0, 1g) when resting flat.
// Defaults to false so true physical tilt/inclination is preserved.
static bool applyAccelTare = false;

// ----------------------------------------------------------------------------
// MPU-6050 I2C Definitions
// ----------------------------------------------------------------------------
#define MPU_ADDR            0x68
#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75

// Scale factors for ±2g and ±250 deg/s
#define ACCEL_SCALE_2G      16384.0f
#define GYRO_SCALE_250      131.0f

// ----------------------------------------------------------------------------
// Calibration Offsets (Subtracted from readings)
// ----------------------------------------------------------------------------
static int16_t gyroBiasX = 0;
static int16_t gyroBiasY = 0;
static int16_t gyroBiasZ = 0;

static int16_t accelBiasX = 0;
static int16_t accelBiasY = 0;
static int16_t accelBiasZ = 0;

static bool isCalibrated = false;

// ----------------------------------------------------------------------------
// State Variables
// ----------------------------------------------------------------------------
BluetoothSerial SerialBT;
static bool isConnected = false;
static unsigned long lastConnectAttempt = 0;
static unsigned long lastTxTime = 0;
static uint32_t packetCount = 0;

// Event callback for clean connection state tracking
void btCallback(esp_spp_cb_event_t event, esp_spp_cb_param_t *param) {
    if (event == ESP_SPP_OPEN_EVT) {
        isConnected = true;
        Serial.println(F("\r\n[BLUETOOTH] Connected to HC-05! Streaming IMU data to STM32...\r\n"));
    } else if (event == ESP_SPP_CLOSE_EVT) {
        isConnected = false;
        Serial.println(F("\r\n[BLUETOOTH] Link closed / Out of range. Reconnecting...\r\n"));
    }
}

// ----------------------------------------------------------------------------
// MPU-6050 Hardware Functions
// ----------------------------------------------------------------------------
static void mpuWrite(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

static uint8_t mpuRead(uint8_t reg) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0;
}

bool mpuInit() {
    Wire.begin(PIN_SDA, PIN_SCL, 400000); // 400 kHz I2C
    delay(100);

    // 1. Verify WHO_AM_I register (Expect 0x68)
    uint8_t id = mpuRead(REG_WHO_AM_I);
    if (id != 0x68) {
        Serial.printf("[ERROR] MPU-6050 WHO_AM_I is 0x%02X (Expected 0x68)\r\n", id);
        return false;
    }

    // 2. Wake up device, use PLL with X gyro clock
    mpuWrite(REG_PWR_MGMT_1, 0x01);
    delay(20);

    // 3. Set DLPF (Digital Low Pass Filter) to 44 Hz
    mpuWrite(REG_CONFIG, 0x03);

    // 4. Sample rate divider (200 Hz internal acquisition)
    mpuWrite(REG_SMPLRT_DIV, 0x04);

    // 5. Accelerometer Full Scale: ±2g (16384 LSB/g)
    mpuWrite(REG_ACCEL_CONFIG, 0x00);

    // 6. Gyroscope Full Scale: ±250 deg/s (131.0 LSB/dps)
    mpuWrite(REG_GYRO_CONFIG, 0x00);
    delay(20);

    return true;
}

bool mpuReadData(int16_t &ax, int16_t &ay, int16_t &az,
                 int16_t &gx, int16_t &gy, int16_t &gz,
                 float &tempC) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_ACCEL_XOUT_H);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) {
        return false;
    }

    // Read 14 contiguous bytes
    ax = (int16_t)((Wire.read() << 8) | Wire.read());
    ay = (int16_t)((Wire.read() << 8) | Wire.read());
    az = (int16_t)((Wire.read() << 8) | Wire.read());

    int16_t rawTemp = (int16_t)((Wire.read() << 8) | Wire.read());
    tempC = ((float)rawTemp / 340.0f) + 36.53f;

    gx = (int16_t)((Wire.read() << 8) | Wire.read());
    gy = (int16_t)((Wire.read() << 8) | Wire.read());
    gz = (int16_t)((Wire.read() << 8) | Wire.read());

    return true;
}

// ----------------------------------------------------------------------------
// Startup Sensor Calibration
// ----------------------------------------------------------------------------
void calibrateSensor(uint16_t numSamples = CALIB_SAMPLES) {
    Serial.println(F("\r\n======================================================="));
    Serial.println(F(" [CALIBRATION] Keep the sensor STILL on the table!     "));
    Serial.println(F(" Sampling gyro zero-rate bias & baseline...           "));
    Serial.println(F("======================================================="));

    int32_t sumGx = 0, sumGy = 0, sumGz = 0;
    int32_t sumAx = 0, sumAy = 0, sumAz = 0;
    uint16_t validCount = 0;

    for (uint16_t i = 0; i < numSamples; i++) {
        int16_t ax, ay, az, gx, gy, gz;
        float tempC;
        if (mpuReadData(ax, ay, az, gx, gy, gz, tempC)) {
            sumGx += gx;
            sumGy += gy;
            sumGz += gz;
            sumAx += ax;
            sumAy += ay;
            sumAz += az;
            validCount++;
        }

        // Fast LED toggle during calibration
        if (i % 10 == 0) {
            digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
        }

        delay(6);
    }

    if (validCount > 0) {
        gyroBiasX = (int16_t)(sumGx / validCount);
        gyroBiasY = (int16_t)(sumGy / validCount);
        gyroBiasZ = (int16_t)(sumGz / validCount);

        accelBiasX = (int16_t)(sumAx / validCount);
        accelBiasY = (int16_t)(sumAy / validCount);
        accelBiasZ = (int16_t)((sumAz / validCount) - 16384);

        isCalibrated = true;

        Serial.printf("[CALIB] SUCCESS! Samples: %u\r\n", validCount);
        Serial.printf("[CALIB] Gyroscope Offsets    -> Gx: %+d | Gy: %+d | Gz: %+d LSB\r\n",
                      gyroBiasX, gyroBiasY, gyroBiasZ);
        Serial.printf("[CALIB] Accel Flat Baseline  -> Ax: %+d | Ay: %+d | Az: %+d LSB\r\n",
                      accelBiasX, accelBiasY, accelBiasZ);
        Serial.println(F("[CALIB] Gyroscope zeroed at rest. Ready!\r\n"));
    } else {
        Serial.println(F("[CALIB ERROR] Could not read sensor during calibration!"));
    }

    digitalWrite(PIN_STATUS_LED, LOW);
}

// ----------------------------------------------------------------------------
// Setup
// ----------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(500);

    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    Serial.println(F("\r\n======================================================="));
    Serial.println(F("   ESP32 -> STM32 Calibrated MPU-6050 Text Streamer    "));
    Serial.println(F("======================================================="));
    Serial.println(F(" Rate:           10 Hz (every 100 ms)"));
    Serial.printf( " HC-05 MAC:      %02X:%02X:%02X:%02X:%02X:%02X | PIN: %s\r\n",
                   HC05_MAC[0], HC05_MAC[1], HC05_MAC[2], HC05_MAC[3], HC05_MAC[4], HC05_MAC[5], HC05_PIN);
    Serial.println(F(" Controls:       'c' = Re-calibrate | 'u' = Units | 'a' = Accel Tare"));
    Serial.println(F("=======================================================\r\n"));

    // 1. Initialize MPU-6050
    Serial.print(F("[INIT] Initializing MPU-6050... "));
    if (!mpuInit()) {
        Serial.println(F("FAILED! Check SDA (GPIO 21), SCL (GPIO 22), 3V3, GND."));
        while (1) {
            digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
            delay(150);
        }
    }
    Serial.println(F("SUCCESS!"));

    // 2. Perform Startup Sensor Calibration
    calibrateSensor(CALIB_SAMPLES);

    // 3. Initialize Bluetooth Classic SPP in Master Mode
    Serial.print(F("[INIT] Initializing Bluetooth Master... "));
    SerialBT.register_callback(btCallback);
    if (!SerialBT.begin("ESP32_IMU_Sender", true)) {
        Serial.println(F("FAILED!"));
        while (1) {
            digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
            delay(300);
        }
    }
    SerialBT.setPin(HC05_PIN, (uint8_t)strlen(HC05_PIN));
    Serial.println(F("SUCCESS!"));
    Serial.println(F("[INIT] Searching and connecting to HC-05 on STM32..."));
}

// ----------------------------------------------------------------------------
// Main Loop
// ----------------------------------------------------------------------------
void loop() {
    unsigned long now = millis();

    // 1. Connection Management & LED Indication
    if (!SerialBT.connected()) {
        isConnected = false;
        // Blink LED slowly while searching
        digitalWrite(PIN_STATUS_LED, ((now / 250) % 2 == 0) ? HIGH : LOW);

        if (now - lastConnectAttempt >= 3500) {
            lastConnectAttempt = now;
            Serial.println(F("[BT] Connecting to HC-05 (00:00:13:01:AF:06)..."));
            if (SerialBT.connect(const_cast<uint8_t*>(HC05_MAC))) {
                isConnected = true;
                digitalWrite(PIN_STATUS_LED, HIGH);
            }
        }
    } else {
        isConnected = true;
        // Solid ON when connected and streaming
        digitalWrite(PIN_STATUS_LED, HIGH);
    }

    // 2. Read Sensor, Subtract Calibration Biases & Transmit to STM32 (10 Hz)
    if (isConnected && (now - lastTxTime >= TX_INTERVAL_MS)) {
        lastTxTime = now;

        int16_t rawAx, rawAy, rawAz;
        int16_t rawGx, rawGy, rawGz;
        float tempC;

        if (mpuReadData(rawAx, rawAy, rawAz, rawGx, rawGy, rawGz, tempC)) {
            packetCount++;

            // Subtract calibration offsets
            int16_t gx = rawGx - gyroBiasX;
            int16_t gy = rawGy - gyroBiasY;
            int16_t gz = rawGz - gyroBiasZ;

            int16_t ax = applyAccelTare ? (rawAx - accelBiasX) : rawAx;
            int16_t ay = applyAccelTare ? (rawAy - accelBiasY) : rawAy;
            int16_t az = applyAccelTare ? (rawAz - accelBiasZ) : rawAz;

            char lineBuf[128];

            if (displayMode == 0) {
                // Mode 0: Clean Counts (Default - Gyro is now 0 at rest!)
                snprintf(lineBuf, sizeof(lineBuf),
                         "Ax: %6d | Ay: %6d | Az: %6d | Gx: %6d | Gy: %6d | Gz: %6d | Temp: %.1f C\r\n",
                         ax, ay, az, gx, gy, gz, tempC);
            } else if (displayMode == 1) {
                // Mode 1: Engineering Units (g, deg/s, deg C)
                float ax_g = (float)ax / ACCEL_SCALE_2G;
                float ay_g = (float)ay / ACCEL_SCALE_2G;
                float az_g = (float)az / ACCEL_SCALE_2G;
                float gx_dps = (float)gx / GYRO_SCALE_250;
                float gy_dps = (float)gy / GYRO_SCALE_250;
                float gz_dps = (float)gz / GYRO_SCALE_250;

                snprintf(lineBuf, sizeof(lineBuf),
                         "Ax: %+5.2fg | Ay: %+5.2fg | Az: %+5.2fg | Gx: %+5.1f | Gy: %+5.1f | Gz: %+5.1f dps | %.1f C\r\n",
                         ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps, tempC);
            } else {
                // Mode 2: CSV Format (For Serial Plotter)
                snprintf(lineBuf, sizeof(lineBuf),
                         "%d,%d,%d,%d,%d,%d,%.1f\r\n",
                         ax, ay, az, gx, gy, gz, tempC);
            }

            // Transmit over Bluetooth to STM32!
            SerialBT.print(lineBuf);

            // Also mirror to ESP32 USB Serial Monitor
            Serial.print(lineBuf);
        }
    }

    // 3. User Commands from Serial Monitor
    if (Serial.available()) {
        char c = (char)Serial.read();
        if (c == 'c' || c == 'C') {
            calibrateSensor(CALIB_SAMPLES);
        } else if (c == 'a' || c == 'A') {
            applyAccelTare = !applyAccelTare;
            Serial.printf("\r\n[CONFIG] Accelerometer Flat Tare is now: %s\r\n\r\n",
                          applyAccelTare ? "ENABLED (Zeroed Flat)" : "DISABLED (True Gravity/Tilt)");
        } else if (c == 'u' || c == 'U') {
            displayMode = (displayMode == 0) ? 1 : 0;
            Serial.printf("\r\n[CONFIG] Display Mode: %s\r\n\r\n",
                          (displayMode == 1) ? "Engineering Units (g, dps, C)" : "Raw Counts");
        } else if (c == 'p' || c == 'P') {
            displayMode = (displayMode == 2) ? 0 : 2;
            Serial.printf("\r\n[CONFIG] Display Mode: %s\r\n\r\n",
                          (displayMode == 2) ? "CSV Plotter Mode" : "Standard Text");
        }
    }

    // 4. Drain any incoming feedback from STM32
    while (SerialBT.available()) {
        SerialBT.read();
    }
}
