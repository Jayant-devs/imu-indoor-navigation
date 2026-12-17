/**
 * ============================================================================
 * @file    mpu6050_imu.h
 * @brief   MPU-6050 I2C Hardware Driver for ESP32 (200 Hz Sampling)
 *          Configures +/-2g accel, +/-500 dps gyro, configurable hardware DLPF
 *          (default 42 Hz for clean 200 Hz anti-aliasing), optional Data-Ready
 *          interrupt output, and contiguous 14-byte burst read at 0x3B.
 * ============================================================================
 */

#ifndef MPU6050_IMU_H_
#define MPU6050_IMU_H_

#include <Arduino.h>
#include <Wire.h>

#define MPU6050_I2C_ADDR        0x68

/* Register Map */
#define MPU6050_SMPLRT_DIV      0x19
#define MPU6050_CONFIG          0x1A
#define MPU6050_GYRO_CONFIG     0x1B
#define MPU6050_ACCEL_CONFIG    0x1C
#define MPU6050_INT_PIN_CFG     0x37
#define MPU6050_INT_ENABLE      0x38
#define MPU6050_INT_STATUS      0x3A
#define MPU6050_ACCEL_XOUT_H    0x3B
#define MPU6050_PWR_MGMT_1      0x6B
#define MPU6050_WHO_AM_I        0x75

/* DLPF Bandwidth Options (1 kHz internal base sample rate for DLPF_CFG = 1..6) */
#define MPU6050_DLPF_98HZ       0x02  /* 98 Hz BW, ~2.8 ms delay (near 100 Hz Nyquist at 200 Hz ODR) */
#define MPU6050_DLPF_42HZ       0x03  /* 42 Hz BW, ~4.8 ms delay (recommended anti-aliasing for 200 Hz ODR) */
#define MPU6050_DLPF_20HZ       0x04  /* 20 Hz BW, ~8.3 ms delay */

/* Sensitivity Scale Factors (+/-2g, +/-500 dps active) */
#define MPU6050_ACCEL_SCALE_2G  16384.0f  /* LSB/g for +/-2g (~0.0006 m/s^2 per LSB) */
#define MPU6050_GYRO_SCALE_250  131.0f    /* LSB/(deg/s) for +/-250 dps */
#define MPU6050_GYRO_FS_500     0x08      /* GYRO_CONFIG FS_SEL=1 (+/-500 dps) */
#define MPU6050_GYRO_SCALE_500  65.5f     /* LSB/(deg/s) for +/-500 dps */
#define GRAVITY_MSS             9.80665f  /* Standard earth gravity in m/s^2 */
#define DEG_TO_RAD_F            0.017453292519943295f
#define RAD_TO_DEG_F            57.29577951308232f

class MPU6050_IMU {
public:
    MPU6050_IMU() :
        initialized(false),
        i2cErrors(0),
        successfulReads(0),
        hasPrevTemp_(false),
        prevTemp_(0),
        tempGlitchStreak_(0) {}

    /**
     * @brief Initializes MPU-6050 over I2C with explicit DLPF and optional DRDY IRQ.
     */
    bool begin(int sdaPin = 21, int sclPin = 22, uint32_t i2cClock = 100000,
               uint8_t dlpfCfg = MPU6050_DLPF_42HZ, bool enableDrdyInt = false) {
        Wire.begin(sdaPin, sclPin, i2cClock);
        Wire.setTimeOut(10);  // Cap I2C bus stalls at 10 ms (safe for 100 kHz burst)
        delay(100);

        // 1. Check WHO_AM_I register (Expect 0x68)
        uint8_t whoAmI = 0;
        if (!readRegisterChecked(MPU6050_WHO_AM_I, whoAmI) || whoAmI != 0x68) {
            return false;
        }

        // 2. Wake up MPU6050, select PLL with X gyroscope reference
        if (!writeRegister(MPU6050_PWR_MGMT_1, 0x01)) {
            return false;
        }
        delay(20);
        uint8_t pwrVal = 0;
        if (!readRegisterChecked(MPU6050_PWR_MGMT_1, pwrVal) || (pwrVal & 0x47U) != 0x01U) {
            return false;
        }

        // 3. Hardware DLPF: DLPF_CFG=3 -> 42 Hz BW (1 kHz internal Fs)
        if (!writeRegisterVerified(MPU6050_CONFIG, dlpfCfg & 0x07U, 0x07U)) {
            return false;
        }

        // 4. Sample Rate Divider: SMPLRT_DIV = 4 -> ODR = 1000 / (1 + 4) = 200 Hz
        if (!writeRegisterVerified(MPU6050_SMPLRT_DIV, 0x04U, 0xFFU)) {
            return false;
        }

        // 5. Gyroscope Full Scale: FS_SEL = 1 (+/- 500 deg/s, 65.5 LSB/dps)
        if (!writeRegisterVerified(MPU6050_GYRO_CONFIG, MPU6050_GYRO_FS_500, 0x18U)) {
            return false;
        }

        // 6. Accelerometer Full Scale: AFS_SEL = 0 (+/- 2g, 16384.0 LSB/g)
        if (!writeRegisterVerified(MPU6050_ACCEL_CONFIG, 0x00U, 0x18U)) {
            return false;
        }

        // 7. Optional Data-Ready Interrupt pin configuration
        if (enableDrdyInt) {
            // Active HIGH, Push-Pull, cleared on any read (INT_RD_CLEAR=1)
            if (!writeRegisterVerified(MPU6050_INT_PIN_CFG, 0x10U, 0x10U)) return false;
            if (!writeRegisterVerified(MPU6050_INT_ENABLE, 0x01U, 0x01U))  return false;
        } else {
            if (!writeRegisterVerified(MPU6050_INT_ENABLE, 0x00U, 0x01U))  return false;
        }

        delay(20);
        initialized = true;
        return true;
    }

    /**
     * @brief Reads 14 contiguous registers starting from 0x3B (Accel, Temp, Gyro).
     */
    bool readSensor(int16_t &ax, int16_t &ay, int16_t &az,
                    int16_t &temp,
                    int16_t &gx, int16_t &gy, int16_t &gz) {
        if (!initialized) return false;

        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(MPU6050_ACCEL_XOUT_H);
        uint8_t err = Wire.endTransmission(false);
        if (err != 0) {
            i2cErrors++;
            Wire.beginTransmission(MPU6050_I2C_ADDR);
            Wire.endTransmission(true);
            return false;
        }

        uint8_t bytesReceived = Wire.requestFrom((uint8_t)MPU6050_I2C_ADDR, (uint8_t)14);
        if (bytesReceived != 14) {
            while (Wire.available()) Wire.read();
            i2cErrors++;
            return false;
        }

        int16_t rx_ax   = (int16_t)((Wire.read() << 8) | Wire.read());
        int16_t rx_ay   = (int16_t)((Wire.read() << 8) | Wire.read());
        int16_t rx_az   = (int16_t)((Wire.read() << 8) | Wire.read());
        int16_t rx_temp = (int16_t)((Wire.read() << 8) | Wire.read());
        int16_t rx_gx   = (int16_t)((Wire.read() << 8) | Wire.read());
        int16_t rx_gy   = (int16_t)((Wire.read() << 8) | Wire.read());
        int16_t rx_gz   = (int16_t)((Wire.read() << 8) | Wire.read());

        // Reject stuck-bus all-zero or all-0xFF reads
        if ((rx_ax == 0 && rx_ay == 0 && rx_az == 0 && rx_gx == 0 && rx_gy == 0 && rx_gz == 0) ||
            (rx_ax == -1 && rx_ay == -1 && rx_az == -1 && rx_gx == -1 && rx_gy == -1 && rx_gz == -1)) {
            i2cErrors++;
            return false;
        }

        // Die temperature cannot jump > ~5 C (1700 LSB) in 5 ms unless bus bit-shifted
        if (hasPrevTemp_) {
            int32_t dTemp = (int32_t)rx_temp - (int32_t)prevTemp_;
            if (dTemp < -1700 || dTemp > 1700) {
                tempGlitchStreak_++;
                if (tempGlitchStreak_ < 3) {
                    i2cErrors++;
                    return false;
                }
            }
        }
        tempGlitchStreak_ = 0;
        prevTemp_ = rx_temp;
        hasPrevTemp_ = true;

        ax = rx_ax; ay = rx_ay; az = rx_az;
        temp = rx_temp;
        gx = rx_gx; gy = rx_gy; gz = rx_gz;

        successfulReads++;
        return true;
    }

    uint32_t getI2CErrors() const { return i2cErrors; }
    uint32_t getSuccessfulReads() const { return successfulReads; }

private:
    bool initialized;
    uint32_t i2cErrors;
    uint32_t successfulReads;
    bool hasPrevTemp_;
    int16_t prevTemp_;
    uint8_t tempGlitchStreak_;

    bool writeRegister(uint8_t reg, uint8_t val) {
        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(reg);
        Wire.write(val);
        return (Wire.endTransmission() == 0);
    }

    bool readRegisterChecked(uint8_t reg, uint8_t &val) {
        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(reg);
        if (Wire.endTransmission(false) != 0) {
            Wire.beginTransmission(MPU6050_I2C_ADDR);
            Wire.endTransmission(true);
            return false;
        }
        if (Wire.requestFrom((uint8_t)MPU6050_I2C_ADDR, (uint8_t)1) != 1 || !Wire.available()) {
            return false;
        }
        val = Wire.read();
        return true;
    }

    bool writeRegisterVerified(uint8_t reg, uint8_t val, uint8_t mask) {
        for (uint8_t attempt = 0; attempt < 2; attempt++) {
            if (writeRegister(reg, val)) {
                uint8_t rb = 0;
                if (readRegisterChecked(reg, rb) && ((rb & mask) == (val & mask))) {
                    return true;
                }
            }
            delay(2);
        }
        return false;
    }
};

#endif /* MPU6050_IMU_H_ */
