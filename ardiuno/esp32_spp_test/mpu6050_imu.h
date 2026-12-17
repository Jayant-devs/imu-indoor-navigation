/**
 * ============================================================================
 * @file    mpu6050_imu.h
 * @brief   MPU-6050 I2C Hardware Driver for ESP32 (200 Hz Sampling)
 *          Configures +/-2g accel, +/-250 dps gyro, hardware DLPF, and
 *          performs contiguous 14-byte burst read at 0x3B.
 * ============================================================================
 */

#ifndef MPU6050_IMU_H_
#define MPU6050_IMU_H_

#include <Arduino.h>
#include <Wire.h>

#define MPU6050_I2C_ADDR        0x68

/* Registers */
#define MPU6050_SMPLRT_DIV      0x19
#define MPU6050_CONFIG          0x1A
#define MPU6050_GYRO_CONFIG     0x1B
#define MPU6050_ACCEL_CONFIG    0x1C
#define MPU6050_ACCEL_XOUT_H    0x3B
#define MPU6050_PWR_MGMT_1      0x6B
#define MPU6050_WHO_AM_I        0x75

/* Sensitivity scale factors */
#define MPU6050_ACCEL_SCALE_2G  16384.0f  /* LSB per g for +/- 2g (Maximum resolution: 0.0006 m/s^2/LSB) */
#define MPU6050_GYRO_SCALE_250  131.0f    /* LSB per (deg/s) for +/- 250 dps (Maximum resolution) */
#define GRAVITY_MSS             9.80665f  /* Standard earth gravity in m/s^2 */
#define DEG_TO_RAD_F            0.017453292519943295f
#define RAD_TO_DEG_F            57.29577951308232f

class MPU6050_IMU {
public:
    MPU6050_IMU() : initialized(false), i2cErrors(0), successfulReads(0) {}

    bool begin(int sdaPin = 21, int sclPin = 22, uint32_t i2cClock = 400000) {
        Wire.begin(sdaPin, sclPin, i2cClock);
        delay(100);

        // 1. Check WHO_AM_I register (Expect 0x68)
        uint8_t whoAmI = readRegister(MPU6050_WHO_AM_I);
        if (whoAmI != 0x68) {
            return false;
        }

        // 2. Wake up MPU6050, auto-select best clock source (PLL with X gyro)
        writeRegister(MPU6050_PWR_MGMT_1, 0x01);
        delay(20);

        // 3. Configure Hardware DLPF: DLPF_CFG = 2 (98 Hz Accel BW, 98 Hz Gyro BW, 1 kHz internal Fs)
        writeRegister(MPU6050_CONFIG, 0x02);

        // 4. Sample Rate Divider: SMPLRT_DIV = 4 -> Sample Rate = 1000 / (1 + 4) = 200 Hz
        writeRegister(MPU6050_SMPLRT_DIV, 0x04);

        // 5. Gyroscope Full Scale: FS_SEL = 0 (+/- 250 deg/s, 131 LSB/dps)
        writeRegister(MPU6050_GYRO_CONFIG, 0x00);

        // 6. Accelerometer Full Scale: AFS_SEL = 0 (+/- 2g, 16384 LSB/g)
        writeRegister(MPU6050_ACCEL_CONFIG, 0x00);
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
            return false;
        }

        uint8_t bytesReceived = Wire.requestFrom((uint8_t)MPU6050_I2C_ADDR, (uint8_t)14);
        if (bytesReceived != 14) {
            i2cErrors++;
            return false;
        }

        ax   = (int16_t)((Wire.read() << 8) | Wire.read());
        ay   = (int16_t)((Wire.read() << 8) | Wire.read());
        az   = (int16_t)((Wire.read() << 8) | Wire.read());
        temp = (int16_t)((Wire.read() << 8) | Wire.read());
        gx   = (int16_t)((Wire.read() << 8) | Wire.read());
        gy   = (int16_t)((Wire.read() << 8) | Wire.read());
        gz   = (int16_t)((Wire.read() << 8) | Wire.read());

        successfulReads++;
        return true;
    }

    uint32_t getI2CErrors() const { return i2cErrors; }
    uint32_t getSuccessfulReads() const { return successfulReads; }

private:
    bool initialized;
    uint32_t i2cErrors;
    uint32_t successfulReads;

    void writeRegister(uint8_t reg, uint8_t val) {
        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(reg);
        Wire.write(val);
        Wire.endTransmission();
    }

    uint8_t readRegister(uint8_t reg) {
        Wire.beginTransmission(MPU6050_I2C_ADDR);
        Wire.write(reg);
        Wire.endTransmission(false);
        Wire.requestFrom((uint8_t)MPU6050_I2C_ADDR, (uint8_t)1);
        if (Wire.available()) {
            return Wire.read();
        }
        return 0;
    }
};

#endif /* MPU6050_IMU_H_ */
