/**
 * ============================================================================
 * @file    madgwick_ahrs.h
 * @brief   Madgwick IMU Orientation Filter, World-Frame Transformation (NWU),
 *          Exact Gravity Removal, and Multi-Condition Stationary Detector.
 * ============================================================================
 *
 * Coordinate Frame Conventions:
 * ------------------------------
 * Body / Sensor Frame (S):
 *   +X_S : Forward
 *   +Y_S : Left
 *   +Z_S : Up (normal to PCB surface)
 *
 * World / Navigation Frame (W):
 *   NWU (North-West-Up) Local Level Frame
 *   +X_W : Horizontal North (Initial Sensor Forward Heading)
 *   +Y_W : Horizontal West (Initial Sensor Left Heading)
 *   +Z_W : Vertical Upward opposing Gravity
 *
 * Specific Force & Gravity Removal:
 *   An accelerometer at rest on a flat table measures upward normal reaction:
 *     a_S = [0, 0, +9.80665] m/s^2.
 *   In World Frame, a_W = R(q) * a_S.
 *   Linear acceleration is:
 *     a_lin_W = a_W - [0, 0, +9.80665]^T.
 * ============================================================================
 */

#ifndef MADGWICK_AHRS_H_
#define MADGWICK_AHRS_H_

#include <Arduino.h>
#include <math.h>

class MadgwickAHRS {
public:
    MadgwickAHRS(float beta = 0.05f) :
        beta_(beta),
        q0(1.0f), q1(0.0f), q2(0.0f), q3(0.0f) {}

    void setBeta(float beta) { beta_ = beta; }
    float getBeta() const { return beta_; }

    void reset() {
        q0 = 1.0f;
        q1 = 0.0f;
        q2 = 0.0f;
        q3 = 0.0f;
    }

    /**
     * @brief Initialize quaternion orientation directly from static gravity vector.
     */
    void initFromGravity(float ax, float ay, float az) {
        float norm = sqrtf(ax * ax + ay * ay + az * az);
        if (norm < 1e-4f) return;
        ax /= norm;
        ay /= norm;
        az /= norm;

        float roll  = atan2f(ay, az);
        float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
        float yaw   = 0.0f; // Startup heading defined as 0 (North)

        float cy = cosf(yaw * 0.5f);
        float sy = sinf(yaw * 0.5f);
        float cp = cosf(pitch * 0.5f);
        float sp = sinf(pitch * 0.5f);
        float cr = cosf(roll * 0.5f);
        float sr = sinf(roll * 0.5f);

        q0 = cr * cp * cy + sr * sp * sy;
        q1 = sr * cp * cy - cr * sp * sy;
        q2 = cr * sp * cy + sr * cp * sy;
        q3 = cr * cp * sy - sr * sp * cy;

        normalizeQuat();
    }

    /**
     * @brief Updates orientation quaternion using gyro (rad/s) and accel (m/s^2).
     */
    void update(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
        if (isnan(gx) || isnan(gy) || isnan(gz) || isnan(ax) || isnan(ay) || isnan(az)) return;
        if (dt <= 0.0f || dt > 0.1f) dt = 0.005f;

        // Gyroscope quaternion derivative: 0.5 * q (x) omega
        float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
        float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
        float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
        float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

        // Accelerometer gradient descent correction (active only if vector valid)
        float a_norm = sqrtf(ax * ax + ay * ay + az * az);
        if (a_norm > 1e-4f) {
            // Gate down accelerometer correction during linear acceleration bursts
            // so dynamic motion does not falsely tilt the gravity reference frame.
            float accelDev = fabsf(a_norm - 9.80665f);
            float effBeta = beta_;
            if (accelDev > 0.35f) {
                float excess = accelDev - 0.35f;
                effBeta = beta_ / (1.0f + excess * excess * 6.0f);
            }

            float invA = 1.0f / a_norm;
            ax *= invA;
            ay *= invA;
            az *= invA;

            float _2q0 = 2.0f * q0;
            float _2q1 = 2.0f * q1;
            float _2q2 = 2.0f * q2;
            float _2q3 = 2.0f * q3;
            float _4q1 = 4.0f * q1;
            float _4q2 = 4.0f * q2;
            float q1q1 = q1 * q1;
            float q2q2 = q2 * q2;

            float fg0 = 2.0f * (q1 * q3 - q0 * q2) - ax;
            float fg1 = 2.0f * (q0 * q1 + q2 * q3) - ay;
            float fg2 = 1.0f - 2.0f * (q1q1 + q2q2) - az;

            float s0 = -_2q2 * fg0 + _2q1 * fg1;
            float s1 =  _2q3 * fg0 + _2q0 * fg1 - _4q1 * fg2;
            float s2 = -_2q0 * fg0 + _2q3 * fg1 - _4q2 * fg2;
            float s3 =  _2q1 * fg0 + _2q2 * fg1;

            float s_norm = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
            if (s_norm > 1e-6f) {
                float invS = 1.0f / s_norm;
                qDot0 -= effBeta * (s0 * invS);
                qDot1 -= effBeta * (s1 * invS);
                qDot2 -= effBeta * (s2 * invS);
                qDot3 -= effBeta * (s3 * invS);
            }
        }

        // Integrate quaternion rate
        q0 += qDot0 * dt;
        q1 += qDot1 * dt;
        q2 += qDot2 * dt;
        q3 += qDot3 * dt;

        normalizeQuat();
    }

    /**
     * @brief Computes Euler angles in degrees (Roll, Pitch, Yaw).
     */
    void getEuler(float &roll_deg, float &pitch_deg, float &yaw_deg) const {
        float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
        float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
        roll_deg = atan2f(sinr_cosp, cosr_cosp) * (180.0f / (float)M_PI);

        float sinp = 2.0f * (q0 * q2 - q3 * q1);
        if (fabsf(sinp) >= 1.0f) {
            pitch_deg = copysignf(90.0f, sinp);
        } else {
            pitch_deg = asinf(sinp) * (180.0f / (float)M_PI);
        }

        float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
        float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
        yaw_deg = atan2f(siny_cosp, cosy_cosp) * (180.0f / (float)M_PI);
    }

    /**
     * @brief Transforms body-frame specific force into World Frame (NWU) in float m/s^2
     *        and subtracts gravity without intermediate integer quantization.
     */
    void transformLinearAccelerationFloat(float ax_s, float ay_s, float az_s,
                                          float &lin_ax_mps2, float &lin_ay_mps2, float &lin_az_mps2) const {
        float r00 = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3;
        float r01 = 2.0f * (q1 * q2 - q0 * q3);
        float r02 = 2.0f * (q1 * q3 + q0 * q2);

        float r10 = 2.0f * (q1 * q2 + q0 * q3);
        float r11 = q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3;
        float r12 = 2.0f * (q2 * q3 - q0 * q1);

        float r20 = 2.0f * (q1 * q3 - q0 * q2);
        float r21 = 2.0f * (q2 * q3 + q0 * q1);
        float r22 = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        float a_world_x = r00 * ax_s + r01 * ay_s + r02 * az_s;
        float a_world_y = r10 * ax_s + r11 * ay_s + r12 * az_s;
        float a_world_z = r20 * ax_s + r21 * ay_s + r22 * az_s;

        lin_ax_mps2 = a_world_x;
        lin_ay_mps2 = a_world_y;
        lin_az_mps2 = a_world_z - 9.80665f;
    }

private:
    float beta_;
    float q0, q1, q2, q3;

    void normalizeQuat() {
        float q_norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        if (q_norm > 1e-6f) {
            float invQ = 1.0f / q_norm;
            q0 *= invQ;
            q1 *= invQ;
            q2 *= invQ;
            q3 *= invQ;
        } else {
            reset();
        }
    }
};

/**
 * @brief Zero-Velocity & Stationary Motion Detector with Entry/Exit Hysteresis
 */
class StationaryDetector {
public:
    StationaryDetector(float gyroThreshDps = 4.5f,
                       float linAccelThreshMps2 = 0.45f,
                       uint16_t reqEnterSamples = 25,
                       uint16_t reqExitSamples = 7) :
        gyroThreshDps_(gyroThreshDps),
        linAccelThreshMps2_(linAccelThreshMps2),
        requiredEnterSamples_((reqEnterSamples > 0U) ? reqEnterSamples : 1U),
        requiredExitSamples_((reqExitSamples > 0U) ? reqExitSamples : 1U),
        enterCount_(0),
        exitCount_(0),
        isStationary_(false) {}

    bool update(float gx_dps, float gy_dps, float gz_dps,
                float lin_ax_mps2, float lin_ay_mps2, float lin_az_mps2) {
        float omega = sqrtf(gx_dps * gx_dps + gy_dps * gy_dps + gz_dps * gz_dps);
        float a_lin = sqrtf(lin_ax_mps2 * lin_ax_mps2 + lin_ay_mps2 * lin_ay_mps2 + lin_az_mps2 * lin_az_mps2);

        if (omega < gyroThreshDps_ && a_lin < linAccelThreshMps2_) {
            exitCount_ = 0;
            if (!isStationary_) {
                if (enterCount_ < requiredEnterSamples_) {
                    enterCount_++;
                }
                if (enterCount_ >= requiredEnterSamples_) {
                    isStationary_ = true;
                }
            }
        } else {
            enterCount_ = 0;
            if (isStationary_) {
                // Exit hysteresis filters single-sample I2C spikes & brief micro-sway,
                // while strong sustained steps break out in ~3 samples (~15 ms at 200 Hz).
                bool strongMotion = (omega > (gyroThreshDps_ * 4.0f)) ||
                                    (a_lin > (linAccelThreshMps2_ * 2.5f));
                uint16_t step = strongMotion ? 3U : 1U;
                if ((uint32_t)exitCount_ + (uint32_t)step >= (uint32_t)requiredExitSamples_) {
                    exitCount_ = 0;
                    isStationary_ = false;
                } else {
                    exitCount_ += step;
                }
            }
        }

        return isStationary_;
    }

    bool isStationary() const { return isStationary_; }
    void reset() {
        enterCount_ = 0;
        exitCount_ = 0;
        isStationary_ = false;
    }

private:
    float gyroThreshDps_;
    float linAccelThreshMps2_;
    uint16_t requiredEnterSamples_;
    uint16_t requiredExitSamples_;
    uint16_t enterCount_;
    uint16_t exitCount_;
    bool isStationary_;
};

#endif /* MADGWICK_AHRS_H_ */
