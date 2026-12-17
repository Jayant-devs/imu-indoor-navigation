/**
 * ============================================================================
 * @file    madgwick_ahrs.h
 * @brief   Madgwick IMU Orientation Filter, World-Frame Transformation,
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
 *   +Z_W : Vertical Upward opposing Gravity (g_W = [0, 0, -9.80665] m/s^2)
 *
 * Specific Force & Gravity Removal:
 *   An accelerometer at rest on a flat table measures upward normal reaction:
 *     a_S = [0, 0, +9.80665] m/s^2.
 *   In World Frame, a_W = R(q) * a_S.
 *   When stationary in any orientation, a_W = [0, 0, +9.80665]^T.
 *   Therefore, linear acceleration is:
 *     a_lin_W = a_W - [0, 0, +9.80665]^T.
 *   At rest: a_lin_W = [0, 0, 0]^T.
 *
 * Yaw Drift Note:
 *   In a 6-DOF IMU without a 3-axis magnetometer, absolute magnetic heading
 *   is unobservable. Yaw represents relative heading integrated from the
 *   calibrated Z gyroscope and is subject to slow gyro drift over time
 *   (typically 0.1 to 0.5 degrees per minute).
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
     *        Eliminates startup filter convergence transient.
     */
    void initFromGravity(float ax, float ay, float az) {
        float norm = sqrtf(ax * ax + ay * ay + az * az);
        if (norm < 1e-4f) return;
        ax /= norm;
        ay /= norm;
        az /= norm;

        // Roll: rotation about X (NWU)
        float roll = atan2f(ay, az);
        // Pitch: rotation about Y (NWU)
        float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
        float yaw = 0.0f; // Startup heading defined as zero (North)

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

        // Normalize
        float q_norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        if (q_norm > 1e-6f) {
            float invQ = 1.0f / q_norm;
            q0 *= invQ;
            q1 *= invQ;
            q2 *= invQ;
            q3 *= invQ;
        }
    }

    /**
     * @brief Updates orientation quaternion using accelerometer and gyroscope measurements.
     * @param gx, gy, gz Angular velocity in radians/second (bias-corrected)
     * @param ax, ay, az Acceleration in m/s^2 or g (normalized internally)
     * @param dt Actual measured sample interval in seconds
     */
    void update(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
        // Protect against invalid inputs (NaN or Inf)
        if (isnan(gx) || isnan(gy) || isnan(gz) || isnan(ax) || isnan(ay) || isnan(az)) return;
        if (dt <= 0.0f || dt > 0.1f) dt = 0.005f; // Fallback to nominal 200 Hz if dt invalid

        // Rate of change of quaternion from gyroscope: 0.5 * q (x) omega
        float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
        float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
        float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
        float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

        // Normalize accelerometer measurement
        float a_norm = sqrtf(ax * ax + ay * ay + az * az);
        if (a_norm > 1e-4f) {
            float invA = 1.0f / a_norm;
            ax *= invA;
            ay *= invA;
            az *= invA;

            // Auxiliary variables for gradient descent
            float _2q0 = 2.0f * q0;
            float _2q1 = 2.0f * q1;
            float _2q2 = 2.0f * q2;
            float _2q3 = 2.0f * q3;
            float _4q1 = 4.0f * q1;
            float _4q2 = 4.0f * q2;
            float _8q1 = 8.0f * q1;
            float _8q2 = 8.0f * q2;
            float q0q0 = q0 * q0;
            float q1q1 = q1 * q1;
            float q2q2 = q2 * q2;
            float q3q3 = q3 * q3;

            // Objective function f_g(q, a) and Jacobian J_g^T(q) for gravity [0, 0, 1] in NWU
            // f_g = [ 2*(q1*q3 - q0*q2) - ax,  2*(q0*q1 + q2*q3) - ay,  2*(0.5 - q1^2 - q2^2) - az ]^T
            // Gradient descent step: s = J_g^T * f_g
            float s0 = -_2q2 * (2.0f * (q1 * q3 - q0 * q2) - ax) + _2q1 * (2.0f * (q0 * q1 + q2 * q3) - ay);
            float s1 =  _2q3 * (2.0f * (q1 * q3 - q0 * q2) - ax) + _2q0 * (2.0f * (q0 * q1 + q2 * q3) - ay) - _4q1 * (1.0f - 2.0f * (q1q1 + q2q2) - az);
            float s2 = -_2q0 * (2.0f * (q1 * q3 - q0 * q2) - ax) + _2q3 * (2.0f * (q0 * q1 + q2 * q3) - ay) - _4q2 * (1.0f - 2.0f * (q1q1 + q2q2) - az);
            float s3 =  _2q1 * (2.0f * (q1 * q3 - q0 * q2) - ax) + _2q2 * (2.0f * (q0 * q1 + q2 * q3) - ay);

            // Normalize step gradient
            float s_norm = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
            if (s_norm > 1e-6f) {
                float invS = 1.0f / s_norm;
                s0 *= invS;
                s1 *= invS;
                s2 *= invS;
                s3 *= invS;

                // Apply feedback step
                qDot0 -= beta_ * s0;
                qDot1 -= beta_ * s1;
                qDot2 -= beta_ * s2;
                qDot3 -= beta_ * s3;
            }
        }

        // Integrate rate of change of quaternion
        q0 += qDot0 * dt;
        q1 += qDot1 * dt;
        q2 += qDot2 * dt;
        q3 += qDot3 * dt;

        // Normalize quaternion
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

    /**
     * @brief Computes Euler angles in degrees (Roll, Pitch, Yaw).
     */
    void getEuler(float &roll_deg, float &pitch_deg, float &yaw_deg) const {
        // Roll: rotation about X (Bank)
        float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
        float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
        roll_deg = atan2f(sinr_cosp, cosr_cosp) * (180.0f / M_PI);

        // Pitch: rotation about Y (Elevation)
        float sinp = 2.0f * (q0 * q2 - q3 * q1);
        if (fabsf(sinp) >= 1.0f) {
            pitch_deg = copysignf(90.0f, sinp); // 90 degrees if out of range
        } else {
            pitch_deg = asinf(sinp) * (180.0f / M_PI);
        }

        // Yaw: rotation about Z (Heading relative to startup)
        float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
        float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
        yaw_deg = atan2f(siny_cosp, cosy_cosp) * (180.0f / M_PI);
    }

    /**
     * @brief Transforms body-frame specific force into world frame (NWU) and removes gravity.
     * @param ax_s, ay_s, az_s Measured body acceleration in m/s^2
     * @param lin_ax_w, lin_ay_w, lin_az_w Output world-frame linear acceleration in mm/s^2
     */
    void transformLinearAcceleration(float ax_s, float ay_s, float az_s,
                                    int16_t &lin_ax_w, int16_t &lin_ay_w, int16_t &lin_az_w) const {
        // Direction Cosine Matrix R_W<-S elements
        float r00 = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3;
        float r01 = 2.0f * (q1 * q2 - q0 * q3);
        float r02 = 2.0f * (q1 * q3 + q0 * q2);

        float r10 = 2.0f * (q1 * q2 + q0 * q3);
        float r11 = q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3;
        float r12 = 2.0f * (q2 * q3 - q0 * q1);

        float r20 = 2.0f * (q1 * q3 - q0 * q2);
        float r21 = 2.0f * (q2 * q3 + q0 * q1);
        float r22 = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        // Rotate measured specific force to world frame
        float a_world_x = r00 * ax_s + r01 * ay_s + r02 * az_s;
        float a_world_y = r10 * ax_s + r11 * ay_s + r12 * az_s;
        float a_world_z = r20 * ax_s + r21 * ay_s + r22 * az_s;

        // Subtract gravity from World Z (+9.80665 m/s^2 reaction force)
        float lin_x_mps2 = a_world_x;
        float lin_y_mps2 = a_world_y;
        float lin_z_mps2 = a_world_z - 9.80665f;

        // Convert to mm/s^2 and clamp to int16 range
        float ax_mm = roundf(lin_x_mps2 * 1000.0f);
        float ay_mm = roundf(lin_y_mps2 * 1000.0f);
        float az_mm = roundf(lin_z_mps2 * 1000.0f);

        if (ax_mm > 32767.0f)  ax_mm = 32767.0f;
        if (ax_mm < -32768.0f) ax_mm = -32768.0f;
        if (ay_mm > 32767.0f)  ay_mm = 32767.0f;
        if (ay_mm < -32768.0f) ay_mm = -32768.0f;
        if (az_mm > 32767.0f)  az_mm = 32767.0f;
        if (az_mm < -32768.0f) az_mm = -32768.0f;

        lin_ax_w = (int16_t)ax_mm;
        lin_ay_w = (int16_t)ay_mm;
        lin_az_w = (int16_t)az_mm;
    }

private:
    float beta_;
    float q0, q1, q2, q3;
};

/**
 * @brief Zero-Velocity & Stationary Motion Detector with Hysteresis
 */
class StationaryDetector {
public:
    StationaryDetector(float gyroThreshDps = 2.5f,
                       float linAccelThreshMps2 = 0.35f,
                       uint16_t reqSamples = 20) :
        gyroThreshDps_(gyroThreshDps),
        linAccelThreshMps2_(linAccelThreshMps2),
        requiredSamples_(reqSamples),
        consecutiveCount_(0),
        isStationary_(false) {}

    bool update(float gx_dps, float gy_dps, float gz_dps,
                int16_t lin_ax_mm, int16_t lin_ay_mm, int16_t lin_az_mm) {
        // 1. Angular velocity magnitude in deg/s
        float omega = sqrtf(gx_dps * gx_dps + gy_dps * gy_dps + gz_dps * gz_dps);

        // 2. Linear acceleration magnitude in m/s^2
        float ax_mps2 = lin_ax_mm * 0.001f;
        float ay_mps2 = lin_ay_mm * 0.001f;
        float az_mps2 = lin_az_mm * 0.001f;
        float a_lin = sqrtf(ax_mps2 * ax_mps2 + ay_mps2 * ay_mps2 + az_mps2 * az_mps2);

        // Both conditions must be met for stationary state
        if (omega < gyroThreshDps_ && a_lin < linAccelThreshMps2_) {
            if (consecutiveCount_ < requiredSamples_) {
                consecutiveCount_++;
            }
            if (consecutiveCount_ >= requiredSamples_) {
                isStationary_ = true;
            }
        } else {
            // Immediate reset when movement detected (fast response for step start)
            consecutiveCount_ = 0;
            isStationary_ = false;
        }

        return isStationary_;
    }

    bool isStationary() const { return isStationary_; }
    void reset() {
        consecutiveCount_ = 0;
        isStationary_ = false;
    }

private:
    float gyroThreshDps_;
    float linAccelThreshMps2_;
    uint16_t requiredSamples_;
    uint16_t consecutiveCount_;
    bool isStationary_;
};

#endif /* MADGWICK_AHRS_H_ */
