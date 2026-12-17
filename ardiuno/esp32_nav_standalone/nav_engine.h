/**
 * ============================================================================
 * @file    nav_engine.h
 * @brief   Standalone 200 Hz Dead-Reckoning Kinematics Engine for ESP32.
 *          Implements deadband noise gating, trapezoidal velocity & trapezoidal
 *          position integration, ZUPT clamping, 2D planar (or 3D) path tracking,
 *          jitter telemetry, and lock-free SPSC trajectory vertex emission for UI.
 * ============================================================================
 */

#ifndef NAV_ENGINE_H_
#define NAV_ENGINE_H_

#include <Arduino.h>
#include <math.h>
#include <string.h>

#define NAV_PLANAR_2D_MODE          1       /* 1: Freeze World Z kinematics (pz=vz=0, 2D path); 0: full 3D */
#define NAV_ACCEL_DEADBAND_MPS2     0.04f   /* 40 mm/s^2 acceleration noise threshold */
#define NAV_MAX_VELOCITY_CLAMP_MPS  10.0f   /* 10 m/s runaway safety clamp */
#define NAV_TRAIL_EMIT_MIN_DIST_M   0.015f  /* Emit map vertex every 1.5 cm of 2D displacement */
#define NAV_TRAIL_QUEUE_SIZE        32      /* Power-of-2 lock-free SPSC queue capacity */

struct TrailVertex {
    float x;
    float y;
    uint32_t epoch;
};

/**
 * @brief Lightweight snapshot copied under short portMUX critical section (<2 us).
 */
struct NavSnapshot {
    // Filtered linear acceleration in World NWU frame (m/s^2)
    float ax, ay, az;
    // Unfiltered linear acceleration in World NWU frame (m/s^2) for diagnostics
    float raw_lin_ax, raw_lin_ay, raw_lin_az;
    // Velocity in World NWU frame (m/s)
    float vx, vy, vz;
    // Displacement in World NWU frame (m)
    float px, py, pz;
    // Cumulative 2D planar (or 3D) path length (m)
    float path_length;
    // Attitude angles (deg)
    float roll, pitch, yaw;
    // Calibration metadata
    float gyro_bias_x, gyro_bias_y, gyro_bias_z;
    float accel_scale_lsb;
    // Status flags
    bool  is_stationary;
    bool  is_calibrated;
    bool  nav_enabled;
    bool  sw1_active;
    bool  imu_stale;
    // Counters & timing jitter telemetry
    uint32_t total_updates;
    uint32_t zupt_count;
    uint32_t tare_epoch;
    uint32_t last_dt_us;
    uint32_t min_dt_us;
    uint32_t max_dt_us;
    float    imu_rate_hz;
    uint32_t imu_reads_ok;
    uint32_t i2c_errors;
};

/**
 * @brief Lock-free Single-Producer Single-Consumer (SPSC) vertex queue.
 *        Core 1 pushes vertices; Core 0 pops them into its own 512-point map array.
 */
class TrailSPSCQueue {
public:
    TrailSPSCQueue() : head_(0), tail_(0) {}

    bool push(float x, float y, uint32_t epoch) {
        uint32_t nextHead = (head_ + 1U) & (NAV_TRAIL_QUEUE_SIZE - 1U);
        if (nextHead == tail_) {
            return false; // Queue full (UI can still use current px/py directly)
        }
        buf_[head_].x = x;
        buf_[head_].y = y;
        buf_[head_].epoch = epoch;
        __sync_synchronize();
        head_ = nextHead;
        return true;
    }

    bool pop(TrailVertex &out) {
        if (tail_ == head_) {
            return false;
        }
        out = buf_[tail_];
        __sync_synchronize();
        tail_ = (tail_ + 1U) & (NAV_TRAIL_QUEUE_SIZE - 1U);
        return true;
    }

    void resetSingleThread() {
        head_ = 0;
        tail_ = 0;
    }

private:
    TrailVertex buf_[NAV_TRAIL_QUEUE_SIZE];
    volatile uint32_t head_;
    volatile uint32_t tail_;
};

class NavEngine {
public:
    NavEngine() {
        init();
    }

    void init() {
        memset(&state_, 0, sizeof(state_));
        state_.nav_enabled = true;
        state_.min_dt_us = 0xFFFFFFFFUL;
        prev_ax_ = prev_ay_ = prev_az_ = 0.0f;
        prev_vx_ = prev_vy_ = prev_vz_ = 0.0f;
        last_emitted_x_ = 0.0f;
        last_emitted_y_ = 0.0f;
        trail_queue_.resetSingleThread();
    }

    /**
     * @brief Tares origin to (0, 0, 0) m, zeroes velocity, and bumps tare_epoch.
     *        Leaves queue tail_ untouched so Core 0 maintains strict SPSC ownership.
     */
    void resetOrigin() {
        state_.vx = state_.vy = state_.vz = 0.0f;
        state_.px = state_.py = state_.pz = 0.0f;
        state_.path_length = 0.0f;
        prev_ax_ = prev_ay_ = prev_az_ = 0.0f;
        prev_vx_ = prev_vy_ = prev_vz_ = 0.0f;
        last_emitted_x_ = 0.0f;
        last_emitted_y_ = 0.0f;
        state_.tare_epoch++;
        trail_queue_.push(0.0f, 0.0f, state_.tare_epoch);
    }

    /**
     * @brief Clears trapezoidal velocity/accel history across long sampling gaps
     *        without discarding accumulated position or path length.
     */
    void resetHistory() {
        state_.vx = state_.vy = state_.vz = 0.0f;
        state_.ax = state_.ay = state_.az = 0.0f;
        prev_ax_ = prev_ay_ = prev_az_ = 0.0f;
        prev_vx_ = prev_vy_ = prev_vz_ = 0.0f;
    }

    void resetStats() {
        state_.total_updates = 0;
        state_.zupt_count = 0;
        state_.min_dt_us = 0xFFFFFFFFUL;
        state_.max_dt_us = 0;
    }

    void setEnabled(bool enabled) {
        state_.nav_enabled = enabled;
        if (!enabled) {
            // Zero integrators on pause so stale velocity does not leak upon resume
            state_.vx = state_.vy = state_.vz = 0.0f;
            prev_vx_ = prev_vy_ = prev_vz_ = 0.0f;
            prev_ax_ = prev_ay_ = prev_az_ = 0.0f;
        }
    }

    bool isEnabled() const { return state_.nav_enabled; }

    /**
     * @brief Feeds a 200 Hz sensor fusion update directly into dead-reckoning kinematics.
     *        Uses measured microsecond dt for both trapezoidal velocity and trapezoidal position.
     */
    void update(float lin_ax_mps2, float lin_ay_mps2, float lin_az_mps2,
                float roll_deg, float pitch_deg, float yaw_deg,
                bool is_stationary, bool is_calibrated, bool sw1_active,
                uint32_t dt_us, float dt_sec) {
        state_.total_updates++;
        state_.roll = roll_deg;
        state_.pitch = pitch_deg;
        state_.yaw = yaw_deg;
        state_.is_stationary = is_stationary;
        state_.is_calibrated = is_calibrated;
        state_.sw1_active = sw1_active;

        state_.raw_lin_ax = lin_ax_mps2;
        state_.raw_lin_ay = lin_ay_mps2;
        state_.raw_lin_az = lin_az_mps2;

        // Track acquisition timing jitter
        state_.last_dt_us = dt_us;
        if (dt_us > 0 && dt_us < state_.min_dt_us) state_.min_dt_us = dt_us;
        if (dt_us > state_.max_dt_us) state_.max_dt_us = dt_us;

        // Apply Acceleration Deadband Threshold
        float cur_ax = (fabsf(lin_ax_mps2) < NAV_ACCEL_DEADBAND_MPS2) ? 0.0f : lin_ax_mps2;
        float cur_ay = (fabsf(lin_ay_mps2) < NAV_ACCEL_DEADBAND_MPS2) ? 0.0f : lin_ay_mps2;
        #if NAV_PLANAR_2D_MODE
            float cur_az = 0.0f;
        #else
            float cur_az = (fabsf(lin_az_mps2) < NAV_ACCEL_DEADBAND_MPS2) ? 0.0f : lin_az_mps2;
        #endif

        state_.ax = cur_ax;
        state_.ay = cur_ay;
        state_.az = cur_az;

        if (!state_.nav_enabled || !is_calibrated) {
            return;
        }

        // Clamp dt to safe integration bounds
        float dt = dt_sec;
        if (dt <= 0.0f || dt > 0.05f) {
            dt = 0.005f;
        }

        if (is_stationary) {
            // Zero-Velocity Update (ZUPT)
            state_.vx = state_.vy = state_.vz = 0.0f;
            state_.ax = state_.ay = state_.az = 0.0f;
            prev_vx_ = prev_vy_ = prev_vz_ = 0.0f;
            prev_ax_ = prev_ay_ = prev_az_ = 0.0f;
            state_.zupt_count++;
        } else {
            // 1. Trapezoidal Velocity Integration: v_k = v_{k-1} + 0.5 * (a_k + a_{k-1}) * dt
            float cur_vx = state_.vx + 0.5f * (cur_ax + prev_ax_) * dt;
            float cur_vy = state_.vy + 0.5f * (cur_ay + prev_ay_) * dt;

            // Clamp runaway velocity
            if (cur_vx >  NAV_MAX_VELOCITY_CLAMP_MPS) cur_vx =  NAV_MAX_VELOCITY_CLAMP_MPS;
            if (cur_vx < -NAV_MAX_VELOCITY_CLAMP_MPS) cur_vx = -NAV_MAX_VELOCITY_CLAMP_MPS;
            if (cur_vy >  NAV_MAX_VELOCITY_CLAMP_MPS) cur_vy =  NAV_MAX_VELOCITY_CLAMP_MPS;
            if (cur_vy < -NAV_MAX_VELOCITY_CLAMP_MPS) cur_vy = -NAV_MAX_VELOCITY_CLAMP_MPS;

            // 2. Trapezoidal Position Integration: p_k = p_{k-1} + 0.5 * (v_k + v_{k-1}) * dt
            float dp_x = 0.5f * (cur_vx + prev_vx_) * dt;
            float dp_y = 0.5f * (cur_vy + prev_vy_) * dt;

            state_.vx = cur_vx;
            state_.vy = cur_vy;
            state_.px += dp_x;
            state_.py += dp_y;

            #if NAV_PLANAR_2D_MODE
                // 3. 2D Planar Mode: ignore vertical Z drift and measure horizontal path length
                state_.vz = 0.0f;
                state_.pz = 0.0f;
                prev_az_ = 0.0f;
                prev_vz_ = 0.0f;
                state_.path_length += sqrtf(dp_x * dp_x + dp_y * dp_y);
            #else
                float cur_vz = state_.vz + 0.5f * (cur_az + prev_az_) * dt;
                if (cur_vz >  NAV_MAX_VELOCITY_CLAMP_MPS) cur_vz =  NAV_MAX_VELOCITY_CLAMP_MPS;
                if (cur_vz < -NAV_MAX_VELOCITY_CLAMP_MPS) cur_vz = -NAV_MAX_VELOCITY_CLAMP_MPS;
                float dp_z = 0.5f * (cur_vz + prev_vz_) * dt;

                state_.vz = cur_vz;
                state_.pz += dp_z;
                prev_az_ = cur_az;
                prev_vz_ = cur_vz;
                state_.path_length += sqrtf(dp_x * dp_x + dp_y * dp_y + dp_z * dp_z);
            #endif

            prev_ax_ = cur_ax;
            prev_ay_ = cur_ay;
            prev_vx_ = cur_vx;
            prev_vy_ = cur_vy;

            // Emit 2D trajectory vertex to UI SPSC queue if displaced >= 1.5 cm
            float dmx = state_.px - last_emitted_x_;
            float dmy = state_.py - last_emitted_y_;
            if ((dmx * dmx + dmy * dmy) >= (NAV_TRAIL_EMIT_MIN_DIST_M * NAV_TRAIL_EMIT_MIN_DIST_M)) {
                if (trail_queue_.push(state_.px, state_.py, state_.tare_epoch)) {
                    last_emitted_x_ = state_.px;
                    last_emitted_y_ = state_.py;
                }
            }
        }
    }

    void updateDiagnostics(float gyro_bx, float gyro_by, float gyro_bz,
                           float accel_scale_lsb, float imu_rate_hz,
                           uint32_t reads_ok, uint32_t i2c_errs,
                           bool imu_stale = false) {
        state_.gyro_bias_x = gyro_bx;
        state_.gyro_bias_y = gyro_by;
        state_.gyro_bias_z = gyro_bz;
        state_.accel_scale_lsb = accel_scale_lsb;
        state_.imu_rate_hz = imu_rate_hz;
        state_.imu_reads_ok = reads_ok;
        state_.i2c_errors = i2c_errs;
        state_.imu_stale = imu_stale;
    }

    void updateHealth(float imu_rate_hz, uint32_t reads_ok, uint32_t i2c_errs, bool imu_stale) {
        state_.imu_rate_hz = imu_rate_hz;
        state_.imu_reads_ok = reads_ok;
        state_.i2c_errors = i2c_errs;
        state_.imu_stale = imu_stale;
    }

    const NavSnapshot &getStateRef() const { return state_; }

    bool popTrailVertex(TrailVertex &v) {
        return trail_queue_.pop(v);
    }

private:
    NavSnapshot state_;
    float prev_ax_, prev_ay_, prev_az_;
    float prev_vx_, prev_vy_, prev_vz_;
    float last_emitted_x_, last_emitted_y_;
    TrailSPSCQueue trail_queue_;
};

#endif /* NAV_ENGINE_H_ */
