/**
  ******************************************************************************
  * @file    mpu6050.c
  * @brief   High-performance IMU processing, calibration & sensor fusion engine.
  *          Receives raw frames from wireless VirtualWire 433 MHz link.
  ******************************************************************************
  */

#include "mpu6050.h"
#include <string.h>
#include <stdlib.h>

/* ========================================================================== */
/*                         INITIALIZATION & CONFIGURATION                     */
/* ========================================================================== */

MPU6050_Status_t MPU6050_InitDriver(MPU6050_HandleTypeDef *hmpu, MPU6050_Accel_FS_t accel_fs, MPU6050_Gyro_FS_t gyro_fs)
{
    if (hmpu == NULL) return MPU6050_ERROR;

    memset(hmpu, 0, sizeof(MPU6050_HandleTypeDef));

    switch (accel_fs) {
        case MPU6050_ACCEL_FS_2G:  hmpu->AccelSensitivity = 16384.0f; break;
        case MPU6050_ACCEL_FS_4G:  hmpu->AccelSensitivity = 8192.0f;  break;
        case MPU6050_ACCEL_FS_8G:  hmpu->AccelSensitivity = 4096.0f;  break;
        case MPU6050_ACCEL_FS_16G: hmpu->AccelSensitivity = 2048.0f;  break;
        default:                   hmpu->AccelSensitivity = 16384.0f; break;
    }

    switch (gyro_fs) {
        case MPU6050_GYRO_FS_250DPS:  hmpu->GyroSensitivity = 131.0f; break;
        case MPU6050_GYRO_FS_500DPS:  hmpu->GyroSensitivity = 65.5f;  break;
        case MPU6050_GYRO_FS_1000DPS: hmpu->GyroSensitivity = 32.8f;  break;
        case MPU6050_GYRO_FS_2000DPS: hmpu->GyroSensitivity = 16.4f;  break;
        default:                      hmpu->GyroSensitivity = 131.0f; break;
    }

    /* Initialize Calibration defaults: unity scales, zero biases */
    hmpu->Calib.Accel_Bias[0]  = 0.0f;
    hmpu->Calib.Accel_Bias[1]  = 0.0f;
    hmpu->Calib.Accel_Bias[2]  = 0.0f;
    hmpu->Calib.Accel_Scale[0] = 1.0f;
    hmpu->Calib.Accel_Scale[1] = 1.0f;
    hmpu->Calib.Accel_Scale[2] = 1.0f;

    hmpu->Calib.Gyro_Bias[0]      = 0.0f;
    hmpu->Calib.Gyro_Bias[1]      = 0.0f;
    hmpu->Calib.Gyro_Bias[2]      = 0.0f;
    hmpu->Calib.Gyro_TempCoeff[0] = 0.0f;
    hmpu->Calib.Gyro_TempCoeff[1] = 0.0f;
    hmpu->Calib.Gyro_TempCoeff[2] = 0.0f;
    hmpu->Calib.Temp_Ref          = 25.0f;
    hmpu->Calib.State             = MPU6050_CALIB_IDLE;
    hmpu->Calib.FaceStep          = MPU6050_6FACE_IDLE;

    /* Initialize Adaptive EMA Filter defaults */
    hmpu->Filter.Enable               = true;
    hmpu->Filter.Alpha_Static         = 0.08f;
    hmpu->Filter.Alpha_Dynamic        = 0.75f;
    hmpu->Filter.Motion_Threshold_g   = 0.04f;
    hmpu->Filter.Motion_Threshold_dps = 2.5f;
    hmpu->Filter.Initialized          = false;

    return MPU6050_OK;
}

/* ========================================================================== */
/*                         DATA ACQUISITION & PROCESSING                      */
/* ========================================================================== */

MPU6050_Status_t MPU6050_ProcessRawFrame(MPU6050_HandleTypeDef *hmpu,
                                          int16_t ax, int16_t ay, int16_t az,
                                          int16_t temp,
                                          int16_t gx, int16_t gy, int16_t gz)
{
    if (hmpu == NULL) return MPU6050_ERROR;

    /* 1. Store raw readings */
    hmpu->Raw.Accel_X = ax;
    hmpu->Raw.Accel_Y = ay;
    hmpu->Raw.Accel_Z = az;
    hmpu->Raw.Temp    = temp;
    hmpu->Raw.Gyro_X  = gx;
    hmpu->Raw.Gyro_Y  = gy;
    hmpu->Raw.Gyro_Z  = gz;

    /* 2. Compute Die Temperature: Temp (deg C) = (TEMP_OUT / 340) + 36.53 */
    hmpu->Scaled.Temperature = ((float)hmpu->Raw.Temp / 340.0f) + 36.53f;

    /* 3. Non-blocking Gyroscope & Accelerometer Flat Calibration accumulation */
    if (hmpu->Calib.State == MPU6050_CALIB_SAMPLING) {
        hmpu->Calib.SumGyro[0]  += hmpu->Raw.Gyro_X;
        hmpu->Calib.SumGyro[1]  += hmpu->Raw.Gyro_Y;
        hmpu->Calib.SumGyro[2]  += hmpu->Raw.Gyro_Z;
        hmpu->Calib.SumTemp     += hmpu->Raw.Temp;
        hmpu->Calib.SumAccel[0] += hmpu->Raw.Accel_X;
        hmpu->Calib.SumAccel[1] += hmpu->Raw.Accel_Y;
        hmpu->Calib.SumAccel[2] += hmpu->Raw.Accel_Z;
        hmpu->Calib.SampleCount++;

        if (hmpu->Calib.SampleCount >= hmpu->Calib.TargetSamples) {
            float n = (float)hmpu->Calib.SampleCount;

            /* Set reference temperature at time of calibration */
            hmpu->Calib.Temp_Ref = ((float)(hmpu->Calib.SumTemp / hmpu->Calib.SampleCount) / 340.0f) + 36.53f;

            /* 1. Compute average gyro bias in deg/s */
            float avg_gx = (float)hmpu->Calib.SumGyro[0] / n;
            float avg_gy = (float)hmpu->Calib.SumGyro[1] / n;
            float avg_gz = (float)hmpu->Calib.SumGyro[2] / n;

            hmpu->Calib.Gyro_Bias[0] = avg_gx / hmpu->GyroSensitivity;
            hmpu->Calib.Gyro_Bias[1] = avg_gy / hmpu->GyroSensitivity;
            hmpu->Calib.Gyro_Bias[2] = avg_gz / hmpu->GyroSensitivity;

            /* 2. Compute fresh accelerometer biases (assumes board is resting flat: X=0g, Y=0g, Z=+1g) */
            float avg_ax_g = ((float)hmpu->Calib.SumAccel[0] / n) / hmpu->AccelSensitivity;
            float avg_ay_g = ((float)hmpu->Calib.SumAccel[1] / n) / hmpu->AccelSensitivity;
            float avg_az_g = ((float)hmpu->Calib.SumAccel[2] / n) / hmpu->AccelSensitivity;

            /* Reset scale factors to fresh unity (1.0) */
            hmpu->Calib.Accel_Scale[0] = 1.0f;
            hmpu->Calib.Accel_Scale[1] = 1.0f;
            hmpu->Calib.Accel_Scale[2] = 1.0f;

            /* Biases: X and Y zeroed, Z offset so resting reads +1.0g under gravity */
            hmpu->Calib.Accel_Bias[0] = avg_ax_g;
            hmpu->Calib.Accel_Bias[1] = avg_ay_g;
            hmpu->Calib.Accel_Bias[2] = avg_az_g - 1.0f;

            /* Reset filter states so previous samples during calibration don't cause lag */
            hmpu->Filter.Initialized = false;

            hmpu->Calib.State = MPU6050_CALIB_COMPLETE;
        }
    }

    /* 4. Accelerometer 6-Parameter Calibration & Scaling: (raw_g - Bias) * Scale */
    float raw_ax_g = (float)hmpu->Raw.Accel_X / hmpu->AccelSensitivity;
    float raw_ay_g = (float)hmpu->Raw.Accel_Y / hmpu->AccelSensitivity;
    float raw_az_g = (float)hmpu->Raw.Accel_Z / hmpu->AccelSensitivity;

    hmpu->Scaled.Ax = (raw_ax_g - hmpu->Calib.Accel_Bias[0]) * hmpu->Calib.Accel_Scale[0];
    hmpu->Scaled.Ay = (raw_ay_g - hmpu->Calib.Accel_Bias[1]) * hmpu->Calib.Accel_Scale[1];
    hmpu->Scaled.Az = (raw_az_g - hmpu->Calib.Accel_Bias[2]) * hmpu->Calib.Accel_Scale[2];

    hmpu->Scaled.Ax_mps2 = hmpu->Scaled.Ax * MPU6050_GRAVITY_EARTH;
    hmpu->Scaled.Ay_mps2 = hmpu->Scaled.Ay * MPU6050_GRAVITY_EARTH;
    hmpu->Scaled.Az_mps2 = hmpu->Scaled.Az * MPU6050_GRAVITY_EARTH;

    /* 5. Gyroscope Scaling with Linear Temperature Compensation */
    float raw_gx_dps = (float)hmpu->Raw.Gyro_X / hmpu->GyroSensitivity;
    float raw_gy_dps = (float)hmpu->Raw.Gyro_Y / hmpu->GyroSensitivity;
    float raw_gz_dps = (float)hmpu->Raw.Gyro_Z / hmpu->GyroSensitivity;

    float delta_T = hmpu->Scaled.Temperature - hmpu->Calib.Temp_Ref;

    hmpu->Scaled.Gx = (raw_gx_dps - hmpu->Calib.Gyro_Bias[0]) - (hmpu->Calib.Gyro_TempCoeff[0] * delta_T);
    hmpu->Scaled.Gy = (raw_gy_dps - hmpu->Calib.Gyro_Bias[1]) - (hmpu->Calib.Gyro_TempCoeff[1] * delta_T);
    hmpu->Scaled.Gz = (raw_gz_dps - hmpu->Calib.Gyro_Bias[2]) - (hmpu->Calib.Gyro_TempCoeff[2] * delta_T);

    /* 6. Adaptive Exponential Moving Average (EMA) Software Filter */
    if (hmpu->Filter.Enable) {
        if (!hmpu->Filter.Initialized) {
            hmpu->Filter.Prev_Ax = hmpu->Scaled.Ax;
            hmpu->Filter.Prev_Ay = hmpu->Scaled.Ay;
            hmpu->Filter.Prev_Az = hmpu->Scaled.Az;
            hmpu->Filter.Prev_Gx = hmpu->Scaled.Gx;
            hmpu->Filter.Prev_Gy = hmpu->Scaled.Gy;
            hmpu->Filter.Prev_Gz = hmpu->Scaled.Gz;
            hmpu->Filter.Initialized = true;

            hmpu->Scaled.Ax_filt = hmpu->Scaled.Ax;
            hmpu->Scaled.Ay_filt = hmpu->Scaled.Ay;
            hmpu->Scaled.Az_filt = hmpu->Scaled.Az;
            hmpu->Scaled.Gx_filt = hmpu->Scaled.Gx;
            hmpu->Scaled.Gy_filt = hmpu->Scaled.Gy;
            hmpu->Scaled.Gz_filt = hmpu->Scaled.Gz;
        } else {
            /* Accelerometer Adaptive EMA */
            float diff_ax = fabsf(hmpu->Scaled.Ax - hmpu->Filter.Prev_Ax);
            float alpha_ax = (diff_ax > hmpu->Filter.Motion_Threshold_g) ? hmpu->Filter.Alpha_Dynamic : hmpu->Filter.Alpha_Static;
            hmpu->Scaled.Ax_filt = alpha_ax * hmpu->Scaled.Ax + (1.0f - alpha_ax) * hmpu->Filter.Prev_Ax;
            hmpu->Filter.Prev_Ax = hmpu->Scaled.Ax_filt;

            float diff_ay = fabsf(hmpu->Scaled.Ay - hmpu->Filter.Prev_Ay);
            float alpha_ay = (diff_ay > hmpu->Filter.Motion_Threshold_g) ? hmpu->Filter.Alpha_Dynamic : hmpu->Filter.Alpha_Static;
            hmpu->Scaled.Ay_filt = alpha_ay * hmpu->Scaled.Ay + (1.0f - alpha_ay) * hmpu->Filter.Prev_Ay;
            hmpu->Filter.Prev_Ay = hmpu->Scaled.Ay_filt;

            float diff_az = fabsf(hmpu->Scaled.Az - hmpu->Filter.Prev_Az);
            float alpha_az = (diff_az > hmpu->Filter.Motion_Threshold_g) ? hmpu->Filter.Alpha_Dynamic : hmpu->Filter.Alpha_Static;
            hmpu->Scaled.Az_filt = alpha_az * hmpu->Scaled.Az + (1.0f - alpha_az) * hmpu->Filter.Prev_Az;
            hmpu->Filter.Prev_Az = hmpu->Scaled.Az_filt;

            /* Gyroscope Adaptive EMA */
            float diff_gx = fabsf(hmpu->Scaled.Gx - hmpu->Filter.Prev_Gx);
            float alpha_gx = (diff_gx > hmpu->Filter.Motion_Threshold_dps) ? hmpu->Filter.Alpha_Dynamic : hmpu->Filter.Alpha_Static;
            hmpu->Scaled.Gx_filt = alpha_gx * hmpu->Scaled.Gx + (1.0f - alpha_gx) * hmpu->Filter.Prev_Gx;
            hmpu->Filter.Prev_Gx = hmpu->Scaled.Gx_filt;

            float diff_gy = fabsf(hmpu->Scaled.Gy - hmpu->Filter.Prev_Gy);
            float alpha_gy = (diff_gy > hmpu->Filter.Motion_Threshold_dps) ? hmpu->Filter.Alpha_Dynamic : hmpu->Filter.Alpha_Static;
            hmpu->Scaled.Gy_filt = alpha_gy * hmpu->Scaled.Gy + (1.0f - alpha_gy) * hmpu->Filter.Prev_Gy;
            hmpu->Filter.Prev_Gy = hmpu->Scaled.Gy_filt;

            float diff_gz = fabsf(hmpu->Scaled.Gz - hmpu->Filter.Prev_Gz);
            float alpha_gz = (diff_gz > hmpu->Filter.Motion_Threshold_dps) ? hmpu->Filter.Alpha_Dynamic : hmpu->Filter.Alpha_Static;
            hmpu->Scaled.Gz_filt = alpha_gz * hmpu->Scaled.Gz + (1.0f - alpha_gz) * hmpu->Filter.Prev_Gz;
            hmpu->Filter.Prev_Gz = hmpu->Scaled.Gz_filt;
        }
    } else {
        hmpu->Scaled.Ax_filt = hmpu->Scaled.Ax;
        hmpu->Scaled.Ay_filt = hmpu->Scaled.Ay;
        hmpu->Scaled.Az_filt = hmpu->Scaled.Az;
        hmpu->Scaled.Gx_filt = hmpu->Scaled.Gx;
        hmpu->Scaled.Gy_filt = hmpu->Scaled.Gy;
        hmpu->Scaled.Gz_filt = hmpu->Scaled.Gz;
    }

    return MPU6050_OK;
}

/* ========================================================================== */
/*                           CALIBRATION & TARE                               */
/* ========================================================================== */

void MPU6050_SetAccelCalib(MPU6050_HandleTypeDef *hmpu, float bx, float by, float bz, float sx, float sy, float sz)
{
    if (hmpu == NULL) return;
    hmpu->Calib.Accel_Bias[0]  = bx;
    hmpu->Calib.Accel_Bias[1]  = by;
    hmpu->Calib.Accel_Bias[2]  = bz;
    hmpu->Calib.Accel_Scale[0] = sx;
    hmpu->Calib.Accel_Scale[1] = sy;
    hmpu->Calib.Accel_Scale[2] = sz;
}

void MPU6050_SetGyroTempCoeff(MPU6050_HandleTypeDef *hmpu, float tcx, float tcy, float tcz)
{
    if (hmpu == NULL) return;
    hmpu->Calib.Gyro_TempCoeff[0] = tcx;
    hmpu->Calib.Gyro_TempCoeff[1] = tcy;
    hmpu->Calib.Gyro_TempCoeff[2] = tcz;
}

MPU6050_Status_t MPU6050_StartNonBlockingCalibration(MPU6050_HandleTypeDef *hmpu, uint16_t sample_count)
{
    if (hmpu == NULL || sample_count == 0) return MPU6050_ERROR;

    hmpu->Calib.TargetSamples = sample_count;
    hmpu->Calib.SampleCount   = 0;
    hmpu->Calib.SumGyro[0]    = 0;
    hmpu->Calib.SumGyro[1]    = 0;
    hmpu->Calib.SumGyro[2]    = 0;
    hmpu->Calib.SumAccel[0]   = 0;
    hmpu->Calib.SumAccel[1]   = 0;
    hmpu->Calib.SumAccel[2]   = 0;
    hmpu->Calib.SumTemp       = 0;
    hmpu->Calib.State         = MPU6050_CALIB_SAMPLING;

    return MPU6050_OK;
}

bool MPU6050_IsCalibrationComplete(MPU6050_HandleTypeDef *hmpu)
{
    if (hmpu == NULL) return false;
    return (hmpu->Calib.State == MPU6050_CALIB_COMPLETE);
}

/**
  * @brief  Step-by-step wireless 6-face calibration triggered by Switch 1 on TX PCB.
  */
MPU6050_6FaceStep_t MPU6050_Advance6FaceCalibration(MPU6050_HandleTypeDef *hmpu)
{
    if (hmpu == NULL) return MPU6050_6FACE_IDLE;

    float raw_ax_g = (float)hmpu->Raw.Accel_X / hmpu->AccelSensitivity;
    float raw_ay_g = (float)hmpu->Raw.Accel_Y / hmpu->AccelSensitivity;
    float raw_az_g = (float)hmpu->Raw.Accel_Z / hmpu->AccelSensitivity;

    switch (hmpu->Calib.FaceStep) {
        case MPU6050_6FACE_IDLE:
            /* Start: Step 1 -> Face +Z (Flat) */
            hmpu->Calib.FaceData[0] = raw_az_g;
            hmpu->Calib.FaceStep = MPU6050_6FACE_Z_POS;
            break;

        case MPU6050_6FACE_Z_POS:
            /* Record Face 1 (+Z) and advance to Face 2 (-Z, upside down) */
            hmpu->Calib.FaceData[0] = raw_az_g;
            hmpu->Calib.FaceStep = MPU6050_6FACE_Z_NEG;
            break;

        case MPU6050_6FACE_Z_NEG:
            /* Record Face 2 (-Z) and advance to Face 3 (+X) */
            hmpu->Calib.FaceData[1] = raw_az_g;
            hmpu->Calib.FaceStep = MPU6050_6FACE_X_POS;
            break;

        case MPU6050_6FACE_X_POS:
            /* Record Face 3 (+X) and advance to Face 4 (-X) */
            hmpu->Calib.FaceData[2] = raw_ax_g;
            hmpu->Calib.FaceStep = MPU6050_6FACE_X_NEG;
            break;

        case MPU6050_6FACE_X_NEG:
            /* Record Face 4 (-X) and advance to Face 5 (+Y) */
            hmpu->Calib.FaceData[3] = raw_ax_g;
            hmpu->Calib.FaceStep = MPU6050_6FACE_Y_POS;
            break;

        case MPU6050_6FACE_Y_POS:
            /* Record Face 5 (+Y) and advance to Face 6 (-Y) */
            hmpu->Calib.FaceData[4] = raw_ay_g;
            hmpu->Calib.FaceStep = MPU6050_6FACE_Y_NEG;
            break;

        case MPU6050_6FACE_Y_NEG:
            /* Record Face 6 (-Y) and compute full 3D 6-parameter calibration! */
            hmpu->Calib.FaceData[5] = raw_ay_g;

            {
                float z_max = hmpu->Calib.FaceData[0];
                float z_min = hmpu->Calib.FaceData[1];
                float x_max = hmpu->Calib.FaceData[2];
                float x_min = hmpu->Calib.FaceData[3];
                float y_max = hmpu->Calib.FaceData[4];
                float y_min = hmpu->Calib.FaceData[5];

                float bx = (x_max + x_min) / 2.0f;
                float by = (y_max + y_min) / 2.0f;
                float bz = (z_max + z_min) / 2.0f;

                float sx = 2.0f / (fabsf(x_max - x_min) > 0.1f ? fabsf(x_max - x_min) : 2.0f);
                float sy = 2.0f / (fabsf(y_max - y_min) > 0.1f ? fabsf(y_max - y_min) : 2.0f);
                float sz = 2.0f / (fabsf(z_max - z_min) > 0.1f ? fabsf(z_max - z_min) : 2.0f);

                MPU6050_SetAccelCalib(hmpu, bx, by, bz, sx, sy, sz);
                MPU6050_ResetFilter(hmpu);
            }
            hmpu->Calib.FaceStep = MPU6050_6FACE_DONE;
            break;

        case MPU6050_6FACE_DONE:
            /* Restart cycle */
            hmpu->Calib.FaceStep = MPU6050_6FACE_IDLE;
            break;
    }

    return hmpu->Calib.FaceStep;
}

/**
  * @brief  Tare / Dynamic zeroing triggered by Switch 2 on TX PCB.
  */
void MPU6050_TareZero(MPU6050_HandleTypeDef *hmpu)
{
    if (hmpu == NULL) return;

    /* Re-zero gyros to current resting readings */
    float raw_gx_dps = (float)hmpu->Raw.Gyro_X / hmpu->GyroSensitivity;
    float raw_gy_dps = (float)hmpu->Raw.Gyro_Y / hmpu->GyroSensitivity;
    float raw_gz_dps = (float)hmpu->Raw.Gyro_Z / hmpu->GyroSensitivity;

    hmpu->Calib.Gyro_Bias[0] = raw_gx_dps;
    hmpu->Calib.Gyro_Bias[1] = raw_gy_dps;
    hmpu->Calib.Gyro_Bias[2] = raw_gz_dps;

    MPU6050_ResetFilter(hmpu);
}

/* ========================================================================== */
/*                         FILTER CONFIGURATION                               */
/* ========================================================================== */

void MPU6050_ConfigureFilter(MPU6050_HandleTypeDef *hmpu, bool enable, float alpha_static, float alpha_dynamic, float motion_thresh_g, float motion_thresh_dps)
{
    if (hmpu == NULL) return;
    hmpu->Filter.Enable               = enable;
    hmpu->Filter.Alpha_Static         = alpha_static;
    hmpu->Filter.Alpha_Dynamic        = alpha_dynamic;
    hmpu->Filter.Motion_Threshold_g   = motion_thresh_g;
    hmpu->Filter.Motion_Threshold_dps = motion_thresh_dps;
    hmpu->Filter.Initialized          = false;
}

void MPU6050_ResetFilter(MPU6050_HandleTypeDef *hmpu)
{
    if (hmpu == NULL) return;
    hmpu->Filter.Initialized = false;
}
