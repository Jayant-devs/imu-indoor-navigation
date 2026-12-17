/**
  ******************************************************************************
  * @file    mpu6050.h
  * @brief   High-performance IMU processing, calibration & sensor fusion engine.
  *          Optimized for distributed processing: ingests raw 16-bit frames
  *          over wireless 433 MHz RF and runs full 6-parameter calibration,
  *          linear temperature drift compensation, and Adaptive EMA filtering.
  ******************************************************************************
  */

#ifndef MPU6050_H_
#define MPU6050_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/* Standard Gravity constant (m/s^2) */
#define MPU6050_GRAVITY_EARTH           9.80665f

/**
  * @brief Driver Return Status codes
  */
typedef enum {
    MPU6050_OK       = 0x00U,
    MPU6050_ERROR    = 0x01U,
    MPU6050_BUSY     = 0x02U
} MPU6050_Status_t;

/**
  * @brief Accelerometer Full Scale Range
  */
typedef enum {
    MPU6050_ACCEL_FS_2G  = 0x00U,  /*!< +/- 2g  (16384 LSB/g) */
    MPU6050_ACCEL_FS_4G  = 0x01U,  /*!< +/- 4g  (8192 LSB/g)  */
    MPU6050_ACCEL_FS_8G  = 0x02U,  /*!< +/- 8g  (4096 LSB/g)  */
    MPU6050_ACCEL_FS_16G = 0x03U   /*!< +/- 16g (2048 LSB/g)  */
} MPU6050_Accel_FS_t;

/**
  * @brief Gyroscope Full Scale Range
  */
typedef enum {
    MPU6050_GYRO_FS_250DPS  = 0x00U,  /*!< +/- 250 deg/s  (131.0 LSB/dps) */
    MPU6050_GYRO_FS_500DPS  = 0x01U,  /*!< +/- 500 deg/s  (65.5 LSB/dps)  */
    MPU6050_GYRO_FS_1000DPS = 0x02U,  /*!< +/- 1000 deg/s (32.8 LSB/dps)  */
    MPU6050_GYRO_FS_2000DPS = 0x03U   /*!< +/- 2000 deg/s (16.4 LSB/dps)  */
} MPU6050_Gyro_FS_t;

/**
  * @brief Raw 16-bit Sensor Measurements
  */
typedef struct {
    int16_t Accel_X;
    int16_t Accel_Y;
    int16_t Accel_Z;
    int16_t Temp;
    int16_t Gyro_X;
    int16_t Gyro_Y;
    int16_t Gyro_Z;
} MPU6050_RawData_t;

/**
  * @brief Converted & Filtered Engineering Units
  */
typedef struct {
    float Ax;           /*!< Acceleration X (g)             */
    float Ay;           /*!< Acceleration Y (g)             */
    float Az;           /*!< Acceleration Z (g)             */
    float Ax_mps2;      /*!< Acceleration X (m/s^2)         */
    float Ay_mps2;      /*!< Acceleration Y (m/s^2)         */
    float Az_mps2;      /*!< Acceleration Z (m/s^2)         */
    float Gx;           /*!< Angular Velocity X (deg/sec)   */
    float Gy;           /*!< Angular Velocity Y (deg/sec)   */
    float Gz;           /*!< Angular Velocity Z (deg/sec)   */
    float Temperature;  /*!< Die Temperature (deg C)        */
    
    /* Adaptive Exponential Moving Average (EMA) Filtered Values */
    float Ax_filt;      /*!< Filtered Acceleration X (g)    */
    float Ay_filt;      /*!< Filtered Acceleration Y (g)    */
    float Az_filt;      /*!< Filtered Acceleration Z (g)    */
    float Gx_filt;      /*!< Filtered Angular Velocity X (deg/s) */
    float Gy_filt;      /*!< Filtered Angular Velocity Y (deg/s) */
    float Gz_filt;      /*!< Filtered Angular Velocity Z (deg/s) */
} MPU6050_ScaledData_t;

/**
  * @brief Non-blocking calibration state machine enum
  */
typedef enum {
    MPU6050_CALIB_IDLE       = 0x00U,
    MPU6050_CALIB_SAMPLING   = 0x01U,
    MPU6050_CALIB_COMPLETE   = 0x02U,
    MPU6050_CALIB_FAILED     = 0x03U
} MPU6050_CalibState_t;

/**
  * @brief 6-Face Interactive Calibration Steps
  */
typedef enum {
    MPU6050_6FACE_IDLE        = 0x00U,
    MPU6050_6FACE_Z_POS       = 0x01U, /* Face 1: Flat (+Z up)         */
    MPU6050_6FACE_Z_NEG       = 0x02U, /* Face 2: Upside down (-Z up)  */
    MPU6050_6FACE_X_POS       = 0x03U, /* Face 3: Right side (+X up)   */
    MPU6050_6FACE_X_NEG       = 0x04U, /* Face 4: Left side (-X up)    */
    MPU6050_6FACE_Y_POS       = 0x05U, /* Face 5: Nose up (+Y up)      */
    MPU6050_6FACE_Y_NEG       = 0x06U, /* Face 6: Nose down (-Y up)    */
    MPU6050_6FACE_DONE        = 0x07U
} MPU6050_6FaceStep_t;

/**
  * @brief 6-Parameter Calibration & Temperature Compensation Structure
  */
typedef struct {
    /* Accelerometer 6-parameter model: (a_raw_g - Bias) * Scale */
    float                   Accel_Bias[3];      /*!< X, Y, Z bias in g */
    float                   Accel_Scale[3];     /*!< X, Y, Z scale factor multiplier */
    
    /* Gyroscope bias and temperature compensation */
    float                   Gyro_Bias[3];       /*!< X, Y, Z bias in deg/s */
    float                   Gyro_TempCoeff[3];  /*!< X, Y, Z temp drift in (deg/s) per deg C */
    float                   Temp_Ref;           /*!< Reference temperature in deg C when calibrated */

    /* Non-blocking flat calibration state */
    MPU6050_CalibState_t    State;
    uint16_t                SampleCount;
    uint16_t                TargetSamples;
    int64_t                 SumGyro[3];
    int64_t                 SumAccel[3];
    int64_t                 SumTemp;

    /* 6-Face Calibration State */
    MPU6050_6FaceStep_t     FaceStep;
    float                   FaceData[6];        /*!< [0]:+Z, [1]:-Z, [2]:+X, [3]:-X, [4]:+Y, [5]:-Y */
} MPU6050_Calib_t;

/**
  * @brief Adaptive Exponential Moving Average (EMA) Software Filter Structure
  */
typedef struct {
    bool                    Enable;             /*!< Filter enable flag */
    float                   Alpha_Static;       /*!< EMA alpha for stationary / smooth motion (e.g. 0.08f) */
    float                   Alpha_Dynamic;      /*!< EMA alpha for rapid motion / footsteps (e.g. 0.75f) */
    float                   Motion_Threshold_g; /*!< Acceleration delta threshold to switch to dynamic (e.g. 0.04g) */
    float                   Motion_Threshold_dps;/*!< Gyro delta threshold to switch to dynamic (e.g. 2.5 dps) */
    bool                    Initialized;
    float                   Prev_Ax;
    float                   Prev_Ay;
    float                   Prev_Az;
    float                   Prev_Gx;
    float                   Prev_Gy;
    float                   Prev_Gz;
} MPU6050_Filter_t;

/**
  * @brief MPU-6050 Device Handle Structure (Pure Data & Fusion Engine)
  */
typedef struct {
    float                   AccelSensitivity;   /*!< Internal: LSB per g             */
    float                   GyroSensitivity;    /*!< Internal: LSB per deg/s         */
    MPU6050_RawData_t       Raw;                /*!< Latest raw measurements         */
    MPU6050_ScaledData_t    Scaled;             /*!< Latest converted measurements   */
    MPU6050_Calib_t         Calib;              /*!< 6-param & Temp calibration      */
    MPU6050_Filter_t        Filter;             /*!< Adaptive EMA Software Filter    */
} MPU6050_HandleTypeDef;

/* ========================================================================== */
/*                           PUBLIC FUNCTION PROTOTYPES                       */
/* ========================================================================== */

/**
  * @brief  Initialize MPU-6050 mathematical driver state.
  *         Sets sensitivities, unity scale factors, zero biases, and adaptive EMA filter defaults.
  * @param  hmpu     Pointer to MPU-6050 handle
  * @param  accel_fs Accelerometer full scale range (e.g. MPU6050_ACCEL_FS_2G)
  * @param  gyro_fs  Gyroscope full scale range (e.g. MPU6050_GYRO_FS_250DPS)
  * @retval MPU6050_Status_t
  */
MPU6050_Status_t MPU6050_InitDriver(MPU6050_HandleTypeDef *hmpu, MPU6050_Accel_FS_t accel_fs, MPU6050_Gyro_FS_t gyro_fs);

/**
  * @brief  Process a raw 14-byte sensor frame received via wireless RF (VirtualWire).
  *         Runs the complete sensor pipeline: temperature computation, calibration accumulation,
  *         6-parameter accelerometer scaling, temperature drift compensation, and adaptive EMA filtering.
  * @param  hmpu Pointer to MPU-6050 handle
  * @param  ax, ay, az Raw 16-bit accelerometer readings
  * @param  temp       Raw 16-bit temperature reading
  * @param  gx, gy, gz Raw 16-bit gyroscope readings
  * @retval MPU6050_Status_t
  */
MPU6050_Status_t MPU6050_ProcessRawFrame(MPU6050_HandleTypeDef *hmpu,
                                          int16_t ax, int16_t ay, int16_t az,
                                          int16_t temp,
                                          int16_t gx, int16_t gy, int16_t gz);

/**
  * @brief  Configure 6-parameter accelerometer calibration (Bias + Scale Factor).
  * @param  hmpu Pointer to MPU-6050 handle
  * @param  bx, by, bz Accelerometer zero-g biases in g
  * @param  sx, sy, sz Accelerometer sensitivity scale multipliers
  */
void MPU6050_SetAccelCalib(MPU6050_HandleTypeDef *hmpu, float bx, float by, float bz, float sx, float sy, float sz);

/**
  * @brief  Configure gyroscope temperature drift coefficients.
  * @param  hmpu Pointer to MPU-6050 handle
  * @param  tcx, tcy, tcz Gyro temperature drift in (deg/s) per deg C
  */
void MPU6050_SetGyroTempCoeff(MPU6050_HandleTypeDef *hmpu, float tcx, float tcy, float tcz);

/**
  * @brief  Start non-blocking flat calibration routine for Accelerometer (resting biases),
  *         Gyroscope (zero-rate offsets) & Temperature reference baseline.
  * @param  hmpu Pointer to MPU-6050 handle
  * @param  sample_count Number of samples to average (e.g. 100)
  * @retval MPU6050_Status_t
  */
MPU6050_Status_t MPU6050_StartNonBlockingCalibration(MPU6050_HandleTypeDef *hmpu, uint16_t sample_count);

/**
  * @brief  Check if non-blocking calibration is complete.
  * @param  hmpu Pointer to MPU-6050 handle
  * @retval bool true if calibration finished, false otherwise
  */
bool MPU6050_IsCalibrationComplete(MPU6050_HandleTypeDef *hmpu);

/**
  * @brief  Advance wireless 6-face accelerometer calibration by 1 step.
  *         Triggered by Switch 1 on the transmitter node PCB.
  * @param  hmpu Pointer to MPU-6050 handle
  * @retval MPU6050_6FaceStep_t Next face step expected
  */
MPU6050_6FaceStep_t MPU6050_Advance6FaceCalibration(MPU6050_HandleTypeDef *hmpu);

/**
  * @brief  Tare / dynamic zeroing. Triggered by Switch 2 on the transmitter node PCB.
  * @param  hmpu Pointer to MPU-6050 handle
  */
void MPU6050_TareZero(MPU6050_HandleTypeDef *hmpu);

/**
  * @brief  Configure Adaptive Exponential Moving Average (EMA) software filter.
  * @param  hmpu Pointer to MPU-6050 handle
  * @param  enable Enable or disable filter
  * @param  alpha_static Smoothing factor for stationary/smooth movement (e.g. 0.08f)
  * @param  alpha_dynamic Smoothing factor for rapid movements/footsteps (e.g. 0.75f)
  * @param  motion_thresh_g Delta acceleration threshold in g (e.g. 0.04g)
  * @param  motion_thresh_dps Delta angular velocity threshold in deg/s (e.g. 2.5 dps)
  */
void MPU6050_ConfigureFilter(MPU6050_HandleTypeDef *hmpu, bool enable, float alpha_static, float alpha_dynamic, float motion_thresh_g, float motion_thresh_dps);

/**
  * @brief  Reset software filter internal state.
  * @param  hmpu Pointer to MPU-6050 handle
  */
void MPU6050_ResetFilter(MPU6050_HandleTypeDef *hmpu);

#ifdef __cplusplus
}
#endif

#endif /* MPU6050_H_ */
