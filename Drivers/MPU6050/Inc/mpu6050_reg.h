/**
  ******************************************************************************
  * @file    mpu6050_reg.h
  * @brief   MPU-6050 6-Axis MotionTracking device register map and bit masks.
  *          Based on InvenSense MPU-6000/MPU-6050 Register Map Revision 4.0.
  ******************************************************************************
  */

#ifndef MPU6050_REG_H_
#define MPU6050_REG_H_

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/*                      MPU-6050 7-BIT I2C SLAVE ADDRESSES                   */
/* ========================================================================== */
#define MPU6050_I2C_ADDR_AD0_LOW        0x68U  /*!< AD0 pin pulled LOW        */
#define MPU6050_I2C_ADDR_AD0_HIGH       0x69U  /*!< AD0 pin pulled HIGH       */
#define MPU6050_WHO_AM_I_DEFAULT_VAL    0x68U  /*!< Expected WHO_AM_I value   */

/* ========================================================================== */
/*                      MPU-6050 REGISTER MAP ADDRESSES                       */
/* ========================================================================== */
#define MPU6050_REG_SELF_TEST_X         0x0DU  /*!< R/W: Gyro/Accel self test X */
#define MPU6050_REG_SELF_TEST_Y         0x0EU  /*!< R/W: Gyro/Accel self test Y */
#define MPU6050_REG_SELF_TEST_Z         0x0FU  /*!< R/W: Gyro/Accel self test Z */
#define MPU6050_REG_SELF_TEST_A         0x10U  /*!< R/W: Accel self test A      */
#define MPU6050_REG_SMPLRT_DIV          0x19U  /*!< R/W: Sample rate divider    */
#define MPU6050_REG_CONFIG              0x1AU  /*!< R/W: Config (FSYNC & DLPF)  */
#define MPU6050_REG_GYRO_CONFIG         0x1BU  /*!< R/W: Gyro full-scale range  */
#define MPU6050_REG_ACCEL_CONFIG        0x1CU  /*!< R/W: Accel full-scale range */
#define MPU6050_REG_MOT_THR             0x1FU  /*!< R/W: Motion detect thresh   */
#define MPU6050_REG_FIFO_EN             0x23U  /*!< R/W: FIFO enable            */
#define MPU6050_REG_I2C_MST_CTRL        0x24U  /*!< R/W: Auxiliary I2C master   */

#define MPU6050_REG_INT_PIN_CFG         0x37U  /*!< R/W: INT pin configuration  */
#define MPU6050_REG_INT_ENABLE          0x38U  /*!< R/W: Interrupt enable       */
#define MPU6050_REG_INT_STATUS          0x3AU  /*!< R  : Interrupt status       */

#define MPU6050_REG_ACCEL_XOUT_H        0x3BU  /*!< R  : Accel X [15:8]         */
#define MPU6050_REG_ACCEL_XOUT_L        0x3CU  /*!< R  : Accel X [7:0]          */
#define MPU6050_REG_ACCEL_YOUT_H        0x3DU  /*!< R  : Accel Y [15:8]         */
#define MPU6050_REG_ACCEL_YOUT_L        0x3EU  /*!< R  : Accel Y [7:0]          */
#define MPU6050_REG_ACCEL_ZOUT_H        0x3FU  /*!< R  : Accel Z [15:8]         */
#define MPU6050_REG_ACCEL_ZOUT_L        0x40U  /*!< R  : Accel Z [7:0]          */

#define MPU6050_REG_TEMP_OUT_H          0x41U  /*!< R  : Temperature [15:8]     */
#define MPU6050_REG_TEMP_OUT_L          0x42U  /*!< R  : Temperature [7:0]      */

#define MPU6050_REG_GYRO_XOUT_H         0x43U  /*!< R  : Gyro X [15:8]          */
#define MPU6050_REG_GYRO_XOUT_L         0x44U  /*!< R  : Gyro X [7:0]           */
#define MPU6050_REG_GYRO_YOUT_H         0x45U  /*!< R  : Gyro Y [15:8]          */
#define MPU6050_REG_GYRO_YOUT_L         0x46U  /*!< R  : Gyro Y [7:0]           */
#define MPU6050_REG_GYRO_ZOUT_H         0x47U  /*!< R  : Gyro Z [15:8]          */
#define MPU6050_REG_GYRO_ZOUT_L         0x48U  /*!< R  : Gyro Z [7:0]           */

#define MPU6050_REG_SIGNAL_PATH_RESET   0x68U  /*!< W  : Signal path reset      */
#define MPU6050_REG_MOT_DETECT_CTRL     0x69U  /*!< R/W: Motion detect control  */
#define MPU6050_REG_USER_CTRL           0x6AU  /*!< R/W: User control           */
#define MPU6050_REG_PWR_MGMT_1          0x6BU  /*!< R/W: Power management 1     */
#define MPU6050_REG_PWR_MGMT_2          0x6CU  /*!< R/W: Power management 2     */
#define MPU6050_REG_FIFO_COUNTH         0x72U  /*!< R  : FIFO count high        */
#define MPU6050_REG_FIFO_COUNTL         0x73U  /*!< R  : FIFO count low         */
#define MPU6050_REG_FIFO_R_W            0x74U  /*!< R/W: FIFO read/write        */
#define MPU6050_REG_WHO_AM_I            0x75U  /*!< R  : Device ID              */

/* ========================================================================== */
/*                           REGISTER BIT DEFINITIONS                         */
/* ========================================================================== */

/* CONFIG (0x1A) */
#define MPU6050_DLPF_CFG_MASK           0x07U
#define MPU6050_EXT_SYNC_SET_MASK       0x38U

/* GYRO_CONFIG (0x1B) */
#define MPU6050_GYRO_FS_SEL_MASK        0x18U
#define MPU6050_GYRO_FS_SEL_POS         3U
#define MPU6050_GYRO_ZG_ST_BIT          (1U << 5)
#define MPU6050_GYRO_YG_ST_BIT          (1U << 6)
#define MPU6050_GYRO_XG_ST_BIT          (1U << 7)

/* ACCEL_CONFIG (0x1C) */
#define MPU6050_ACCEL_AFS_SEL_MASK      0x18U
#define MPU6050_ACCEL_AFS_SEL_POS       3U
#define MPU6050_ACCEL_ZA_ST_BIT         (1U << 5)
#define MPU6050_ACCEL_YA_ST_BIT         (1U << 6)
#define MPU6050_ACCEL_XA_ST_BIT         (1U << 7)

/* INT_ENABLE (0x38) */
#define MPU6050_INT_DATA_RDY_EN         (1U << 0)
#define MPU6050_INT_I2C_MST_EN          (1U << 3)
#define MPU6050_INT_FIFO_OFLOW_EN       (1U << 4)
#define MPU6050_INT_MOT_EN              (1U << 6)

/* INT_STATUS (0x3A) */
#define MPU6050_INT_STATUS_DATA_RDY     (1U << 0)
#define MPU6050_INT_STATUS_I2C_MST      (1U << 3)
#define MPU6050_INT_STATUS_FIFO_OFLOW   (1U << 4)
#define MPU6050_INT_STATUS_MOT          (1U << 6)

/* USER_CTRL (0x6A) */
#define MPU6050_USER_SIG_COND_RESET     (1U << 0)
#define MPU6050_USER_I2C_MST_RESET      (1U << 1)
#define MPU6050_USER_FIFO_RESET         (1U << 2)
#define MPU6050_USER_I2C_IF_DIS         (1U << 4)
#define MPU6050_USER_I2C_MST_EN         (1U << 5)
#define MPU6050_USER_FIFO_EN            (1U << 6)

/* PWR_MGMT_1 (0x6B) */
#define MPU6050_PWR1_CLKSEL_MASK        0x07U
#define MPU6050_PWR1_TEMP_DIS           (1U << 3)
#define MPU6050_PWR1_CYCLE              (1U << 5)
#define MPU6050_PWR1_SLEEP              (1U << 6)
#define MPU6050_PWR1_DEVICE_RESET       (1U << 7)

/* SIGNAL_PATH_RESET (0x68) */
#define MPU6050_SIG_TEMP_RESET          (1U << 0)
#define MPU6050_SIG_ACCEL_RESET         (1U << 1)
#define MPU6050_SIG_GYRO_RESET          (1U << 2)

/* Burst frame size: 6 Accel + 2 Temp + 6 Gyro = 14 bytes */
#define MPU6050_BURST_FRAME_SIZE        14U

#ifdef __cplusplus
}
#endif

#endif /* MPU6050_REG_H_ */
