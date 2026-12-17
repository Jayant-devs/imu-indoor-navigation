/**
  ******************************************************************************
  * @file           : nav_protocol.h
  * @brief          : v2 Binary Telemetry Protocol for Standalone ESP32 -> HC-05 -> STM32.
  *                   Defines a 52-byte packed binary frame with CRC-8 validation
  *                   carrying attitude, linear acceleration, velocity, position,
  *                   path length, IMU loop timing stats, 1g norm, and error counters.
  ******************************************************************************
  * @attention
  *
  * Packet Frame Layout (52 Bytes Total, Little-Endian):
  * [0]      magic           (0xAA)
  * [1]      seq             (Rolling 0..255)
  * [2]      status          (Bit0:SW1, Bit1:NAV_EN, Bit2:STAT/ZUPT, Bit3:CALIB_OK, Bit4:SETTLING, Bit5:CALIBRATING, Bit6:IMU_STALE)
  * [3]      version         (0x02)
  * [4..5]   imu_rate_dhz    (uint16_t, IMU rate in 0.1 Hz units, e.g. 2000 = 200.0 Hz)
  * [6..7]   last_dt_us      (uint16_t, Latest IMU loop interval in us, clamped 65535)
  * [8..9]   min_dt_us       (uint16_t, Min loop interval in us, clamped 65535)
  * [10..11] max_dt_us       (uint16_t, Max loop interval in us, clamped 65535)
  * [12..13] roll_cdeg       (int16_t,  Roll in 0.01 deg)
  * [14..15] pitch_cdeg      (int16_t,  Pitch in 0.01 deg)
  * [16..17] yaw_cdeg        (int16_t,  Yaw in 0.01 deg)
  * [18..19] lin_ax_mms2     (int16_t,  Raw World-X linear accel in mm/s^2)
  * [20..21] lin_ay_mms2     (int16_t,  Raw World-Y linear accel in mm/s^2)
  * [22..23] lin_az_mms2     (int16_t,  Raw World-Z linear accel in mm/s^2)
  * [24..25] vel_x_mms       (int16_t,  World-X velocity in mm/s)
  * [26..27] vel_y_mms       (int16_t,  World-Y velocity in mm/s)
  * [28..29] vel_z_mms       (int16_t,  World-Z velocity in mm/s)
  * [30..33] pos_x_mm        (int32_t,  World-X displacement in mm)
  * [34..37] pos_y_mm        (int32_t,  World-Y displacement in mm)
  * [38..41] pos_z_mm        (int32_t,  World-Z displacement in mm)
  * [42..45] path_mm         (uint32_t, Cumulative 3D path length in mm)
  * [46..47] accel_scale_lsb (uint16_t, Calibrated 1g magnitude in raw LSB)
  * [48..49] i2c_errors      (uint16_t, MPU-6050 I2C error counter, clamped 65535)
  * [50]     ui_fps          (uint8_t,  ESP32 ST7789 UI FPS)
  * [51]     crc8            (uint8_t,  CRC-8 over bytes 0..50, poly=0x07, init=0x00)
  *
  ******************************************************************************
  */

#ifndef NAV_PROTOCOL_H_
#define NAV_PROTOCOL_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* Packet constants */
#define NAV_PACKET_MAGIC            0xAAU
#define NAV_PROTOCOL_VERSION        0x02U
#define NAV_PACKET_SIZE             52U
#define NAV_PAYLOAD_SIZE            51U   /* Bytes 0..50 covered by CRC-8 */

/* Status Bitmask Definitions */
#define NAV_STATUS_SW1_ACTIVE       (1U << 0)
#define NAV_STATUS_NAV_ENABLED      (1U << 1)
#define NAV_STATUS_STATIONARY       (1U << 2)
#define NAV_STATUS_CALIB_COMPLETE   (1U << 3)
#define NAV_STATUS_SETTLING         (1U << 4)
#define NAV_STATUS_CALIBRATING      (1U << 5)
#define NAV_STATUS_IMU_STALE        (1U << 6)

/* Byte Offset Definitions */
typedef enum {
    NAV_OFFSET_MAGIC           = 0,
    NAV_OFFSET_SEQ             = 1,
    NAV_OFFSET_STATUS          = 2,
    NAV_OFFSET_VERSION         = 3,
    NAV_OFFSET_IMU_RATE_DHZ    = 4,
    NAV_OFFSET_LAST_DT_US      = 6,
    NAV_OFFSET_MIN_DT_US       = 8,
    NAV_OFFSET_MAX_DT_US       = 10,
    NAV_OFFSET_ROLL_CDEG       = 12,
    NAV_OFFSET_PITCH_CDEG      = 14,
    NAV_OFFSET_YAW_CDEG        = 16,
    NAV_OFFSET_LIN_AX_MMS2     = 18,
    NAV_OFFSET_LIN_AY_MMS2     = 20,
    NAV_OFFSET_LIN_AZ_MMS2     = 22,
    NAV_OFFSET_VEL_X_MMS       = 24,
    NAV_OFFSET_VEL_Y_MMS       = 26,
    NAV_OFFSET_VEL_Z_MMS       = 28,
    NAV_OFFSET_POS_X_MM        = 30,
    NAV_OFFSET_POS_Y_MM        = 34,
    NAV_OFFSET_POS_Z_MM        = 38,
    NAV_OFFSET_PATH_MM         = 42,
    NAV_OFFSET_ACCEL_SCALE_LSB = 46,
    NAV_OFFSET_I2C_ERRORS      = 48,
    NAV_OFFSET_UI_FPS          = 50,
    NAV_OFFSET_CRC8            = 51
} NavPacketOffset_t;

#pragma pack(push, 1)
typedef struct {
    uint8_t  magic;
    uint8_t  seq;
    uint8_t  status;
    uint8_t  version;
    uint16_t imu_rate_dhz;
    uint16_t last_dt_us;
    uint16_t min_dt_us;
    uint16_t max_dt_us;
    int16_t  roll_cdeg;
    int16_t  pitch_cdeg;
    int16_t  yaw_cdeg;
    int16_t  lin_ax_mms2;
    int16_t  lin_ay_mms2;
    int16_t  lin_az_mms2;
    int16_t  vel_x_mms;
    int16_t  vel_y_mms;
    int16_t  vel_z_mms;
    int32_t  pos_x_mm;
    int32_t  pos_y_mm;
    int32_t  pos_z_mm;
    uint32_t path_mm;
    uint16_t accel_scale_lsb;
    uint16_t i2c_errors;
    uint8_t  ui_fps;
    uint8_t  crc8;
} NavPacket_t;
#pragma pack(pop)

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(NavPacket_t) == NAV_PACKET_SIZE, "NavPacket_t must be exactly 52 bytes");
#elif defined(__cplusplus) && (__cplusplus >= 201103L)
static_assert(sizeof(NavPacket_t) == NAV_PACKET_SIZE, "NavPacket_t must be exactly 52 bytes");
#endif

static const uint8_t NAV_CRC8_TABLE[256] = {
    0x00, 0x07, 0x0E, 0x09, 0x1C, 0x1B, 0x12, 0x15, 0x38, 0x3F, 0x36, 0x31, 0x24, 0x23, 0x2A, 0x2D,
    0x70, 0x77, 0x7E, 0x79, 0x6C, 0x6B, 0x62, 0x65, 0x48, 0x4F, 0x46, 0x41, 0x54, 0x53, 0x5A, 0x5D,
    0xE0, 0xE7, 0xEE, 0xE9, 0xFC, 0xFB, 0xF2, 0xF5, 0xD8, 0xDF, 0xD6, 0xD1, 0xC4, 0xC3, 0xCA, 0xCD,
    0x90, 0x97, 0x9E, 0x99, 0x8C, 0x8B, 0x82, 0x85, 0xA8, 0xAF, 0xA6, 0xA1, 0xB4, 0xB3, 0xBA, 0xBD,
    0xC7, 0xC0, 0xC9, 0xCE, 0xDB, 0xDC, 0xD5, 0xD2, 0xFF, 0xF8, 0xF1, 0xF6, 0xE3, 0xE4, 0xED, 0xEA,
    0xB7, 0xB0, 0xB9, 0xBE, 0xAB, 0xAC, 0xA5, 0xA2, 0x8F, 0x88, 0x81, 0x86, 0x93, 0x94, 0x9D, 0x9A,
    0x27, 0x20, 0x29, 0x2E, 0x3B, 0x3C, 0x35, 0x32, 0x1F, 0x18, 0x11, 0x16, 0x03, 0x04, 0x0D, 0x0A,
    0x57, 0x50, 0x59, 0x5E, 0x4B, 0x4C, 0x45, 0x42, 0x6F, 0x68, 0x61, 0x66, 0x73, 0x74, 0x7D, 0x7A,
    0x89, 0x8E, 0x87, 0x80, 0x95, 0x92, 0x9B, 0x9C, 0xB1, 0xB6, 0xBF, 0xB8, 0xAD, 0xAA, 0xA3, 0xA4,
    0xF9, 0xFE, 0xF7, 0xF0, 0xE5, 0xE2, 0xEB, 0xEC, 0xC1, 0xC6, 0xCF, 0xC8, 0xDD, 0xDA, 0xD3, 0xD4,
    0x69, 0x6E, 0x67, 0x60, 0x75, 0x72, 0x7B, 0x7C, 0x51, 0x56, 0x5F, 0x58, 0x4D, 0x4A, 0x43, 0x44,
    0x19, 0x1E, 0x17, 0x10, 0x05, 0x02, 0x0B, 0x0C, 0x21, 0x26, 0x2F, 0x28, 0x3D, 0x3A, 0x33, 0x34,
    0x4E, 0x49, 0x40, 0x47, 0x52, 0x55, 0x5C, 0x5B, 0x76, 0x71, 0x78, 0x7F, 0x6A, 0x6D, 0x64, 0x63,
    0x3E, 0x39, 0x30, 0x37, 0x22, 0x25, 0x2C, 0x2B, 0x06, 0x01, 0x08, 0x0F, 0x1A, 0x1D, 0x14, 0x13,
    0xAE, 0xA9, 0xA0, 0xA7, 0xB2, 0xB5, 0xBC, 0xBB, 0x96, 0x91, 0x98, 0x9F, 0x8A, 0x8D, 0x84, 0x83,
    0xDE, 0xD9, 0xD0, 0xD7, 0xC2, 0xC5, 0xCC, 0xCB, 0xE6, 0xE1, 0xE8, 0xEF, 0xFA, 0xFD, 0xF4, 0xF3
};

static inline uint8_t NavProtocol_CRC8(const uint8_t *data, uint16_t length)
{
    uint8_t crc = 0x00U;
    if (data != NULL)
    {
        for (uint16_t i = 0; i < length; i++)
        {
            crc = NAV_CRC8_TABLE[crc ^ data[i]];
        }
    }
    return crc;
}

static inline void NavProtocol_PutU16(uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8) & 0xFFU);
}

static inline void NavProtocol_PutU32(uint8_t *dst, uint32_t val)
{
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8) & 0xFFU);
    dst[2] = (uint8_t)((val >> 16) & 0xFFU);
    dst[3] = (uint8_t)((val >> 24) & 0xFFU);
}

static inline uint16_t NavProtocol_GetU16(const uint8_t *src)
{
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

static inline uint32_t NavProtocol_GetU32(const uint8_t *src)
{
    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

static inline void NavProtocol_Serialize(const NavPacket_t *pkt, uint8_t *buffer)
{
    if (pkt == NULL || buffer == NULL) return;

    buffer[NAV_OFFSET_MAGIC]   = NAV_PACKET_MAGIC;
    buffer[NAV_OFFSET_SEQ]     = pkt->seq;
    buffer[NAV_OFFSET_STATUS]  = pkt->status;
    buffer[NAV_OFFSET_VERSION] = NAV_PROTOCOL_VERSION;

    NavProtocol_PutU16(&buffer[NAV_OFFSET_IMU_RATE_DHZ],    pkt->imu_rate_dhz);
    NavProtocol_PutU16(&buffer[NAV_OFFSET_LAST_DT_US],      pkt->last_dt_us);
    NavProtocol_PutU16(&buffer[NAV_OFFSET_MIN_DT_US],       pkt->min_dt_us);
    NavProtocol_PutU16(&buffer[NAV_OFFSET_MAX_DT_US],       pkt->max_dt_us);

    NavProtocol_PutU16(&buffer[NAV_OFFSET_ROLL_CDEG],       (uint16_t)pkt->roll_cdeg);
    NavProtocol_PutU16(&buffer[NAV_OFFSET_PITCH_CDEG],      (uint16_t)pkt->pitch_cdeg);
    NavProtocol_PutU16(&buffer[NAV_OFFSET_YAW_CDEG],        (uint16_t)pkt->yaw_cdeg);

    NavProtocol_PutU16(&buffer[NAV_OFFSET_LIN_AX_MMS2],     (uint16_t)pkt->lin_ax_mms2);
    NavProtocol_PutU16(&buffer[NAV_OFFSET_LIN_AY_MMS2],     (uint16_t)pkt->lin_ay_mms2);
    NavProtocol_PutU16(&buffer[NAV_OFFSET_LIN_AZ_MMS2],     (uint16_t)pkt->lin_az_mms2);

    NavProtocol_PutU16(&buffer[NAV_OFFSET_VEL_X_MMS],       (uint16_t)pkt->vel_x_mms);
    NavProtocol_PutU16(&buffer[NAV_OFFSET_VEL_Y_MMS],       (uint16_t)pkt->vel_y_mms);
    NavProtocol_PutU16(&buffer[NAV_OFFSET_VEL_Z_MMS],       (uint16_t)pkt->vel_z_mms);

    NavProtocol_PutU32(&buffer[NAV_OFFSET_POS_X_MM],        (uint32_t)pkt->pos_x_mm);
    NavProtocol_PutU32(&buffer[NAV_OFFSET_POS_Y_MM],        (uint32_t)pkt->pos_y_mm);
    NavProtocol_PutU32(&buffer[NAV_OFFSET_POS_Z_MM],        (uint32_t)pkt->pos_z_mm);
    NavProtocol_PutU32(&buffer[NAV_OFFSET_PATH_MM],         pkt->path_mm);

    NavProtocol_PutU16(&buffer[NAV_OFFSET_ACCEL_SCALE_LSB], pkt->accel_scale_lsb);
    NavProtocol_PutU16(&buffer[NAV_OFFSET_I2C_ERRORS],      pkt->i2c_errors);

    buffer[NAV_OFFSET_UI_FPS] = pkt->ui_fps;
    buffer[NAV_OFFSET_CRC8]   = NavProtocol_CRC8(buffer, NAV_PAYLOAD_SIZE);
}

static inline void NavProtocol_Deserialize(const uint8_t *buffer, NavPacket_t *pkt)
{
    if (buffer == NULL || pkt == NULL) return;

    pkt->magic           = buffer[NAV_OFFSET_MAGIC];
    pkt->seq             = buffer[NAV_OFFSET_SEQ];
    pkt->status          = buffer[NAV_OFFSET_STATUS];
    pkt->version         = buffer[NAV_OFFSET_VERSION];

    pkt->imu_rate_dhz    = NavProtocol_GetU16(&buffer[NAV_OFFSET_IMU_RATE_DHZ]);
    pkt->last_dt_us      = NavProtocol_GetU16(&buffer[NAV_OFFSET_LAST_DT_US]);
    pkt->min_dt_us       = NavProtocol_GetU16(&buffer[NAV_OFFSET_MIN_DT_US]);
    pkt->max_dt_us       = NavProtocol_GetU16(&buffer[NAV_OFFSET_MAX_DT_US]);

    pkt->roll_cdeg       = (int16_t)NavProtocol_GetU16(&buffer[NAV_OFFSET_ROLL_CDEG]);
    pkt->pitch_cdeg      = (int16_t)NavProtocol_GetU16(&buffer[NAV_OFFSET_PITCH_CDEG]);
    pkt->yaw_cdeg        = (int16_t)NavProtocol_GetU16(&buffer[NAV_OFFSET_YAW_CDEG]);

    pkt->lin_ax_mms2     = (int16_t)NavProtocol_GetU16(&buffer[NAV_OFFSET_LIN_AX_MMS2]);
    pkt->lin_ay_mms2     = (int16_t)NavProtocol_GetU16(&buffer[NAV_OFFSET_LIN_AY_MMS2]);
    pkt->lin_az_mms2     = (int16_t)NavProtocol_GetU16(&buffer[NAV_OFFSET_LIN_AZ_MMS2]);

    pkt->vel_x_mms       = (int16_t)NavProtocol_GetU16(&buffer[NAV_OFFSET_VEL_X_MMS]);
    pkt->vel_y_mms       = (int16_t)NavProtocol_GetU16(&buffer[NAV_OFFSET_VEL_Y_MMS]);
    pkt->vel_z_mms       = (int16_t)NavProtocol_GetU16(&buffer[NAV_OFFSET_VEL_Z_MMS]);

    pkt->pos_x_mm        = (int32_t)NavProtocol_GetU32(&buffer[NAV_OFFSET_POS_X_MM]);
    pkt->pos_y_mm        = (int32_t)NavProtocol_GetU32(&buffer[NAV_OFFSET_POS_Y_MM]);
    pkt->pos_z_mm        = (int32_t)NavProtocol_GetU32(&buffer[NAV_OFFSET_POS_Z_MM]);
    pkt->path_mm         = NavProtocol_GetU32(&buffer[NAV_OFFSET_PATH_MM]);

    pkt->accel_scale_lsb = NavProtocol_GetU16(&buffer[NAV_OFFSET_ACCEL_SCALE_LSB]);
    pkt->i2c_errors      = NavProtocol_GetU16(&buffer[NAV_OFFSET_I2C_ERRORS]);

    pkt->ui_fps          = buffer[NAV_OFFSET_UI_FPS];
    pkt->crc8            = buffer[NAV_OFFSET_CRC8];
}

#ifdef __cplusplus
}
#endif

#endif /* NAV_PROTOCOL_H_ */
