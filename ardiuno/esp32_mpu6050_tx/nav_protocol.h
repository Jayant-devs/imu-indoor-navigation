/**
  ******************************************************************************
  * @file           : nav_protocol.h
  * @brief          : Binary Communication Protocol for IMU Indoor Navigation
  *                   Defines the definitive 18-byte packed binary packet,
  *                   CRC-8 lookup table, and explicit endian-safe serialization.
  ******************************************************************************
  * @attention
  *
  * Packet Frame Layout (18 Bytes Total):
  * [0]      magic   (0xAA)
  * [1]      seq     (Rolling 0-255)
  * [2]      status  (Bit 0:SW1, Bit 1:SW2, Bit 2:Stationary, Bit 3:CalibComplete)
  * [3..4]   lin_ax  (int16_t, World-frame X linear acceleration in mm/s^2, Little-Endian)
  * [5..6]   lin_ay  (int16_t, World-frame Y linear acceleration in mm/s^2, Little-Endian)
  * [7..8]   lin_az  (int16_t, World-frame Z linear acceleration in mm/s^2, Little-Endian)
  * [9..10]  roll    (int16_t, Euler roll in centi-degrees, Little-Endian)
  * [11..12] pitch   (int16_t, Euler pitch in centi-degrees, Little-Endian)
  * [13..14] yaw     (int16_t, Euler relative yaw in centi-degrees, Little-Endian)
  * [15..16] dt_ms   (uint16_t, Frame generation interval in ms, Little-Endian)
  * [17]     crc8    (CRC-8 checksum over bytes 0..16, poly=0x07, init=0x00)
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
#define NAV_PACKET_SIZE             18U
#define NAV_PAYLOAD_SIZE            17U   /* Bytes covered by CRC-8 */

/* Status Bitmask Definitions */
#define NAV_STATUS_SW1_ACTIVE       (1U << 0)  /*!< Bit 0: Hardware Switch 1 state */
#define NAV_STATUS_SW2_ACTIVE       (1U << 1)  /*!< Bit 1: Hardware Switch 2 state */
#define NAV_STATUS_STATIONARY       (1U << 2)  /*!< Bit 2: ZUPT / Stationary flag   */
#define NAV_STATUS_CALIB_COMPLETE   (1U << 3)  /*!< Bit 3: Gyro startup calibration finished */

/* Byte Offset Definitions */
typedef enum {
    NAV_OFFSET_MAGIC    = 0,
    NAV_OFFSET_SEQ      = 1,
    NAV_OFFSET_STATUS   = 2,
    NAV_OFFSET_LIN_AX   = 3,
    NAV_OFFSET_LIN_AY   = 5,
    NAV_OFFSET_LIN_AZ   = 7,
    NAV_OFFSET_ROLL     = 9,
    NAV_OFFSET_PITCH    = 11,
    NAV_OFFSET_YAW      = 13,
    NAV_OFFSET_DT_MS    = 15,
    NAV_OFFSET_CRC8     = 17
} NavPacketOffset_t;

/**
 * @brief Logical packed navigation packet structure.
 * Exactly 18 bytes.
 */
#pragma pack(push, 1)
typedef struct {
    uint8_t  magic;     /*!< Byte 0: Fixed 0xAA synchronization marker */
    uint8_t  seq;       /*!< Byte 1: Rolling packet sequence counter (0..255) */
    uint8_t  status;    /*!< Byte 2: Sensor & button status flags */
    int16_t  lin_ax;    /*!< Bytes 3..4: World X linear accel (mm/s^2) */
    int16_t  lin_ay;    /*!< Bytes 5..6: World Y linear accel (mm/s^2) */
    int16_t  lin_az;    /*!< Bytes 7..8: World Z linear accel (mm/s^2) */
    int16_t  roll;      /*!< Bytes 9..10: Roll in centi-degrees (0.01 deg) */
    int16_t  pitch;     /*!< Bytes 11..12: Pitch in centi-degrees (0.01 deg) */
    int16_t  yaw;       /*!< Bytes 13..14: Relative Yaw in centi-degrees (0.01 deg) */
    uint16_t dt_ms;     /*!< Bytes 15..16: Generation interval (nominally 20 ms) */
    uint8_t  crc8;      /*!< Byte 17: CRC-8 checksum */
} NavPacket_t;
#pragma pack(pop)

/* Compile-time structure size verification */
#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(NavPacket_t) == NAV_PACKET_SIZE, "NavPacket_t must be exactly 18 bytes");
#elif defined(__cplusplus) && (__cplusplus >= 201103L)
static_assert(sizeof(NavPacket_t) == NAV_PACKET_SIZE, "NavPacket_t must be exactly 18 bytes");
#endif

/**
 * @brief 256-entry CRC-8 Lookup Table
 * Polynomial: 0x07 (x^8 + x^2 + x + 1), Initial: 0x00, No reflect, Final XOR: 0x00.
 */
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

/**
 * @brief Computes CRC-8 checksum using the lookup table.
 * @param data Pointer to input data buffer
 * @param length Number of bytes to compute over
 * @retval 8-bit checksum value
 */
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

/**
 * @brief Explicitly serializes a NavPacket_t into an 18-byte little-endian byte array.
 * @param pkt Pointer to input packet structure
 * @param buffer Output buffer of at least 18 bytes
 */
static inline void NavProtocol_Serialize(const NavPacket_t *pkt, uint8_t *buffer)
{
    if (pkt == NULL || buffer == NULL) return;

    buffer[NAV_OFFSET_MAGIC]  = NAV_PACKET_MAGIC;
    buffer[NAV_OFFSET_SEQ]    = pkt->seq;
    buffer[NAV_OFFSET_STATUS] = pkt->status;

    buffer[NAV_OFFSET_LIN_AX]     = (uint8_t)(pkt->lin_ax & 0xFF);
    buffer[NAV_OFFSET_LIN_AX + 1] = (uint8_t)((pkt->lin_ax >> 8) & 0xFF);

    buffer[NAV_OFFSET_LIN_AY]     = (uint8_t)(pkt->lin_ay & 0xFF);
    buffer[NAV_OFFSET_LIN_AY + 1] = (uint8_t)((pkt->lin_ay >> 8) & 0xFF);

    buffer[NAV_OFFSET_LIN_AZ]     = (uint8_t)(pkt->lin_az & 0xFF);
    buffer[NAV_OFFSET_LIN_AZ + 1] = (uint8_t)((pkt->lin_az >> 8) & 0xFF);

    buffer[NAV_OFFSET_ROLL]       = (uint8_t)(pkt->roll & 0xFF);
    buffer[NAV_OFFSET_ROLL + 1]   = (uint8_t)((pkt->roll >> 8) & 0xFF);

    buffer[NAV_OFFSET_PITCH]      = (uint8_t)(pkt->pitch & 0xFF);
    buffer[NAV_OFFSET_PITCH + 1]  = (uint8_t)((pkt->pitch >> 8) & 0xFF);

    buffer[NAV_OFFSET_YAW]        = (uint8_t)(pkt->yaw & 0xFF);
    buffer[NAV_OFFSET_YAW + 1]    = (uint8_t)((pkt->yaw >> 8) & 0xFF);

    buffer[NAV_OFFSET_DT_MS]      = (uint8_t)(pkt->dt_ms & 0xFF);
    buffer[NAV_OFFSET_DT_MS + 1]  = (uint8_t)((pkt->dt_ms >> 8) & 0xFF);

    buffer[NAV_OFFSET_CRC8]       = NavProtocol_CRC8(buffer, NAV_PAYLOAD_SIZE);
}

/**
 * @brief Explicitly deserializes an 18-byte little-endian byte array into NavPacket_t.
 * @param buffer Input buffer of 18 bytes
 * @param pkt Pointer to output packet structure
 */
static inline void NavProtocol_Deserialize(const uint8_t *buffer, NavPacket_t *pkt)
{
    if (buffer == NULL || pkt == NULL) return;

    pkt->magic   = buffer[NAV_OFFSET_MAGIC];
    pkt->seq     = buffer[NAV_OFFSET_SEQ];
    pkt->status  = buffer[NAV_OFFSET_STATUS];

    pkt->lin_ax  = (int16_t)((uint16_t)buffer[NAV_OFFSET_LIN_AX] |
                           ((uint16_t)buffer[NAV_OFFSET_LIN_AX + 1] << 8));

    pkt->lin_ay  = (int16_t)((uint16_t)buffer[NAV_OFFSET_LIN_AY] |
                           ((uint16_t)buffer[NAV_OFFSET_LIN_AY + 1] << 8));

    pkt->lin_az  = (int16_t)((uint16_t)buffer[NAV_OFFSET_LIN_AZ] |
                           ((uint16_t)buffer[NAV_OFFSET_LIN_AZ + 1] << 8));

    pkt->roll    = (int16_t)((uint16_t)buffer[NAV_OFFSET_ROLL] |
                           ((uint16_t)buffer[NAV_OFFSET_ROLL + 1] << 8));

    pkt->pitch   = (int16_t)((uint16_t)buffer[NAV_OFFSET_PITCH] |
                           ((uint16_t)buffer[NAV_OFFSET_PITCH + 1] << 8));

    pkt->yaw     = (int16_t)((uint16_t)buffer[NAV_OFFSET_YAW] |
                           ((uint16_t)buffer[NAV_OFFSET_YAW + 1] << 8));

    pkt->dt_ms   = (uint16_t)((uint16_t)buffer[NAV_OFFSET_DT_MS] |
                            ((uint16_t)buffer[NAV_OFFSET_DT_MS + 1] << 8));

    pkt->crc8    = buffer[NAV_OFFSET_CRC8];
}

#ifdef __cplusplus
}
#endif

#endif /* NAV_PROTOCOL_H_ */
