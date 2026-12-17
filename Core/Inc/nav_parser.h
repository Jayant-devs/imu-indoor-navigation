/**
  ******************************************************************************
  * @file           : nav_parser.h
  * @brief          : Robust Sliding-Window Byte-Stream Parser for 52-Byte v2 NavPacket
  *                   with CRC-8 Validation, Resynchronization & Sequence Loss Tracking.
  ******************************************************************************
  */

#ifndef NAV_PARSER_H_
#define NAV_PARSER_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "nav_protocol.h"
#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Parser diagnostic statistics structure.
 */
typedef struct {
    uint32_t total_bytes_processed; /*!< Total stream bytes passed into parser */
    uint32_t valid_packets;         /*!< Successfully verified and decoded packets */
    uint32_t crc_errors;            /*!< Candidate frames that failed CRC-8 check */
    uint32_t version_errors;        /*!< CRC-valid or candidate frames with unsupported version */
    uint32_t resync_count;          /*!< Number of sliding-window resynchronizations */
    uint32_t missing_packets;       /*!< Total skipped/lost sequence frames detected */
    uint32_t duplicate_packets;     /*!< Packets received with identical sequence */
    uint8_t  last_seq;              /*!< Most recently accepted sequence number */
} NavParserStats_t;

/**
 * @brief Parser instance structure.
 */
typedef struct {
    uint8_t          buffer[NAV_PACKET_SIZE]; /*!< 52-byte assembly window */
    uint8_t          buf_index;               /*!< Current byte fill position */
    bool             has_sync;                /*!< Sync header 0xAA acquired */
    bool             first_packet;            /*!< First packet sequence initialization flag */
    uint8_t          last_seq;                /*!< Previous sequence counter */
    NavParserStats_t stats;                   /*!< Diagnostic statistics */
} NavParser_t;

/**
 * @brief Initializes the parser state machine and clears statistics.
 * @param parser Pointer to parser instance
 */
void NavParser_Init(NavParser_t *parser);

/**
 * @brief Resets sequence tracking (next valid frame sets a new baseline)
 *        without clearing cumulative link statistics.
 * @param parser Pointer to parser instance
 */
void NavParser_ResetSequence(NavParser_t *parser);

/**
 * @brief Feeds a single byte from UART ring buffer into the parser state machine.
 * @param parser Pointer to parser instance
 * @param byte Single received byte
 * @param out_pkt Pointer to output packet structure populated when a valid frame completes
 * @param gap_detected Output flag set to true if a sequence gap occurred before this packet
 * @param gap_count Output number of missing frames in the gap (if gap_detected is true)
 * @retval true if a complete, CRC-valid packet was decoded into out_pkt; false otherwise.
 */
bool NavParser_ProcessByte(NavParser_t *parser,
                           uint8_t byte,
                           NavPacket_t *out_pkt,
                           bool *gap_detected,
                           uint8_t *gap_count);

/**
 * @brief Copies the current diagnostic statistics from the parser.
 * @param parser Pointer to parser instance
 * @param stats Pointer to destination statistics structure
 */
void NavParser_GetStats(const NavParser_t *parser, NavParserStats_t *stats);

#ifdef __cplusplus
}
#endif

#endif /* NAV_PARSER_H_ */
