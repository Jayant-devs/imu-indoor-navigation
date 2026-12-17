/**
  ******************************************************************************
  * @file           : nav_parser.c
  * @brief          : Robust Sliding-Window Byte-Stream Parser for 52-Byte v2 NavPacket
  ******************************************************************************
  */

#include "nav_parser.h"

void NavParser_Init(NavParser_t *parser)
{
    if (parser == NULL) return;

    memset(parser->buffer, 0, sizeof(parser->buffer));
    parser->buf_index = 0;
    parser->has_sync = false;
    parser->first_packet = true;
    parser->last_seq = 0;

    memset(&parser->stats, 0, sizeof(parser->stats));
}

void NavParser_ResetSequence(NavParser_t *parser)
{
    if (parser == NULL) return;
    parser->first_packet = true;
}

bool NavParser_ProcessByte(NavParser_t *parser,
                           uint8_t byte,
                           NavPacket_t *out_pkt,
                           bool *gap_detected,
                           uint8_t *gap_count)
{
    if (parser == NULL || out_pkt == NULL) return false;

    if (gap_detected != NULL) *gap_detected = false;
    if (gap_count != NULL)    *gap_count = 0;

    parser->stats.total_bytes_processed++;

    // State 1: Hunting for start-of-frame synchronization marker (0xAA)
    if (!parser->has_sync)
    {
        if (byte == NAV_PACKET_MAGIC)
        {
            parser->buffer[0] = byte;
            parser->buf_index = 1;
            parser->has_sync = true;
        }
        return false;
    }

    // State 2: Accumulating remaining bytes into the 52-byte assembly window
    parser->buffer[parser->buf_index++] = byte;

    if (parser->buf_index >= NAV_PACKET_SIZE)
    {
        // 52 bytes accumulated: perform CRC-8 validation over bytes 0..50
        uint8_t computed_crc = NavProtocol_CRC8(parser->buffer, NAV_PAYLOAD_SIZE);
        uint8_t received_crc = parser->buffer[NAV_OFFSET_CRC8];
        bool crc_ok = (computed_crc == received_crc);
        bool ver_ok = (parser->buffer[NAV_OFFSET_VERSION] == NAV_PROTOCOL_VERSION);

        if (crc_ok && ver_ok)
        {
            // CRC-8 and Version Passed: Valid Candidate Packet Frame!
            uint8_t rx_seq = parser->buffer[NAV_OFFSET_SEQ];

            if (parser->first_packet)
            {
                parser->first_packet = false;
                parser->last_seq = rx_seq;
            }
            else
            {
                uint8_t diff = (uint8_t)(rx_seq - parser->last_seq);
                if (diff == 1)
                {
                    // Perfect sequential packet
                }
                else if (diff == 0)
                {
                    // Duplicate frame
                    parser->stats.duplicate_packets++;
                }
                else
                {
                    // Sequence Gap Detected! (diff > 1, accounts for 8-bit rollover)
                    uint8_t lost = (uint8_t)(diff - 1);
                    parser->stats.missing_packets += lost;
                    if (gap_detected != NULL) *gap_detected = true;
                    if (gap_count != NULL)    *gap_count = lost;
                }
                parser->last_seq = rx_seq;
            }

            parser->stats.valid_packets++;
            parser->stats.last_seq = parser->last_seq;

            // Deserialize endian-safely into output packet
            NavProtocol_Deserialize(parser->buffer, out_pkt);

            // Reset parser assembly window for next frame
            parser->buf_index = 0;
            parser->has_sync = false;
            return true;
        }
        else
        {
            // Differentiate CRC corruption from protocol version mismatches
            if (!crc_ok)
            {
                parser->stats.crc_errors++;
            }
            else
            {
                parser->stats.version_errors++;
            }
            parser->stats.resync_count++;

            // Sliding-Window Recovery: scan buffer[1..17] for another potential 0xAA
            int16_t next_sync_idx = -1;
            for (uint8_t i = 1; i < NAV_PACKET_SIZE; i++)
            {
                if (parser->buffer[i] == NAV_PACKET_MAGIC)
                {
                    next_sync_idx = (int16_t)i;
                    break;
                }
            }

            if (next_sync_idx > 0)
            {
                // Shift surviving candidate bytes forward
                uint8_t remaining = (uint8_t)(NAV_PACKET_SIZE - next_sync_idx);
                memmove(&parser->buffer[0], &parser->buffer[next_sync_idx], remaining);
                parser->buf_index = remaining;
                parser->has_sync = true;
            }
            else
            {
                // No sync marker found in remainder: reset to hunt state
                parser->buf_index = 0;
                parser->has_sync = false;
            }

            return false;
        }
    }

    return false;
}

void NavParser_GetStats(const NavParser_t *parser, NavParserStats_t *stats)
{
    if (parser != NULL && stats != NULL)
    {
        *stats = parser->stats;
    }
}
