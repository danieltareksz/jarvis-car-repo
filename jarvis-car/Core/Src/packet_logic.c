/**
 * @file    packet_logic.c
 * @brief   Radio payload validation. See packet_logic.h. No HAL or RTOS calls here.
 */
#include "packet_logic.h"
#include <stddef.h>

/* Byte positions inside the 3-byte payload (same order as RadioPacket_t). */
#define PKT_SEQ_IDX    0U
#define PKT_CMD_IDX    1U
#define PKT_SPEED_IDX  2U

bool Packet_Decode(const uint8_t *raw, uint8_t len, RadioPacket_t *out)
{
    if ((raw == NULL) || (out == NULL) || (len != RADIO_PAYLOAD_SIZE)) {
        return false;
    }
    if (!Command_IsValid(raw[PKT_CMD_IDX])) {
        return false;
    }
    if (raw[PKT_SPEED_IDX] > RADIO_SPEED_MAX_PCT) {
        return false;
    }
    out->seq   = raw[PKT_SEQ_IDX];
    out->cmd   = raw[PKT_CMD_IDX];
    out->speed = raw[PKT_SPEED_IDX];
    return true;
}
