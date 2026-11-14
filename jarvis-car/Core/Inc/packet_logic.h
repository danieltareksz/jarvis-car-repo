/**
 * @file    packet_logic.h
 * @brief   Pure check of a received radio payload (robot side).
 *
 * No HAL, no RTOS, unit-tested on a PC (tests/host). Receive_Task reads the
 * raw bytes from the nRF24 and only forwards the command when this check
 * passes; anything else is dropped (spec 4.5).
 */
#ifndef PACKET_LOGIC_H
#define PACKET_LOGIC_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

/**
 * Decode raw payload bytes into *out. Returns true only if:
 *  - raw and out are not NULL,
 *  - len == RADIO_PAYLOAD_SIZE (3 bytes),
 *  - cmd is a known Command_t (Command_IsValid),
 *  - speed <= RADIO_SPEED_MAX_PCT (100).
 * On false, *out is left unchanged. seq is not checked: the nRF24 already
 * drops repeated packets from its own retransmissions, and a repeated
 * command is harmless.
 */
bool Packet_Decode(const uint8_t *raw, uint8_t len, RadioPacket_t *out);

#endif /* PACKET_LOGIC_H */
