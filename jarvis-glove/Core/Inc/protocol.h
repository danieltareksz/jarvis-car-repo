/**
 * @file    protocol.h
 * @brief   Radio protocol shared by the glove and the robot.
 *
 * This file must stay IDENTICAL in jarvis-glove/Core/Inc and
 * jarvis-car/Core/Inc. Edit both copies together.
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

/** Commands sent from the glove to the robot. */
typedef enum {
    CMD_STOP = 0,
    CMD_FORWARD,
    CMD_BACKWARD,
    CMD_LEFT,
    CMD_RIGHT,
    CMD_COUNT            /* number of valid commands, not a command */
} Command_t;

/** One radio payload (fixed size, 3 bytes). [PROPOSED] */
typedef struct __attribute__((packed)) {
    uint8_t seq;         /* increments every packet                    */
    uint8_t cmd;         /* Command_t                                  */
    uint8_t speed;       /* PWM duty in percent, 0-100                 */
} RadioPacket_t;

_Static_assert(sizeof(RadioPacket_t) == 3U, "payload must be 3 bytes");

/* nRF24L01 link settings: must match on both boards. [PROPOSED] */
#define RADIO_PAYLOAD_SIZE   ((uint8_t)sizeof(RadioPacket_t))
#define RADIO_CHANNEL        76U                          /* 2476 MHz        */
#define RADIO_ADDRESS        { 'J', 'R', 'V', 'S', '1' } /* 5-byte pipe addr */
#define RADIO_HEARTBEAT_MS   50U                          /* glove resend    */
#define RADIO_SPEED_MAX_PCT  100U                         /* speed field max */

/* Air settings used by nrf24.c (both boards must use the same values). [PROPOSED] */
#define RADIO_DATA_RATE_KBPS 1000U    /* 1 Mbps: 250, 1000 or 2000            */
#define RADIO_RETRIES        3U       /* auto-retransmits after a missed ACK  */
#define RADIO_RETRY_DELAY_US 500U     /* wait between retries, 250-4000 step 250 */
/* CRC is always 16-bit with auto-ACK on pipe 0 (set in nrf24.c). */

_Static_assert((RADIO_DATA_RATE_KBPS == 250U) || (RADIO_DATA_RATE_KBPS == 1000U)
               || (RADIO_DATA_RATE_KBPS == 2000U), "nRF24 supports 250k, 1M or 2M");
_Static_assert(RADIO_RETRIES <= 15U, "ARC field is 4 bits");
_Static_assert((RADIO_RETRY_DELAY_US >= 250U) && (RADIO_RETRY_DELAY_US <= 4000U)
               && ((RADIO_RETRY_DELAY_US % 250U) == 0U), "ARD is 250-4000 us in 250 us steps");
_Static_assert(RADIO_CHANNEL <= 125U, "nRF24 channels are 0-125");

/** True if the byte received is a known command. */
static inline bool Command_IsValid(uint8_t cmd)
{
    return cmd < (uint8_t)CMD_COUNT;
}

#endif /* PROTOCOL_H */
