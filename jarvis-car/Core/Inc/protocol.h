#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    CMD_STOP = 0,
    CMD_FORWARD,
    CMD_BACKWARD,
    CMD_LEFT,
    CMD_RIGHT,
    CMD_COUNT
} Command_t;

typedef struct __attribute__((packed)) {
    uint8_t seq;
    uint8_t cmd;
    uint8_t speed;
} RadioPacket_t;

#define RADIO_PAYLOAD_SIZE ((uint8_t)sizeof(RadioPacket_t))
#define RADIO_HEARTBEAT_MS 50U
#define RADIO_SPEED_MAX_PCT 100U

#define RADIO_CHANNEL 76U
#define RADIO_ADDRESS {'J', 'R', 'V', 'S', '1'}
#define RADIO_DATA_RATE_KBPS 1000U
#define RADIO_RETRIES 3U
#define RADIO_RETRY_DELAY_US 500U

_Static_assert(sizeof(RadioPacket_t) == 3U, "payload must be 3 bytes");
_Static_assert(RADIO_DATA_RATE_KBPS == 250U || RADIO_DATA_RATE_KBPS == 1000U || RADIO_DATA_RATE_KBPS == 2000U,
               "nRF24 supports 250k, 1M or 2M");
_Static_assert(RADIO_RETRIES <= 15U, "ARC field is 4 bits");
_Static_assert(RADIO_RETRY_DELAY_US >= 250U && RADIO_RETRY_DELAY_US <= 4000U && RADIO_RETRY_DELAY_US % 250U == 0U,
               "ARD is 250-4000 us in 250 us steps");
_Static_assert(RADIO_CHANNEL <= 125U, "nRF24 channels are 0-125");

static inline bool Command_IsValid(uint8_t cmd) {return cmd < CMD_COUNT;}

#endif
