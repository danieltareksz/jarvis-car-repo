#ifndef LINK_FRAME_H
#define LINK_FRAME_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

#define LINK_FRAME_START 0xA5U
#define LINK_FRAME_SIZE 5U
#define LINK_CRC8_POLY 0x07U
#define LINK_CRC8_INIT 0x00U
#define LINK_RING_SIZE 64U

_Static_assert(LINK_FRAME_SIZE == 2U + RADIO_PAYLOAD_SIZE, "frame = start + payload + CRC");
_Static_assert((LINK_RING_SIZE & (LINK_RING_SIZE - 1U)) == 0U, "ring size must be a power of 2");

typedef struct {
    uint8_t buf[LINK_FRAME_SIZE];
    uint8_t len;
    uint32_t frames_ok;
    uint32_t frames_bad;
    uint32_t bytes_skipped;
} LinkDecoder_t;

/* head and dropped are written only by the ISR, tail only by the task */
typedef struct {
    uint8_t data[LINK_RING_SIZE];
    volatile uint32_t head;
    volatile uint32_t tail;
    volatile uint32_t dropped;
} LinkRing_t;

uint8_t Link_Crc8(const uint8_t *data, uint8_t len);
void LinkFrame_Encode(const RadioPacket_t *pkt, uint8_t out[LINK_FRAME_SIZE]);

void LinkDecoder_Reset(LinkDecoder_t *d);
bool LinkDecoder_Push(LinkDecoder_t *d, uint8_t byte, RadioPacket_t *out);

void LinkRing_Reset(LinkRing_t *r);
bool LinkRing_Put(LinkRing_t *r, uint8_t byte);
bool LinkRing_Get(LinkRing_t *r, uint8_t *byte);

#endif
