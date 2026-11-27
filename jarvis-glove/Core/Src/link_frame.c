#include "link_frame.h"
#include <stddef.h>
#include <string.h>

#define CRC8_TOP_BIT 0x80U
#define BITS_PER_BYTE 8U

#define FRAME_SEQ_IDX 1U
#define FRAME_CMD_IDX 2U
#define FRAME_SPEED_IDX 3U
#define FRAME_CRC_IDX 4U

uint8_t Link_Crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = LINK_CRC8_INIT;
    if(data == NULL) {return crc;}

    for(uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for(uint8_t b = 0; b < BITS_PER_BYTE; b++) {
            if(crc & CRC8_TOP_BIT) {
                crc = (uint8_t)(crc << 1) ^ LINK_CRC8_POLY;
            }
            else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

void LinkFrame_Encode(const RadioPacket_t *pkt, uint8_t out[LINK_FRAME_SIZE]) {
    if(pkt == NULL || out == NULL) {return;}
    out[0] = LINK_FRAME_START;
    out[FRAME_SEQ_IDX] = pkt->seq;
    out[FRAME_CMD_IDX] = pkt->cmd;
    out[FRAME_SPEED_IDX] = pkt->speed;
    out[FRAME_CRC_IDX] = Link_Crc8(&out[FRAME_SEQ_IDX], RADIO_PAYLOAD_SIZE);
}

void LinkDecoder_Reset(LinkDecoder_t *d) {
    if(d == NULL) {return;}
    memset(d, 0, sizeof(*d));
}

static bool isValidWindow(const uint8_t w[LINK_FRAME_SIZE]) {
    return Link_Crc8(&w[FRAME_SEQ_IDX], RADIO_PAYLOAD_SIZE) == w[FRAME_CRC_IDX] && Command_IsValid(w[FRAME_CMD_IDX]);
}

static void dropToNextStart(LinkDecoder_t *d) {
    uint8_t i = 1;
    while(i < d->len && d->buf[i] != LINK_FRAME_START) {
        i++;
    }
    d->len = d->len - i;
    memmove(&d->buf[0], &d->buf[i], d->len);
}

bool LinkDecoder_Push(LinkDecoder_t *d, uint8_t byte, RadioPacket_t *out) {
    if(d == NULL || out == NULL) {return false;}
    if(d->len == 0 && byte != LINK_FRAME_START) {
        d->bytes_skipped++;
        return false;
    }
    d->buf[d->len] = byte;
    d->len++;
    if(d->len < LINK_FRAME_SIZE) {return false;}

    if(isValidWindow(d->buf)) {
        out->seq = d->buf[FRAME_SEQ_IDX];
        out->cmd = d->buf[FRAME_CMD_IDX];
        out->speed = d->buf[FRAME_SPEED_IDX];
        d->len = 0;
        d->frames_ok++;
        return true;
    }
    d->frames_bad++;
    dropToNextStart(d);
    return false;
}

void LinkRing_Reset(LinkRing_t *r) {
    if(r == NULL) {return;}
    r->head = 0;
    r->tail = 0;
    r->dropped = 0;
}

bool LinkRing_Put(LinkRing_t *r, uint8_t byte) {
    if(r == NULL) {return false;}
    uint32_t head = r->head;
    if(head - r->tail >= LINK_RING_SIZE) {
        r->dropped = r->dropped + 1U;
        return false;
    }
    r->data[head & (LINK_RING_SIZE - 1U)] = byte;
    r->head = head + 1U;
    return true;
}

bool LinkRing_Get(LinkRing_t *r, uint8_t *byte) {
    if(r == NULL || byte == NULL) {return false;}
    uint32_t tail = r->tail;
    if(tail == r->head) {return false;}
    *byte = r->data[tail & (LINK_RING_SIZE - 1U)];
    r->tail = tail + 1U;
    return true;
}
