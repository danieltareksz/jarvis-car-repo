/**
 * @file    link_frame.c
 * @brief   XBee link framing and the receive ring buffer. See link_frame.h.
 *
 * This file must stay IDENTICAL in jarvis-glove/Core/Src and jarvis-car/Core/Src.
 * No HAL or RTOS calls here.
 */
#include "link_frame.h"
#include <stddef.h>
#include <string.h>

#define CRC8_TOP_BIT   0x80U
#define BITS_PER_BYTE  8U

/* Positions inside a frame. */
#define FRAME_SEQ_IDX    1U
#define FRAME_CMD_IDX    2U
#define FRAME_SPEED_IDX  3U
#define FRAME_CRC_IDX    4U

/* ---- CRC-8 ------------------------------------------------------------------ */
uint8_t Link_Crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = (uint8_t)LINK_CRC8_INIT;
    if (data == NULL) {
        return crc;
    }
    for (uint8_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < BITS_PER_BYTE; b++) {
            crc = ((crc & CRC8_TOP_BIT) != 0U) ? (uint8_t)((uint8_t)(crc << 1) ^ LINK_CRC8_POLY)
                                               : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* ---- Encoder ---------------------------------------------------------------- */
void LinkFrame_Encode(const RadioPacket_t *pkt, uint8_t out[LINK_FRAME_SIZE])
{
    if ((pkt == NULL) || (out == NULL)) {
        return;
    }
    out[0]               = (uint8_t)LINK_FRAME_START;
    out[FRAME_SEQ_IDX]   = pkt->seq;
    out[FRAME_CMD_IDX]   = pkt->cmd;
    out[FRAME_SPEED_IDX] = pkt->speed;
    out[FRAME_CRC_IDX]   = Link_Crc8(&out[FRAME_SEQ_IDX], RADIO_PAYLOAD_SIZE);
}

/* ---- Decoder ---------------------------------------------------------------- */
void LinkDecoder_Reset(LinkDecoder_t *d)
{
    if (d == NULL) {
        return;
    }
    (void)memset(d, 0, sizeof(*d));
}

/* A full 5-byte window: start byte already checked; check CRC and cmd. */
static bool window_valid(const uint8_t w[LINK_FRAME_SIZE])
{
    return (Link_Crc8(&w[FRAME_SEQ_IDX], RADIO_PAYLOAD_SIZE) == w[FRAME_CRC_IDX])
        && Command_IsValid(w[FRAME_CMD_IDX]);
}

/* After a bad window, keep the bytes from the next 0xA5 on (it may be the real
 * start of a frame that was hidden behind a lost or corrupted byte). */
static void resync(LinkDecoder_t *d)
{
    uint8_t i = 1U;
    while ((i < d->len) && (d->buf[i] != (uint8_t)LINK_FRAME_START)) {
        i++;
    }
    d->len = (uint8_t)(d->len - i);
    (void)memmove(&d->buf[0], &d->buf[i], d->len);
}

bool LinkDecoder_Push(LinkDecoder_t *d, uint8_t byte, RadioPacket_t *out)
{
    if ((d == NULL) || (out == NULL)) {
        return false;
    }
    if ((d->len == 0U) && (byte != (uint8_t)LINK_FRAME_START)) {
        d->bytes_skipped++;                          /* hunting for the start byte */
        return false;
    }
    d->buf[d->len] = byte;
    d->len++;
    if (d->len < LINK_FRAME_SIZE) {
        return false;                                /* frame not complete yet */
    }

    if (window_valid(d->buf)) {
        out->seq   = d->buf[FRAME_SEQ_IDX];
        out->cmd   = d->buf[FRAME_CMD_IDX];
        out->speed = d->buf[FRAME_SPEED_IDX];
        d->len = 0U;
        d->frames_ok++;
        return true;
    }
    d->frames_bad++;
    resync(d);                                       /* len is now 0-4 */
    return false;
}

/* ---- Ring buffer -------------------------------------------------------------- */
void LinkRing_Reset(LinkRing_t *r)
{
    if (r == NULL) {
        return;
    }
    r->head = 0U;
    r->tail = 0U;
    r->dropped = 0U;
}

bool LinkRing_Put(LinkRing_t *r, uint8_t byte)
{
    if (r == NULL) {
        return false;
    }
    uint32_t head = r->head;
    if ((uint32_t)(head - r->tail) >= LINK_RING_SIZE) {
        r->dropped = r->dropped + 1U;                /* full: lose the new byte */
        return false;
    }
    r->data[head & (LINK_RING_SIZE - 1U)] = byte;
    r->head = head + 1U;                             /* publish after the data */
    return true;
}

bool LinkRing_Get(LinkRing_t *r, uint8_t *byte)
{
    if ((r == NULL) || (byte == NULL)) {
        return false;
    }
    uint32_t tail = r->tail;
    if (tail == r->head) {
        return false;                                /* empty */
    }
    *byte = r->data[tail & (LINK_RING_SIZE - 1U)];
    r->tail = tail + 1U;                             /* free the slot after reading */
    return true;
}
