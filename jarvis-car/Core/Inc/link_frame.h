/**
 * @file    link_frame.h
 * @brief   Framing for the XBee (UART) radio link, plus a one-producer /
 *          one-consumer byte ring buffer for the receiver.
 *
 * This file must stay IDENTICAL in jarvis-glove/Core/Inc and
 * jarvis-car/Core/Inc (and link_frame.c in both Core/Src), like protocol.h.
 *
 * No HAL, no RTOS: everything here is unit-tested on a PC (tests/host).
 *
 * An XBee in transparent mode is a "wireless serial cable": it sends a byte
 * stream with no packet boundaries and no ACK. So every RadioPacket_t is
 * wrapped in a 5-byte frame the receiver can find and check:
 *
 *     byte 0   LINK_FRAME_START (0xA5)
 *     byte 1   seq
 *     byte 2   cmd
 *     byte 3   speed
 *     byte 4   CRC-8 of bytes 1-3 (polynomial 0x07, initial value 0x00,
 *              no reflection, no final XOR; the common "CRC-8")
 *
 * The payload is NOT escaped: 0xA5 may appear as seq, cmd, speed or CRC.
 * The decoder copes by checking each 5-byte window, and on a bad window it
 * slides to the next 0xA5 it has already seen (resync).
 */
#ifndef LINK_FRAME_H
#define LINK_FRAME_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

#define LINK_FRAME_START   0xA5U   /* first byte of every frame              */
#define LINK_FRAME_SIZE    5U      /* start + seq + cmd + speed + CRC-8      */
#define LINK_CRC8_POLY     0x07U   /* x^8 + x^2 + x + 1                      */
#define LINK_CRC8_INIT     0x00U

_Static_assert(LINK_FRAME_SIZE == (2U + RADIO_PAYLOAD_SIZE), "frame = start + payload + CRC");

/** CRC-8 (poly 0x07, init 0x00) of len bytes. Check value: "123456789" -> 0xF4. */
uint8_t Link_Crc8(const uint8_t *data, uint8_t len);

/** Wrap one packet in a frame: out[0..4] = 0xA5, seq, cmd, speed, CRC-8. */
void LinkFrame_Encode(const RadioPacket_t *pkt, uint8_t out[LINK_FRAME_SIZE]);

/* ---- Decoder: one byte at a time ----------------------------------------- */

/** Decoder state and counters. Owned by one task (no sharing with an ISR). */
typedef struct {
    uint8_t  buf[LINK_FRAME_SIZE];   /* bytes of the frame being collected   */
    uint8_t  len;                    /* how many are in buf (0-4)            */
    uint32_t frames_ok;              /* frames accepted                      */
    uint32_t frames_bad;             /* 5-byte windows rejected (CRC or cmd) */
    uint32_t bytes_skipped;          /* bytes dropped while hunting for 0xA5 */
} LinkDecoder_t;

void LinkDecoder_Reset(LinkDecoder_t *d);

/**
 * Feed one received byte. Returns true (and fills *out) when it completes a
 * valid frame: start byte 0xA5, matching CRC-8 and cmd < CMD_COUNT.
 * speed is not checked here; the receiver still runs Packet_Decode().
 * A frame may arrive split over any number of calls.
 */
bool LinkDecoder_Push(LinkDecoder_t *d, uint8_t byte, RadioPacket_t *out);

/* ---- Byte ring buffer (UART receive ISR -> Receive_Task) ------------------ */

#define LINK_RING_SIZE     64U     /* bytes; power of 2. ~12 frames, >0.5 s of heartbeats */
_Static_assert((LINK_RING_SIZE & (LINK_RING_SIZE - 1U)) == 0U, "ring size must be a power of 2");

/**
 * Single producer (the UART RX ISR) / single consumer (Receive_Task).
 * head and dropped are written only by the producer, tail only by the
 * consumer, so no lock is needed (Lec 5: one writer per shared variable,
 * volatile, 32 bits). head and tail count bytes for ever; the index is the
 * count modulo LINK_RING_SIZE, and unsigned subtraction handles wrap-around.
 */
typedef struct {
    uint8_t           data[LINK_RING_SIZE];
    volatile uint32_t head;      /* bytes written (producer only)          */
    volatile uint32_t tail;      /* bytes read (consumer only)             */
    volatile uint32_t dropped;   /* bytes lost because the ring was full   */
} LinkRing_t;

void LinkRing_Reset(LinkRing_t *r);

/** Producer side (ISR). False, and the byte is counted as dropped, if full. */
bool LinkRing_Put(LinkRing_t *r, uint8_t byte);

/** Consumer side (task). False if empty. */
bool LinkRing_Get(LinkRing_t *r, uint8_t *byte);

#endif /* LINK_FRAME_H */
