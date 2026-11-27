/**
 * Host unit tests for link_frame.c (XBee link framing and the receive ring):
 *   jarvis-car/Core/Src/link_frame.c  (identical copy in jarvis-glove)
 * Run on a PC (not the STM32):   sh tests/host/run_tests.sh
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "protocol.h"
#include "link_frame.h"
#include "packet_logic.h"

static int g_fail = 0, g_pass = 0;

#define CHECK(cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

#define MAX_OUT 64

/* Feed n bytes; store every decoded packet in out[]. Returns how many. */
static int feed(LinkDecoder_t *d, const uint8_t *bytes, int n, RadioPacket_t *out)
{
    int got = 0;
    for (int i = 0; i < n; i++) {
        RadioPacket_t p;
        if (LinkDecoder_Push(d, bytes[i], &p)) {
            if (got < MAX_OUT) {
                out[got] = p;
            }
            got++;
        }
    }
    return got;
}

static RadioPacket_t pkt(uint8_t seq, uint8_t cmd, uint8_t speed)
{
    RadioPacket_t p = { .seq = seq, .cmd = cmd, .speed = speed };
    return p;
}

static int same(RadioPacket_t a, RadioPacket_t b)
{
    return a.seq == b.seq && a.cmd == b.cmd && a.speed == b.speed;
}

static void test_crc8(void)
{
    const uint8_t check[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    CHECK(Link_Crc8(check, (uint8_t)sizeof(check)) == 0xF4U);   /* standard CRC-8 check value */
    CHECK(Link_Crc8(check, 0U) == LINK_CRC8_INIT);
    CHECK(Link_Crc8(NULL, 3U) == LINK_CRC8_INIT);
    const uint8_t one[] = { 0x01U };
    CHECK(Link_Crc8(one, 1U) == 0x07U);                          /* = the polynomial */
}

static void test_encode_layout(void)
{
    uint8_t f[LINK_FRAME_SIZE];
    RadioPacket_t p = pkt(7U, (uint8_t)CMD_LEFT, 60U);
    LinkFrame_Encode(&p, f);
    CHECK(f[0] == LINK_FRAME_START);
    CHECK(f[1] == 7U && f[2] == (uint8_t)CMD_LEFT && f[3] == 60U);
    CHECK(f[4] == Link_Crc8(&f[1], 3U));
    CHECK(LINK_FRAME_SIZE == 5U);
}

static void test_round_trip_every_command(void)
{
    const uint8_t seqs[] = { 0U, 1U, 0x7FU, 0xA5U, 0xFFU };
    const uint8_t speeds[] = { 0U, 60U, 100U, 0xA5U };
    for (uint8_t c = 0U; c < (uint8_t)CMD_COUNT; c++) {
        for (unsigned s = 0U; s < sizeof(seqs); s++) {
            for (unsigned v = 0U; v < sizeof(speeds); v++) {
                LinkDecoder_t d;
                LinkDecoder_Reset(&d);
                uint8_t f[LINK_FRAME_SIZE];
                RadioPacket_t in = pkt(seqs[s], c, speeds[v]), out[MAX_OUT];
                LinkFrame_Encode(&in, f);
                CHECK(feed(&d, f, LINK_FRAME_SIZE, out) == 1 && same(out[0], in));
                CHECK(d.len == 0U && d.frames_ok == 1U && d.frames_bad == 0U);
            }
        }
    }
}

static void test_resync_after_garbage(void)
{
    LinkDecoder_t d;
    LinkDecoder_Reset(&d);
    uint8_t stream[32];
    int n = 0;
    const uint8_t junk[] = { 0x00U, 0x13U, 0xFFU, 0xA5U, 0x42U, 0xA5U, 0xA5U, 0x99U };  /* includes stray 0xA5s */
    memcpy(&stream[n], junk, sizeof(junk));
    n += (int)sizeof(junk);
    RadioPacket_t in = pkt(3U, (uint8_t)CMD_FORWARD, 60U), out[MAX_OUT];
    LinkFrame_Encode(&in, &stream[n]);
    n += LINK_FRAME_SIZE;
    CHECK(feed(&d, stream, n, out) == 1 && same(out[0], in));
    CHECK(d.bytes_skipped >= 3U);

    /* pure noise with no start byte never produces a packet */
    LinkDecoder_Reset(&d);
    int got = 0;
    for (unsigned i = 0U; i < 1000U; i++) {
        RadioPacket_t p;
        uint8_t b = (uint8_t)((i * 37U) & 0xFFU);
        if (b == LINK_FRAME_START) { b = 0x00U; }
        got += LinkDecoder_Push(&d, b, &p) ? 1 : 0;
    }
    CHECK(got == 0 && d.len == 0U);
}

static void test_start_byte_inside_payload(void)
{
    /* seq, cmd-free fields and speed equal to the start byte */
    LinkDecoder_t d;
    LinkDecoder_Reset(&d);
    uint8_t f[LINK_FRAME_SIZE];
    RadioPacket_t in = pkt(0xA5U, (uint8_t)CMD_RIGHT, 0xA5U), out[MAX_OUT];
    LinkFrame_Encode(&in, f);
    CHECK(feed(&d, f, LINK_FRAME_SIZE, out) == 1 && same(out[0], in));

    /* a frame whose CRC byte itself is 0xA5 */
    int found = 0;
    for (unsigned s = 0U; s < 256U && !found; s++) {
        RadioPacket_t p = pkt((uint8_t)s, (uint8_t)CMD_STOP, 0U);
        LinkFrame_Encode(&p, f);
        if (f[4] == LINK_FRAME_START) {
            found = 1;
            LinkDecoder_Reset(&d);
            CHECK(feed(&d, f, LINK_FRAME_SIZE, out) == 1 && same(out[0], p));
            /* and the very next frame still decodes (the 0xA5 CRC was consumed) */
            RadioPacket_t q = pkt(9U, (uint8_t)CMD_BACKWARD, 60U);
            uint8_t g[LINK_FRAME_SIZE];
            LinkFrame_Encode(&q, g);
            CHECK(feed(&d, g, LINK_FRAME_SIZE, out) == 1 && same(out[0], q));
        }
    }
    CHECK(found);
}

static void test_bad_checksum(void)
{
    LinkDecoder_t d;
    LinkDecoder_Reset(&d);
    uint8_t f[LINK_FRAME_SIZE];
    RadioPacket_t in = pkt(1U, (uint8_t)CMD_FORWARD, 60U), out[MAX_OUT];
    LinkFrame_Encode(&in, f);
    f[4] ^= 0x01U;
    CHECK(feed(&d, f, LINK_FRAME_SIZE, out) == 0 && d.frames_bad == 1U);
    /* the stream recovers on the next good frame */
    LinkFrame_Encode(&in, f);
    CHECK(feed(&d, f, LINK_FRAME_SIZE, out) == 1 && same(out[0], in));
}

static void test_no_single_bit_error_accepted(void)
{
    /* Flip every bit of the payload and CRC of many frames: CRC-8 must catch
     * all of them, so a corrupted frame is never taken as a different command. */
    int accepted_wrong = 0, total = 0;
    for (uint8_t c = 0U; c < (uint8_t)CMD_COUNT; c++) {
        for (unsigned s = 0U; s < 256U; s += 17U) {
            RadioPacket_t in = pkt((uint8_t)s, c, 60U);
            uint8_t f[LINK_FRAME_SIZE];
            LinkFrame_Encode(&in, f);
            for (unsigned pos = 1U; pos < LINK_FRAME_SIZE; pos++) {
                for (unsigned bit = 0U; bit < 8U; bit++) {
                    uint8_t g[LINK_FRAME_SIZE];
                    memcpy(g, f, sizeof(g));
                    g[pos] ^= (uint8_t)(1U << bit);
                    LinkDecoder_t d;
                    LinkDecoder_Reset(&d);
                    RadioPacket_t out[MAX_OUT];
                    total++;
                    if (feed(&d, g, LINK_FRAME_SIZE, out) != 0) {
                        accepted_wrong++;
                    }
                }
            }
        }
    }
    CHECK(total > 0 && accepted_wrong == 0);
}

static void test_invalid_cmd(void)
{
    LinkDecoder_t d;
    LinkDecoder_Reset(&d);
    uint8_t f[LINK_FRAME_SIZE];
    RadioPacket_t bad = pkt(1U, (uint8_t)CMD_COUNT, 60U), out[MAX_OUT];   /* correct CRC, bad cmd */
    LinkFrame_Encode(&bad, f);
    CHECK(feed(&d, f, LINK_FRAME_SIZE, out) == 0 && d.frames_bad == 1U);
    bad.cmd = 0xFFU;
    LinkFrame_Encode(&bad, f);
    CHECK(feed(&d, f, LINK_FRAME_SIZE, out) == 0 && d.frames_bad == 2U);
}

static void test_split_across_calls(void)
{
    uint8_t f[LINK_FRAME_SIZE];
    RadioPacket_t in = pkt(42U, (uint8_t)CMD_BACKWARD, 60U), out[MAX_OUT];
    LinkFrame_Encode(&in, f);
    /* every split point: first part, then the rest in a separate call */
    for (int cut = 1; cut < (int)LINK_FRAME_SIZE; cut++) {
        LinkDecoder_t d;
        LinkDecoder_Reset(&d);
        CHECK(feed(&d, f, cut, out) == 0);
        CHECK(feed(&d, &f[cut], (int)LINK_FRAME_SIZE - cut, out) == 1 && same(out[0], in));
    }
    /* one byte per call: only the last one completes the frame */
    LinkDecoder_t d;
    LinkDecoder_Reset(&d);
    for (unsigned i = 0U; i < LINK_FRAME_SIZE; i++) {
        RadioPacket_t p;
        bool done = LinkDecoder_Push(&d, f[i], &p);
        CHECK(done == (i == LINK_FRAME_SIZE - 1U));
        if (done) { CHECK(same(p, in)); }
    }
}

static void test_back_to_back(void)
{
    LinkDecoder_t d;
    LinkDecoder_Reset(&d);
    uint8_t stream[20 * LINK_FRAME_SIZE];
    RadioPacket_t in[20], out[MAX_OUT];
    for (unsigned i = 0U; i < 20U; i++) {
        in[i] = pkt((uint8_t)i, (uint8_t)(i % CMD_COUNT), 60U);
        LinkFrame_Encode(&in[i], &stream[i * LINK_FRAME_SIZE]);
    }
    CHECK(feed(&d, stream, (int)sizeof(stream), out) == 20);
    int in_order = 1;
    for (unsigned i = 0U; i < 20U; i++) {
        in_order = in_order && same(out[i], in[i]);
    }
    CHECK(in_order && d.frames_ok == 20U && d.frames_bad == 0U && d.bytes_skipped == 0U);
}

static void test_lost_byte_then_next_frame(void)
{
    /* a frame missing its last two bytes (radio dropout), then a full frame */
    LinkDecoder_t d;
    LinkDecoder_Reset(&d);
    uint8_t a[LINK_FRAME_SIZE], b[LINK_FRAME_SIZE];
    RadioPacket_t pa = pkt(1U, (uint8_t)CMD_FORWARD, 60U), pb = pkt(2U, (uint8_t)CMD_STOP, 60U), out[MAX_OUT];
    LinkFrame_Encode(&pa, a);
    LinkFrame_Encode(&pb, b);
    CHECK(feed(&d, a, 3, out) == 0);
    CHECK(feed(&d, b, LINK_FRAME_SIZE, out) == 1 && same(out[0], pb));
}

static void test_same_path_as_nrf(void)
{
    /* decoded payload goes through Packet_Decode like an nRF payload */
    LinkDecoder_t d;
    LinkDecoder_Reset(&d);
    uint8_t f[LINK_FRAME_SIZE];
    RadioPacket_t in = pkt(5U, (uint8_t)CMD_LEFT, 60U), out[MAX_OUT], chk;
    LinkFrame_Encode(&in, f);
    CHECK(feed(&d, f, LINK_FRAME_SIZE, out) == 1);
    uint8_t raw[RADIO_PAYLOAD_SIZE] = { out[0].seq, out[0].cmd, out[0].speed };
    CHECK(Packet_Decode(raw, RADIO_PAYLOAD_SIZE, &chk) && same(chk, in));
    /* speed > 100 passes the frame check but Packet_Decode drops it */
    RadioPacket_t fast = pkt(6U, (uint8_t)CMD_FORWARD, 101U);
    LinkFrame_Encode(&fast, f);
    CHECK(feed(&d, f, LINK_FRAME_SIZE, out) == 1);
    uint8_t raw2[RADIO_PAYLOAD_SIZE] = { out[0].seq, out[0].cmd, out[0].speed };
    CHECK(!Packet_Decode(raw2, RADIO_PAYLOAD_SIZE, &chk));
}

static void test_null_args(void)
{
    LinkDecoder_t d;
    LinkDecoder_Reset(&d);
    RadioPacket_t p;
    CHECK(!LinkDecoder_Push(NULL, LINK_FRAME_START, &p));
    CHECK(!LinkDecoder_Push(&d, LINK_FRAME_START, NULL));
    LinkFrame_Encode(NULL, NULL);                    /* must not crash */
    LinkDecoder_Reset(NULL);
    CHECK(!LinkRing_Put(NULL, 0U));
    uint8_t b;
    CHECK(!LinkRing_Get(NULL, &b));
}

static void test_ring(void)
{
    LinkRing_t r;
    LinkRing_Reset(&r);
    uint8_t b = 0U;
    CHECK(!LinkRing_Get(&r, &b));                    /* empty */
    for (unsigned i = 0U; i < LINK_RING_SIZE; i++) {
        CHECK(LinkRing_Put(&r, (uint8_t)i));
    }
    CHECK(!LinkRing_Put(&r, 0xEEU) && r.dropped == 1U);   /* full: new byte dropped */
    int fifo = 1;
    for (unsigned i = 0U; i < LINK_RING_SIZE; i++) {
        fifo = fifo && LinkRing_Get(&r, &b) && (b == (uint8_t)i);
    }
    CHECK(fifo && !LinkRing_Get(&r, &b));

    /* counters wrapping past UINT32_MAX keep working (unsigned subtraction) */
    r.head = 0xFFFFFFF0U;
    r.tail = 0xFFFFFFF0U;
    int ok = 1;
    for (unsigned i = 0U; i < 100U; i++) {
        ok = ok && LinkRing_Put(&r, (uint8_t)(i + 1U));
        ok = ok && LinkRing_Get(&r, &b) && (b == (uint8_t)(i + 1U));
    }
    CHECK(ok && r.head < 0x100U && r.head == r.tail);
}

static void test_ring_into_decoder(void)
{
    /* the car's path: ISR puts bytes, Receive_Task drains them into the decoder */
    LinkRing_t r;
    LinkDecoder_t d;
    LinkRing_Reset(&r);
    LinkDecoder_Reset(&d);
    int got = 0, ok = 1;
    for (unsigned round = 0U; round < 50U; round++) {
        RadioPacket_t in = pkt((uint8_t)round, (uint8_t)(round % CMD_COUNT), 60U);
        uint8_t f[LINK_FRAME_SIZE];
        LinkFrame_Encode(&in, f);
        for (unsigned i = 0U; i < LINK_FRAME_SIZE; i++) {
            (void)LinkRing_Put(&r, f[i]);
        }
        uint8_t b;
        RadioPacket_t p;
        while (LinkRing_Get(&r, &b)) {
            if (LinkDecoder_Push(&d, b, &p)) {
                got++;
                ok = ok && same(p, in);
            }
        }
    }
    CHECK(got == 50 && ok && r.dropped == 0U);
}

int main(void)
{
    test_crc8();
    test_encode_layout();
    test_round_trip_every_command();
    test_resync_after_garbage();
    test_start_byte_inside_payload();
    test_bad_checksum();
    test_no_single_bit_error_accepted();
    test_invalid_cmd();
    test_split_across_calls();
    test_back_to_back();
    test_lost_byte_then_next_frame();
    test_same_path_as_nrf();
    test_null_args();
    test_ring();
    test_ring_into_decoder();
    printf("link frame: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
