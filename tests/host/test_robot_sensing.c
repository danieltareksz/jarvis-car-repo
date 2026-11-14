/**
 * Host unit tests for the robot's sensing logic:
 *   jarvis-car/Core/Src/echo_logic.c    (HC-SR04 width -> cm)
 *   jarvis-car/Core/Src/packet_logic.c  (radio payload validation)
 * plus the echo -> obstacle chain through Drive_ObstacleUpdate().
 * Run on a PC (not the STM32):   sh tests/host/run_tests.sh
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "app_config.h"
#include "protocol.h"
#include "echo_logic.h"
#include "packet_logic.h"
#include "drive_logic.h"

static int g_fail = 0, g_pass = 0;

#define CHECK(cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

/* width in us for a distance in cm */
#define US_FOR_CM(cm) ((uint32_t)(cm) * ECHO_US_PER_CM)

static void test_echo_width_to_cm(void)
{
    CHECK(Echo_WidthToCm(true, 0U) == 0U);
    CHECK(Echo_WidthToCm(true, 57U) == 0U);                /* rounds down          */
    CHECK(Echo_WidthToCm(true, 58U) == 1U);
    CHECK(Echo_WidthToCm(true, US_FOR_CM(20)) == 20U);
    CHECK(Echo_WidthToCm(true, US_FOR_CM(20) - 1U) == 19U);
    CHECK(Echo_WidthToCm(true, 1160U) == 20U);             /* 1160 / 58 = 20        */
    CHECK(Echo_WidthToCm(true, ECHO_MAX_US - 1U) == (ECHO_MAX_US - 1U) / ECHO_US_PER_CM);
}

static void test_echo_no_echo_is_clear(void)
{
    CHECK(Echo_WidthToCm(false, 0U) == ECHO_DISTANCE_CLEAR);        /* no echo           */
    CHECK(Echo_WidthToCm(false, 500U) == ECHO_DISTANCE_CLEAR);      /* stale width ignored */
    CHECK(Echo_WidthToCm(true, ECHO_MAX_US) == ECHO_DISTANCE_CLEAR); /* 38 ms: out of range */
    CHECK(Echo_WidthToCm(true, ECHO_MAX_US + 1U) == ECHO_DISTANCE_CLEAR);
    CHECK(Echo_WidthToCm(true, UINT32_MAX) == ECHO_DISTANCE_CLEAR);
    CHECK(ECHO_DISTANCE_CLEAR == UINT32_MAX);
}

static void test_echo_to_obstacle_chain(void)
{
    bool obst = false;
    obst = Drive_ObstacleUpdate(obst, Echo_WidthToCm(true, US_FOR_CM(50)));  CHECK(!obst);
    obst = Drive_ObstacleUpdate(obst, Echo_WidthToCm(true, US_FOR_CM(19)));  CHECK(obst);
    obst = Drive_ObstacleUpdate(obst, Echo_WidthToCm(true, US_FOR_CM(23)));  CHECK(obst);  /* band */
    obst = Drive_ObstacleUpdate(obst, Echo_WidthToCm(false, 0U));            CHECK(!obst); /* no echo */
    obst = Drive_ObstacleUpdate(obst, Echo_WidthToCm(true, US_FOR_CM(10)));  CHECK(obst);
    obst = Drive_ObstacleUpdate(obst, Echo_WidthToCm(true, ECHO_MAX_US));    CHECK(!obst); /* 38 ms */
}

static void test_packet_valid(void)
{
    RadioPacket_t p;
    for (uint8_t c = 0U; c < (uint8_t)CMD_COUNT; c++) {
        uint8_t raw[3] = { 7U, c, 60U };
        memset(&p, 0, sizeof(p));
        CHECK(Packet_Decode(raw, 3U, &p));
        CHECK(p.seq == 7U && p.cmd == c && p.speed == 60U);
    }
    uint8_t edge[3] = { 255U, (uint8_t)CMD_FORWARD, (uint8_t)RADIO_SPEED_MAX_PCT };
    CHECK(Packet_Decode(edge, 3U, &p) && p.speed == 100U && p.seq == 255U);
    uint8_t zero[3] = { 0U, (uint8_t)CMD_STOP, 0U };
    CHECK(Packet_Decode(zero, 3U, &p) && p.speed == 0U);
    CHECK(RADIO_PAYLOAD_SIZE == 3U);
}

static void test_packet_invalid(void)
{
    RadioPacket_t p = { .seq = 1U, .cmd = (uint8_t)CMD_LEFT, .speed = 42U };
    const RadioPacket_t before = p;
    uint8_t bad_cmd[3]   = { 1U, (uint8_t)CMD_COUNT, 60U };
    uint8_t bad_cmd2[3]  = { 1U, 0xFFU, 60U };
    uint8_t bad_speed[3] = { 1U, (uint8_t)CMD_FORWARD, 101U };
    uint8_t ok[3]        = { 1U, (uint8_t)CMD_FORWARD, 60U };

    CHECK(!Packet_Decode(bad_cmd, 3U, &p));
    CHECK(!Packet_Decode(bad_cmd2, 3U, &p));
    CHECK(!Packet_Decode(bad_speed, 3U, &p));
    CHECK(!Packet_Decode(ok, 2U, &p));            /* too short */
    CHECK(!Packet_Decode(ok, 4U, &p));            /* too long  */
    CHECK(!Packet_Decode(ok, 0U, &p));
    CHECK(!Packet_Decode(NULL, 3U, &p));
    CHECK(!Packet_Decode(ok, 3U, NULL));
    CHECK(memcmp(&p, &before, sizeof(p)) == 0);   /* untouched on failure */
}

static void test_bad_packet_never_moves_the_robot(void)
{
    /* A decoded packet feeds Drive_Compute; a rejected one is dropped, so the
     * last good command (or the link timeout) decides. Check that a raw
     * invalid cmd would also be refused by Drive_Compute on its own. */
    DriveOutputs_t o = Drive_Compute((uint8_t)CMD_COUNT, true, false, 60U);
    CHECK(o.dir == DRIVE_STOP && o.duty_pct == 0U && o.servo_us == SERVO_CENTER_US);
}

int main(void)
{
    test_echo_width_to_cm();
    test_echo_no_echo_is_clear();
    test_echo_to_obstacle_chain();
    test_packet_valid();
    test_packet_invalid();
    test_bad_packet_never_moves_the_robot();
    printf("robot sensing: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
