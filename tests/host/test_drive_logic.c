/**
 * Host unit tests for jarvis-car/Core/Src/drive_logic.c.
 * Run on a PC (not the STM32):   sh tests/host/run_tests.sh
 * Every safety rule of the robot's drive is checked here.
 */
#include <stdio.h>
#include <stdint.h>
#include "drive_logic.h"
#include "app_config.h"
#include "protocol.h"

static int g_fail = 0, g_pass = 0;

#define CHECK(cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

static int is_safe(DriveOutputs_t o)
{
    return o.dir == DRIVE_STOP && o.duty_pct == 0U && o.servo_us == SERVO_CENTER_US;
}

static void test_commands_with_link_and_no_obstacle(void)
{
    DriveOutputs_t o;
    o = Drive_Compute(CMD_FORWARD, true, false, 60U);
    CHECK(o.dir == DRIVE_FORWARD && o.duty_pct == 60U && o.servo_us == SERVO_CENTER_US && !o.blocked);
    o = Drive_Compute(CMD_BACKWARD, true, false, 60U);
    CHECK(o.dir == DRIVE_BACKWARD && o.duty_pct == 60U && o.servo_us == SERVO_CENTER_US);
    o = Drive_Compute(CMD_LEFT, true, false, 60U);
    CHECK(o.dir == DRIVE_FORWARD && o.servo_us == SERVO_LEFT_US);
    o = Drive_Compute(CMD_RIGHT, true, false, 60U);
    CHECK(o.dir == DRIVE_FORWARD && o.servo_us == SERVO_RIGHT_US);
    o = Drive_Compute(CMD_STOP, true, false, 60U);
    CHECK(is_safe(o) && !o.blocked);
}

static void test_link_loss_always_safe(void)
{
    for (uint8_t c = 0U; c < (uint8_t)CMD_COUNT; c++) {
        CHECK(is_safe(Drive_Compute(c, false, false, 60U)));
        CHECK(is_safe(Drive_Compute(c, false, true, 60U)));
    }
}

static void test_obstacle_rule(void)
{
    DriveOutputs_t o;
    o = Drive_Compute(CMD_FORWARD, true, true, 60U);  CHECK(is_safe(o) && o.blocked);
    o = Drive_Compute(CMD_LEFT,    true, true, 60U);  CHECK(is_safe(o) && o.blocked);
    o = Drive_Compute(CMD_RIGHT,   true, true, 60U);  CHECK(is_safe(o) && o.blocked);
    o = Drive_Compute(CMD_BACKWARD, true, true, 60U); /* escape route stays open */
    CHECK(o.dir == DRIVE_BACKWARD && o.servo_us == SERVO_CENTER_US && !o.blocked);
    o = Drive_Compute(CMD_STOP, true, true, 60U);     CHECK(is_safe(o) && !o.blocked);
}

static void test_invalid_input(void)
{
    CHECK(is_safe(Drive_Compute((uint8_t)CMD_COUNT, true, false, 60U)));
    CHECK(is_safe(Drive_Compute(0xFFU, true, false, 60U)));
    DriveOutputs_t o = Drive_Compute(CMD_FORWARD, true, false, 250U);   /* duty clamped */
    CHECK(o.duty_pct == 100U);
    o = Drive_Compute(CMD_FORWARD, true, false, 0U);                   /* 0 % = stopped */
    CHECK(o.dir == DRIVE_STOP && o.duty_pct == 0U);
}

static void test_servo_clamp(void)
{
    CHECK(Drive_ClampServoUS(0U) == SERVO_MIN_US);
    CHECK(Drive_ClampServoUS((uint16_t)(SERVO_MIN_US - 1U)) == SERVO_MIN_US);
    CHECK(Drive_ClampServoUS((uint16_t)(SERVO_MAX_US + 1U)) == SERVO_MAX_US);
    CHECK(Drive_ClampServoUS((uint16_t)SERVO_MIN_US) == SERVO_MIN_US);
    CHECK(Drive_ClampServoUS((uint16_t)SERVO_MAX_US) == SERVO_MAX_US);
    CHECK(SERVO_LEFT_US < SERVO_CENTER_US && SERVO_CENTER_US < SERVO_RIGHT_US);
    CHECK(Drive_ClampServoUS(65535U) == SERVO_MAX_US);
    CHECK(Drive_ClampServoUS(SERVO_CENTER_US) == SERVO_CENTER_US);
    for (uint8_t c = 0U; c < (uint8_t)CMD_COUNT; c++) {
        DriveOutputs_t o = Drive_Compute(c, true, false, 60U);
        CHECK(o.servo_us >= SERVO_MIN_US && o.servo_us <= SERVO_MAX_US);
    }
}

static void test_link_timeout_and_wraparound(void)
{
    CHECK(Drive_LinkOk(1000U, 1000U, LINK_TIMEOUT_MS));
    CHECK(Drive_LinkOk(1300U, 1000U, LINK_TIMEOUT_MS));        /* exactly 300 ms: still ok */
    CHECK(!Drive_LinkOk(1301U, 1000U, LINK_TIMEOUT_MS));       /* 301 ms: lost             */
    /* tick counter wraps from 0xFFFFFFFF to 0 */
    CHECK(Drive_LinkOk(100U, 0xFFFFFFF0U, LINK_TIMEOUT_MS));   /* 16 + 100 = 116 ms: ok    */
    CHECK(!Drive_LinkOk(400U, 0xFFFFFFF0U, LINK_TIMEOUT_MS));  /* 16 + 400 = 416 ms: lost  */
}

static void test_obstacle_hysteresis(void)
{
    const uint32_t set = OBSTACLE_SET_CM, clr = OBSTACLE_CLEAR_CM, mid = (set + clr) / 2U;
    CHECK(Drive_ObstacleUpdate(false, set - 1U) == true);    /* below SET: set           */
    CHECK(Drive_ObstacleUpdate(false, set) == false);        /* band, was clear: stays   */
    CHECK(Drive_ObstacleUpdate(true, mid) == true);          /* band, was set: stays     */
    CHECK(Drive_ObstacleUpdate(true, clr) == true);          /* CLEAR is still the band  */
    CHECK(Drive_ObstacleUpdate(true, clr + 1U) == false);    /* above CLEAR: clear       */
    CHECK(set == 40U && clr == 50U);                         /* D-051 values             */
    CHECK(Drive_ObstacleUpdate(true, UINT32_MAX) == false); /* no echo = clear      */
}

int main(void)
{
    test_commands_with_link_and_no_obstacle();
    test_link_loss_always_safe();
    test_obstacle_rule();
    test_invalid_input();
    test_servo_clamp();
    test_link_timeout_and_wraparound();
    test_obstacle_hysteresis();
    printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
