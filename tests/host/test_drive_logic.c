#include <stdio.h>
#include <stdint.h>
#include "drive_logic.h"
#include "app_config.h"
#include "protocol.h"

static int fails = 0, passes = 0;

#define CHECK(cond) do { \
    if(cond) {passes++;} \
    else {fails++; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);} \
} while(0)

static int isSafe(DriveOutputs_t o) {
    return o.dir == DRIVE_STOP && o.duty_pct == 0U && o.servo_us == SERVO_CENTER_US;
}

static void testCommandsWithLinkAndNoObstacle(void) {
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
    CHECK(isSafe(o) && !o.blocked);
}

static void testLinkLossAlwaysSafe(void) {
    for(uint8_t c = 0U; c < (uint8_t)CMD_COUNT; c++) {
        CHECK(isSafe(Drive_Compute(c, false, false, 60U)));
        CHECK(isSafe(Drive_Compute(c, false, true, 60U)));
    }
}

static void testObstacleRule(void) {
    DriveOutputs_t o;
    o = Drive_Compute(CMD_FORWARD, true, true, 60U);
    CHECK(isSafe(o) && o.blocked);
    o = Drive_Compute(CMD_LEFT, true, true, 60U);
    CHECK(isSafe(o) && o.blocked);
    o = Drive_Compute(CMD_RIGHT, true, true, 60U);
    CHECK(isSafe(o) && o.blocked);
    o = Drive_Compute(CMD_BACKWARD, true, true, 60U);
    CHECK(o.dir == DRIVE_BACKWARD && o.servo_us == SERVO_CENTER_US && !o.blocked);
    o = Drive_Compute(CMD_STOP, true, true, 60U);
    CHECK(isSafe(o) && !o.blocked);
}

static void testInvalidInput(void) {
    CHECK(isSafe(Drive_Compute((uint8_t)CMD_COUNT, true, false, 60U)));
    CHECK(isSafe(Drive_Compute(0xFFU, true, false, 60U)));
    DriveOutputs_t o = Drive_Compute(CMD_FORWARD, true, false, 250U);
    CHECK(o.duty_pct == 100U);
    o = Drive_Compute(CMD_FORWARD, true, false, 0U);
    CHECK(o.dir == DRIVE_STOP && o.duty_pct == 0U);
}

static void testServoClamp(void) {
    CHECK(Drive_ClampServoUS(0U) == SERVO_MIN_US);
    CHECK(Drive_ClampServoUS((uint16_t)(SERVO_MIN_US - 1U)) == SERVO_MIN_US);
    CHECK(Drive_ClampServoUS((uint16_t)(SERVO_MAX_US + 1U)) == SERVO_MAX_US);
    CHECK(Drive_ClampServoUS((uint16_t)SERVO_MIN_US) == SERVO_MIN_US);
    CHECK(Drive_ClampServoUS((uint16_t)SERVO_MAX_US) == SERVO_MAX_US);
    CHECK(SERVO_LEFT_US < SERVO_CENTER_US && SERVO_CENTER_US < SERVO_RIGHT_US);
    CHECK(Drive_ClampServoUS(65535U) == SERVO_MAX_US);
    CHECK(Drive_ClampServoUS(SERVO_CENTER_US) == SERVO_CENTER_US);
    for(uint8_t c = 0U; c < (uint8_t)CMD_COUNT; c++) {
        DriveOutputs_t o = Drive_Compute(c, true, false, 60U);
        CHECK(o.servo_us >= SERVO_MIN_US && o.servo_us <= SERVO_MAX_US);
    }
}

static void testLinkTimeoutAndWraparound(void) {
    CHECK(Drive_LinkOk(1000U, 1000U, LINK_TIMEOUT_MS));
    CHECK(Drive_LinkOk(1300U, 1000U, LINK_TIMEOUT_MS));
    CHECK(!Drive_LinkOk(1301U, 1000U, LINK_TIMEOUT_MS));
    CHECK(Drive_LinkOk(100U, 0xFFFFFFF0U, LINK_TIMEOUT_MS));
    CHECK(!Drive_LinkOk(400U, 0xFFFFFFF0U, LINK_TIMEOUT_MS));
}

static void testObstacleHysteresis(void) {
    const uint32_t set = OBSTACLE_SET_CM, clr = OBSTACLE_CLEAR_CM, mid = (set + clr) / 2U;
    CHECK(Drive_ObstacleUpdate(false, set - 1U) == true);
    CHECK(Drive_ObstacleUpdate(false, set) == false);
    CHECK(Drive_ObstacleUpdate(true, mid) == true);
    CHECK(Drive_ObstacleUpdate(true, clr) == true);
    CHECK(Drive_ObstacleUpdate(true, clr + 1U) == false);
    CHECK(set == 40U && clr == 50U);
    CHECK(Drive_ObstacleUpdate(true, UINT32_MAX) == false);
}

int main(void) {
    testCommandsWithLinkAndNoObstacle();
    testLinkLossAlwaysSafe();
    testObstacleRule();
    testInvalidInput();
    testServoClamp();
    testLinkTimeoutAndWraparound();
    testObstacleHysteresis();
    printf("%d passed, %d failed\n", passes, fails);
    return fails == 0 ? 0 : 1;
}
