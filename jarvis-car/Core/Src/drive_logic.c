/**
 * @file    drive_logic.c
 * @brief   Pure decision logic for the robot's drive and steering.
 *          See drive_logic.h for the rules. No HAL or RTOS calls here.
 */
#include "drive_logic.h"
#include "app_config.h"
#include "protocol.h"

DriveOutputs_t Drive_SafeOutputs(void)
{
    DriveOutputs_t out = {
        .dir = DRIVE_STOP,
        .duty_pct = 0U,
        .servo_us = SERVO_CENTER_US,
        .blocked = false
    };
    return out;
}

uint16_t Drive_ClampServoUS(uint16_t us)
{
    if (us < SERVO_MIN_US) {
        return (uint16_t)SERVO_MIN_US;
    }
    if (us > SERVO_MAX_US) {
        return (uint16_t)SERVO_MAX_US;
    }
    return us;
}

DriveOutputs_t Drive_Compute(uint8_t cmd, bool link_ok, bool obstacle, uint8_t duty_pct)
{
    DriveOutputs_t out = Drive_SafeOutputs();

    if (!link_ok || !Command_IsValid(cmd) || (cmd == (uint8_t)CMD_STOP)) {
        return out;                              /* stop, servo centred */
    }

    /* FORWARD, LEFT and RIGHT all move the car forward, so the obstacle
     * rule refuses all three. BACKWARD stays allowed as the escape route. */
    if (obstacle && (cmd != (uint8_t)CMD_BACKWARD)) {
        out.blocked = true;
        return out;
    }

    if (duty_pct > DRIVE_DUTY_MAX_PCT) {
        duty_pct = DRIVE_DUTY_MAX_PCT;
    }
    out.duty_pct = duty_pct;

    switch ((Command_t)cmd) {
    case CMD_FORWARD:
        out.dir = DRIVE_FORWARD;
        out.servo_us = SERVO_CENTER_US;
        break;
    case CMD_BACKWARD:
        out.dir = DRIVE_BACKWARD;
        out.servo_us = SERVO_CENTER_US;
        break;
    case CMD_LEFT:
        out.dir = DRIVE_FORWARD;
        out.servo_us = SERVO_LEFT_US;
        break;
    case CMD_RIGHT:
        out.dir = DRIVE_FORWARD;
        out.servo_us = SERVO_RIGHT_US;
        break;
    default:                                     /* not reachable: checked above */
        return Drive_SafeOutputs();
    }

    if (out.duty_pct == 0U) {
        out.dir = DRIVE_STOP;                    /* 0 % means stopped, keep it consistent */
    }
    out.servo_us = Drive_ClampServoUS(out.servo_us);
    return out;
}

bool Drive_LinkOk(uint32_t now_ms, uint32_t last_rx_ms, uint32_t timeout_ms)
{
    return (uint32_t)(now_ms - last_rx_ms) <= timeout_ms;
}

bool Drive_ObstacleUpdate(bool was_obstacle, uint32_t distance_cm)
{
    if (distance_cm < OBSTACLE_SET_CM) {
        return true;
    }
    if (distance_cm > OBSTACLE_CLEAR_CM) {
        return false;
    }
    return was_obstacle;                         /* inside the band: no change */
}
