#include "drive_logic.h"
#include "app_config.h"
#include "protocol.h"

DriveOutputs_t Drive_SafeOutputs(void) {
    DriveOutputs_t out = {.dir = DRIVE_STOP, .duty_pct = 0, .servo_us = SERVO_CENTER_US, .blocked = false};
    return out;
}

uint16_t Drive_ClampServoUS(uint16_t us) {
    if(us < SERVO_MIN_US) {return SERVO_MIN_US;}
    if(us > SERVO_MAX_US) {return SERVO_MAX_US;}
    return us;
}

static bool movesForward(uint8_t cmd) {return cmd == CMD_FORWARD || cmd == CMD_LEFT || cmd == CMD_RIGHT;}

DriveOutputs_t Drive_Compute(uint8_t cmd, bool link_ok, bool obstacle, uint8_t duty_pct) {
    DriveOutputs_t out = Drive_SafeOutputs();
    if(!link_ok || !Command_IsValid(cmd) || cmd == CMD_STOP) {return out;}
    if(obstacle && movesForward(cmd)) {
        out.blocked = true;
        return out;
    }

    if(duty_pct > DRIVE_DUTY_MAX_PCT) {duty_pct = DRIVE_DUTY_MAX_PCT;}
    out.duty_pct = duty_pct;
    out.dir = (cmd == CMD_BACKWARD) ? DRIVE_BACKWARD : DRIVE_FORWARD;
    if(cmd == CMD_LEFT) {
        out.servo_us = SERVO_LEFT_US;
    }
    else if(cmd == CMD_RIGHT) {
        out.servo_us = SERVO_RIGHT_US;
    }

    if(out.duty_pct == 0) {out.dir = DRIVE_STOP;}
    out.servo_us = Drive_ClampServoUS(out.servo_us);
    return out;
}

bool Drive_LinkOk(uint32_t now_ms, uint32_t last_rx_ms, uint32_t timeout_ms) {
    return now_ms - last_rx_ms <= timeout_ms;
}

bool Drive_ObstacleUpdate(bool was_obstacle, uint32_t distance_cm) {
    if(distance_cm < OBSTACLE_SET_CM) {return true;}
    if(distance_cm > OBSTACLE_CLEAR_CM) {return false;}
    return was_obstacle;
}
