/**
 * @file    drive_logic.h
 * @brief   Pure decision logic for the robot's drive and steering.
 *
 * No HAL, no RTOS: these functions only turn inputs into the outputs the
 * hardware should show, so every safety rule can be unit-tested on a PC
 * (see tests/host/run_tests.sh). Motor_Task calls Drive_Compute() and hands the result
 * to Actuators_Apply().
 */
#ifndef DRIVE_LOGIC_H
#define DRIVE_LOGIC_H

#include <stdint.h>
#include <stdbool.h>

/** Direction of the rear drive motor. */
typedef enum {
    DRIVE_STOP = 0,
    DRIVE_FORWARD,
    DRIVE_BACKWARD
} DriveDir_t;

/** What the actuators should do right now. */
typedef struct {
    DriveDir_t dir;       /* IN1/IN2 pattern                              */
    uint8_t    duty_pct;  /* ENA PWM duty, 0-100 (0 whenever dir = STOP)  */
    uint16_t   servo_us;  /* steering pulse, always inside the limits     */
    bool       blocked;   /* true if the obstacle rule refused the command */
} DriveOutputs_t;

/**
 * Turn the current command into actuator outputs.
 * Rules (project spec F3, F5, F6, F10):
 *  - link lost or an invalid command      -> stop, servo centred
 *  - STOP                                 -> stop, servo centred
 *  - obstacle and FORWARD / LEFT / RIGHT  -> stop, servo centred, blocked
 *  - BACKWARD is always allowed (escape route), with the servo straight
 * @param cmd       command byte received (Command_t)
 * @param link_ok   false once LINK_TIMEOUT_MS passed without a valid packet
 * @param obstacle  state of OBSTACLE_EVENT
 * @param duty_pct  requested drive duty, clamped to 0-100
 */
DriveOutputs_t Drive_Compute(uint8_t cmd, bool link_ok, bool obstacle, uint8_t duty_pct);

/** Outputs for the safe state: drive stopped, servo centred. */
DriveOutputs_t Drive_SafeOutputs(void);

/** Clamp a servo pulse to SERVO_MIN_US..SERVO_MAX_US. */
uint16_t Drive_ClampServoUS(uint16_t us);

/**
 * True while the link is alive: fewer than timeout_ms ticks since the last
 * valid packet. Uses unsigned subtraction, so tick wrap-around is safe.
 */
bool Drive_LinkOk(uint32_t now_ms, uint32_t last_rx_ms, uint32_t timeout_ms);

/**
 * Obstacle flag with hysteresis (Lab 2): set below OBSTACLE_SET_CM, clear
 * above OBSTACLE_CLEAR_CM, otherwise keep the previous state.
 * Pass UINT32_MAX when there was no echo (nothing in range = clear).
 */
bool Drive_ObstacleUpdate(bool was_obstacle, uint32_t distance_cm);

#endif /* DRIVE_LOGIC_H */
