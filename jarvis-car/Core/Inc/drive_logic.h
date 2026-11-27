#ifndef DRIVE_LOGIC_H
#define DRIVE_LOGIC_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    DRIVE_STOP = 0,
    DRIVE_FORWARD,
    DRIVE_BACKWARD
} DriveDir_t;

typedef struct {
    DriveDir_t dir;
    uint8_t duty_pct;
    uint16_t servo_us;
    bool blocked;
} DriveOutputs_t;

DriveOutputs_t Drive_Compute(uint8_t cmd, bool link_ok, bool obstacle, uint8_t duty_pct);
DriveOutputs_t Drive_SafeOutputs(void);
uint16_t Drive_ClampServoUS(uint16_t us);
bool Drive_LinkOk(uint32_t now_ms, uint32_t last_rx_ms, uint32_t timeout_ms);
bool Drive_ObstacleUpdate(bool was_obstacle, uint32_t distance_cm);

#endif
