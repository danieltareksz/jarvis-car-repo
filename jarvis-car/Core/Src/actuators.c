/**
 * @file    actuators.c
 * @brief   Applies DriveOutputs_t to the drive motor and the steering servo.
 */
#include "actuators.h"
#include "motor.h"
#include "servo.h"

#ifdef HAL_TIM_MODULE_ENABLED
void Actuators_Init(TIM_HandleTypeDef *htim_drive, uint32_t drive_channel,
                    TIM_HandleTypeDef *htim_servo, uint32_t servo_channel)
{
    Motor_Init(htim_drive, drive_channel);   /* starts at 0 %, IN1 = IN2 = 0 */
    Servo_Init(htim_servo, servo_channel);   /* starts centred              */
}
#endif

void Actuators_Apply(const DriveOutputs_t *out)
{
    if (out == NULL) {
        Actuators_SafeState();
        return;
    }
    /* Steer first, then drive, so a turn starts with the wheels already angled. */
    Servo_WritePulseUS(out->servo_us);
    Motor_Set(out->dir, out->duty_pct);
}

void Actuators_SafeState(void)
{
    Motor_Stop();
    Servo_Center();
}
