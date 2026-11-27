#include "actuators.h"
#include "motor.h"
#include "servo.h"

#ifdef HAL_TIM_MODULE_ENABLED
void Actuators_Init(TIM_HandleTypeDef *htim_drive, uint32_t drive_channel,
                    TIM_HandleTypeDef *htim_servo, uint32_t servo_channel) {
    Motor_Init(htim_drive, drive_channel);
    Servo_Init(htim_servo, servo_channel);
}
#endif

void Actuators_Apply(const DriveOutputs_t *out) {
    if(out == NULL) {
        Actuators_SafeState();
        return;
    }
    Servo_WritePulseUS(out->servo_us);
    Motor_Set(out->dir, out->duty_pct);
}

void Actuators_SafeState(void) {
    Motor_Stop();
    Servo_Center();
}
