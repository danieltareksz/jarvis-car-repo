#include "servo.h"
#include "app_config.h"
#include "drive_logic.h"

#ifdef HAL_TIM_MODULE_ENABLED

static TIM_HandleTypeDef *pwm_timer = NULL;
static uint32_t pwm_channel = 0;

void Servo_Init(TIM_HandleTypeDef *htim, uint32_t channel) {
    pwm_timer = htim;
    pwm_channel = channel;
    __HAL_TIM_SET_COMPARE(pwm_timer, pwm_channel, SERVO_CENTER_US);
    HAL_TIM_PWM_Start(pwm_timer, pwm_channel);
}

void Servo_WritePulseUS(uint16_t pulse_us) {
    if(pwm_timer == NULL) {return;}
    __HAL_TIM_SET_COMPARE(pwm_timer, pwm_channel, Drive_ClampServoUS(pulse_us));
}

void Servo_Center(void) {Servo_WritePulseUS(SERVO_CENTER_US);}

#else
#warning "servo.c compiled out: enable TIM4 in CubeMX"
void Servo_WritePulseUS(uint16_t pulse_us) {}
void Servo_Center(void) {}
#endif
