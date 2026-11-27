#include "motor.h"
#include "app_config.h"

#ifdef HAL_TIM_MODULE_ENABLED

#if !defined(IN1_Pin) || !defined(IN2_Pin)
#error "Give PC0 / PC1 the user labels IN1 / IN2 in CubeMX"
#endif

static TIM_HandleTypeDef *pwm_timer = NULL;
static uint32_t pwm_channel = 0;

static uint32_t dutyToCompare(uint8_t duty_pct) {
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(pwm_timer);
    if(duty_pct > DRIVE_DUTY_MAX_PCT) {duty_pct = DRIVE_DUTY_MAX_PCT;}
    return (arr + 1U) * duty_pct / 100U;
}

void Motor_Init(TIM_HandleTypeDef *htim, uint32_t channel) {
    pwm_timer = htim;
    pwm_channel = channel;
    HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(pwm_timer, pwm_channel, 0U);
    HAL_TIM_PWM_Start(pwm_timer, pwm_channel);
}

void Motor_Set(DriveDir_t dir, uint8_t duty_pct) {
    if(pwm_timer == NULL) {return;}
    if(dir == DRIVE_STOP || duty_pct == 0) {
        Motor_Stop();
        return;
    }

    /* duty stays at 0 while IN1/IN2 change */
    __HAL_TIM_SET_COMPARE(pwm_timer, pwm_channel, 0U);
    if(dir == DRIVE_FORWARD) {
        HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_SET);
    }
    else {
        HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_SET);
    }
    __HAL_TIM_SET_COMPARE(pwm_timer, pwm_channel, dutyToCompare(duty_pct));
}

void Motor_Stop(void) {
    if(pwm_timer == NULL) {return;}
    __HAL_TIM_SET_COMPARE(pwm_timer, pwm_channel, 0U);
    HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_RESET);
}

#else
#warning "motor.c compiled out: enable TIM3 and label PC0/PC1 as IN1/IN2 in CubeMX"
void Motor_Set(DriveDir_t dir, uint8_t duty_pct) {}
void Motor_Stop(void) {}
#endif
