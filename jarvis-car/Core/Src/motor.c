/**
 * @file    motor.c
 * @brief   Rear drive motor through L298N channel A.
 *
 *          | dir      | IN1 | IN2 | ENA      |
 *          |----------|-----|-----|----------|
 *          | FORWARD  |  1  |  0  | duty     |
 *          | BACKWARD |  0  |  1  | duty     |
 *          | STOP     |  0  |  0  | 0 %      |
 *
 * If FORWARD drives backwards on the bench, swap OUT1/OUT2 on the L298N
 * (wiring), not these pins. Only Motor_Task may call these functions.
 */
#include "motor.h"
#include "app_config.h"

#ifdef HAL_TIM_MODULE_ENABLED

#if !defined(IN1_Pin) || !defined(IN2_Pin)
#error "Give PC0 / PC1 the user labels IN1 / IN2 in CubeMX (CUBEMX_SETUP.md section B.1)"
#endif

static TIM_HandleTypeDef *s_htim = NULL;
static uint32_t s_channel = 0U;

/* Duty (percent) -> compare value, using the timer's real ARR (999 -> 1 kHz). */
static uint32_t duty_to_compare(uint8_t duty_pct)
{
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(s_htim);
    if (duty_pct > DRIVE_DUTY_MAX_PCT) {
        duty_pct = DRIVE_DUTY_MAX_PCT;
    }
    return ((arr + 1U) * (uint32_t)duty_pct) / 100U;
}

void Motor_Init(TIM_HandleTypeDef *htim, uint32_t channel)
{
    s_htim = htim;
    s_channel = channel;
    HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(s_htim, s_channel, 0U);
    (void)HAL_TIM_PWM_Start(s_htim, s_channel);
}

void Motor_Set(DriveDir_t dir, uint8_t duty_pct)
{
    if (s_htim == NULL) {
        return;                                  /* not initialised yet */
    }
    if ((dir == DRIVE_STOP) || (duty_pct == 0U)) {
        Motor_Stop();
        return;
    }

    /* Drop the duty to 0 while the direction pins change, then apply it. */
    __HAL_TIM_SET_COMPARE(s_htim, s_channel, 0U);
    if (dir == DRIVE_FORWARD) {
        HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_SET);
    } else {                                     /* DRIVE_BACKWARD */
        HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_SET);
    }
    __HAL_TIM_SET_COMPARE(s_htim, s_channel, duty_to_compare(duty_pct));
}

void Motor_Stop(void)
{
    if (s_htim == NULL) {
        return;
    }
    __HAL_TIM_SET_COMPARE(s_htim, s_channel, 0U);
    HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_RESET);
}

#else  /* TIM not enabled yet: apply code-docs/CUBEMX_SETUP.md (TIM3 CH1 on PA6) */
#warning "motor.c compiled out: enable TIM3 and label PC0/PC1 as IN1/IN2 in CubeMX (CUBEMX_SETUP.md section B)"
void Motor_Set(DriveDir_t dir, uint8_t duty_pct) { (void)dir; (void)duty_pct; }
void Motor_Stop(void) { }
#endif
