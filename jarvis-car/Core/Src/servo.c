/**
 * @file    servo.c
 * @brief   Steering servo driver (TIM4 CH1 on PB6, PSC 79 / ARR 19999 -> 50 Hz).
 *
 * The timer counts in 1 us steps, so the compare value equals the pulse
 * width in microseconds. Every pulse goes through Drive_ClampServoUS(), so
 * the servo can never be driven past the configured steering limits.
 */
#include "servo.h"
#include "app_config.h"
#include "drive_logic.h"

#ifdef HAL_TIM_MODULE_ENABLED

static TIM_HandleTypeDef *s_htim = NULL;
static uint32_t s_channel = 0U;

void Servo_Init(TIM_HandleTypeDef *htim, uint32_t channel)
{
    s_htim = htim;
    s_channel = channel;
    __HAL_TIM_SET_COMPARE(s_htim, s_channel, SERVO_CENTER_US);   /* centre before output starts */
    (void)HAL_TIM_PWM_Start(s_htim, s_channel);
}

void Servo_WritePulseUS(uint16_t pulse_us)
{
    if (s_htim == NULL) {
        return;                                  /* not initialised yet */
    }
    __HAL_TIM_SET_COMPARE(s_htim, s_channel, Drive_ClampServoUS(pulse_us));
}

void Servo_Center(void)
{
    Servo_WritePulseUS((uint16_t)SERVO_CENTER_US);
}

#else  /* TIM not enabled yet: apply code-docs/CUBEMX_SETUP.md (TIM4 CH1 on PB6) */
#warning "servo.c compiled out: enable TIM4 in CubeMX (CUBEMX_SETUP.md section B)"
void Servo_WritePulseUS(uint16_t pulse_us) { (void)pulse_us; }
void Servo_Center(void) { }
#endif
