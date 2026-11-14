/**
 * @file    hcsr04.c
 * @brief   HC-SR04 driver (TRIG on US_TRIG / PA1, ECHO on TIM2 CH1 / PA0).
 *
 * Sharing data with the interrupt (Lab 5, Lec 5: "ISRs set flags", single
 * writer, volatile, at most 32 bits):
 *
 *   variable           written by       read by
 *   s_trigger_count    task only        ISR       (+1 for every new trigger)
 *   s_edge_count_id    ISR only         ISR       (which trigger the edges belong to)
 *   s_rise_us          ISR only         ISR
 *   s_rise_seen        ISR only         ISR
 *   s_echo_width_us    ISR only         task
 *   s_done_count       ISR only         task      (trigger whose echo is complete)
 *
 * "Echo ready" means s_done_count == s_trigger_count, so the task never has
 * to clear a flag that the ISR sets: every variable has exactly one writer.
 * The first edge after a trigger is taken as the rising edge, the next one
 * as the falling edge; any further edges are ignored until the next trigger.
 */
#include "hcsr04.h"
#include "app_config.h"
#include "echo_logic.h"

#ifdef HAL_TIM_MODULE_ENABLED

#if !defined(US_TRIG_Pin) || !defined(US_TRIG_GPIO_Port)
#error "Give PA1 the user label US_TRIG in CubeMX (CUBEMX_SETUP.md section B.1)"
#endif

static TIM_HandleTypeDef *s_htim = NULL;
static uint32_t s_channel = 0U;
static HAL_TIM_ActiveChannel s_active_channel = HAL_TIM_ACTIVE_CHANNEL_CLEARED;

static volatile uint32_t s_trigger_count = 0U;   /* task writes */
static volatile uint32_t s_edge_count_id = 0U;   /* ISR writes  */
static volatile uint32_t s_rise_us = 0U;         /* ISR writes  */
static volatile bool     s_rise_seen = false;    /* ISR writes  */
static volatile uint32_t s_echo_width_us = 0U;   /* ISR writes  */
static volatile uint32_t s_done_count = 0U;      /* ISR writes  */

/* TIM_CHANNEL_x (used by the HAL functions) -> HAL_TIM_ACTIVE_CHANNEL_x
 * (what htim->Channel shows inside the capture callback). */
static HAL_TIM_ActiveChannel to_active_channel(uint32_t channel)
{
    switch (channel) {
    case TIM_CHANNEL_1: return HAL_TIM_ACTIVE_CHANNEL_1;
    case TIM_CHANNEL_2: return HAL_TIM_ACTIVE_CHANNEL_2;
    case TIM_CHANNEL_3: return HAL_TIM_ACTIVE_CHANNEL_3;
    case TIM_CHANNEL_4: return HAL_TIM_ACTIVE_CHANNEL_4;
    default:            return HAL_TIM_ACTIVE_CHANNEL_CLEARED;
    }
}

void HCSR04_Init(TIM_HandleTypeDef *htim, uint32_t channel)
{
    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
    s_htim = htim;
    s_channel = channel;
    s_active_channel = to_active_channel(channel);
    (void)HAL_TIM_IC_Start_IT(s_htim, s_channel);   /* counter runs from here on */
}

void HCSR04_OnCapture(TIM_HandleTypeDef *htim)
{
    if ((s_htim == NULL) || (htim == NULL) || (htim->Instance != s_htim->Instance)
        || (htim->Channel != s_active_channel)) {
        return;                                      /* not our timer / channel */
    }

    uint32_t now_us = HAL_TIM_ReadCapturedValue(htim, s_channel);
    uint32_t trigger = s_trigger_count;

    if (s_edge_count_id != trigger) {               /* first edge after a trigger: rising */
        s_edge_count_id = trigger;
        s_rise_us = now_us;
        s_rise_seen = true;
    } else if (s_rise_seen) {                        /* second edge: falling */
        s_echo_width_us = now_us - s_rise_us;        /* unsigned: safe across counter wrap */
        s_rise_seen = false;
        s_done_count = trigger;                      /* written last: width is ready */
    } else {
        /* extra edge for an echo already measured: ignore */
    }
}

void HCSR04_Trigger(void)
{
    if (s_htim == NULL) {
        return;                                      /* not initialised yet */
    }
    s_trigger_count = s_trigger_count + 1U;          /* old echo no longer counts */

    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_SET);
    uint32_t start = __HAL_TIM_GET_COUNTER(s_htim);  /* TIM2: 1 count = 1 us */
    while ((uint32_t)(__HAL_TIM_GET_COUNTER(s_htim) - start) < HCSR04_TRIG_PULSE_US) {
        /* about 12 us busy-wait; the timer always runs once Init has started it */
    }
    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
}

bool HCSR04_GetEchoWidthUS(uint32_t *width_us)
{
    if ((width_us == NULL) || (s_htim == NULL)) {
        return false;
    }
    if (s_done_count != s_trigger_count) {
        return false;                                /* no complete echo yet */
    }
    *width_us = s_echo_width_us;
    return true;
}

#else  /* TIM not enabled yet: apply code-docs/CUBEMX_SETUP.md (TIM2 CH1 on PA0) */
#warning "hcsr04.c compiled out: enable TIM2 CH1 input capture and label PA1 as US_TRIG in CubeMX (CUBEMX_SETUP.md section B)"
void HCSR04_Trigger(void) { }
bool HCSR04_GetEchoWidthUS(uint32_t *width_us) { (void)width_us; return false; }
#endif

uint32_t HCSR04_ReadDistanceCm(void)
{
    uint32_t width_us = 0U;
    bool ready = HCSR04_GetEchoWidthUS(&width_us);
    return Echo_WidthToCm(ready, width_us);
}
