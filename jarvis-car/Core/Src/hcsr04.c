#include "hcsr04.h"
#include "app_config.h"
#include "echo_logic.h"

#ifdef HAL_TIM_MODULE_ENABLED

#if !defined(US_TRIG_Pin) || !defined(US_TRIG_GPIO_Port)
#error "Give PA1 the user label US_TRIG in CubeMX"
#endif

static TIM_HandleTypeDef *capture_timer = NULL;
static uint32_t capture_channel = 0;
static HAL_TIM_ActiveChannel active_channel = HAL_TIM_ACTIVE_CHANNEL_CLEARED;

/* trigger_count is written only by the task, the rest only by the ISR;
   the echo is ready when done_trigger catches up with trigger_count */
static volatile uint32_t trigger_count = 0;
static volatile uint32_t edge_trigger = 0;
static volatile uint32_t rise_us = 0;
static volatile bool rise_seen = false;
static volatile uint32_t echo_width_us = 0;
static volatile uint32_t done_trigger = 0;

static HAL_TIM_ActiveChannel toActiveChannel(uint32_t channel) {
    switch(channel) {
    case TIM_CHANNEL_1: return HAL_TIM_ACTIVE_CHANNEL_1;
    case TIM_CHANNEL_2: return HAL_TIM_ACTIVE_CHANNEL_2;
    case TIM_CHANNEL_3: return HAL_TIM_ACTIVE_CHANNEL_3;
    case TIM_CHANNEL_4: return HAL_TIM_ACTIVE_CHANNEL_4;
    default: return HAL_TIM_ACTIVE_CHANNEL_CLEARED;
    }
}

void HCSR04_Init(TIM_HandleTypeDef *htim, uint32_t channel) {
    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
    capture_timer = htim;
    capture_channel = channel;
    active_channel = toActiveChannel(channel);
    HAL_TIM_IC_Start_IT(capture_timer, capture_channel);
}

void HCSR04_OnCapture(TIM_HandleTypeDef *htim) {
    if(capture_timer == NULL || htim == NULL) {return;}
    if(htim->Instance != capture_timer->Instance || htim->Channel != active_channel) {return;}

    uint32_t now_us = HAL_TIM_ReadCapturedValue(htim, capture_channel);
    uint32_t trigger = trigger_count;
    if(edge_trigger != trigger) {
        edge_trigger = trigger;
        rise_us = now_us;
        rise_seen = true;
    }
    else if(rise_seen) {
        echo_width_us = now_us - rise_us;
        rise_seen = false;
        done_trigger = trigger;
    }
}

void HCSR04_Trigger(void) {
    if(capture_timer == NULL) {return;}
    trigger_count = trigger_count + 1U;

    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_SET);
    uint32_t start = __HAL_TIM_GET_COUNTER(capture_timer);
    while(__HAL_TIM_GET_COUNTER(capture_timer) - start < HCSR04_TRIG_PULSE_US) {}
    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
}

bool HCSR04_GetEchoWidthUS(uint32_t *width_us) {
    if(width_us == NULL || capture_timer == NULL) {return false;}
    if(done_trigger != trigger_count) {return false;}
    *width_us = echo_width_us;
    return true;
}

#else
#warning "hcsr04.c compiled out: enable TIM2 CH1 input capture and label PA1 as US_TRIG in CubeMX"
void HCSR04_Trigger(void) {}
bool HCSR04_GetEchoWidthUS(uint32_t *width_us) {return false;}
#endif

uint32_t HCSR04_ReadDistanceCm(void) {
    uint32_t width_us = 0;
    bool ready = HCSR04_GetEchoWidthUS(&width_us);
    return Echo_WidthToCm(ready, width_us);
}
