/**
 * @file    robot_bringup.c
 * @brief   Step-by-step actuator bench tests (see robot_bringup.h).
 */
#include "robot_bringup.h"

#if defined(HAL_TIM_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED)

#include <stdio.h>
#include <string.h>
#include "app_config.h"
#include "actuators.h"
#include "motor.h"
#include "servo.h"

static UART_HandleTypeDef *s_huart = NULL;

static void say(const char *text)
{
    (void)HAL_UART_Transmit(s_huart, (uint8_t *)text, (uint16_t)strlen(text), 100U);
}

#if BRINGUP_STEP != 3            /* step 3 does not print servo pulses */
static void say_pulse(uint16_t us)
{
    char buf[40];
    (void)snprintf(buf, sizeof(buf), "servo = %u us\r\n", (unsigned)us);
    say(buf);
}
#endif

void Bringup_RobotActuators(UART_HandleTypeDef *huart)
{
    s_huart = huart;
    say("\r\nJarvis Car bring-up\r\n");
    Actuators_SafeState();

#if BRINGUP_STEP == 1
    say("Step 1: servo centred at 1500 us. Fit the horn straight now.\r\n");
    Servo_Center();
    say_pulse((uint16_t)SERVO_CENTER_US);

#elif BRINGUP_STEP == 2
    say("Step 2: servo sweep inside the limits. Wheels off the ground.\r\n");
    for (int32_t us = (int32_t)SERVO_CENTER_US; us > (int32_t)SERVO_MIN_US; us -= 10) {
        Servo_WritePulseUS((uint16_t)us);
        say_pulse((uint16_t)us);
        HAL_Delay(300U);
    }
    Servo_WritePulseUS((uint16_t)SERVO_MIN_US);  /* end exactly on the limit */
    say_pulse((uint16_t)SERVO_MIN_US);
    HAL_Delay(1000U);
    Servo_Center();
    HAL_Delay(1000U);
    for (int32_t us = (int32_t)SERVO_CENTER_US; us < (int32_t)SERVO_MAX_US; us += 10) {
        Servo_WritePulseUS((uint16_t)us);
        say_pulse((uint16_t)us);
        HAL_Delay(300U);
    }
    Servo_WritePulseUS((uint16_t)SERVO_MAX_US);
    say_pulse((uint16_t)SERVO_MAX_US);
    HAL_Delay(1000U);
    Servo_Center();
    say("Sweep done. If the knuckles hit their stops, narrow SERVO_MIN_US / SERVO_MAX_US.\r\n");

#elif BRINGUP_STEP == 3
    say("Step 3: drive motor at 50 %. Wheels off the ground.\r\n");
    say("FORWARD\r\n");  Motor_Set(DRIVE_FORWARD, 50U);  HAL_Delay(2000U);
    say("STOP\r\n");     Motor_Stop();                   HAL_Delay(1000U);
    say("BACKWARD\r\n"); Motor_Set(DRIVE_BACKWARD, 50U); HAL_Delay(2000U);
    say("STOP\r\n");     Motor_Stop();
    say("If FORWARD went backwards, swap OUT1 and OUT2 on the L298N.\r\n");

#else
#error "BRINGUP_STEP must be 1, 2 or 3"
#endif

    Actuators_SafeState();
    say("Bring-up step finished: drive stopped, servo centred.\r\n");
}

#endif
