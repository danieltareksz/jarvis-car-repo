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

#if defined(HAL_IWDG_MODULE_ENABLED)
#include "iwdg.h"
#endif

static UART_HandleTypeDef *s_huart = NULL;

static void say(const char *text)
{
    (void)HAL_UART_Transmit(s_huart, (uint8_t *)text, (uint16_t)strlen(text), 100U);
}

/*
 * The IWDG (~500 ms) is started by MX_IWDG_Init() before these bench tests run,
 * and Motor_Task (which normally refreshes it) does not exist yet. So the bench
 * code refreshes it itself and never waits longer than 100 ms at a time.
 * This is bench-only code; in normal operation Motor_Task is the only refresher.
 */
static void bringup_kick(void)
{
#if defined(HAL_IWDG_MODULE_ENABLED)
    (void)HAL_IWDG_Refresh(&hiwdg);
#endif
}

static void bringup_wait(uint32_t ms)
{
    while (ms > 0U) {
        uint32_t chunk = (ms > 100U) ? 100U : ms;
        HAL_Delay(chunk);
        bringup_kick();
        ms -= chunk;
    }
}

/* Park after a step so the board does not reset and repeat it. */
static void bringup_hold(void)
{
    Actuators_SafeState();
    say("Holding here (drive stopped, servo centred). Press RESET to run the step again.\r\n");
    for (;;) {
        bringup_wait(100U);
    }
}

#if (BRINGUP_STEP < 1) || (BRINGUP_STEP > 5)
#error "BRINGUP_STEP must be 1 to 5"
#endif

#if (BRINGUP_STEP == 1) || (BRINGUP_STEP == 2)   /* only the servo steps print pulses */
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
    Actuators_SafeState();
#if BRINGUP_STEP >= 4
    return;                      /* sensor steps: see Bringup_RobotSensors() */
#else
    say("\r\nJarvis Car bring-up\r\n");
#endif

#if BRINGUP_STEP == 1
    say("Step 1: servo at its centre pulse (SERVO_CENTER_US). Wheels should point straight.\r\n");
    Servo_Center();
    say_pulse((uint16_t)SERVO_CENTER_US);

#elif BRINGUP_STEP == 2
    say("Step 2: servo sweep inside the limits. Wheels off the ground.\r\n");
    for (int32_t us = (int32_t)SERVO_CENTER_US; us > (int32_t)SERVO_MIN_US; us -= 10) {
        Servo_WritePulseUS((uint16_t)us);
        say_pulse((uint16_t)us);
        bringup_wait(300U);
    }
    Servo_WritePulseUS((uint16_t)SERVO_MIN_US);  /* end exactly on the limit */
    say_pulse((uint16_t)SERVO_MIN_US);
    bringup_wait(1000U);
    Servo_Center();
    bringup_wait(1000U);
    for (int32_t us = (int32_t)SERVO_CENTER_US; us < (int32_t)SERVO_MAX_US; us += 10) {
        Servo_WritePulseUS((uint16_t)us);
        say_pulse((uint16_t)us);
        bringup_wait(300U);
    }
    Servo_WritePulseUS((uint16_t)SERVO_MAX_US);
    say_pulse((uint16_t)SERVO_MAX_US);
    bringup_wait(1000U);
    Servo_Center();
    say("Sweep done. If the knuckles hit their stops, narrow SERVO_MIN_US / SERVO_MAX_US.\r\n");

#elif BRINGUP_STEP == 3
    say("Step 3: drive motor at 50 %. Wheels off the ground.\r\n");
    say("FORWARD\r\n");  Motor_Set(DRIVE_FORWARD, 50U);  bringup_wait(2000U);
    say("STOP\r\n");     Motor_Stop();                   bringup_wait(1000U);
    say("BACKWARD\r\n"); Motor_Set(DRIVE_BACKWARD, 50U); bringup_wait(2000U);
    say("STOP\r\n");     Motor_Stop();
    say("If FORWARD went backwards, swap OUT1 and OUT2 on the L298N.\r\n");

#endif

#if BRINGUP_STEP <= 3
    Actuators_SafeState();
    say("Bring-up step finished: drive stopped, servo centred.\r\n");
    bringup_hold();
#endif
}

/* ---- Steps 4-5: HC-SR04 and nRF24L01 -------------------------------------- */
#if defined(HAL_SPI_MODULE_ENABLED)

#include "hcsr04.h"
#include "nrf24.h"
#include "packet_logic.h"
#include "drive_logic.h"

#if BRINGUP_STEP == 5
static void say_reg(const char *name, uint8_t reg)
{
    char buf[48];
    uint8_t v = 0U;
    NRF24_Status_t st = NRF24_ReadReg(reg, &v);
    (void)snprintf(buf, sizeof(buf), "  %-11s 0x%02X = 0x%02X%s\r\n", name, (unsigned)reg,
                   (unsigned)v, (st == NRF24_OK) ? "" : "  (SPI error)");
    say(buf);
}
#endif

void Bringup_RobotSensors(UART_HandleTypeDef *huart, SPI_HandleTypeDef *hspi)
{
    char buf[64];
    s_huart = huart;
    Actuators_SafeState();                       /* nothing moves during these steps */

#if BRINGUP_STEP == 4
    (void)hspi;
    bool obstacle = false;
    say("\r\nStep 4: HC-SR04 distance every 60 ms for 15 s.\r\n");
    for (uint32_t i = 0U; i < 250U; i++) {
        HCSR04_Trigger();
        bringup_wait(DISTANCE_ECHO_WAIT_MS);
        uint32_t width_us = 0U;
        bool ready = HCSR04_GetEchoWidthUS(&width_us);
        uint32_t cm = HCSR04_ReadDistanceCm();
        obstacle = Drive_ObstacleUpdate(obstacle, cm);
        if (cm == ECHO_DISTANCE_CLEAR) {
            (void)snprintf(buf, sizeof(buf), "%s  clear       OBSTACLE=%u\r\n",
                           ready ? "echo>=38ms" : "no echo   ", (unsigned)obstacle);
        } else {
            (void)snprintf(buf, sizeof(buf), "width=%5lu us  %3lu cm  OBSTACLE=%u\r\n",
                           (unsigned long)width_us, (unsigned long)cm, (unsigned)obstacle);
        }
        say(buf);
        bringup_wait(DISTANCE_PERIOD_MS - DISTANCE_ECHO_WAIT_MS);
    }
    say("Step 4 done. Expect OBSTACLE=1 below 20 cm and 0 again only above 25 cm.\r\n");
    bringup_hold();

#elif BRINGUP_STEP == 5
    say("\r\nStep 5: nRF24L01 as receiver (PA level minimum).\r\n");
    NRF24_Status_t st = NRF24_Init(hspi, NRF24_ROLE_RX);
    (void)snprintf(buf, sizeof(buf), "NRF24_Init = %d (0 = OK, 3 = not found)\r\n", (int)st);
    say(buf);
    say_reg("CONFIG", NRF24_REG_CONFIG);         /* expect 0x0F (CRC16, PWR_UP, PRIM_RX) */
    say_reg("EN_AA", NRF24_REG_EN_AA);           /* expect 0x01 */
    say_reg("SETUP_AW", NRF24_REG_SETUP_AW);     /* expect 0x03 */
    say_reg("SETUP_RETR", NRF24_REG_SETUP_RETR); /* expect 0x13 */
    say_reg("RF_CH", NRF24_REG_RF_CH);           /* expect 0x4C (76) */
    say_reg("RF_SETUP", NRF24_REG_RF_SETUP);     /* expect 0x00 (1 Mbps, -18 dBm) */
    say_reg("STATUS", NRF24_REG_STATUS);         /* expect 0x0E (RX FIFO empty) */
    say_reg("RX_PW_P0", NRF24_REG_RX_PW_P0);     /* expect 0x03 */
    if (st != NRF24_OK) {
        say("Check 3.3 V, the 10 uF capacitor, SPI2 wiring and the NRF_CSN/NRF_CE pins.\r\n");
        bringup_hold();
    }
    say("Listening for 30 s ...\r\n");
    uint32_t start = HAL_GetTick();
    uint32_t good = 0U, bad = 0U;
    while ((uint32_t)(HAL_GetTick() - start) < 30000U) {
        bringup_kick();
        bool avail = false;
        if ((NRF24_RxAvailable(&avail) == NRF24_OK) && avail) {
            uint8_t raw[RADIO_PAYLOAD_SIZE];
            RadioPacket_t pkt;
            if (NRF24_ReadPayload(raw, RADIO_PAYLOAD_SIZE) != NRF24_OK) {
                continue;
            }
            if (Packet_Decode(raw, RADIO_PAYLOAD_SIZE, &pkt)) {
                good++;
                (void)snprintf(buf, sizeof(buf), "seq=%3u cmd=%u speed=%3u\r\n",
                               (unsigned)pkt.seq, (unsigned)pkt.cmd, (unsigned)pkt.speed);
            } else {
                bad++;
                (void)snprintf(buf, sizeof(buf), "dropped: %02X %02X %02X\r\n",
                               (unsigned)raw[0], (unsigned)raw[1], (unsigned)raw[2]);
            }
            say(buf);
        }
    }
    (void)snprintf(buf, sizeof(buf), "Step 5 done: %lu valid, %lu dropped, IRQs counted %lu\r\n",
                   (unsigned long)good, (unsigned long)bad, (unsigned long)NRF24_IrqCount());
    say(buf);
    bringup_hold();

#else
    (void)hspi;                                  /* steps 1-3: see Bringup_RobotActuators() */
    (void)buf;
#endif
}

#endif /* HAL_SPI_MODULE_ENABLED */

#endif
