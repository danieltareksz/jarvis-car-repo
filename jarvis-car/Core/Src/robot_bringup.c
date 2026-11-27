#include "robot_bringup.h"

#if defined(HAL_TIM_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED)

#include <stdio.h>
#include <string.h>
#include "app_config.h"
#include "actuators.h"
#include "motor.h"
#include "servo.h"
#include "drive_logic.h"
#include "hcsr04.h"
#include "nrf24.h"
#include "packet_logic.h"

#if defined(HAL_IWDG_MODULE_ENABLED)
#include "iwdg.h"
#endif

#if BRINGUP_STEP < 1 || BRINGUP_STEP > 5
#error "BRINGUP_STEP must be 1 to 5"
#endif

static UART_HandleTypeDef *uart = NULL;

static void say(const char *text) {
    HAL_UART_Transmit(uart, (uint8_t *)text, (uint16_t)strlen(text), 100U);
}

/* the IWDG is already running and Motor_Task does not exist yet */
static void kickWatchdog(void) {
#if defined(HAL_IWDG_MODULE_ENABLED)
    HAL_IWDG_Refresh(&hiwdg);
#endif
}

static void waitMs(uint32_t ms) {
    while(ms > 0) {
        uint32_t chunk = (ms > 100U) ? 100U : ms;
        HAL_Delay(chunk);
        kickWatchdog();
        ms -= chunk;
    }
}

static void holdHere(void) {
    Actuators_SafeState();
    say("Holding here (drive stopped, servo centred). Press RESET to run the step again.\r\n");
    for(;;) {
        waitMs(100U);
    }
}

#if BRINGUP_STEP == 1 || BRINGUP_STEP == 2
static void sayPulse(uint16_t us) {
    char buf[40];
    snprintf(buf, sizeof(buf), "servo = %u us\r\n", (unsigned)us);
    say(buf);
}
#endif

#if BRINGUP_STEP == 1
static void testServoCenter(void) {
    say("Step 1: servo at its centre pulse (SERVO_CENTER_US). Wheels should point straight.\r\n");
    Servo_Center();
    sayPulse(SERVO_CENTER_US);
}
#endif

#if BRINGUP_STEP == 2
static void testServoSweep(void) {
    say("Step 2: servo sweep inside the limits. Wheels off the ground.\r\n");
    for(int32_t us = SERVO_CENTER_US; us > (int32_t)SERVO_MIN_US; us -= 10) {
        Servo_WritePulseUS((uint16_t)us);
        sayPulse((uint16_t)us);
        waitMs(300U);
    }
    Servo_WritePulseUS(SERVO_MIN_US);
    sayPulse(SERVO_MIN_US);
    waitMs(1000U);
    Servo_Center();
    waitMs(1000U);

    for(int32_t us = SERVO_CENTER_US; us < (int32_t)SERVO_MAX_US; us += 10) {
        Servo_WritePulseUS((uint16_t)us);
        sayPulse((uint16_t)us);
        waitMs(300U);
    }
    Servo_WritePulseUS(SERVO_MAX_US);
    sayPulse(SERVO_MAX_US);
    waitMs(1000U);
    Servo_Center();
    say("Sweep done. If the knuckles hit their stops, narrow SERVO_MIN_US / SERVO_MAX_US.\r\n");
}
#endif

#if BRINGUP_STEP == 3
static void testMotor(void) {
    say("Step 3: drive motor at 50 %. Wheels off the ground.\r\n");
    say("FORWARD\r\n");
    Motor_Set(DRIVE_FORWARD, 50U);
    waitMs(2000U);
    say("STOP\r\n");
    Motor_Stop();
    waitMs(1000U);
    say("BACKWARD\r\n");
    Motor_Set(DRIVE_BACKWARD, 50U);
    waitMs(2000U);
    say("STOP\r\n");
    Motor_Stop();
    say("If FORWARD went backwards, swap OUT1 and OUT2 on the L298N.\r\n");
}
#endif

void Bringup_RobotActuators(UART_HandleTypeDef *huart) {
    uart = huart;
    Actuators_SafeState();
#if BRINGUP_STEP <= 3
    say("\r\nJarvis Car bring-up\r\n");
#if BRINGUP_STEP == 1
    testServoCenter();
#elif BRINGUP_STEP == 2
    testServoSweep();
#else
    testMotor();
#endif
    Actuators_SafeState();
    say("Bring-up step finished: drive stopped, servo centred.\r\n");
    holdHere();
#endif
}

#if defined(HAL_SPI_MODULE_ENABLED)

#if BRINGUP_STEP == 4
static void testDistance(void) {
    char buf[96];
    bool obstacle = false;
    say("\r\nStep 4: HC-SR04 distance every 60 ms for 15 s.\r\n");
    for(uint32_t i = 0; i < 250U; i++) {
        HCSR04_Trigger();
        waitMs(DISTANCE_ECHO_WAIT_MS);
        uint32_t width_us = 0;
        bool ready = HCSR04_GetEchoWidthUS(&width_us);
        uint32_t cm = HCSR04_ReadDistanceCm();
        obstacle = Drive_ObstacleUpdate(obstacle, cm);
        if(cm == ECHO_DISTANCE_CLEAR) {
            snprintf(buf, sizeof(buf), "%s  clear       OBSTACLE=%u\r\n",
                     ready ? "echo>=38ms" : "no echo   ", (unsigned)obstacle);
        }
        else {
            snprintf(buf, sizeof(buf), "width=%5lu us  %3lu cm  OBSTACLE=%u\r\n",
                     (unsigned long)width_us, (unsigned long)cm, (unsigned)obstacle);
        }
        say(buf);
        waitMs(DISTANCE_PERIOD_MS - DISTANCE_ECHO_WAIT_MS);
    }
    snprintf(buf, sizeof(buf), "Step 4 done. Expect OBSTACLE=1 below %u cm and 0 again only above %u cm.\r\n",
             (unsigned)OBSTACLE_SET_CM, (unsigned)OBSTACLE_CLEAR_CM);
    say(buf);
    holdHere();
}
#endif

#if BRINGUP_STEP == 5
static void sayReg(const char *name, uint8_t reg) {
    char buf[48];
    uint8_t v = 0;
    NRF24_Status_t st = NRF24_ReadReg(reg, &v);
    snprintf(buf, sizeof(buf), "  %-11s 0x%02X = 0x%02X%s\r\n", name, (unsigned)reg,
             (unsigned)v, (st == NRF24_OK) ? "" : "  (SPI error)");
    say(buf);
}

static void testRadio(SPI_HandleTypeDef *hspi) {
    char buf[64];
    say("\r\nStep 5: nRF24L01 as receiver (PA level minimum).\r\n");
    NRF24_Status_t st = NRF24_Init(hspi, NRF24_ROLE_RX);
    snprintf(buf, sizeof(buf), "NRF24_Init = %d (0 = OK, 3 = not found)\r\n", (int)st);
    say(buf);
    sayReg("CONFIG", NRF24_REG_CONFIG);
    sayReg("EN_AA", NRF24_REG_EN_AA);
    sayReg("SETUP_AW", NRF24_REG_SETUP_AW);
    sayReg("SETUP_RETR", NRF24_REG_SETUP_RETR);
    sayReg("RF_CH", NRF24_REG_RF_CH);
    sayReg("RF_SETUP", NRF24_REG_RF_SETUP);
    sayReg("STATUS", NRF24_REG_STATUS);
    sayReg("RX_PW_P0", NRF24_REG_RX_PW_P0);
    if(st != NRF24_OK) {
        say("Check 3.3 V, the 10 uF capacitor, SPI2 wiring and the NRF_CSN/NRF_CE pins.\r\n");
        holdHere();
    }

    say("Listening for 30 s ...\r\n");
    uint32_t start = HAL_GetTick();
    uint32_t good = 0, bad = 0;
    while(HAL_GetTick() - start < 30000U) {
        kickWatchdog();
        bool avail = false;
        if(NRF24_RxAvailable(&avail) != NRF24_OK || !avail) {continue;}

        uint8_t raw[RADIO_PAYLOAD_SIZE];
        RadioPacket_t pkt;
        if(NRF24_ReadPayload(raw, RADIO_PAYLOAD_SIZE) != NRF24_OK) {continue;}
        if(Packet_Decode(raw, RADIO_PAYLOAD_SIZE, &pkt)) {
            good++;
            snprintf(buf, sizeof(buf), "seq=%3u cmd=%u speed=%3u\r\n",
                     (unsigned)pkt.seq, (unsigned)pkt.cmd, (unsigned)pkt.speed);
        }
        else {
            bad++;
            snprintf(buf, sizeof(buf), "dropped: %02X %02X %02X\r\n",
                     (unsigned)raw[0], (unsigned)raw[1], (unsigned)raw[2]);
        }
        say(buf);
    }
    snprintf(buf, sizeof(buf), "Step 5 done: %lu valid, %lu dropped, IRQs counted %lu\r\n",
             (unsigned long)good, (unsigned long)bad, (unsigned long)NRF24_IrqCount());
    say(buf);
    holdHere();
}
#endif

void Bringup_RobotSensors(UART_HandleTypeDef *huart, SPI_HandleTypeDef *hspi) {
    uart = huart;
    Actuators_SafeState();
#if BRINGUP_STEP == 4
    testDistance();
#elif BRINGUP_STEP == 5
    testRadio(hspi);
#endif
}

#endif

#endif
