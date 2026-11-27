/**
 * @file    glove_bringup.c
 * @brief   Step-by-step glove bench tests (see glove_bringup.h).
 */
#include "glove_bringup.h"

#if defined(HAL_I2C_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED)

#include <stdio.h>
#include <string.h>
#include "app_config.h"
#include "protocol.h"
#include "gesture_logic.h"
#include "mpu6050.h"

#if (BRINGUP_STEP < 1) || (BRINGUP_STEP > 3)
#error "BRINGUP_STEP must be 1, 2 or 3"
#endif

static UART_HandleTypeDef *s_huart = NULL;

static void say(const char *text)
{
    (void)HAL_UART_Transmit(s_huart, (uint8_t *)text, (uint16_t)strlen(text), 100U);
}

#if BRINGUP_STEP >= 2
static const char *const k_cmd_name[CMD_COUNT] = { "STOP", "FORWARD", "BACKWARD", "LEFT", "RIGHT" };

static Tilt_t s_bias;
static TiltFilter_t s_filter;
static Debounce_t s_debounce;
static uint8_t s_current_cmd = (uint8_t)CMD_STOP;

/* Init the sensor and average GESTURE_CAL_SAMPLES level-hand readings. */
static bool start_gestures(I2C_HandleTypeDef *hi2c)
{
    char buf[64];
    MPU6050_Status_t st = MPU6050_Init(hi2c);
    (void)snprintf(buf, sizeof(buf), "MPU6050_Init = %d (0 = OK)\r\n", (int)st);
    say(buf);
    if (st != MPU6050_OK) {
        return false;
    }
    say("Hold the hand LEVEL: calibrating ...\r\n");
    HAL_Delay(1000U);

    BiasCal_t cal;
    BiasCal_Reset(&cal);
    uint32_t misses = 0U;
    while (!BiasCal_Done(&cal)) {
        AccelRaw_t raw;
        Tilt_t t;
        if ((MPU6050_ReadAccel(&raw) == MPU6050_OK) && Gesture_TiltFromAccel(&raw, &t)) {
            (void)BiasCal_Add(&cal, t);
        } else {
            misses++;                               /* no data: skip, do not count */
        }
        HAL_Delay(SENSOR_PERIOD_MS);
    }
    s_bias = BiasCal_Bias(&cal);
    Angles_t b = Gesture_ToCdeg(s_bias);
    (void)snprintf(buf, sizeof(buf), "bias pitch=%d roll=%d cdeg, %lu failed reads\r\n",
                   (int)b.pitch_cdeg, (int)b.roll_cdeg, (unsigned long)misses);
    say(buf);
    TiltFilter_Reset(&s_filter);
    Debounce_Reset(&s_debounce);
    s_current_cmd = (uint8_t)CMD_STOP;
    return true;
}

/* One Sensor_Task + Gesture_Task cycle. Returns false on "no data". */
static bool gesture_step(Angles_t *angles, Command_t *cls)
{
    AccelRaw_t raw;
    Tilt_t t;
    Command_t out;
    if ((MPU6050_ReadAccel(&raw) != MPU6050_OK) || !Gesture_TiltFromAccel(&raw, &t)) {
        return false;
    }
    *angles = Gesture_ToCdeg(TiltFilter_Update(&s_filter, Gesture_RemoveBias(t, s_bias)));
    *cls = Gesture_Classify(*angles);
    if (Debounce_Update(&s_debounce, *cls, &out)) {
        s_current_cmd = (uint8_t)out;
    }
    return true;
}

static void say_gesture(const Angles_t *a, Command_t cls)
{
    char buf[80];
    (void)snprintf(buf, sizeof(buf), "pitch=%6d roll=%6d cdeg  class=%-8s cmd=%s\r\n",
                   (int)a->pitch_cdeg, (int)a->roll_cdeg, k_cmd_name[cls],
                   k_cmd_name[s_current_cmd]);
    say(buf);
}
#endif /* BRINGUP_STEP >= 2 */

void Bringup_Glove(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c)
{
    s_huart = huart;
#if BRINGUP_STEP == 1
    char buf[48];
    uint32_t found = 0U;
    say("\r\nJarvis Glove bring-up\r\nStep 1: I2C1 scan\r\n");
    for (uint16_t addr = 1U; addr < 128U; addr++) {
        if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(addr << 1), 2U, 5U) == HAL_OK) {
            (void)snprintf(buf, sizeof(buf), "  device at 0x%02X\r\n", (unsigned)addr);
            say(buf);
            found++;
        }
    }
    if (found == 0U) {
        say("  nothing found: check 3.3 V, GND, SCL=PB8, SDA=PB9 and the pull-ups\r\n");
    }
    MPU6050_Status_t st = MPU6050_Init(hi2c);
    uint8_t who = 0U;
    (void)MPU6050_ReadWhoAmI(&who);
    (void)snprintf(buf, sizeof(buf), "MPU6050_Init = %d, WHO_AM_I = 0x%02X\r\n", (int)st, (unsigned)who);
    say(buf);
    say((st == MPU6050_OK) ? "MPU6050 OK (0x68 = MPU6050, 0x70 = MPU6500)\r\n"
                           : "MPU6050 not OK: 1 = I2C off, 2 = no answer, 3 = wrong WHO_AM_I\r\n");

#elif BRINGUP_STEP == 2
    say("\r\nJarvis Glove bring-up\r\nStep 2: angles, EWMA, classification, debounce\r\n");
    if (!start_gestures(hi2c)) {
        return;
    }
    uint32_t next = HAL_GetTick();
    for (uint32_t i = 0U; i < 1000U; i++) {         /* 1000 x 20 ms = 20 s */
        Angles_t a;
        Command_t cls;
        if (!gesture_step(&a, &cls)) {
            say("no data (I2C error)\r\n");
        } else if ((i % 5U) == 0U) {                /* print every 100 ms */
            say_gesture(&a, cls);
        }
        next += SENSOR_PERIOD_MS;
        while ((int32_t)(HAL_GetTick() - next) < 0) { }
    }
    say("Step 2 done. Flip GESTURE_PITCH_SIGN / GESTURE_ROLL_SIGN if a direction is reversed.\r\n");

#else
    (void)hi2c;                                     /* step 3: see Bringup_GloveRadio() */
#endif
}

/* ---- Step 3: gestures over the radio ------------------------------------- */
#if defined(HAL_SPI_MODULE_ENABLED)

#include "nrf24.h"

void Bringup_GloveRadio(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c, SPI_HandleTypeDef *hspi)
{
    s_huart = huart;
#if BRINGUP_STEP == 3
    char buf[80];
    say("\r\nJarvis Glove bring-up\r\nStep 3: gestures over the nRF24 (PA minimum)\r\n");
    NRF24_Status_t rs = NRF24_Init(hspi, NRF24_ROLE_TX);
    uint8_t ch = 0U, setup = 0U;
    (void)NRF24_ReadReg(NRF24_REG_RF_CH, &ch);
    (void)NRF24_ReadReg(NRF24_REG_RF_SETUP, &setup);
    (void)snprintf(buf, sizeof(buf), "NRF24_Init = %d, RF_CH = %u, RF_SETUP = 0x%02X\r\n",
                   (int)rs, (unsigned)ch, (unsigned)setup);
    say(buf);
    if ((rs != NRF24_OK) || !start_gestures(hi2c)) {
        say("Stopped: fix the radio or the sensor first.\r\n");
        return;
    }

    uint8_t seq = 0U;
    uint32_t ok = 0U, max_rt = 0U, other = 0U;
    uint32_t next = HAL_GetTick();
    uint32_t last_send = next;
    for (uint32_t i = 0U; i < 1500U; i++) {         /* 1500 x 20 ms = 30 s */
        Angles_t a;
        Command_t cls;
        (void)gesture_step(&a, &cls);
        if ((uint32_t)(HAL_GetTick() - last_send) >= RADIO_HEARTBEAT_MS) {
            last_send = HAL_GetTick();
            RadioPacket_t pkt = { .seq = seq++, .cmd = s_current_cmd, .speed = (uint8_t)GLOVE_SPEED_PCT };
            NRF24_Status_t st = NRF24_Send((const uint8_t *)&pkt, RADIO_PAYLOAD_SIZE);
            if (st == NRF24_OK) { ok++; } else if (st == NRF24_ERR_MAX_RT) { max_rt++; } else { other++; }
        }
        if ((i % 50U) == 0U) {                      /* summary every second */
            (void)snprintf(buf, sizeof(buf), "cmd=%-8s sent OK=%lu no-ACK=%lu error=%lu\r\n",
                           k_cmd_name[s_current_cmd], (unsigned long)ok,
                           (unsigned long)max_rt, (unsigned long)other);
            say(buf);
        }
        next += SENSOR_PERIOD_MS;
        while ((int32_t)(HAL_GetTick() - next) < 0) { }
    }
    say("Step 3 done. All no-ACK: is the robot running bring-up step 5?\r\n");
#else
    (void)hi2c;
    (void)hspi;
#endif
}

#endif /* HAL_SPI_MODULE_ENABLED */

#endif
