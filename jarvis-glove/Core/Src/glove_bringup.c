#include "glove_bringup.h"

#if defined(HAL_I2C_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED)

#include <stdio.h>
#include <string.h>
#include "app_config.h"
#include "protocol.h"
#include "gesture_logic.h"
#include "mpu6050.h"
#include "nrf24.h"

#if BRINGUP_STEP < 1 || BRINGUP_STEP > 3
#error "BRINGUP_STEP must be 1, 2 or 3"
#endif

static UART_HandleTypeDef *uart = NULL;

static void say(const char *text) {
    HAL_UART_Transmit(uart, (uint8_t *)text, (uint16_t)strlen(text), 100U);
}

#if BRINGUP_STEP == 1
static void testSensor(I2C_HandleTypeDef *hi2c) {
    char buf[48];
    uint32_t found = 0;
    say("\r\nJarvis Glove bring-up\r\nStep 1: I2C1 scan\r\n");
    for(uint16_t addr = 1; addr < 128U; addr++) {
        if(HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(addr << 1), 2U, 5U) == HAL_OK) {
            snprintf(buf, sizeof(buf), "  device at 0x%02X\r\n", (unsigned)addr);
            say(buf);
            found++;
        }
    }
    if(found == 0) {say("  nothing found: check 3.3 V, GND, SCL=PB8, SDA=PB9 and the pull-ups\r\n");}

    MPU6050_Status_t st = MPU6050_Init(hi2c);
    uint8_t who = 0;
    MPU6050_ReadWhoAmI(&who);
    snprintf(buf, sizeof(buf), "MPU6050_Init = %d, WHO_AM_I = 0x%02X\r\n", (int)st, (unsigned)who);
    say(buf);
    say((st == MPU6050_OK) ? "MPU6050 OK (0x68 = MPU6050, 0x70 = MPU6500)\r\n"
                           : "MPU6050 not OK: 1 = I2C off, 2 = no answer, 3 = wrong WHO_AM_I\r\n");
}
#endif

#if BRINGUP_STEP >= 2
static const char *const cmd_names[CMD_COUNT] = {"STOP", "FORWARD", "BACKWARD", "LEFT", "RIGHT"};

static Tilt_t bias;
static TiltFilter_t filter;
static Debounce_t debounce;
static uint8_t current_cmd = CMD_STOP;

static bool startGestures(I2C_HandleTypeDef *hi2c) {
    char buf[64];
    MPU6050_Status_t st = MPU6050_Init(hi2c);
    snprintf(buf, sizeof(buf), "MPU6050_Init = %d (0 = OK)\r\n", (int)st);
    say(buf);
    if(st != MPU6050_OK) {return false;}
    say("Hold the hand LEVEL: calibrating ...\r\n");
    HAL_Delay(1000U);

    BiasCal_t cal;
    BiasCal_Reset(&cal);
    uint32_t misses = 0;
    while(!BiasCal_Done(&cal)) {
        AccelRaw_t raw;
        Tilt_t t;
        if(MPU6050_ReadAccel(&raw) == MPU6050_OK && Gesture_TiltFromAccel(&raw, &t)) {
            BiasCal_Add(&cal, t);
        }
        else {
            misses++;
        }
        HAL_Delay(SENSOR_PERIOD_MS);
    }
    bias = BiasCal_Bias(&cal);
    Angles_t b = Gesture_ToCdeg(bias);
    snprintf(buf, sizeof(buf), "bias pitch=%d roll=%d cdeg, %lu failed reads\r\n",
             (int)b.pitch_cdeg, (int)b.roll_cdeg, (unsigned long)misses);
    say(buf);
    TiltFilter_Reset(&filter);
    Debounce_Reset(&debounce);
    current_cmd = CMD_STOP;
    return true;
}

static bool gestureStep(Angles_t *angles, Command_t *cls) {
    AccelRaw_t raw;
    Tilt_t t;
    Command_t out;
    if(MPU6050_ReadAccel(&raw) != MPU6050_OK || !Gesture_TiltFromAccel(&raw, &t)) {return false;}
    *angles = Gesture_ToCdeg(TiltFilter_Update(&filter, Gesture_RemoveBias(t, bias)));
    *cls = Gesture_Classify(*angles);
    if(Debounce_Update(&debounce, *cls, &out)) {current_cmd = out;}
    return true;
}

static void waitUntil(uint32_t tick) {
    while((int32_t)(HAL_GetTick() - tick) < 0) {}
}
#endif

#if BRINGUP_STEP == 2
static void sayGesture(const Angles_t *a, Command_t cls) {
    char buf[80];
    snprintf(buf, sizeof(buf), "pitch=%6d roll=%6d cdeg  class=%-8s cmd=%s\r\n",
             (int)a->pitch_cdeg, (int)a->roll_cdeg, cmd_names[cls], cmd_names[current_cmd]);
    say(buf);
}

static void testGestures(I2C_HandleTypeDef *hi2c) {
    say("\r\nJarvis Glove bring-up\r\nStep 2: angles, EWMA, classification, debounce\r\n");
    if(!startGestures(hi2c)) {return;}

    uint32_t next = HAL_GetTick();
    for(uint32_t i = 0; i < 1000U; i++) {
        Angles_t a;
        Command_t cls;
        if(!gestureStep(&a, &cls)) {
            say("no data (I2C error)\r\n");
        }
        else if(i % 5U == 0) {
            sayGesture(&a, cls);
        }
        next += SENSOR_PERIOD_MS;
        waitUntil(next);
    }
    say("Step 2 done. Flip GESTURE_PITCH_SIGN / GESTURE_ROLL_SIGN if a direction is reversed.\r\n");
}
#endif

void Bringup_Glove(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c) {
    uart = huart;
#if BRINGUP_STEP == 1
    testSensor(hi2c);
#elif BRINGUP_STEP == 2
    testGestures(hi2c);
#endif
}

#if defined(HAL_SPI_MODULE_ENABLED)

#if BRINGUP_STEP == 3
static void testRadio(I2C_HandleTypeDef *hi2c, SPI_HandleTypeDef *hspi) {
    char buf[80];
    say("\r\nJarvis Glove bring-up\r\nStep 3: gestures over the nRF24 (PA minimum)\r\n");
    NRF24_Status_t rs = NRF24_Init(hspi, NRF24_ROLE_TX);
    uint8_t ch = 0, setup = 0;
    NRF24_ReadReg(NRF24_REG_RF_CH, &ch);
    NRF24_ReadReg(NRF24_REG_RF_SETUP, &setup);
    snprintf(buf, sizeof(buf), "NRF24_Init = %d, RF_CH = %u, RF_SETUP = 0x%02X\r\n", (int)rs, (unsigned)ch, (unsigned)setup);
    say(buf);
    if(rs != NRF24_OK || !startGestures(hi2c)) {
        say("Stopped: fix the radio or the sensor first.\r\n");
        return;
    }

    uint8_t seq = 0;
    uint32_t ok = 0, max_rt = 0, other = 0;
    uint32_t next = HAL_GetTick();
    uint32_t last_send = next;
    for(uint32_t i = 0; i < 1500U; i++) {
        Angles_t a;
        Command_t cls;
        gestureStep(&a, &cls);
        if(HAL_GetTick() - last_send >= RADIO_HEARTBEAT_MS) {
            last_send = HAL_GetTick();
            RadioPacket_t pkt = {.seq = seq++, .cmd = current_cmd, .speed = GLOVE_SPEED_PCT};
            NRF24_Status_t st = NRF24_Send((const uint8_t *)&pkt, RADIO_PAYLOAD_SIZE);
            if(st == NRF24_OK) {
                ok++;
            }
            else if(st == NRF24_ERR_MAX_RT) {
                max_rt++;
            }
            else {
                other++;
            }
        }
        if(i % 50U == 0) {
            snprintf(buf, sizeof(buf), "cmd=%-8s sent OK=%lu no-ACK=%lu error=%lu\r\n",
                     cmd_names[current_cmd], (unsigned long)ok, (unsigned long)max_rt, (unsigned long)other);
            say(buf);
        }
        next += SENSOR_PERIOD_MS;
        waitUntil(next);
    }
    say("Step 3 done. All no-ACK: is the robot running bring-up step 5?\r\n");
}
#endif

void Bringup_GloveRadio(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c, SPI_HandleTypeDef *hspi) {
    uart = huart;
#if BRINGUP_STEP == 3
    testRadio(hi2c, hspi);
#endif
}

#endif

#endif
