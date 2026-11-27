/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "usart.h"
#include "spi.h"
#include "i2c.h"
#include "app_config.h"
#include "protocol.h"
#include "gesture_logic.h"   /* Angles_t, the angleQueue item type */
#include "mpu6050.h"
#include "nrf24.h"
#include "link_frame.h"   /* XBee frames (LINK_USE_XBEE) */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* Deadline-miss counters (spec 4.9 S7). Each one is written only by its own
 * task and read by LED_Task (or the debugger). */
volatile uint32_t g_miss_sensor  = 0U;
volatile uint32_t g_miss_gesture = 0U;
volatile uint32_t g_miss_send    = 0U;
volatile uint32_t g_miss_led     = 0U;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Sensor_Task */
osThreadId_t Sensor_TaskHandle;
const osThreadAttr_t Sensor_Task_attributes = {
  .name = "Sensor_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Send_Task */
osThreadId_t Send_TaskHandle;
const osThreadAttr_t Send_Task_attributes = {
  .name = "Send_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for Gesture_Task */
osThreadId_t Gesture_TaskHandle;
const osThreadAttr_t Gesture_Task_attributes = {
  .name = "Gesture_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for LED_Task */
osThreadId_t LED_TaskHandle;
const osThreadAttr_t LED_Task_attributes = {
  .name = "LED_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for angleQueue */
osMessageQueueId_t angleQueueHandle;
const osMessageQueueAttr_t angleQueue_attributes = {
  .name = "angleQueue"
};
/* Definitions for cmdQueue */
osMessageQueueId_t cmdQueueHandle;
const osMessageQueueAttr_t cmdQueue_attributes = {
  .name = "cmdQueue"
};
/* Definitions for uartMutex */
osMutexId_t uartMutexHandle;
const osMutexAttr_t uartMutex_attributes = {
  .name = "uartMutex"
};
/* Definitions for txSemaphore */
osSemaphoreId_t txSemaphoreHandle;
const osSemaphoreAttr_t txSemaphore_attributes = {
  .name = "txSemaphore"
};
/* Definitions for linkEvents */
osEventFlagsId_t linkEventsHandle;
const osEventFlagsAttr_t linkEvents_attributes = {
  .name = "linkEvents"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void log_line(const char *text);
#if !LINK_USE_XBEE
static void report_radio(const char *task, NRF24_Status_t st);
#endif
static void report_mpu(void);
static void print_angles(Angles_t a, Command_t cls, uint8_t cmd);
static inline void check_deadline(uint32_t release, uint32_t deadline_ms, volatile uint32_t *miss);
static void set_link_result(bool ok);
#if LINK_USE_XBEE && XBEE_SET_BROADCAST
static void xbee_set_broadcast(void);
#endif
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartSensorTask(void *argument);
void StartSendTask(void *argument);
void StartGestureTask(void *argument);
void StartLEDTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* A task overflowed its stack (configCHECK_FOR_STACK_OVERFLOW = 2). Stop
   here: the glove stops sending, so the robot's 300 ms link-loss stop takes
   over. Use the debugger to read pcTaskName. */
   (void)xTask;
   (void)pcTaskName;
   taskDISABLE_INTERRUPTS();
   for (;;) {
   }
}
/* USER CODE END 4 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of uartMutex */
  uartMutexHandle = osMutexNew(&uartMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of txSemaphore */
  txSemaphoreHandle = osSemaphoreNew(1, 0, &txSemaphore_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of angleQueue */
  angleQueueHandle = osMessageQueueNew (5, sizeof(Angles_t), &angleQueue_attributes);

  /* creation of cmdQueue */
  cmdQueueHandle = osMessageQueueNew (5, sizeof(uint8_t), &cmdQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of Sensor_Task */
  Sensor_TaskHandle = osThreadNew(StartSensorTask, NULL, &Sensor_Task_attributes);

  /* creation of Send_Task */
  Send_TaskHandle = osThreadNew(StartSendTask, NULL, &Send_Task_attributes);

  /* creation of Gesture_Task */
  Gesture_TaskHandle = osThreadNew(StartGestureTask, NULL, &Gesture_Task_attributes);

  /* creation of LED_Task */
  LED_TaskHandle = osThreadNew(StartLEDTask, NULL, &LED_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* creation of linkEvents */
  linkEventsHandle = osEventFlagsNew(&linkEvents_attributes);

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  (void)argument;
  for(;;)
  {
    osDelay(osWaitForever);      /* not used: CubeMX would not delete this task (D-033) */
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartSensorTask */
/**
* @brief Function implementing the Sensor_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void *argument)
{
  /* USER CODE BEGIN StartSensorTask */
  /* Sensor_Task (T = D = 20 ms): MPU6050 -> angles -> bias -> EWMA -> angleQueue.
   * The first GESTURE_CAL_SAMPLES good readings (GESTURE_CAL_TIME_MS = 3 s, hand held level)
   * become the bias; nothing is posted until then. A failed read is "no data":
   * the sample is skipped and the period is kept (spec 4.5, Lec 4). */
  (void)argument;
  bool sensor_ok = (MPU6050_Init(&hi2c1) == MPU6050_OK);
  if (!sensor_ok) {
    report_mpu();
  } else {
    log_line("Sensor_Task: hold the hand level, calibrating\r\n");
  }
  BiasCal_t cal;
  TiltFilter_t filter;
  BiasCal_Reset(&cal);
  TiltFilter_Reset(&filter);
  bool cal_reported = false;
  uint32_t next = osKernelGetTickCount();

  for(;;)
  {
    if (!sensor_ok) {
      sensor_ok = (MPU6050_Init(&hi2c1) == MPU6050_OK);   /* retry once per period */
      if (sensor_ok) {
        log_line("Sensor_Task: MPU6050 found, hold the hand level, calibrating\r\n");
      }
    } else {
      AccelRaw_t raw;
      Tilt_t tilt;
      if ((MPU6050_ReadAccel(&raw) == MPU6050_OK) && Gesture_TiltFromAccel(&raw, &tilt)) {
        if (!BiasCal_Done(&cal)) {
          (void)BiasCal_Add(&cal, tilt);
        } else {
          if (!cal_reported) {
            cal_reported = true;
            Angles_t b = Gesture_ToCdeg(BiasCal_Bias(&cal));
            char buf[96];
            (void)snprintf(buf, sizeof(buf), "Sensor_Task: calibration done, bias pitch=%d roll=%d cdeg\r\n",
                           (int)b.pitch_cdeg, (int)b.roll_cdeg);
            log_line(buf);
          }
          tilt = Gesture_RemoveBias(tilt, BiasCal_Bias(&cal));
          tilt = TiltFilter_Update(&filter, tilt);
          Angles_t angles = Gesture_ToCdeg(tilt);
          (void)osMessageQueuePut(angleQueueHandle, &angles, 0U, 0U);   /* drop if full */
        }
      }
    }
    check_deadline(next, SENSOR_DEADLINE_MS, &g_miss_sensor);
    next += SENSOR_PERIOD_MS;
    (void)osDelayUntil(next);
  }
  /* USER CODE END StartSensorTask */
}

/* USER CODE BEGIN Header_StartSendTask */
/**
* @brief Function implementing the Send_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSendTask */
void StartSendTask(void *argument)
{
  /* USER CODE BEGIN StartSendTask */
  /* Send_Task (D = 5 ms): send the current command on every change, and at
   * least every RADIO_HEARTBEAT_MS as a heartbeat (spec 4.5, F4). It never
   * prints in its loop (spec 4.9 S5). */
  (void)argument;
#if LINK_USE_XBEE
  /* XBee: USART1 is already set up by MX_USART1_UART_Init(); no nRF24 init. */
  log_line("Send_Task: link = XBee on USART1 (PA9 TX, PA10 RX, 9600 8N1)\r\n");
#if XBEE_SET_BROADCAST
  xbee_set_broadcast();                              /* ~2.3 s, before the first frame */
#endif
#else
  NRF24_Status_t rs = NRF24_Init(&hspi2, NRF24_ROLE_TX);
  if (rs != NRF24_OK) {
    report_radio("Send_Task", rs);
    do {
      set_link_result(false);
      osDelay(NRF24_RETRY_MS);
    } while (NRF24_Init(&hspi2, NRF24_ROLE_TX) != NRF24_OK);
  }
  log_line("Send_Task: link = nRF24 on SPI2, radio ready\r\n");
#endif

  uint8_t current_cmd = (uint8_t)CMD_STOP;
  uint8_t seq = 0U;
#if !LINK_USE_XBEE && USE_TX_IRQ
  (void)osSemaphoreAcquire(txSemaphoreHandle, 0U);   /* start depleted */
#endif

  for(;;)
  {
    uint8_t cmd = (uint8_t)CMD_STOP;
    if (osMessageQueueGet(cmdQueueHandle, &cmd, NULL, RADIO_HEARTBEAT_MS) == osOK) {
      current_cmd = cmd;                             /* new command */
    }                                                /* timeout: heartbeat, resend current */
    uint32_t release = osKernelGetTickCount();

    RadioPacket_t pkt = { .seq = seq, .cmd = current_cmd, .speed = (uint8_t)GLOVE_SPEED_PCT };
    seq++;

#if LINK_USE_XBEE
    /* XBee: wrap the packet in a 5-byte frame and write it to USART1
     * (about 5.2 ms at 9600, bounded by XBEE_TX_TIMEOUT_MS).
     * Transparent mode has NO acknowledgement, so a completed UART transmit
     * is all the glove can know: it counts as TX_OK for linkEvents and the
     * link LED. A dead or out-of-range car is not detected here; the car's
     * own 300 ms link-loss stop covers that case. */
    uint8_t frame[LINK_FRAME_SIZE];
    LinkFrame_Encode(&pkt, frame);
    set_link_result(HAL_UART_Transmit(&huart1, frame, (uint16_t)LINK_FRAME_SIZE,
                                      XBEE_TX_TIMEOUT_MS) == HAL_OK);
#else
#if USE_TX_IRQ
    /* Block on the radio IRQ instead of polling (D-036). */
    (void)osSemaphoreAcquire(txSemaphoreHandle, 0U);
    NRF24_Status_t st = NRF24_StartSend((const uint8_t *)&pkt, RADIO_PAYLOAD_SIZE);
    if (st == NRF24_OK) {
      if (osSemaphoreAcquire(txSemaphoreHandle, NRF24_TX_TIMEOUT_MS) == osOK) {
        st = NRF24_FinishSend();
      } else {
        (void)NRF24_FinishSend();                    /* still clear flags and flush */
        st = NRF24_ERR_TIMEOUT;
      }
    }
#else
    /* Poll STATUS for the result, bounded by NRF24_TX_TIMEOUT_US (D-043). */
    NRF24_Status_t st = NRF24_Send((const uint8_t *)&pkt, RADIO_PAYLOAD_SIZE);
#endif
    set_link_result(st == NRF24_OK);
#endif /* LINK_USE_XBEE */
#if LINK_USE_XBEE
    check_deadline(release, XBEE_SEND_DEADLINE_MS, &g_miss_send);   /* the UART send itself is ~5.2 ms */
#else
    check_deadline(release, SEND_DEADLINE_MS, &g_miss_send);
#endif
  }
  /* USER CODE END StartSendTask */
}

/* USER CODE BEGIN Header_StartGestureTask */
/**
* @brief Function implementing the Gesture_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartGestureTask */
void StartGestureTask(void *argument)
{
  /* USER CODE BEGIN StartGestureTask */
  /* Gesture_Task (D = 20 ms): classify each reading, post a command when two
   * readings in a row agree and it changed (spec 4.5, D-010). With no angles
   * for GESTURE_NO_DATA_MS it posts STOP once (fail safe on a dead sensor, D-037). */
  (void)argument;
  Debounce_t debounce;
  Debounce_Reset(&debounce);
  uint8_t last_posted = (uint8_t)CMD_STOP;
  uint32_t readings = 0U;
#if DEBUG_PRINT && DEBUG_ANGLES
  {
    char hdr[96];
    (void)snprintf(hdr, sizeof(hdr), "Angles: STOP inside +/-%d.%02d deg, move at +/-%d.%02d deg or more\r\n",
                   GESTURE_DEADZONE_CDEG / 100, GESTURE_DEADZONE_CDEG % 100,
                   GESTURE_THRESHOLD_CDEG / 100, GESTURE_THRESHOLD_CDEG % 100);
    log_line(hdr);
  }
#endif

  for(;;)
  {
    Angles_t angles;
    osStatus_t got = osMessageQueueGet(angleQueueHandle, &angles, NULL, GESTURE_NO_DATA_MS);
    uint32_t release = osKernelGetTickCount();

    if (got == osOK) {
      Command_t out;
      Command_t cls = Gesture_Classify(angles);
      if (Debounce_Update(&debounce, cls, &out)) {
        uint8_t b = (uint8_t)out;
        if (osMessageQueuePut(cmdQueueHandle, &b, 0U, 0U) == osOK) {
          last_posted = b;
        }
      }
      readings++;
      if ((readings % ANGLES_PRINT_EVERY) == 0U) {
        print_angles(angles, cls, last_posted);       /* calibration output (DEBUG_ANGLES) */
      }
      check_deadline(release, GESTURE_DEADLINE_MS, &g_miss_gesture);
    } else if (got == osErrorTimeout) {
      Debounce_Reset(&debounce);                     /* start again from STOP */
      if (last_posted != (uint8_t)CMD_STOP) {
        uint8_t b = (uint8_t)CMD_STOP;
        if (osMessageQueuePut(cmdQueueHandle, &b, 0U, 0U) == osOK) {
          last_posted = b;
        }
      }
    } else {
      /* other errors: nothing received, try again */
    }
  }
  /* USER CODE END StartGestureTask */
}

/* USER CODE BEGIN Header_StartLEDTask */
/**
* @brief Function implementing the LED_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartLEDTask */
void StartLEDTask(void *argument)
{
  /* USER CODE BEGIN StartLEDTask */
  /* LED_Task (T = D = 100 ms): LINK_LED on while sends are ACKed, blinking
   * while they fail, off before the first send (spec 4.5). */
  (void)argument;
  uint32_t next = osKernelGetTickCount();
  uint32_t periods = 0U;
#if LINK_USE_XBEE
  log_line("Jarvis Glove: tasks running (link: XBee)\r\n");
#else
  log_line("Jarvis Glove: tasks running (link: nRF24)\r\n");
#endif

  for(;;)
  {
    uint32_t flags = osEventFlagsGet(linkEventsHandle);
    if ((flags & osFlagsError) != 0U) {
      flags = 0U;                                    /* read failed: no flags */
    }
    if ((flags & TX_OK_EVENT) != 0U) {
      HAL_GPIO_WritePin(LINK_LED_GPIO_Port, LINK_LED_Pin, GPIO_PIN_SET);
    } else if ((flags & TX_FAIL_EVENT) != 0U) {
      HAL_GPIO_TogglePin(LINK_LED_GPIO_Port, LINK_LED_Pin);
    } else {
      HAL_GPIO_WritePin(LINK_LED_GPIO_Port, LINK_LED_Pin, GPIO_PIN_RESET);
    }

    periods++;
#if DEBUG_PRINT
    if ((periods % LED_REPORT_PERIODS) == 0U) {
      uint32_t s = g_miss_sensor, g = g_miss_gesture, t = g_miss_send, l = g_miss_led;
      if ((s | g | t | l) != 0U) {
        char buf[128];
        (void)snprintf(buf, sizeof(buf), "deadline misses: sensor=%lu gesture=%lu send=%lu led=%lu\r\n",
                       (unsigned long)s, (unsigned long)g, (unsigned long)t, (unsigned long)l);
        log_line(buf);
      }
    }
#endif
#if DEBUG_STATS
    if ((periods % LED_STATS_PERIODS) == 0U) {
      static char stats[512];                        /* static: not on the task stack */
      vTaskGetRunTimeStats(stats);                   /* measurement builds only (D-041) */
      log_line(stats);
    }
#endif
    check_deadline(next, LED_DEADLINE_MS, &g_miss_led);
    next += LED_PERIOD_MS;
    (void)osDelayUntil(next);
  }
  /* USER CODE END StartLEDTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* Start-up and error messages only. One HAL_UART_Transmit per mutex hold,
 * no delay inside (spec 4.9 S5). Compiled out when DEBUG_PRINT is 0. */
static void log_line(const char *text)
{
#if DEBUG_PRINT
  if (osMutexAcquire(uartMutexHandle, 10U) == osOK) {
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)text, (uint16_t)strlen(text), 100U);
    (void)osMutexRelease(uartMutexHandle);
  }
#else
  (void)text;
#endif
}

#if !LINK_USE_XBEE
/* Start-up diagnosis when the nRF24 does not answer (DEBUG_PRINT builds).
 * STATUS is clocked back on every SPI command, so its value says what the bus sees:
 *   0x0E           chip answers (fault is elsewhere, e.g. a read-back mismatch)
 *   0x00           MISO stuck low: module unpowered, or MISO not on PB14
 *   0xFF           MISO high / floating: module missing, or MISO/CSN not connected
 *   anything else  noisy bus: check GND, the 10 uF capacitor and the wire lengths */
static void report_radio(const char *task, NRF24_Status_t st)
{
#if DEBUG_PRINT
  uint8_t status = 0U, ch = 0U;
  (void)NRF24_GetStatus(&status);
  (void)NRF24_ReadReg(NRF24_REG_RF_CH, &ch);
  char buf[128];
  (void)snprintf(buf, sizeof(buf), "%s: nRF24 init failed (code %d), STATUS=0x%02X RF_CH=0x%02X (want 0x%02X); retrying every second\r\n",
                 task, (int)st, (unsigned)status, (unsigned)ch, (unsigned)RADIO_CHANNEL);
  log_line(buf);
#else
  (void)task;
  (void)st;
#endif
}
#endif

/* Start-up diagnosis when the MPU6050 does not answer (DEBUG_PRINT builds):
 * WHO_AM_I at 0x68, then a scan of the whole I2C1 bus (Lab 3 scanner). */
static void report_mpu(void)
{
#if DEBUG_PRINT
  char buf[96];
  uint8_t who = 0U;
  MPU6050_Status_t st = MPU6050_ReadWhoAmI(&who);
  (void)snprintf(buf, sizeof(buf), "Sensor_Task: MPU6050 not ready at 0x68 (code %d, WHO_AM_I=0x%02X); I2C1 scan:",
                 (int)st, (unsigned)((st == MPU6050_OK) ? who : 0U));
  log_line(buf);
  uint32_t found = 0U;
  for (uint16_t addr = 1U; addr < 128U; addr++) {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 1U, MPU6050_I2C_TIMEOUT_MS) == HAL_OK) {
      (void)snprintf(buf, sizeof(buf), " 0x%02X", (unsigned)addr);
      log_line(buf);
      found++;
    }
  }
  log_line((found == 0U) ? " nothing (check 3.3 V, GND, SCL=PB8, SDA=PB9, pull-ups); retrying\r\n"
                         : " ; retrying\r\n");
#endif
}

/* Calibration output (DEBUG_ANGLES): one line per ANGLES_PRINT_EVERY readings,
 * e.g. "pitch= +12.34 roll=  -3.21 deg  class=STOP     sent=STOP". */
static void print_angles(Angles_t a, Command_t cls, uint8_t cmd)
{
#if DEBUG_PRINT && DEBUG_ANGLES
  static const char *const k_cmd_name[CMD_COUNT] = { "STOP", "FORWARD", "BACKWARD", "LEFT", "RIGHT" };
  int32_t p = a.pitch_cdeg, r = a.roll_cdeg;
  int32_t pa = (p < 0) ? -p : p, ra = (r < 0) ? -r : r;
  char buf[96];
  (void)snprintf(buf, sizeof(buf), "pitch=%c%3ld.%02ld roll=%c%3ld.%02ld deg  class=%-8s sent=%s\r\n",
                 (p < 0) ? '-' : '+', (long)(pa / 100), (long)(pa % 100),
                 (r < 0) ? '-' : '+', (long)(ra / 100), (long)(ra % 100),
                 k_cmd_name[cls], k_cmd_name[(cmd < (uint8_t)CMD_COUNT) ? cmd : 0U]);
  log_line(buf);
#else
  (void)a;
  (void)cls;
  (void)cmd;
#endif
}

#if LINK_USE_XBEE && XBEE_SET_BROADCAST
/* ---- XBee command mode at boot (D-048). Send_Task only, before its loop. --- */
/* Read one reply line (up to '\r') from the XBee, NUL-terminated. */
static bool xbee_read_line(char *buf, uint32_t len, uint32_t timeout_ms)
{
  uint32_t n = 0U;
  uint32_t start = osKernelGetTickCount();
  while ((uint32_t)(osKernelGetTickCount() - start) < timeout_ms) {
    uint8_t c;
    __HAL_UART_CLEAR_OREFLAG(&huart1);              /* never let an overrun stall reception */
    if (HAL_UART_Receive(&huart1, &c, 1U, 0U) != HAL_OK) {   /* timeout 0: just check */
      osDelay(1U);                                   /* nothing yet: let the other tasks run */
      continue;
    }
    if (c == (uint8_t)'\r') {
      buf[n] = '\0';
      return true;
    }
    if ((n + 1U) < len) {
      buf[n] = (char)c;
      n++;
    }
  }
  buf[n] = '\0';
  return false;
}

/* Send one AT command (ending in '\r') and read its reply line. */
static bool xbee_cmd(const char *cmd, char *reply, uint32_t len)
{
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)cmd, (uint16_t)strlen(cmd), XBEE_AT_REPLY_MS);
  return xbee_read_line(reply, len, XBEE_AT_REPLY_MS);
}

/* Enter command mode (1 s silence, "+++", 1 s, "OK"), log the radio's
 * settings, set the destination to broadcast and leave command mode. Nothing
 * is saved (no ATWR). If the radio does not answer, the glove carries on and
 * sends with the radio's saved settings. */
static void xbee_set_broadcast(void)
{
  char id[12] = "", ch[12] = "", my[12] = "", dl[12] = "", ok[12] = "";
  char buf[128];

  __HAL_UART_CLEAR_OREFLAG(&huart1);
  osDelay(XBEE_GUARD_MS);                            /* silence before +++ */
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)"+++", 3U, XBEE_AT_REPLY_MS);
  if (!xbee_read_line(ok, sizeof(ok), XBEE_GUARD_MS + XBEE_AT_REPLY_MS) || (strcmp(ok, "OK") != 0)) {
    log_line("Send_Task: XBee did not answer +++ (check DIN<-PA9, DOUT->PA10, power, 9600 baud); using its saved settings\r\n");
    return;
  }
  (void)xbee_cmd("ATID\r", id, sizeof(id));          /* PAN ID: must match the car's radio */
  (void)xbee_cmd("ATCH\r", ch, sizeof(ch));          /* channel: must match too            */
  (void)xbee_cmd("ATMY\r", my, sizeof(my));
  (void)xbee_cmd("ATDL\r", dl, sizeof(dl));
  bool set = true;
#if XBEE_FORCE_NETWORK
  set = xbee_cmd("ATID" XBEE_PAN_ID "\r", ok, sizeof(ok)) && (strcmp(ok, "OK") == 0)
     && xbee_cmd("ATCH" XBEE_CHANNEL "\r", ok, sizeof(ok)) && (strcmp(ok, "OK") == 0);
#endif
  /* Broadcast, so whichever radio is on the car hears the glove. */
  set = set && xbee_cmd("ATDH0\r", ok, sizeof(ok)) && (strcmp(ok, "OK") == 0)
            && xbee_cmd("ATDLFFFF\r", ok, sizeof(ok)) && (strcmp(ok, "OK") == 0);
  (void)xbee_cmd("ATCN\r", ok, sizeof(ok));          /* apply and go back to transparent mode */
#if XBEE_FORCE_NETWORK
  const char *now = "now PAN=" XBEE_PAN_ID " CH=" XBEE_CHANNEL " DL=FFFF (broadcast, not saved)";
#else
  const char *now = "kept PAN and CH, now DL=FFFF (broadcast, not saved)";
#endif
  (void)snprintf(buf, sizeof(buf), "Send_Task: XBee PAN=%s CH=%s MY=%s DL=%s; %s\r\n",
                 id, ch, my, dl, set ? now : "setting it FAILED (left as it was)");
  log_line(buf);
}
#endif

/* Count a miss if this pass finished later than release + D (1 ms resolution). */
static inline void check_deadline(uint32_t release, uint32_t deadline_ms, volatile uint32_t *miss)
{
  if ((uint32_t)(osKernelGetTickCount() - release) > deadline_ms) {
    *miss = *miss + 1U;
  }
}

/* Send_Task is the only writer of TX_OK_EVENT / TX_FAIL_EVENT: set one, clear the other. */
static void set_link_result(bool ok)
{
  if (ok) {
    (void)osEventFlagsSet(linkEventsHandle, TX_OK_EVENT);
    (void)osEventFlagsClear(linkEventsHandle, TX_FAIL_EVENT);
  } else {
    (void)osEventFlagsSet(linkEventsHandle, TX_FAIL_EVENT);
    (void)osEventFlagsClear(linkEventsHandle, TX_OK_EVENT);
  }
}

#if USE_TX_IRQ
/* ---- Interrupt callback: it only notifies ("ISRs set flags; tasks act") ---- */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == NRF_IRQ_Pin) {              /* B1 (PC13) shares EXTI15_10: check the pin */
    NRF24_OnIrq();
    (void)osSemaphoreRelease(txSemaphoreHandle);
  }
}
#endif
/* USER CODE END Application */

