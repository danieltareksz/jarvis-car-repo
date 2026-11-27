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
#include "gesture_logic.h"
#include "mpu6050.h"
#include "nrf24.h"
#include "link_frame.h"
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
volatile uint32_t g_miss_sensor = 0U;
volatile uint32_t g_miss_gesture = 0U;
volatile uint32_t g_miss_send = 0U;
volatile uint32_t g_miss_led = 0U;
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
static void logLine(const char *text);
static bool readTilt(Tilt_t *tilt);
static void reportMpu(void);
static void reportBias(Tilt_t bias);
static bool sendPacket(const RadioPacket_t *pkt);
static void setLinkResult(bool ok);
static void postCommand(uint8_t cmd, uint8_t *last_posted);
static void printAngles(Angles_t a, Command_t cls, uint8_t cmd);
static inline void checkDeadline(uint32_t release, uint32_t deadline_ms, volatile uint32_t *miss);
#if !LINK_USE_XBEE
static void startNrf24(void);
static void reportRadio(const char *task, NRF24_Status_t st);
#endif
#if LINK_USE_XBEE && XBEE_SET_BROADCAST
static void xbeeSetBroadcast(void);
#endif
#if DEBUG_PRINT && DEBUG_ANGLES
static void printThresholds(void);
#endif
#if DEBUG_PRINT
static void printDeadlineMisses(void);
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
  taskDISABLE_INTERRUPTS();
  for(;;) {}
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
  for(;;)
  {
    osDelay(osWaitForever);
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
  bool sensor_ok = MPU6050_Init(&hi2c1) == MPU6050_OK;
  if(!sensor_ok) {
    reportMpu();
  }
  else {
    logLine("Sensor_Task: hold the hand level, calibrating\r\n");
  }
  BiasCal_t cal;
  TiltFilter_t filter;
  BiasCal_Reset(&cal);
  TiltFilter_Reset(&filter);
  bool cal_reported = false;
  uint32_t next = osKernelGetTickCount();

  for(;;)
  {
    Tilt_t tilt;
    if(!sensor_ok) {
      sensor_ok = MPU6050_Init(&hi2c1) == MPU6050_OK;
      if(sensor_ok) {logLine("Sensor_Task: MPU6050 found, hold the hand level, calibrating\r\n");}
    }
    else if(readTilt(&tilt)) {
      if(!BiasCal_Done(&cal)) {
        BiasCal_Add(&cal, tilt);
      }
      else {
        if(!cal_reported) {
          cal_reported = true;
          reportBias(BiasCal_Bias(&cal));
        }
        tilt = Gesture_RemoveBias(tilt, BiasCal_Bias(&cal));
        tilt = TiltFilter_Update(&filter, tilt);
        Angles_t angles = Gesture_ToCdeg(tilt);
        osMessageQueuePut(angleQueueHandle, &angles, 0U, 0U);
      }
    }
    checkDeadline(next, SENSOR_DEADLINE_MS, &g_miss_sensor);
    next += SENSOR_PERIOD_MS;
    osDelayUntil(next);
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
#if LINK_USE_XBEE
  logLine("Send_Task: link = XBee on USART1 (PA9 TX, PA10 RX, 9600 8N1)\r\n");
#if XBEE_SET_BROADCAST
  xbeeSetBroadcast();
#endif
#else
  startNrf24();
  logLine("Send_Task: link = nRF24 on SPI2, radio ready\r\n");
#endif

  uint8_t current_cmd = CMD_STOP;
  uint8_t seq = 0;
#if !LINK_USE_XBEE && USE_TX_IRQ
  osSemaphoreAcquire(txSemaphoreHandle, 0U);
#endif

  for(;;)
  {
    uint8_t cmd = CMD_STOP;
    if(osMessageQueueGet(cmdQueueHandle, &cmd, NULL, RADIO_HEARTBEAT_MS) == osOK) {current_cmd = cmd;}
    uint32_t release = osKernelGetTickCount();

    RadioPacket_t pkt = {.seq = seq, .cmd = current_cmd, .speed = GLOVE_SPEED_PCT};
    seq++;
    setLinkResult(sendPacket(&pkt));
#if LINK_USE_XBEE
    checkDeadline(release, XBEE_SEND_DEADLINE_MS, &g_miss_send);
#else
    checkDeadline(release, SEND_DEADLINE_MS, &g_miss_send);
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
  Debounce_t debounce;
  Debounce_Reset(&debounce);
  uint8_t last_posted = CMD_STOP;
  uint32_t readings = 0;
#if DEBUG_PRINT && DEBUG_ANGLES
  printThresholds();
#endif

  for(;;)
  {
    Angles_t angles;
    osStatus_t got = osMessageQueueGet(angleQueueHandle, &angles, NULL, GESTURE_NO_DATA_MS);
    uint32_t release = osKernelGetTickCount();

    if(got == osOK) {
      Command_t out;
      Command_t cls = Gesture_Classify(angles);
      if(Debounce_Update(&debounce, cls, &out)) {postCommand(out, &last_posted);}
      readings++;
      if(readings % ANGLES_PRINT_EVERY == 0U) {printAngles(angles, cls, last_posted);}
      checkDeadline(release, GESTURE_DEADLINE_MS, &g_miss_gesture);
    }
    else if(got == osErrorTimeout) {
      Debounce_Reset(&debounce);
      if(last_posted != CMD_STOP) {postCommand(CMD_STOP, &last_posted);}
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
  uint32_t next = osKernelGetTickCount();
  uint32_t periods = 0;
#if LINK_USE_XBEE
  logLine("Jarvis Glove: tasks running (link: XBee)\r\n");
#else
  logLine("Jarvis Glove: tasks running (link: nRF24)\r\n");
#endif

  for(;;)
  {
    uint32_t flags = osEventFlagsGet(linkEventsHandle);
    if(flags & osFlagsError) {flags = 0U;}
    if(flags & TX_OK_EVENT) {
      HAL_GPIO_WritePin(LINK_LED_GPIO_Port, LINK_LED_Pin, GPIO_PIN_SET);
    }
    else if(flags & TX_FAIL_EVENT) {
      HAL_GPIO_TogglePin(LINK_LED_GPIO_Port, LINK_LED_Pin);
    }
    else {
      HAL_GPIO_WritePin(LINK_LED_GPIO_Port, LINK_LED_Pin, GPIO_PIN_RESET);
    }

    periods++;
#if DEBUG_PRINT
    if(periods % LED_REPORT_PERIODS == 0U) {printDeadlineMisses();}
#endif
#if DEBUG_STATS
    if(periods % LED_STATS_PERIODS == 0U) {
      static char stats[512];
      vTaskGetRunTimeStats(stats);
      logLine(stats);
    }
#endif
    checkDeadline(next, LED_DEADLINE_MS, &g_miss_led);
    next += LED_PERIOD_MS;
    osDelayUntil(next);
  }
  /* USER CODE END StartLEDTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void logLine(const char *text)
{
#if DEBUG_PRINT
  if(osMutexAcquire(uartMutexHandle, 10U) == osOK) {
    HAL_UART_Transmit(&huart2, (uint8_t *)text, (uint16_t)strlen(text), 100U);
    osMutexRelease(uartMutexHandle);
  }
#endif
}

static bool readTilt(Tilt_t *tilt)
{
  AccelRaw_t raw;
  return MPU6050_ReadAccel(&raw) == MPU6050_OK && Gesture_TiltFromAccel(&raw, tilt);
}

static void reportMpu(void)
{
#if DEBUG_PRINT
  char buf[96];
  uint8_t who = 0;
  MPU6050_Status_t st = MPU6050_ReadWhoAmI(&who);
  snprintf(buf, sizeof(buf), "Sensor_Task: MPU6050 not ready at 0x68 (code %d, WHO_AM_I=0x%02X); I2C1 scan:",
           (int)st, (unsigned)((st == MPU6050_OK) ? who : 0U));
  logLine(buf);
  uint32_t found = 0;
  for(uint16_t addr = 1; addr < 128U; addr++) {
    if(HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 1U, MPU6050_I2C_TIMEOUT_MS) == HAL_OK) {
      snprintf(buf, sizeof(buf), " 0x%02X", (unsigned)addr);
      logLine(buf);
      found++;
    }
  }
  logLine((found == 0) ? " nothing (check 3.3 V, GND, SCL=PB8, SDA=PB9, pull-ups); retrying\r\n" : " ; retrying\r\n");
#endif
}

static void reportBias(Tilt_t bias)
{
  Angles_t b = Gesture_ToCdeg(bias);
  char buf[96];
  snprintf(buf, sizeof(buf), "Sensor_Task: calibration done, bias pitch=%d roll=%d cdeg\r\n",
           (int)b.pitch_cdeg, (int)b.roll_cdeg);
  logLine(buf);
}

static bool sendPacket(const RadioPacket_t *pkt)
{
#if LINK_USE_XBEE
  /* transparent mode has no ACK: a finished UART send is all the glove can know */
  uint8_t frame[LINK_FRAME_SIZE];
  LinkFrame_Encode(pkt, frame);
  return HAL_UART_Transmit(&huart1, frame, LINK_FRAME_SIZE, XBEE_TX_TIMEOUT_MS) == HAL_OK;
#elif USE_TX_IRQ
  osSemaphoreAcquire(txSemaphoreHandle, 0U);
  if(NRF24_StartSend((const uint8_t *)pkt, RADIO_PAYLOAD_SIZE) != NRF24_OK) {return false;}
  if(osSemaphoreAcquire(txSemaphoreHandle, NRF24_TX_TIMEOUT_MS) != osOK) {
    NRF24_FinishSend();
    return false;
  }
  return NRF24_FinishSend() == NRF24_OK;
#else
  return NRF24_Send((const uint8_t *)pkt, RADIO_PAYLOAD_SIZE) == NRF24_OK;
#endif
}

static void setLinkResult(bool ok)
{
  if(ok) {
    osEventFlagsSet(linkEventsHandle, TX_OK_EVENT);
    osEventFlagsClear(linkEventsHandle, TX_FAIL_EVENT);
  }
  else {
    osEventFlagsSet(linkEventsHandle, TX_FAIL_EVENT);
    osEventFlagsClear(linkEventsHandle, TX_OK_EVENT);
  }
}

static void postCommand(uint8_t cmd, uint8_t *last_posted)
{
  if(osMessageQueuePut(cmdQueueHandle, &cmd, 0U, 0U) == osOK) {*last_posted = cmd;}
}

static void printAngles(Angles_t a, Command_t cls, uint8_t cmd)
{
#if DEBUG_PRINT && DEBUG_ANGLES
  static const char *const cmd_names[CMD_COUNT] = {"STOP", "FORWARD", "BACKWARD", "LEFT", "RIGHT"};
  int32_t p = a.pitch_cdeg, r = a.roll_cdeg;
  int32_t pa = (p < 0) ? -p : p, ra = (r < 0) ? -r : r;
  char buf[96];
  snprintf(buf, sizeof(buf), "pitch=%c%3ld.%02ld roll=%c%3ld.%02ld deg  class=%-8s sent=%s\r\n",
           (p < 0) ? '-' : '+', (long)(pa / 100), (long)(pa % 100),
           (r < 0) ? '-' : '+', (long)(ra / 100), (long)(ra % 100),
           cmd_names[cls], cmd_names[(cmd < CMD_COUNT) ? cmd : 0U]);
  logLine(buf);
#endif
}

#if DEBUG_PRINT && DEBUG_ANGLES
static void printThresholds(void)
{
  char buf[96];
  snprintf(buf, sizeof(buf), "Angles: STOP inside +/-%d.%02d deg, move at +/-%d.%02d deg or more\r\n",
           GESTURE_DEADZONE_CDEG / 100, GESTURE_DEADZONE_CDEG % 100,
           GESTURE_THRESHOLD_CDEG / 100, GESTURE_THRESHOLD_CDEG % 100);
  logLine(buf);
}
#endif

#if DEBUG_PRINT
static void printDeadlineMisses(void)
{
  uint32_t s = g_miss_sensor, g = g_miss_gesture, t = g_miss_send, l = g_miss_led;
  if((s | g | t | l) == 0U) {return;}
  char buf[128];
  snprintf(buf, sizeof(buf), "deadline misses: sensor=%lu gesture=%lu send=%lu led=%lu\r\n",
           (unsigned long)s, (unsigned long)g, (unsigned long)t, (unsigned long)l);
  logLine(buf);
}
#endif

static inline void checkDeadline(uint32_t release, uint32_t deadline_ms, volatile uint32_t *miss)
{
  if(osKernelGetTickCount() - release > deadline_ms) {*miss = *miss + 1U;}
}

#if !LINK_USE_XBEE
static void startNrf24(void)
{
  NRF24_Status_t st = NRF24_Init(&hspi2, NRF24_ROLE_TX);
  if(st == NRF24_OK) {return;}
  reportRadio("Send_Task", st);
  do {
    setLinkResult(false);
    osDelay(NRF24_RETRY_MS);
  } while(NRF24_Init(&hspi2, NRF24_ROLE_TX) != NRF24_OK);
}

static void reportRadio(const char *task, NRF24_Status_t st)
{
#if DEBUG_PRINT
  uint8_t status = 0, ch = 0;
  NRF24_GetStatus(&status);
  NRF24_ReadReg(NRF24_REG_RF_CH, &ch);
  char buf[128];
  snprintf(buf, sizeof(buf), "%s: nRF24 init failed (code %d), STATUS=0x%02X RF_CH=0x%02X (want 0x%02X); retrying every second\r\n",
           task, (int)st, (unsigned)status, (unsigned)ch, (unsigned)RADIO_CHANNEL);
  logLine(buf);
#endif
}
#endif

#if LINK_USE_XBEE && XBEE_SET_BROADCAST
static bool xbeeReadLine(char *buf, uint32_t len, uint32_t timeout_ms)
{
  uint32_t n = 0;
  uint32_t start = osKernelGetTickCount();
  while(osKernelGetTickCount() - start < timeout_ms) {
    uint8_t c;
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    if(HAL_UART_Receive(&huart1, &c, 1U, 0U) != HAL_OK) {
      osDelay(1U);
      continue;
    }
    if(c == '\r') {
      buf[n] = '\0';
      return true;
    }
    if(n + 1U < len) {
      buf[n] = (char)c;
      n++;
    }
  }
  buf[n] = '\0';
  return false;
}

static bool xbeeCommand(const char *cmd, char *reply, uint32_t len)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)cmd, (uint16_t)strlen(cmd), XBEE_AT_REPLY_MS);
  return xbeeReadLine(reply, len, XBEE_AT_REPLY_MS);
}

static bool xbeeCommandOk(const char *cmd, char *reply, uint32_t len)
{
  return xbeeCommand(cmd, reply, len) && strcmp(reply, "OK") == 0;
}

static void xbeeSetBroadcast(void)
{
  char id[12] = "", ch[12] = "", my[12] = "", dl[12] = "", ok[12] = "";
  char buf[128];

  __HAL_UART_CLEAR_OREFLAG(&huart1);
  osDelay(XBEE_GUARD_MS);
  HAL_UART_Transmit(&huart1, (uint8_t *)"+++", 3U, XBEE_AT_REPLY_MS);
  if(!xbeeReadLine(ok, sizeof(ok), XBEE_GUARD_MS + XBEE_AT_REPLY_MS) || strcmp(ok, "OK") != 0) {
    logLine("Send_Task: XBee did not answer +++ (check DIN<-PA9, DOUT->PA10, power, 9600 baud); using its saved settings\r\n");
    return;
  }
  xbeeCommand("ATID\r", id, sizeof(id));
  xbeeCommand("ATCH\r", ch, sizeof(ch));
  xbeeCommand("ATMY\r", my, sizeof(my));
  xbeeCommand("ATDL\r", dl, sizeof(dl));
  bool set = true;
#if XBEE_FORCE_NETWORK
  set = xbeeCommandOk("ATID" XBEE_PAN_ID "\r", ok, sizeof(ok)) && xbeeCommandOk("ATCH" XBEE_CHANNEL "\r", ok, sizeof(ok));
#endif
  set = set && xbeeCommandOk("ATDH0\r", ok, sizeof(ok)) && xbeeCommandOk("ATDLFFFF\r", ok, sizeof(ok));
  xbeeCommand("ATCN\r", ok, sizeof(ok));
#if XBEE_FORCE_NETWORK
  const char *now = "now PAN=" XBEE_PAN_ID " CH=" XBEE_CHANNEL " DL=FFFF (broadcast, not saved)";
#else
  const char *now = "kept PAN and CH, now DL=FFFF (broadcast, not saved)";
#endif
  snprintf(buf, sizeof(buf), "Send_Task: XBee PAN=%s CH=%s MY=%s DL=%s; %s\r\n",
           id, ch, my, dl, set ? now : "setting it FAILED (left as it was)");
  logLine(buf);
}
#endif

#if USE_TX_IRQ
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if(GPIO_Pin == NRF_IRQ_Pin) {
    NRF24_OnIrq();
    osSemaphoreRelease(txSemaphoreHandle);
  }
}
#endif
/* USER CODE END Application */

