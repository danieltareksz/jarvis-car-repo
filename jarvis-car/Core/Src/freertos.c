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
#include "tim.h"
#include "iwdg.h"
#include "app_config.h"
#include "protocol.h"
#include "drive_logic.h"
#include "actuators.h"
#include "hcsr04.h"
#include "nrf24.h"
#include "packet_logic.h"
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
volatile uint32_t g_miss_receive = 0U;
volatile uint32_t g_rx_packets = 0U;
volatile uint8_t g_rx_last_cmd = 0U;
volatile uint32_t g_miss_motor = 0U;
volatile uint32_t g_miss_distance = 0U;
volatile uint32_t g_sonar_cm = 0U;
volatile uint32_t g_sonar_pings = 0U;
volatile uint32_t g_sonar_echoes = 0U;
volatile uint32_t g_miss_led = 0U;
#if LINK_USE_XBEE
static LinkRing_t xbee_ring;
static uint8_t xbee_rx_byte;
volatile uint32_t g_xbee_uart_errors = 0U;
volatile uint32_t g_xbee_frames_bad = 0U;
volatile uint32_t g_xbee_bytes_skip = 0U;
#endif
/* USER CODE END Variables */
/* Definitions for DefaultTask */
osThreadId_t DefaultTaskHandle;
const osThreadAttr_t DefaultTask_attributes = {
  .name = "DefaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Receive_Task */
osThreadId_t Receive_TaskHandle;
const osThreadAttr_t Receive_Task_attributes = {
  .name = "Receive_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for Motor_Task */
osThreadId_t Motor_TaskHandle;
const osThreadAttr_t Motor_Task_attributes = {
  .name = "Motor_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Distance_Task */
osThreadId_t Distance_TaskHandle;
const osThreadAttr_t Distance_Task_attributes = {
  .name = "Distance_Task",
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
/* Definitions for rxCmdQueue */
osMessageQueueId_t rxCmdQueueHandle;
const osMessageQueueAttr_t rxCmdQueue_attributes = {
  .name = "rxCmdQueue"
};
/* Definitions for uartMutex */
osMutexId_t uartMutexHandle;
const osMutexAttr_t uartMutex_attributes = {
  .name = "uartMutex"
};
/* Definitions for rfSemaphore */
osSemaphoreId_t rfSemaphoreHandle;
const osSemaphoreAttr_t rfSemaphore_attributes = {
  .name = "rfSemaphore"
};
/* Definitions for echoSemaphore */
osSemaphoreId_t echoSemaphoreHandle;
const osSemaphoreAttr_t echoSemaphore_attributes = {
  .name = "echoSemaphore"
};
/* Definitions for robotEvents */
osEventFlagsId_t robotEventsHandle;
const osEventFlagsAttr_t robotEvents_attributes = {
  .name = "robotEvents"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void logLine(const char *text);
static void forwardIfValid(const uint8_t raw[RADIO_PAYLOAD_SIZE]);
static void setRobotEvent(uint32_t event, bool on);
static bool readEvents(uint32_t *flags);
static inline void checkDeadline(uint32_t release, uint32_t deadline_ms, volatile uint32_t *miss);
#if LINK_USE_XBEE
static void xbeeArmRx(void);
#if XBEE_SET_NETWORK
static void xbeeSetNetwork(void);
#endif
#else
static void startNrf24(void);
static void drainNrf24(void);
static void reportRadio(const char *task, NRF24_Status_t st);
#endif
#if DEBUG_PRINT
static void printRadioReport(bool link_ok);
static void printSonarReport(bool obstacle);
static void printDeadlineMisses(void);
#endif
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartReceiveTask(void *argument);
void StartMotorTask(void *argument);
void StartDistanceTask(void *argument);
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
  /* creation of rfSemaphore */
  rfSemaphoreHandle = osSemaphoreNew(1, 0, &rfSemaphore_attributes);

  /* creation of echoSemaphore */
  echoSemaphoreHandle = osSemaphoreNew(1, 0, &echoSemaphore_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of rxCmdQueue */
  rxCmdQueueHandle = osMessageQueueNew (5, sizeof(uint8_t), &rxCmdQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of DefaultTask */
  DefaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &DefaultTask_attributes);

  /* creation of Receive_Task */
  Receive_TaskHandle = osThreadNew(StartReceiveTask, NULL, &Receive_Task_attributes);

  /* creation of Motor_Task */
  Motor_TaskHandle = osThreadNew(StartMotorTask, NULL, &Motor_Task_attributes);

  /* creation of Distance_Task */
  Distance_TaskHandle = osThreadNew(StartDistanceTask, NULL, &Distance_Task_attributes);

  /* creation of LED_Task */
  LED_TaskHandle = osThreadNew(StartLEDTask, NULL, &LED_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* creation of robotEvents */
  robotEventsHandle = osEventFlagsNew(&robotEvents_attributes);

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

/* USER CODE BEGIN Header_StartReceiveTask */
/**
* @brief Function implementing the Receive_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartReceiveTask */
void StartReceiveTask(void *argument)
{
  /* USER CODE BEGIN StartReceiveTask */
#if LINK_USE_XBEE
  LinkDecoder_t decoder;
  LinkDecoder_Reset(&decoder);
  LinkRing_Reset(&xbee_ring);
  osSemaphoreAcquire(rfSemaphoreHandle, 0U);
  xbeeArmRx();
#if XBEE_SET_NETWORK
  xbeeSetNetwork();
  uint8_t leftover;
  while(LinkRing_Get(&xbee_ring, &leftover)) {}
#endif
  logLine("Receive_Task: link = XBee on USART1 (PA9 TX, PA10 RX, 9600 8N1), listening\r\n");

  for(;;)
  {
    osStatus_t got = osSemaphoreAcquire(rfSemaphoreHandle, RECEIVE_ALIVE_MS);
    uint32_t release = osKernelGetTickCount();

    uint8_t byte;
    RadioPacket_t frame;
    while(LinkRing_Get(&xbee_ring, &byte)) {
      if(LinkDecoder_Push(&decoder, byte, &frame)) {
        const uint8_t raw[RADIO_PAYLOAD_SIZE] = {frame.seq, frame.cmd, frame.speed};
        forwardIfValid(raw);
      }
    }
    g_xbee_frames_bad = decoder.frames_bad;
    g_xbee_bytes_skip = decoder.bytes_skipped;

    if(got == osOK) {
      checkDeadline(release, RECEIVE_DEADLINE_MS, &g_miss_receive);
    }
    else if(huart1.RxState == HAL_UART_STATE_READY) {
      xbeeArmRx();
    }
    osEventFlagsSet(robotEventsHandle, ALIVE_RECEIVE);
  }
#else
  startNrf24();
  logLine("Receive_Task: radio listening\r\n");
  osSemaphoreAcquire(rfSemaphoreHandle, 0U);

  for(;;)
  {
    osStatus_t got = osSemaphoreAcquire(rfSemaphoreHandle, RECEIVE_ALIVE_MS);
    uint32_t release = osKernelGetTickCount();
    if(got == osOK || NRF24_IrqPinActive()) {drainNrf24();}
    if(got == osOK) {checkDeadline(release, RECEIVE_DEADLINE_MS, &g_miss_receive);}
    osEventFlagsSet(robotEventsHandle, ALIVE_RECEIVE);
  }
#endif
  /* USER CODE END StartReceiveTask */
}

/* USER CODE BEGIN Header_StartMotorTask */
/**
* @brief Function implementing the Motor_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void *argument)
{
  /* USER CODE BEGIN StartMotorTask */
  Actuators_SafeState();
  uint8_t current_cmd = CMD_STOP;
  uint32_t last_rx = osKernelGetTickCount();

  for(;;)
  {
    uint8_t cmd = CMD_STOP;
    osStatus_t got = osMessageQueueGet(rxCmdQueueHandle, &cmd, NULL, MOTOR_TASK_TIMEOUT_MS);
    uint32_t release = osKernelGetTickCount();
    if(got == osOK) {
      current_cmd = cmd;
      last_rx = release;
    }

    bool link_ok = Drive_LinkOk(release, last_rx, LINK_TIMEOUT_MS);
    setRobotEvent(CONNECTION_LOST_EVENT, !link_ok);

    uint32_t flags = 0U;
    bool flags_ok = readEvents(&flags);
    bool obstacle = !flags_ok || (flags & OBSTACLE_EVENT) != 0U;
    DriveOutputs_t out = Drive_Compute(current_cmd, link_ok, obstacle, DRIVE_DUTY_PCT);
    Actuators_Apply(&out);

    if(flags_ok && (flags & ALIVE_ALL) == ALIVE_ALL) {
      HAL_IWDG_Refresh(&hiwdg);
      osEventFlagsClear(robotEventsHandle, ALIVE_ALL);
    }
    checkDeadline(release, MOTOR_DEADLINE_MS, &g_miss_motor);
  }
  /* USER CODE END StartMotorTask */
}

/* USER CODE BEGIN Header_StartDistanceTask */
/**
* @brief Function implementing the Distance_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDistanceTask */
void StartDistanceTask(void *argument)
{
  /* USER CODE BEGIN StartDistanceTask */
  bool obstacle = false;
  uint32_t next = osKernelGetTickCount();

  for(;;)
  {
#if USE_ECHO_SEMAPHORE
    osSemaphoreAcquire(echoSemaphoreHandle, 0U);
    HCSR04_Trigger();
    osSemaphoreAcquire(echoSemaphoreHandle, DISTANCE_ECHO_WAIT_MS);
#else
    HCSR04_Trigger();
    osDelay(DISTANCE_ECHO_WAIT_MS);
#endif
    uint32_t cm = HCSR04_ReadDistanceCm();
    g_sonar_cm = cm;
    g_sonar_pings++;
    if(cm != ECHO_DISTANCE_CLEAR) {g_sonar_echoes++;}

    obstacle = Drive_ObstacleUpdate(obstacle, cm);
    setRobotEvent(OBSTACLE_EVENT, obstacle);
    osEventFlagsSet(robotEventsHandle, ALIVE_DISTANCE);

    checkDeadline(next, DISTANCE_DEADLINE_MS, &g_miss_distance);
    next += DISTANCE_PERIOD_MS;
    osDelayUntil(next);
  }
  /* USER CODE END StartDistanceTask */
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
  logLine("Jarvis Car: tasks running (link: XBee)\r\n");
#else
  logLine("Jarvis Car: tasks running (link: nRF24)\r\n");
#endif

  for(;;)
  {
    uint32_t flags = 0U;
    readEvents(&flags);
    bool link_ok = (flags & CONNECTION_LOST_EVENT) == 0U;
    bool obstacle = (flags & OBSTACLE_EVENT) != 0U;
    HAL_GPIO_WritePin(LINK_LED_GPIO_Port, LINK_LED_Pin, link_ok ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(OBST_LED_GPIO_Port, OBST_LED_Pin, obstacle ? GPIO_PIN_SET : GPIO_PIN_RESET);
    osEventFlagsSet(robotEventsHandle, ALIVE_LED);

    periods++;
#if DEBUG_PRINT
    if(periods % RX_REPORT_PERIODS == 0U) {
      printRadioReport(link_ok);
      printSonarReport(obstacle);
    }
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

static void forwardIfValid(const uint8_t raw[RADIO_PAYLOAD_SIZE])
{
  RadioPacket_t pkt;
  if(!Packet_Decode(raw, RADIO_PAYLOAD_SIZE, &pkt)) {return;}
  uint8_t cmd = pkt.cmd;
  osMessageQueuePut(rxCmdQueueHandle, &cmd, 0U, 0U);
  g_rx_packets++;
  g_rx_last_cmd = cmd;
}

static void setRobotEvent(uint32_t event, bool on)
{
  if(on) {
    osEventFlagsSet(robotEventsHandle, event);
  }
  else {
    osEventFlagsClear(robotEventsHandle, event);
  }
}

static bool readEvents(uint32_t *flags)
{
  uint32_t f = osEventFlagsGet(robotEventsHandle);
  if(f & osFlagsError) {return false;}
  *flags = f;
  return true;
}

static inline void checkDeadline(uint32_t release, uint32_t deadline_ms, volatile uint32_t *miss)
{
  if(osKernelGetTickCount() - release > deadline_ms) {*miss = *miss + 1U;}
}

#if DEBUG_PRINT
static const char *cmdName(uint8_t cmd)
{
  static const char *const names[CMD_COUNT] = {"STOP", "FORWARD", "BACKWARD", "LEFT", "RIGHT"};
  return (cmd < CMD_COUNT) ? names[cmd] : "?";
}

static void printRadioReport(bool link_ok)
{
  static uint32_t rx_prev = 0;
  uint32_t rx_now = g_rx_packets;
  uint8_t last = g_rx_last_cmd;
  char buf[192];
#if LINK_USE_XBEE
  static uint32_t bytes_prev = 0;
  uint32_t bytes_now = xbee_ring.head;
  snprintf(buf, sizeof(buf), "xbee: %lu frames/s, %lu bytes/s, last cmd=%s, link=%s (bad frames=%lu, skipped bytes=%lu, uart errors=%lu, ring drops=%lu)\r\n",
           (unsigned long)(rx_now - rx_prev), (unsigned long)(bytes_now - bytes_prev), cmdName(last), link_ok ? "OK" : "LOST",
           (unsigned long)g_xbee_frames_bad, (unsigned long)g_xbee_bytes_skip,
           (unsigned long)g_xbee_uart_errors, (unsigned long)xbee_ring.dropped);
  bytes_prev = bytes_now;
#else
  snprintf(buf, sizeof(buf), "radio: %lu packets/s, last cmd=%s, link=%s\r\n",
           (unsigned long)(rx_now - rx_prev), cmdName(last), link_ok ? "OK" : "LOST");
#endif
  logLine(buf);
  rx_prev = rx_now;
}

static void printSonarReport(bool obstacle)
{
  static uint32_t pings_prev = 0, echoes_prev = 0;
  uint32_t cm = g_sonar_cm, pings = g_sonar_pings, echoes = g_sonar_echoes;
  char buf[96];
  if(cm == ECHO_DISTANCE_CLEAR) {
    snprintf(buf, sizeof(buf), "sonar: no echo (clear), %lu of %lu pings echoed, OBSTACLE=%u\r\n",
             (unsigned long)(echoes - echoes_prev), (unsigned long)(pings - pings_prev), obstacle ? 1U : 0U);
  }
  else {
    snprintf(buf, sizeof(buf), "sonar: %lu cm, %lu of %lu pings echoed, OBSTACLE=%u (set <%u, clear >%u cm)\r\n",
             (unsigned long)cm, (unsigned long)(echoes - echoes_prev), (unsigned long)(pings - pings_prev),
             obstacle ? 1U : 0U, (unsigned)OBSTACLE_SET_CM, (unsigned)OBSTACLE_CLEAR_CM);
  }
  logLine(buf);
  pings_prev = pings;
  echoes_prev = echoes;
}

static void printDeadlineMisses(void)
{
  uint32_t r = g_miss_receive, m = g_miss_motor, d = g_miss_distance, l = g_miss_led;
  if((r | m | d | l) == 0U) {return;}
  char buf[128];
  snprintf(buf, sizeof(buf), "deadline misses: receive=%lu motor=%lu distance=%lu led=%lu\r\n",
           (unsigned long)r, (unsigned long)m, (unsigned long)d, (unsigned long)l);
  logLine(buf);
}
#endif

#if !LINK_USE_XBEE
static void startNrf24(void)
{
  NRF24_Status_t st = NRF24_Init(&hspi2, NRF24_ROLE_RX);
  if(st != NRF24_OK) {reportRadio("Receive_Task", st);}
  uint32_t waited_ms = 0;
  while(st != NRF24_OK) {
    osEventFlagsSet(robotEventsHandle, ALIVE_RECEIVE);
    osDelay(RECEIVE_ALIVE_MS);
    waited_ms += RECEIVE_ALIVE_MS;
    if(waited_ms >= NRF24_RETRY_MS) {
      waited_ms = 0;
      st = NRF24_Init(&hspi2, NRF24_ROLE_RX);
    }
  }
}

static void drainNrf24(void)
{
  /* clear first, so a packet that lands during the drain makes a new IRQ edge */
  NRF24_ClearIrqFlags();
  bool avail = false;
  while(NRF24_RxAvailable(&avail) == NRF24_OK && avail) {
    uint8_t raw[RADIO_PAYLOAD_SIZE];
    if(NRF24_ReadPayload(raw, RADIO_PAYLOAD_SIZE) != NRF24_OK) {break;}
    forwardIfValid(raw);
  }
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

#if LINK_USE_XBEE && XBEE_SET_NETWORK
static void receiveCheckIn(void) {osEventFlagsSet(robotEventsHandle, ALIVE_RECEIVE);}

static void waitCheckingIn(uint32_t ms)
{
  while(ms > 0) {
    uint32_t step = (ms > RECEIVE_ALIVE_MS) ? RECEIVE_ALIVE_MS : ms;
    osDelay(step);
    ms -= step;
    receiveCheckIn();
  }
}

/* sleeps on rfSemaphore: a busy wait here starves Motor_Task and the IWDG resets the board */
static bool xbeeReadLine(char *buf, uint32_t len, uint32_t timeout_ms)
{
  uint32_t n = 0;
  uint32_t start = osKernelGetTickCount();
  for(;;) {
    uint8_t c;
    while(LinkRing_Get(&xbee_ring, &c)) {
      if(c == '\r') {
        buf[n] = '\0';
        return true;
      }
      if(n + 1U < len) {
        buf[n] = (char)c;
        n++;
      }
    }
    if(osKernelGetTickCount() - start >= timeout_ms) {break;}
    osSemaphoreAcquire(rfSemaphoreHandle, XBEE_AT_POLL_MS);
    receiveCheckIn();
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

static void xbeeSetNetwork(void)
{
  char id[12] = "", ch[12] = "", my[12] = "", ok[12] = "";
  char buf[128];

  waitCheckingIn(XBEE_GUARD_MS);
  HAL_UART_Transmit(&huart1, (uint8_t *)"+++", 3U, XBEE_AT_REPLY_MS);
  if(!xbeeReadLine(ok, sizeof(ok), XBEE_GUARD_MS + XBEE_AT_REPLY_MS) || strcmp(ok, "OK") != 0) {
    logLine("Receive_Task: XBee did not answer +++ (check PA9->DIN, DOUT->PA10, power, 9600 baud); using its saved settings\r\n");
    return;
  }
  xbeeCommand("ATID\r", id, sizeof(id));
  xbeeCommand("ATCH\r", ch, sizeof(ch));
  xbeeCommand("ATMY\r", my, sizeof(my));
  bool set = xbeeCommandOk("ATID" XBEE_PAN_ID "\r", ok, sizeof(ok)) && xbeeCommandOk("ATCH" XBEE_CHANNEL "\r", ok, sizeof(ok));
  xbeeCommand("ATCN\r", ok, sizeof(ok));
  snprintf(buf, sizeof(buf), "Receive_Task: XBee was PAN=%s CH=%s MY=%s; %s\r\n",
           id, ch, my, set ? "now PAN=" XBEE_PAN_ID " CH=" XBEE_CHANNEL " (not saved)" : "setting it FAILED (left as it was)");
  logLine(buf);
}
#endif

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if(GPIO_Pin == NRF_IRQ_Pin) {
    NRF24_OnIrq();
    osSemaphoreRelease(rfSemaphoreHandle);
  }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  HCSR04_OnCapture(htim);
#if USE_ECHO_SEMAPHORE
  uint32_t width_us;
  if(HCSR04_GetEchoWidthUS(&width_us)) {osSemaphoreRelease(echoSemaphoreHandle);}
#endif
}

#if LINK_USE_XBEE
static void xbeeArmRx(void) {HAL_UART_Receive_IT(&huart1, &xbee_rx_byte, 1U);}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if(huart->Instance == USART1) {
    LinkRing_Put(&xbee_ring, xbee_rx_byte);
    xbeeArmRx();
    osSemaphoreRelease(rfSemaphoreHandle);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if(huart->Instance == USART1) {
    g_xbee_uart_errors = g_xbee_uart_errors + 1U;
    xbeeArmRx();
  }
}
#endif
/* USER CODE END Application */

