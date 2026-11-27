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
volatile uint32_t g_miss_receive  = 0U;
/* Radio debug counters: written only by Receive_Task, read by LED_Task. */
volatile uint32_t g_rx_packets    = 0U;
volatile uint8_t  g_rx_last_cmd   = 0U;
volatile uint32_t g_miss_motor    = 0U;
volatile uint32_t g_miss_distance = 0U;
/* Sonar debug counters: written only by Distance_Task, read by LED_Task. */
volatile uint32_t g_sonar_cm      = 0U;   /* last distance, ECHO_DISTANCE_CLEAR = nothing */
volatile uint32_t g_sonar_pings   = 0U;   /* triggers sent                                */
volatile uint32_t g_sonar_echoes  = 0U;   /* triggers that got an echo in range          */
volatile uint32_t g_miss_led      = 0U;
#if LINK_USE_XBEE
/* XBee receive path (D-047). The USART1 RX ISR only stores bytes; Receive_Task
 * decodes them ("ISRs set flags; tasks act"). One writer per variable:
 *   s_xbee_ring.head/.dropped  ISR        s_xbee_ring.tail   Receive_Task
 *   g_xbee_uart_errors         ISR        g_xbee_frames_bad  Receive_Task */
static LinkRing_t s_xbee_ring;
static uint8_t s_xbee_rx_byte;                  /* HAL receives each byte here */
volatile uint32_t g_xbee_uart_errors = 0U;      /* overrun / framing / noise   */
volatile uint32_t g_xbee_frames_bad  = 0U;      /* CRC or cmd rejected         */
volatile uint32_t g_xbee_bytes_skip  = 0U;      /* bytes before a 0xA5 (noise) */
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
static void log_line(const char *text);
#if LINK_USE_XBEE
static void xbee_arm_rx(void);
#if XBEE_SET_NETWORK
static void xbee_set_network(void);
#endif
#else
static void report_radio(const char *task, NRF24_Status_t st);
#endif
static inline void check_deadline(uint32_t release, uint32_t deadline_ms, volatile uint32_t *miss);
static bool get_events(uint32_t *flags);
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
   /* A task overflowed its stack (configCHECK_FOR_STACK_OVERFLOW = 2). Stop
   here: Motor_Task no longer refreshes the IWDG, so the board resets within
   ~500 ms and restarts in the safe state (drive off, servo centred). */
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
  (void)argument;
  for(;;)
  {
    osDelay(osWaitForever);      /* not used: CubeMX would not delete this task (D-033) */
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
  /* Receive_Task (D = 5 ms): radio IRQ -> read every payload -> rxCmdQueue.
   * It never prints in its loop (spec 4.9 S5). It also checks in with the
   * watchdog at least every RECEIVE_ALIVE_MS, even with no packets (D-039). */
  (void)argument;
#if LINK_USE_XBEE
  /* XBee: bytes arrive one at a time on USART1. The RX ISR puts them in
   * s_xbee_ring and releases rfSemaphore; this task drains the ring into the
   * frame decoder. A ring (not decoding in the ISR) keeps the ISR to a few
   * instructions and lets every valid frame take the same path as an nRF
   * packet: Packet_Decode -> rxCmdQueue, from this task, with the same
   * deadline counter and watchdog check-in. No nRF24 init in this mode. */
  LinkDecoder_t decoder;
  LinkDecoder_Reset(&decoder);
  LinkRing_Reset(&s_xbee_ring);
  (void)osSemaphoreAcquire(rfSemaphoreHandle, 0U);   /* start depleted */
  xbee_arm_rx();
#if XBEE_SET_NETWORK
  xbee_set_network();                                /* ~2.3 s; replies arrive through the ring */
  {
    uint8_t leftover;
    while (LinkRing_Get(&s_xbee_ring, &leftover)) {
      /* drop any command-mode bytes so the decoder starts clean */
    }
  }
#endif
  log_line("Receive_Task: link = XBee on USART1 (PA9 TX, PA10 RX, 9600 8N1), listening\r\n");

  for(;;)
  {
    osStatus_t got = osSemaphoreAcquire(rfSemaphoreHandle, RECEIVE_ALIVE_MS);
    uint32_t release = osKernelGetTickCount();

    uint8_t byte;
    RadioPacket_t frame;
    while (LinkRing_Get(&s_xbee_ring, &byte)) {
      if (LinkDecoder_Push(&decoder, byte, &frame)) {
        /* Same checks and queue as an nRF payload. */
        const uint8_t raw[RADIO_PAYLOAD_SIZE] = { frame.seq, frame.cmd, frame.speed };
        RadioPacket_t pkt;
        if (Packet_Decode(raw, RADIO_PAYLOAD_SIZE, &pkt)) {
          uint8_t cmd = pkt.cmd;
          (void)osMessageQueuePut(rxCmdQueueHandle, &cmd, 0U, 0U);   /* never block */
          g_rx_packets++;                            /* radio debug report (LED_Task) */
          g_rx_last_cmd = cmd;
        }                                            /* invalid packets are dropped */
      }
    }
    g_xbee_frames_bad = decoder.frames_bad;
    g_xbee_bytes_skip = decoder.bytes_skipped;

    if (got == osOK) {
      check_deadline(release, RECEIVE_DEADLINE_MS, &g_miss_receive);
    } else if (huart1.RxState == HAL_UART_STATE_READY) {
      /* Quiet for RECEIVE_ALIVE_MS and reception is not armed (an error the
       * callback could not recover from): arm it again, never hang. */
      xbee_arm_rx();
    }
    (void)osEventFlagsSet(robotEventsHandle, ALIVE_RECEIVE);
  }
#else
  NRF24_Status_t rs = NRF24_Init(&hspi2, NRF24_ROLE_RX);
  if (rs != NRF24_OK) {
    report_radio("Receive_Task", rs);
  }
  uint32_t waited_ms = 0U;
  while (rs != NRF24_OK) {
    /* Keep checking in so the IWDG does not reset the board; Motor_Task
     * sees no packets and holds the safe state (link lost). */
    (void)osEventFlagsSet(robotEventsHandle, ALIVE_RECEIVE);
    osDelay(RECEIVE_ALIVE_MS);
    waited_ms += RECEIVE_ALIVE_MS;
    if (waited_ms >= NRF24_RETRY_MS) {
      waited_ms = 0U;
      rs = NRF24_Init(&hspi2, NRF24_ROLE_RX);
    }
  }
  log_line("Receive_Task: radio listening\r\n");
  (void)osSemaphoreAcquire(rfSemaphoreHandle, 0U);   /* start depleted */

  for(;;)
  {
    osStatus_t got = osSemaphoreAcquire(rfSemaphoreHandle, RECEIVE_ALIVE_MS);
    uint32_t release = osKernelGetTickCount();

    /* Also drain on a timeout if IRQ is still low: a missed edge must not
     * leave the FIFO full with the interrupt stuck active. */
    if ((got == osOK) || NRF24_IrqPinActive()) {
      /* Clear the flags FIRST, so a packet that arrives during the drain
       * makes a new falling edge on IRQ. */
      (void)NRF24_ClearIrqFlags();
      bool avail = false;
      while ((NRF24_RxAvailable(&avail) == NRF24_OK) && avail) {
        uint8_t raw[RADIO_PAYLOAD_SIZE];
        RadioPacket_t pkt;
        if (NRF24_ReadPayload(raw, RADIO_PAYLOAD_SIZE) != NRF24_OK) {
          break;                                     /* SPI error: try next wake-up */
        }
        if (Packet_Decode(raw, RADIO_PAYLOAD_SIZE, &pkt)) {
          uint8_t cmd = pkt.cmd;
          (void)osMessageQueuePut(rxCmdQueueHandle, &cmd, 0U, 0U);   /* never block */
          g_rx_packets++;                            /* radio debug report (LED_Task) */
          g_rx_last_cmd = cmd;
        }                                            /* invalid packets are dropped */
      }
    }
    if (got == osOK) {
      check_deadline(release, RECEIVE_DEADLINE_MS, &g_miss_receive);
    }
    (void)osEventFlagsSet(robotEventsHandle, ALIVE_RECEIVE);
  }
#endif /* LINK_USE_XBEE */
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
  /* Motor_Task (D = 50 ms): the ONLY writer of IN1/IN2, TIM3 CH1 and TIM4 CH1,
   * and the only task that refreshes the IWDG (spec 4.6, D-039). Every
   * drive/steering rule is in Drive_Compute(); this task only gathers inputs. */
  (void)argument;
  Actuators_SafeState();                             /* drive off, servo centred */
  uint8_t current_cmd = (uint8_t)CMD_STOP;
  uint32_t last_rx = osKernelGetTickCount();

  for(;;)
  {
    uint8_t cmd = (uint8_t)CMD_STOP;
    osStatus_t got = osMessageQueueGet(rxCmdQueueHandle, &cmd, NULL, MOTOR_TASK_TIMEOUT_MS);
    uint32_t release = osKernelGetTickCount();
    if (got == osOK) {
      current_cmd = cmd;
      last_rx = release;
    }

    bool link_ok = Drive_LinkOk(release, last_rx, LINK_TIMEOUT_MS);
    if (link_ok) {
      (void)osEventFlagsClear(robotEventsHandle, CONNECTION_LOST_EVENT);
    } else {
      (void)osEventFlagsSet(robotEventsHandle, CONNECTION_LOST_EVENT);
    }

    uint32_t flags = 0U;
    bool flags_ok = get_events(&flags);
    /* Fail safe: if the flags cannot be read, behave as if there is an obstacle. */
    bool obstacle = !flags_ok || ((flags & OBSTACLE_EVENT) != 0U);

    DriveOutputs_t out = Drive_Compute(current_cmd, link_ok, obstacle, (uint8_t)DRIVE_DUTY_PCT);
    Actuators_Apply(&out);

    /* Refresh the IWDG only when every other task has checked in since the
     * last refresh; a hung task therefore resets the board (D-039). */
    if (flags_ok && ((flags & ALIVE_ALL) == ALIVE_ALL)) {
      (void)HAL_IWDG_Refresh(&hiwdg);
      (void)osEventFlagsClear(robotEventsHandle, ALIVE_ALL);
    }
    check_deadline(release, MOTOR_DEADLINE_MS, &g_miss_motor);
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
  /* Distance_Task (T = D = 60 ms): trigger the HC-SR04, wait for the echo,
   * update OBSTACLE_EVENT with the 20 cm / 25 cm hysteresis (spec 4.5). */
  (void)argument;
  bool obstacle = false;
  uint32_t next = osKernelGetTickCount();

  for(;;)
  {
#if USE_ECHO_SEMAPHORE
    (void)osSemaphoreAcquire(echoSemaphoreHandle, 0U);          /* drop an old signal */
    HCSR04_Trigger();
    (void)osSemaphoreAcquire(echoSemaphoreHandle, DISTANCE_ECHO_WAIT_MS);  /* timeout = no echo */
#else
    HCSR04_Trigger();
    osDelay(DISTANCE_ECHO_WAIT_MS);                              /* fixed wait (D-043) */
#endif
    uint32_t cm = HCSR04_ReadDistanceCm();            /* ECHO_DISTANCE_CLEAR = nothing seen */
    g_sonar_cm = cm;                                  /* sonar debug report (LED_Task) */
    g_sonar_pings++;
    if (cm != ECHO_DISTANCE_CLEAR) {
      g_sonar_echoes++;
    }
    obstacle = Drive_ObstacleUpdate(obstacle, cm);
    if (obstacle) {
      (void)osEventFlagsSet(robotEventsHandle, OBSTACLE_EVENT);
    } else {
      (void)osEventFlagsClear(robotEventsHandle, OBSTACLE_EVENT);
    }
    (void)osEventFlagsSet(robotEventsHandle, ALIVE_DISTANCE);

    check_deadline(next, DISTANCE_DEADLINE_MS, &g_miss_distance);
    next += DISTANCE_PERIOD_MS;
    (void)osDelayUntil(next);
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
  /* LED_Task (T = D = 100 ms): show the link and obstacle state; it only
   * reads robotEvents, it never waits on or clears them (spec 4.5). */
  (void)argument;
  uint32_t next = osKernelGetTickCount();
  uint32_t periods = 0U;
#if LINK_USE_XBEE
  log_line("Jarvis Car: tasks running (link: XBee)\r\n");
#else
  log_line("Jarvis Car: tasks running (link: nRF24)\r\n");
#endif

  for(;;)
  {
    uint32_t flags = 0U;
    if (!get_events(&flags)) {
      flags = 0U;
    }
    HAL_GPIO_WritePin(LINK_LED_GPIO_Port, LINK_LED_Pin,
                      ((flags & CONNECTION_LOST_EVENT) == 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(OBST_LED_GPIO_Port, OBST_LED_Pin,
                      ((flags & OBSTACLE_EVENT) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    (void)osEventFlagsSet(robotEventsHandle, ALIVE_LED);

    periods++;
#if DEBUG_PRINT
    /* Radio report every 1 s: packets received and the last command. */
    if ((periods % RX_REPORT_PERIODS) == 0U) {
      static uint32_t rx_prev = 0U;
      static const char *const k_cmd[CMD_COUNT] = { "STOP", "FORWARD", "BACKWARD", "LEFT", "RIGHT" };
      uint32_t rx_now = g_rx_packets;
      uint8_t last = g_rx_last_cmd;
      char rbuf[192];
#if LINK_USE_XBEE
      /* bytes/s counts every byte the UART received (the ring's head counter),
       * valid or not: 0 means nothing reaches PA10; bytes without frames means
       * garbage (wrong baud rate, noise); about 100 bytes/s = 20 good frames/s. */
      static uint32_t bytes_prev = 0U;
      uint32_t bytes_now = s_xbee_ring.head;
      (void)snprintf(rbuf, sizeof(rbuf), "xbee: %lu frames/s, %lu bytes/s, last cmd=%s, link=%s (bad frames=%lu, skipped bytes=%lu, uart errors=%lu, ring drops=%lu)\r\n",
                     (unsigned long)(rx_now - rx_prev), (unsigned long)(bytes_now - bytes_prev),
                     (last < (uint8_t)CMD_COUNT) ? k_cmd[last] : "?",
                     ((flags & CONNECTION_LOST_EVENT) == 0U) ? "OK" : "LOST",
                     (unsigned long)g_xbee_frames_bad, (unsigned long)g_xbee_bytes_skip,
                     (unsigned long)g_xbee_uart_errors, (unsigned long)s_xbee_ring.dropped);
      bytes_prev = bytes_now;
#else
      (void)snprintf(rbuf, sizeof(rbuf), "radio: %lu packets/s, last cmd=%s, link=%s\r\n",
                     (unsigned long)(rx_now - rx_prev),
                     (last < (uint8_t)CMD_COUNT) ? k_cmd[last] : "?",
                     ((flags & CONNECTION_LOST_EVENT) == 0U) ? "OK" : "LOST");
#endif
      log_line(rbuf);
      rx_prev = rx_now;

      /* Sonar report every 1 s: last distance, echoes per ping, flag state. */
      static uint32_t pings_prev = 0U, echoes_prev = 0U;
      uint32_t cm_now = g_sonar_cm, pings_now = g_sonar_pings, echoes_now = g_sonar_echoes;
      char sbuf[96];
      if (cm_now == ECHO_DISTANCE_CLEAR) {
        (void)snprintf(sbuf, sizeof(sbuf), "sonar: no echo (clear), %lu of %lu pings echoed, OBSTACLE=%u\r\n",
                       (unsigned long)(echoes_now - echoes_prev), (unsigned long)(pings_now - pings_prev),
                       ((flags & OBSTACLE_EVENT) != 0U) ? 1U : 0U);
      } else {
        (void)snprintf(sbuf, sizeof(sbuf), "sonar: %lu cm, %lu of %lu pings echoed, OBSTACLE=%u (set <%u, clear >%u cm)\r\n",
                       (unsigned long)cm_now,
                       (unsigned long)(echoes_now - echoes_prev), (unsigned long)(pings_now - pings_prev),
                       ((flags & OBSTACLE_EVENT) != 0U) ? 1U : 0U,
                       (unsigned)OBSTACLE_SET_CM, (unsigned)OBSTACLE_CLEAR_CM);
      }
      log_line(sbuf);
      pings_prev = pings_now;
      echoes_prev = echoes_now;
    }
    if ((periods % LED_REPORT_PERIODS) == 0U) {
      uint32_t r = g_miss_receive, m = g_miss_motor, d = g_miss_distance, l = g_miss_led;
      if ((r | m | d | l) != 0U) {
        char buf[128];
        (void)snprintf(buf, sizeof(buf), "deadline misses: receive=%lu motor=%lu distance=%lu led=%lu\r\n",
                       (unsigned long)r, (unsigned long)m, (unsigned long)d, (unsigned long)l);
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

#if LINK_USE_XBEE && XBEE_SET_NETWORK
/* ---- XBee command mode at boot (D-049). Receive_Task only, before it arms
 * interrupt reception. Every wait checks in with the watchdog (D-039), so the
 * ~2.3 s setup never lets the IWDG reset the board. ------------------------ */
static void xbee_alive(void)
{
  (void)osEventFlagsSet(robotEventsHandle, ALIVE_RECEIVE);
}

/* osDelay in RECEIVE_ALIVE_MS steps, checking in after each one. */
static void xbee_wait(uint32_t ms)
{
  while (ms > 0U) {
    uint32_t step = (ms > RECEIVE_ALIVE_MS) ? RECEIVE_ALIVE_MS : ms;
    osDelay(step);
    ms -= step;
    xbee_alive();
  }
}

/* Read one reply line (up to '\r') from the XBee, NUL-terminated. The bytes
 * come in through the normal interrupt path (ring + rfSemaphore), so this task
 * SLEEPS while it waits. A busy-wait here would starve Motor_Task, which then
 * could not refresh the IWDG, and the board would reset (seen on the bench). */
static bool xbee_read_line(char *buf, uint32_t len, uint32_t timeout_ms)
{
  uint32_t n = 0U;
  uint32_t start = osKernelGetTickCount();
  for (;;) {
    uint8_t c;
    while (LinkRing_Get(&s_xbee_ring, &c)) {
      if (c == (uint8_t)'\r') {
        buf[n] = '\0';
        return true;
      }
      if ((n + 1U) < len) {
        buf[n] = (char)c;
        n++;
      }
    }
    if ((uint32_t)(osKernelGetTickCount() - start) >= timeout_ms) {
      break;
    }
    (void)osSemaphoreAcquire(rfSemaphoreHandle, XBEE_AT_POLL_MS);   /* sleep until a byte arrives */
    xbee_alive();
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

/* Enter command mode, log the radio's settings, put it on the glove's PAN ID
 * and channel, leave command mode. Nothing is saved (no ATWR). If the radio
 * does not answer, the car carries on with the radio's saved settings. */
static void xbee_set_network(void)
{
  char id[12] = "", ch[12] = "", my[12] = "", ok[12] = "";
  char buf[128];

  xbee_wait(XBEE_GUARD_MS);                          /* silence before +++ */
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)"+++", 3U, XBEE_AT_REPLY_MS);
  if (!xbee_read_line(ok, sizeof(ok), XBEE_GUARD_MS + XBEE_AT_REPLY_MS) || (strcmp(ok, "OK") != 0)) {
    log_line("Receive_Task: XBee did not answer +++ (check PA9->DIN, DOUT->PA10, power, 9600 baud); using its saved settings\r\n");
    return;
  }
  (void)xbee_cmd("ATID\r", id, sizeof(id));
  (void)xbee_cmd("ATCH\r", ch, sizeof(ch));
  (void)xbee_cmd("ATMY\r", my, sizeof(my));
  bool set = xbee_cmd("ATID" XBEE_PAN_ID "\r", ok, sizeof(ok)) && (strcmp(ok, "OK") == 0)
          && xbee_cmd("ATCH" XBEE_CHANNEL "\r", ok, sizeof(ok)) && (strcmp(ok, "OK") == 0);
  (void)xbee_cmd("ATCN\r", ok, sizeof(ok));          /* apply and go back to transparent mode */
  (void)snprintf(buf, sizeof(buf), "Receive_Task: XBee was PAN=%s CH=%s MY=%s; %s\r\n",
                 id, ch, my, set ? "now PAN=" XBEE_PAN_ID " CH=" XBEE_CHANNEL " (not saved)"
                                 : "setting it FAILED (left as it was)");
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

/* Read robotEvents without consuming them. False if the read failed. */
static bool get_events(uint32_t *flags)
{
  uint32_t f = osEventFlagsGet(robotEventsHandle);
  if ((f & osFlagsError) != 0U) {
    return false;
  }
  *flags = f;
  return true;
}

/* ---- Interrupt callbacks: they only notify ("ISRs set flags; tasks act") ---- */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == NRF_IRQ_Pin) {              /* B1 (PC13) shares EXTI15_10: check the pin */
    NRF24_OnIrq();
    (void)osSemaphoreRelease(rfSemaphoreHandle);
  }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  HCSR04_OnCapture(htim);                     /* ignores other timers / channels itself */
#if USE_ECHO_SEMAPHORE
  uint32_t width_us;
  if (HCSR04_GetEchoWidthUS(&width_us)) {     /* only reads volatile counters: ISR-safe */
    (void)osSemaphoreRelease(echoSemaphoreHandle);
  }
#endif
}

#if LINK_USE_XBEE
/* Start (or restart) interrupt reception of one byte on USART1. If it is
 * already armed HAL returns HAL_BUSY, which is fine. */
static void xbee_arm_rx(void)
{
  (void)HAL_UART_Receive_IT(&huart1, &s_xbee_rx_byte, 1U);
}

/* One XBee byte received: store it, re-arm, wake Receive_Task. USART2 (debug
 * console) is transmit-only and never calls this; check the instance anyway. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1) {
    (void)LinkRing_Put(&s_xbee_ring, s_xbee_rx_byte);   /* full: counted as dropped */
    xbee_arm_rx();
    (void)osSemaphoreRelease(rfSemaphoreHandle);
  }
}

/* Overrun, framing or noise error on USART1: count it and re-arm reception.
 * For blocking errors HAL has already stopped reception and cleared the
 * flags, so the re-arm succeeds; Receive_Task re-arms as a backstop. A lost
 * or broken byte only costs one frame, which the decoder drops by CRC. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1) {
    g_xbee_uart_errors = g_xbee_uart_errors + 1U;
    xbee_arm_rx();
  }
}
#endif
/* USER CODE END Application */

