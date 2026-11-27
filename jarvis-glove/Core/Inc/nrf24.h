/**
 * @file    nrf24.h
 * @brief   Register-level nRF24L01(+) driver on SPI2 (CSN = NRF_CSN, CE = NRF_CE,
 *          IRQ = NRF_IRQ, active low).
 *
 * This file must stay IDENTICAL in jarvis-glove/Core/Inc and
 * jarvis-car/Core/Inc (and nrf24.c in both Core/Src). Edit both copies together.
 *
 * Link settings (channel, address, data rate, payload size, retries) come
 * from protocol.h, so both boards always match. Only one task per board may
 * use the radio (Send_Task on the glove, Receive_Task on the robot); the
 * driver has no mutex of its own.
 *
 * Timing: NRF24_Init() and NRF24_Send() busy-wait for a few microseconds on
 * the Cortex-M4 cycle counter (DWT), never with HAL_Delay(), so tasks can
 * call them. The SPI calls use a short HAL timeout (NRF24_SPI_TIMEOUT_MS).
 */
#ifndef NRF24_H
#define NRF24_H

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

/* ---- Register map (nRF24L01+ datasheet, section 9) ---------------------- */
#define NRF24_REG_CONFIG       0x00U
#define NRF24_REG_EN_AA        0x01U
#define NRF24_REG_EN_RXADDR    0x02U
#define NRF24_REG_SETUP_AW     0x03U
#define NRF24_REG_SETUP_RETR   0x04U
#define NRF24_REG_RF_CH        0x05U
#define NRF24_REG_RF_SETUP     0x06U
#define NRF24_REG_STATUS       0x07U
#define NRF24_REG_OBSERVE_TX   0x08U
#define NRF24_REG_RPD          0x09U
#define NRF24_REG_RX_ADDR_P0   0x0AU
#define NRF24_REG_TX_ADDR      0x10U
#define NRF24_REG_RX_PW_P0     0x11U
#define NRF24_REG_FIFO_STATUS  0x17U
#define NRF24_REG_DYNPD        0x1CU
#define NRF24_REG_FEATURE      0x1DU

/* STATUS bits */
#define NRF24_STATUS_RX_DR     (1U << 6)   /* data received        */
#define NRF24_STATUS_TX_DS     (1U << 5)   /* data sent (ACK seen) */
#define NRF24_STATUS_MAX_RT    (1U << 4)   /* gave up after retries */
#define NRF24_STATUS_IRQ_MASK  (NRF24_STATUS_RX_DR | NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT)

/* ---- Driver timing --------------------------------------------------------- */
#define NRF24_TX_TIMEOUT_US    5000U  /* bounded wait for TX_DS / MAX_RT (Send_Task D = 5 ms) */
#define NRF24_CE_PULSE_US        15U  /* datasheet: CE high >= 10 us starts a transmit        */
#define NRF24_POWERUP_US       1500U  /* power-down -> standby start-up time                  */
#define NRF24_SPI_TIMEOUT_MS      2U  /* HAL SPI timeout per transfer                         */

/** Result of every driver call. */
typedef enum {
    NRF24_OK = 0,
    NRF24_ERR_NOT_READY,   /* NRF24_Init() not called, or SPI2 not enabled in CubeMX */
    NRF24_ERR_SPI,         /* HAL SPI error or timeout                              */
    NRF24_ERR_NOT_FOUND,   /* register read-back failed: module missing / miswired  */
    NRF24_ERR_PARAM,       /* bad argument                                          */
    NRF24_ERR_MAX_RT,      /* no ACK after RADIO_RETRIES retransmits                */
    NRF24_ERR_TIMEOUT      /* neither TX_DS nor MAX_RT within NRF24_TX_TIMEOUT_US   */
} NRF24_Status_t;

/** Which end of the link this board is. */
typedef enum {
    NRF24_ROLE_TX = 0,     /* glove: primary transmitter */
    NRF24_ROLE_RX          /* robot: primary receiver, listens all the time */
} NRF24_Role_t;

/** Output power (RF_SETUP.RF_PWR). PA+LNA modules: keep MIN on the bench. */
typedef enum {
    NRF24_PA_MIN = 0,      /* -18 dBm */
    NRF24_PA_LOW,          /* -12 dBm */
    NRF24_PA_HIGH,         /*  -6 dBm */
    NRF24_PA_MAX           /*   0 dBm */
} NRF24_PaLevel_t;

#define NRF24_PA_DEFAULT       NRF24_PA_MIN   /* level set by NRF24_Init() */

#ifdef HAL_SPI_MODULE_ENABLED
/**
 * Configure the module with the protocol.h settings and NRF24_PA_DEFAULT,
 * then power it up (TX: standby, RX: listening with CE high).
 * Call at least 100 ms after power-on (module reset time), e.g. in main.c
 * USER CODE BEGIN 2. Returns NRF24_ERR_NOT_FOUND if register read-back fails.
 */
NRF24_Status_t NRF24_Init(SPI_HandleTypeDef *hspi, NRF24_Role_t role);
#endif

/** Read / write one register (reg = 5-bit address). */
NRF24_Status_t NRF24_ReadReg(uint8_t reg, uint8_t *value);
NRF24_Status_t NRF24_WriteReg(uint8_t reg, uint8_t value);

/** Read / write a multi-byte register (addresses), LSB first. len <= 5. */
NRF24_Status_t NRF24_ReadRegMulti(uint8_t reg, uint8_t *buf, uint8_t len);
NRF24_Status_t NRF24_WriteRegMulti(uint8_t reg, const uint8_t *buf, uint8_t len);

/** STATUS register (sent back by the chip during a NOP command). */
NRF24_Status_t NRF24_GetStatus(uint8_t *status);

/**
 * TX role: send one payload of RADIO_PAYLOAD_SIZE bytes and wait (bounded by
 * NRF24_TX_TIMEOUT_US) for TX_DS (ACK received) or MAX_RT (no ACK).
 * Clears the flags afterwards and flushes the TX FIFO on failure.
 * Returns NRF24_OK, NRF24_ERR_MAX_RT or NRF24_ERR_TIMEOUT.
 */
NRF24_Status_t NRF24_Send(const uint8_t *payload, uint8_t len);

/**
 * TX role, first half of a send: write the payload and pulse CE, then return
 * without waiting. The IRQ pin goes low when the result (TX_DS or MAX_RT) is
 * ready; then call NRF24_FinishSend(). Same checks as NRF24_Send().
 */
NRF24_Status_t NRF24_StartSend(const uint8_t *payload, uint8_t len);

/**
 * TX role, second half: read STATUS. TX_DS -> NRF24_OK, MAX_RT ->
 * NRF24_ERR_MAX_RT, neither yet -> NRF24_ERR_TIMEOUT. Always clears the flags,
 * and flushes the TX FIFO on any failure.
 */
NRF24_Status_t NRF24_FinishSend(void);

/** RX role: *available = true while the RX FIFO holds at least one payload. */
NRF24_Status_t NRF24_RxAvailable(bool *available);

/** RX role: read the oldest payload (len = RADIO_PAYLOAD_SIZE) and clear RX_DR. */
NRF24_Status_t NRF24_ReadPayload(uint8_t *buf, uint8_t len);

/** Write 1 to RX_DR, TX_DS and MAX_RT (this releases the IRQ pin). */
NRF24_Status_t NRF24_ClearIrqFlags(void);

/** Change the output power (RF_SETUP.RF_PWR); data rate is kept. */
NRF24_Status_t NRF24_SetPaLevel(NRF24_PaLevel_t level);

/** True while the IRQ pin is low (an RX_DR / TX_DS / MAX_RT flag is set). For polling. */
bool NRF24_IrqPinActive(void);

/**
 * Interrupt side: call from HAL_GPIO_EXTI_Callback() when GPIO_Pin == NRF_IRQ_Pin
 * (milestone 4). Only counts the interrupt; the SPI work stays in the task.
 */
void NRF24_OnIrq(void);

/** Number of NRF24_OnIrq() calls so far (bring-up / debugging). */
uint32_t NRF24_IrqCount(void);

#endif /* NRF24_H */
