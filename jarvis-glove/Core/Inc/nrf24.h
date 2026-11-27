#ifndef NRF24_H
#define NRF24_H

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

#define NRF24_REG_CONFIG 0x00U
#define NRF24_REG_EN_AA 0x01U
#define NRF24_REG_EN_RXADDR 0x02U
#define NRF24_REG_SETUP_AW 0x03U
#define NRF24_REG_SETUP_RETR 0x04U
#define NRF24_REG_RF_CH 0x05U
#define NRF24_REG_RF_SETUP 0x06U
#define NRF24_REG_STATUS 0x07U
#define NRF24_REG_OBSERVE_TX 0x08U
#define NRF24_REG_RPD 0x09U
#define NRF24_REG_RX_ADDR_P0 0x0AU
#define NRF24_REG_TX_ADDR 0x10U
#define NRF24_REG_RX_PW_P0 0x11U
#define NRF24_REG_FIFO_STATUS 0x17U
#define NRF24_REG_DYNPD 0x1CU
#define NRF24_REG_FEATURE 0x1DU

#define NRF24_STATUS_RX_DR (1U << 6)
#define NRF24_STATUS_TX_DS (1U << 5)
#define NRF24_STATUS_MAX_RT (1U << 4)
#define NRF24_STATUS_IRQ_MASK (NRF24_STATUS_RX_DR | NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT)

#define NRF24_TX_TIMEOUT_US 5000U
#define NRF24_CE_PULSE_US 15U
#define NRF24_POWERUP_US 1500U
#define NRF24_SPI_TIMEOUT_MS 2U

typedef enum {
    NRF24_OK = 0,
    NRF24_ERR_NOT_READY,
    NRF24_ERR_SPI,
    NRF24_ERR_NOT_FOUND,
    NRF24_ERR_PARAM,
    NRF24_ERR_MAX_RT,
    NRF24_ERR_TIMEOUT
} NRF24_Status_t;

typedef enum {
    NRF24_ROLE_TX = 0,
    NRF24_ROLE_RX
} NRF24_Role_t;

typedef enum {
    NRF24_PA_MIN = 0,
    NRF24_PA_LOW,
    NRF24_PA_HIGH,
    NRF24_PA_MAX
} NRF24_PaLevel_t;

#define NRF24_PA_DEFAULT NRF24_PA_MIN

#ifdef HAL_SPI_MODULE_ENABLED
NRF24_Status_t NRF24_Init(SPI_HandleTypeDef *hspi, NRF24_Role_t role);
#endif

NRF24_Status_t NRF24_ReadReg(uint8_t reg, uint8_t *value);
NRF24_Status_t NRF24_WriteReg(uint8_t reg, uint8_t value);
NRF24_Status_t NRF24_ReadRegMulti(uint8_t reg, uint8_t *buf, uint8_t len);
NRF24_Status_t NRF24_WriteRegMulti(uint8_t reg, const uint8_t *buf, uint8_t len);
NRF24_Status_t NRF24_GetStatus(uint8_t *status);

NRF24_Status_t NRF24_Send(const uint8_t *payload, uint8_t len);
NRF24_Status_t NRF24_StartSend(const uint8_t *payload, uint8_t len);
NRF24_Status_t NRF24_FinishSend(void);

NRF24_Status_t NRF24_RxAvailable(bool *available);
NRF24_Status_t NRF24_ReadPayload(uint8_t *buf, uint8_t len);

NRF24_Status_t NRF24_ClearIrqFlags(void);
NRF24_Status_t NRF24_SetPaLevel(NRF24_PaLevel_t level);
bool NRF24_IrqPinActive(void);

void NRF24_OnIrq(void);
uint32_t NRF24_IrqCount(void);

#endif
