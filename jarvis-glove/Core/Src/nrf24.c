/**
 * @file    nrf24.c
 * @brief   Register-level nRF24L01(+) driver. See nrf24.h.
 *
 * This file must stay IDENTICAL in jarvis-glove/Core/Src and jarvis-car/Core/Src.
 *
 * Every SPI command is one CSN-low ... CSN-high frame: the first byte is the
 * command, and the chip clocks its STATUS register back at the same time.
 * Both boards use pipe 0 with the protocol.h address, 16-bit CRC, auto-ACK
 * and a fixed payload of RADIO_PAYLOAD_SIZE bytes.
 */
#include "nrf24.h"
#include <string.h>
#include "protocol.h"

/* ---- Interrupt side (no HAL needed) ------------------------------------ */
static volatile uint32_t s_irq_count = 0U;     /* written only by the ISR */

void NRF24_OnIrq(void)
{
    s_irq_count = s_irq_count + 1U;
}

uint32_t NRF24_IrqCount(void)
{
    return s_irq_count;
}

#ifdef HAL_SPI_MODULE_ENABLED

#if !defined(NRF_CSN_Pin) || !defined(NRF_CE_Pin) || !defined(NRF_IRQ_Pin)
#error "Give PB12 / PA8 / PB10 the user labels NRF_CSN / NRF_CE / NRF_IRQ in CubeMX (CUBEMX_SETUP.md sections A, B.1, C.1)"
#endif

/* ---- SPI commands (datasheet section 8.3.1) ----------------------------- */
#define CMD_R_REGISTER     0x00U
#define CMD_W_REGISTER     0x20U
#define CMD_REGISTER_MASK  0x1FU
#define CMD_R_RX_PAYLOAD   0x61U
#define CMD_W_TX_PAYLOAD   0xA0U
#define CMD_FLUSH_TX       0xE1U
#define CMD_FLUSH_RX       0xE2U
#define CMD_NOP            0xFFU

/* ---- Register bits ------------------------------------------------------ */
#define CONFIG_EN_CRC      (1U << 3)
#define CONFIG_CRCO        (1U << 2)      /* 1 = 16-bit CRC */
#define CONFIG_PWR_UP      (1U << 1)
#define CONFIG_PRIM_RX     (1U << 0)
#define PIPE0_BIT          (1U << 0)      /* EN_AA / EN_RXADDR bit for pipe 0 */
#define SETUP_AW_5_BYTES   0x03U
#define RF_DR_LOW          (1U << 5)      /* 250 kbps */
#define RF_DR_HIGH         (1U << 3)      /* 2 Mbps   */
#define RF_PWR_SHIFT       1U
#define RF_PWR_MASK        (0x03U << RF_PWR_SHIFT)
#define ARD_SHIFT          4U
#define ARD_STEP_US        250U
#define FIFO_RX_EMPTY      (1U << 0)

#define ADDR_WIDTH         5U
#define MAX_PAYLOAD        32U
#define FRAME_MAX          (1U + MAX_PAYLOAD)   /* command byte + data */
#define US_PER_S           1000000U

static SPI_HandleTypeDef *s_hspi = NULL;
static NRF24_Role_t s_role = NRF24_ROLE_TX;
static const uint8_t s_address[ADDR_WIDTH] = RADIO_ADDRESS;

_Static_assert(sizeof(s_address) == ADDR_WIDTH, "RADIO_ADDRESS must be 5 bytes");
_Static_assert(RADIO_PAYLOAD_SIZE <= MAX_PAYLOAD, "nRF24 payload is at most 32 bytes");

/* ---- Small helpers ------------------------------------------------------ */
static inline void csn_low(void)  { HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_RESET); }
static inline void csn_high(void) { HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_SET); }
static inline void ce_low(void)   { HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, GPIO_PIN_RESET); }
static inline void ce_high(void)  { HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, GPIO_PIN_SET); }

/* Microsecond timing on the DWT cycle counter (80 cycles per us at 80 MHz). */
static void cycle_counter_start(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t elapsed_us(uint32_t start_cycles)
{
    uint32_t cycles_per_us = SystemCoreClock / US_PER_S;
    return (uint32_t)(DWT->CYCCNT - start_cycles) / cycles_per_us;   /* unsigned: wrap-safe */
}

static void wait_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    while (elapsed_us(start) < us) {
        /* short busy-wait (at most NRF24_POWERUP_US, only in NRF24_Init) */
    }
}

/* One SPI frame: send cmd + tx_data (or NOP bytes), receive status + rx_data. */
static NRF24_Status_t transfer(uint8_t cmd, const uint8_t *tx_data, uint8_t *rx_data,
                               uint8_t len, uint8_t *status)
{
    uint8_t tx[FRAME_MAX];
    uint8_t rx[FRAME_MAX];

    if (s_hspi == NULL) {
        return NRF24_ERR_NOT_READY;
    }
    if (len > MAX_PAYLOAD) {
        return NRF24_ERR_PARAM;
    }
    tx[0] = cmd;
    if (tx_data != NULL) {
        (void)memcpy(&tx[1], tx_data, len);
    } else {
        (void)memset(&tx[1], CMD_NOP, len);
    }

    csn_low();
    HAL_StatusTypeDef hs = HAL_SPI_TransmitReceive(s_hspi, tx, rx, (uint16_t)(len + 1U),
                                                   NRF24_SPI_TIMEOUT_MS);
    csn_high();
    if (hs != HAL_OK) {
        return NRF24_ERR_SPI;
    }
    if (status != NULL) {
        *status = rx[0];
    }
    if (rx_data != NULL) {
        (void)memcpy(rx_data, &rx[1], len);
    }
    return NRF24_OK;
}

static uint8_t rf_setup_value(NRF24_PaLevel_t level)
{
    uint8_t rate_bits;
#if RADIO_DATA_RATE_KBPS == 250U
    rate_bits = RF_DR_LOW;
#elif RADIO_DATA_RATE_KBPS == 2000U
    rate_bits = RF_DR_HIGH;
#else
    rate_bits = 0U;                               /* 1 Mbps */
#endif
    return (uint8_t)(rate_bits | (((uint8_t)level << RF_PWR_SHIFT) & RF_PWR_MASK));
}

/* ---- Register access ------------------------------------------------------ */
NRF24_Status_t NRF24_ReadReg(uint8_t reg, uint8_t *value)
{
    if (value == NULL) {
        return NRF24_ERR_PARAM;
    }
    return transfer((uint8_t)(CMD_R_REGISTER | (reg & CMD_REGISTER_MASK)), NULL, value, 1U, NULL);
}

NRF24_Status_t NRF24_WriteReg(uint8_t reg, uint8_t value)
{
    return transfer((uint8_t)(CMD_W_REGISTER | (reg & CMD_REGISTER_MASK)), &value, NULL, 1U, NULL);
}

NRF24_Status_t NRF24_ReadRegMulti(uint8_t reg, uint8_t *buf, uint8_t len)
{
    if ((buf == NULL) || (len == 0U) || (len > ADDR_WIDTH)) {
        return NRF24_ERR_PARAM;
    }
    return transfer((uint8_t)(CMD_R_REGISTER | (reg & CMD_REGISTER_MASK)), NULL, buf, len, NULL);
}

NRF24_Status_t NRF24_WriteRegMulti(uint8_t reg, const uint8_t *buf, uint8_t len)
{
    if ((buf == NULL) || (len == 0U) || (len > ADDR_WIDTH)) {
        return NRF24_ERR_PARAM;
    }
    return transfer((uint8_t)(CMD_W_REGISTER | (reg & CMD_REGISTER_MASK)), buf, NULL, len, NULL);
}

NRF24_Status_t NRF24_GetStatus(uint8_t *status)
{
    if (status == NULL) {
        return NRF24_ERR_PARAM;
    }
    return transfer(CMD_NOP, NULL, NULL, 0U, status);
}

NRF24_Status_t NRF24_ClearIrqFlags(void)
{
    return NRF24_WriteReg(NRF24_REG_STATUS, (uint8_t)NRF24_STATUS_IRQ_MASK);  /* write 1 to clear */
}

NRF24_Status_t NRF24_SetPaLevel(NRF24_PaLevel_t level)
{
    if (level > NRF24_PA_MAX) {
        return NRF24_ERR_PARAM;
    }
    return NRF24_WriteReg(NRF24_REG_RF_SETUP, rf_setup_value(level));
}

bool NRF24_IrqPinActive(void)
{
    return HAL_GPIO_ReadPin(NRF_IRQ_GPIO_Port, NRF_IRQ_Pin) == GPIO_PIN_RESET;   /* active low */
}

/* ---- Set-up ------------------------------------------------------------- */
NRF24_Status_t NRF24_Init(SPI_HandleTypeDef *hspi, NRF24_Role_t role)
{
    NRF24_Status_t st = NRF24_OK;
    const uint8_t config_off = (uint8_t)(CONFIG_EN_CRC | CONFIG_CRCO);   /* powered down */
    const uint8_t retr = (uint8_t)((((RADIO_RETRY_DELAY_US / ARD_STEP_US) - 1U) << ARD_SHIFT)
                                   | RADIO_RETRIES);

    if ((hspi == NULL) || (role > NRF24_ROLE_RX)) {
        return NRF24_ERR_PARAM;
    }
    s_hspi = hspi;
    s_role = role;
    ce_low();
    csn_high();
    cycle_counter_start();

    /* Write every setting while powered down; stop at the first SPI error. */
    if (st == NRF24_OK) { st = NRF24_WriteReg(NRF24_REG_CONFIG, config_off); }
    if (st == NRF24_OK) { st = NRF24_WriteReg(NRF24_REG_EN_AA, (uint8_t)PIPE0_BIT); }
    if (st == NRF24_OK) { st = NRF24_WriteReg(NRF24_REG_EN_RXADDR, (uint8_t)PIPE0_BIT); }
    if (st == NRF24_OK) { st = NRF24_WriteReg(NRF24_REG_SETUP_AW, SETUP_AW_5_BYTES); }
    if (st == NRF24_OK) { st = NRF24_WriteReg(NRF24_REG_SETUP_RETR, retr); }
    if (st == NRF24_OK) { st = NRF24_WriteReg(NRF24_REG_RF_CH, (uint8_t)RADIO_CHANNEL); }
    if (st == NRF24_OK) { st = NRF24_WriteReg(NRF24_REG_RF_SETUP, rf_setup_value(NRF24_PA_DEFAULT)); }
    if (st == NRF24_OK) { st = NRF24_WriteReg(NRF24_REG_RX_PW_P0, RADIO_PAYLOAD_SIZE); }
    if (st == NRF24_OK) { st = NRF24_WriteReg(NRF24_REG_DYNPD, 0U); }     /* fixed payload size */
    if (st == NRF24_OK) { st = NRF24_WriteReg(NRF24_REG_FEATURE, 0U); }
    /* TX_ADDR and RX_ADDR_P0 are the same, so the transmitter hears the ACK. */
    if (st == NRF24_OK) { st = NRF24_WriteRegMulti(NRF24_REG_TX_ADDR, s_address, ADDR_WIDTH); }
    if (st == NRF24_OK) { st = NRF24_WriteRegMulti(NRF24_REG_RX_ADDR_P0, s_address, ADDR_WIDTH); }
    if (st != NRF24_OK) {
        return st;
    }

    /* The chip has no ID register: read settings back to prove it is there. */
    uint8_t ch = 0U, aw = 0U;
    uint8_t addr[ADDR_WIDTH] = { 0U };
    if (st == NRF24_OK) { st = NRF24_ReadReg(NRF24_REG_RF_CH, &ch); }
    if (st == NRF24_OK) { st = NRF24_ReadReg(NRF24_REG_SETUP_AW, &aw); }
    if (st == NRF24_OK) { st = NRF24_ReadRegMulti(NRF24_REG_RX_ADDR_P0, addr, ADDR_WIDTH); }
    if (st != NRF24_OK) {
        return st;
    }
    if ((ch != (uint8_t)RADIO_CHANNEL) || (aw != SETUP_AW_5_BYTES)
        || (memcmp(addr, s_address, ADDR_WIDTH) != 0)) {
        return NRF24_ERR_NOT_FOUND;
    }

    /* Start clean, then power up. */
    if (st == NRF24_OK) { st = transfer(CMD_FLUSH_TX, NULL, NULL, 0U, NULL); }
    if (st == NRF24_OK) { st = transfer(CMD_FLUSH_RX, NULL, NULL, 0U, NULL); }
    if (st == NRF24_OK) { st = NRF24_ClearIrqFlags(); }
    if (st == NRF24_OK) {
        uint8_t config_on = (uint8_t)(config_off | CONFIG_PWR_UP);
        if (role == NRF24_ROLE_RX) {
            config_on = (uint8_t)(config_on | CONFIG_PRIM_RX);
        }
        st = NRF24_WriteReg(NRF24_REG_CONFIG, config_on);
    }
    if (st != NRF24_OK) {
        return st;
    }
    wait_us(NRF24_POWERUP_US);                      /* power-down -> standby */
    if (role == NRF24_ROLE_RX) {
        ce_high();                                  /* listen continuously */
    }
    return NRF24_OK;
}

/* ---- Transmit (glove) --------------------------------------------------- */
/*
 * A send has two halves so Send_Task can sleep while the radio works:
 *   NRF24_StartSend()   write the payload and pulse CE (returns at once)
 *   ... the chip transmits, waits for the ACK, retries; then IRQ goes low ...
 *   NRF24_FinishSend()  read the result, clear the flags, flush on failure
 * NRF24_Send() runs both halves with a polling loop in between (bring-up).
 */
NRF24_Status_t NRF24_StartSend(const uint8_t *payload, uint8_t len)
{
    if ((payload == NULL) || (len != RADIO_PAYLOAD_SIZE)) {
        return NRF24_ERR_PARAM;
    }
    if ((s_hspi == NULL) || (s_role != NRF24_ROLE_TX)) {
        return NRF24_ERR_NOT_READY;
    }

    NRF24_Status_t st = transfer(CMD_W_TX_PAYLOAD, payload, NULL, len, NULL);
    if (st != NRF24_OK) {
        return st;
    }

    /* A CE pulse of >= 10 us sends the payload (with auto-ACK and retries). */
    uint32_t start = DWT->CYCCNT;
    ce_high();
    while (elapsed_us(start) < NRF24_CE_PULSE_US) {
        /* about 15 us */
    }
    ce_low();
    return NRF24_OK;
}

/* STATUS -> result: TX_DS = ACK received, MAX_RT = gave up, neither = still busy. */
static NRF24_Status_t tx_result(uint8_t status)
{
    if ((status & NRF24_STATUS_TX_DS) != 0U) {
        return NRF24_OK;
    }
    if ((status & NRF24_STATUS_MAX_RT) != 0U) {
        return NRF24_ERR_MAX_RT;
    }
    return NRF24_ERR_TIMEOUT;
}

/* Clear the flags (releases the IRQ pin) and drop an unsent payload. */
static void tx_cleanup(NRF24_Status_t result)
{
    (void)NRF24_ClearIrqFlags();
    if (result != NRF24_OK) {
        (void)transfer(CMD_FLUSH_TX, NULL, NULL, 0U, NULL);
    }
}

NRF24_Status_t NRF24_FinishSend(void)
{
    uint8_t status = 0U;
    NRF24_Status_t st = NRF24_GetStatus(&status);
    if (st == NRF24_OK) {
        st = tx_result(status);
    }
    tx_cleanup(st);
    return st;
}

NRF24_Status_t NRF24_Send(const uint8_t *payload, uint8_t len)
{
    uint32_t start = DWT->CYCCNT;
    NRF24_Status_t st = NRF24_StartSend(payload, len);
    if (st != NRF24_OK) {
        return st;
    }

    /* Bounded wait for TX_DS or MAX_RT, polling STATUS over SPI. */
    st = NRF24_ERR_TIMEOUT;
    while (elapsed_us(start) < NRF24_TX_TIMEOUT_US) {
        uint8_t status = 0U;
        if (NRF24_GetStatus(&status) != NRF24_OK) {
            st = NRF24_ERR_SPI;
            break;
        }
        st = tx_result(status);
        if (st != NRF24_ERR_TIMEOUT) {
            break;
        }
    }
    tx_cleanup(st);
    return st;
}

/* ---- Receive (robot) ---------------------------------------------------- */
NRF24_Status_t NRF24_RxAvailable(bool *available)
{
    uint8_t fifo = 0U;

    if (available == NULL) {
        return NRF24_ERR_PARAM;
    }
    NRF24_Status_t st = NRF24_ReadReg(NRF24_REG_FIFO_STATUS, &fifo);
    *available = (st == NRF24_OK) && ((fifo & FIFO_RX_EMPTY) == 0U);
    return st;
}

NRF24_Status_t NRF24_ReadPayload(uint8_t *buf, uint8_t len)
{
    if ((buf == NULL) || (len != RADIO_PAYLOAD_SIZE)) {
        return NRF24_ERR_PARAM;
    }
    NRF24_Status_t st = transfer(CMD_R_RX_PAYLOAD, NULL, buf, len, NULL);
    if (st != NRF24_OK) {
        return st;
    }
    return NRF24_WriteReg(NRF24_REG_STATUS, (uint8_t)NRF24_STATUS_RX_DR);
}

#else  /* SPI not enabled yet: apply code-docs/CUBEMX_SETUP.md (SPI2: PB13 SCK, PB14 MISO, PB15 MOSI) */
#warning "nrf24.c compiled out: enable SPI2 and label PB12/PA8/PB10 as NRF_CSN/NRF_CE/NRF_IRQ in CubeMX (CUBEMX_SETUP.md)"
NRF24_Status_t NRF24_ReadReg(uint8_t reg, uint8_t *value) { (void)reg; (void)value; return NRF24_ERR_NOT_READY; }
NRF24_Status_t NRF24_WriteReg(uint8_t reg, uint8_t value) { (void)reg; (void)value; return NRF24_ERR_NOT_READY; }
NRF24_Status_t NRF24_ReadRegMulti(uint8_t reg, uint8_t *buf, uint8_t len) { (void)reg; (void)buf; (void)len; return NRF24_ERR_NOT_READY; }
NRF24_Status_t NRF24_WriteRegMulti(uint8_t reg, const uint8_t *buf, uint8_t len) { (void)reg; (void)buf; (void)len; return NRF24_ERR_NOT_READY; }
NRF24_Status_t NRF24_GetStatus(uint8_t *status) { (void)status; return NRF24_ERR_NOT_READY; }
NRF24_Status_t NRF24_Send(const uint8_t *payload, uint8_t len) { (void)payload; (void)len; return NRF24_ERR_NOT_READY; }
NRF24_Status_t NRF24_StartSend(const uint8_t *payload, uint8_t len) { (void)payload; (void)len; return NRF24_ERR_NOT_READY; }
NRF24_Status_t NRF24_FinishSend(void) { return NRF24_ERR_NOT_READY; }
NRF24_Status_t NRF24_RxAvailable(bool *available) { if (available != NULL) { *available = false; } return NRF24_ERR_NOT_READY; }
NRF24_Status_t NRF24_ReadPayload(uint8_t *buf, uint8_t len) { (void)buf; (void)len; return NRF24_ERR_NOT_READY; }
NRF24_Status_t NRF24_ClearIrqFlags(void) { return NRF24_ERR_NOT_READY; }
NRF24_Status_t NRF24_SetPaLevel(NRF24_PaLevel_t level) { (void)level; return NRF24_ERR_NOT_READY; }
bool NRF24_IrqPinActive(void) { return false; }
#endif
