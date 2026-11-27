#include "nrf24.h"
#include <string.h>
#include "protocol.h"

static volatile uint32_t irq_count = 0;

void NRF24_OnIrq(void) {irq_count = irq_count + 1U;}
uint32_t NRF24_IrqCount(void) {return irq_count;}

#ifdef HAL_SPI_MODULE_ENABLED

#if !defined(NRF_CSN_Pin) || !defined(NRF_CE_Pin) || !defined(NRF_IRQ_Pin)
#error "Give PB12 / PA8 / PB10 the user labels NRF_CSN / NRF_CE / NRF_IRQ in CubeMX"
#endif

#define CMD_R_REGISTER 0x00U
#define CMD_W_REGISTER 0x20U
#define CMD_REGISTER_MASK 0x1FU
#define CMD_R_RX_PAYLOAD 0x61U
#define CMD_W_TX_PAYLOAD 0xA0U
#define CMD_FLUSH_TX 0xE1U
#define CMD_FLUSH_RX 0xE2U
#define CMD_NOP 0xFFU

#define CONFIG_EN_CRC (1U << 3)
#define CONFIG_CRC_16BIT (1U << 2)
#define CONFIG_PWR_UP (1U << 1)
#define CONFIG_PRIM_RX (1U << 0)
#define CONFIG_POWERED_DOWN (CONFIG_EN_CRC | CONFIG_CRC_16BIT)
#define PIPE0_BIT (1U << 0)
#define SETUP_AW_5_BYTES 0x03U
#define RF_DR_250KBPS (1U << 5)
#define RF_DR_2MBPS (1U << 3)
#define RF_PWR_SHIFT 1U
#define RF_PWR_MASK (0x03U << RF_PWR_SHIFT)
#define ARD_SHIFT 4U
#define ARD_STEP_US 250U
#define SETUP_RETR_VALUE ((((RADIO_RETRY_DELAY_US / ARD_STEP_US) - 1U) << ARD_SHIFT) | RADIO_RETRIES)
#define FIFO_RX_EMPTY (1U << 0)

#define ADDR_WIDTH 5U
#define MAX_PAYLOAD 32U
#define FRAME_MAX (1U + MAX_PAYLOAD)
#define US_PER_S 1000000U

static SPI_HandleTypeDef *spi = NULL;
static NRF24_Role_t my_role = NRF24_ROLE_TX;
static const uint8_t address[ADDR_WIDTH] = RADIO_ADDRESS;

_Static_assert(sizeof(address) == ADDR_WIDTH, "RADIO_ADDRESS must be 5 bytes");
_Static_assert(RADIO_PAYLOAD_SIZE <= MAX_PAYLOAD, "nRF24 payload is at most 32 bytes");

static inline void csnLow(void) {HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_RESET);}
static inline void csnHigh(void) {HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_SET);}
static inline void ceLow(void) {HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, GPIO_PIN_RESET);}
static inline void ceHigh(void) {HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, GPIO_PIN_SET);}

static void startCycleCounter(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t elapsedUs(uint32_t start_cycles) {
    uint32_t cycles_per_us = SystemCoreClock / US_PER_S;
    return (DWT->CYCCNT - start_cycles) / cycles_per_us;
}

static void waitUs(uint32_t us) {
    uint32_t start = DWT->CYCCNT;
    while(elapsedUs(start) < us) {}
}

/* the chip clocks STATUS back while the command byte goes out */
static NRF24_Status_t transfer(uint8_t cmd, const uint8_t *tx_data, uint8_t *rx_data, uint8_t len, uint8_t *status) {
    uint8_t tx[FRAME_MAX];
    uint8_t rx[FRAME_MAX];

    if(spi == NULL) {return NRF24_ERR_NOT_READY;}
    if(len > MAX_PAYLOAD) {return NRF24_ERR_PARAM;}
    tx[0] = cmd;
    if(tx_data != NULL) {
        memcpy(&tx[1], tx_data, len);
    }
    else {
        memset(&tx[1], CMD_NOP, len);
    }

    csnLow();
    HAL_StatusTypeDef hs = HAL_SPI_TransmitReceive(spi, tx, rx, (uint16_t)(len + 1U), NRF24_SPI_TIMEOUT_MS);
    csnHigh();
    if(hs != HAL_OK) {return NRF24_ERR_SPI;}
    if(status != NULL) {*status = rx[0];}
    if(rx_data != NULL) {memcpy(rx_data, &rx[1], len);}
    return NRF24_OK;
}

static uint8_t rfSetupValue(NRF24_PaLevel_t level) {
#if RADIO_DATA_RATE_KBPS == 250U
    uint8_t rate_bits = RF_DR_250KBPS;
#elif RADIO_DATA_RATE_KBPS == 2000U
    uint8_t rate_bits = RF_DR_2MBPS;
#else
    uint8_t rate_bits = 0;
#endif
    return (uint8_t)(rate_bits | (((uint8_t)level << RF_PWR_SHIFT) & RF_PWR_MASK));
}

NRF24_Status_t NRF24_ReadReg(uint8_t reg, uint8_t *value) {
    if(value == NULL) {return NRF24_ERR_PARAM;}
    return transfer((uint8_t)(CMD_R_REGISTER | (reg & CMD_REGISTER_MASK)), NULL, value, 1U, NULL);
}

NRF24_Status_t NRF24_WriteReg(uint8_t reg, uint8_t value) {
    return transfer((uint8_t)(CMD_W_REGISTER | (reg & CMD_REGISTER_MASK)), &value, NULL, 1U, NULL);
}

NRF24_Status_t NRF24_ReadRegMulti(uint8_t reg, uint8_t *buf, uint8_t len) {
    if(buf == NULL || len == 0 || len > ADDR_WIDTH) {return NRF24_ERR_PARAM;}
    return transfer((uint8_t)(CMD_R_REGISTER | (reg & CMD_REGISTER_MASK)), NULL, buf, len, NULL);
}

NRF24_Status_t NRF24_WriteRegMulti(uint8_t reg, const uint8_t *buf, uint8_t len) {
    if(buf == NULL || len == 0 || len > ADDR_WIDTH) {return NRF24_ERR_PARAM;}
    return transfer((uint8_t)(CMD_W_REGISTER | (reg & CMD_REGISTER_MASK)), buf, NULL, len, NULL);
}

NRF24_Status_t NRF24_GetStatus(uint8_t *status) {
    if(status == NULL) {return NRF24_ERR_PARAM;}
    return transfer(CMD_NOP, NULL, NULL, 0, status);
}

NRF24_Status_t NRF24_ClearIrqFlags(void) {
    return NRF24_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_IRQ_MASK);
}

NRF24_Status_t NRF24_SetPaLevel(NRF24_PaLevel_t level) {
    if(level > NRF24_PA_MAX) {return NRF24_ERR_PARAM;}
    return NRF24_WriteReg(NRF24_REG_RF_SETUP, rfSetupValue(level));
}

bool NRF24_IrqPinActive(void) {
    return HAL_GPIO_ReadPin(NRF_IRQ_GPIO_Port, NRF_IRQ_Pin) == GPIO_PIN_RESET;
}

static NRF24_Status_t writeSettings(void) {
    const uint8_t settings[][2] = {
        {NRF24_REG_CONFIG, CONFIG_POWERED_DOWN},
        {NRF24_REG_EN_AA, PIPE0_BIT},
        {NRF24_REG_EN_RXADDR, PIPE0_BIT},
        {NRF24_REG_SETUP_AW, SETUP_AW_5_BYTES},
        {NRF24_REG_SETUP_RETR, SETUP_RETR_VALUE},
        {NRF24_REG_RF_CH, RADIO_CHANNEL},
        {NRF24_REG_RF_SETUP, rfSetupValue(NRF24_PA_DEFAULT)},
        {NRF24_REG_RX_PW_P0, RADIO_PAYLOAD_SIZE},
        {NRF24_REG_DYNPD, 0},
        {NRF24_REG_FEATURE, 0}
    };
    for(uint32_t i = 0; i < sizeof(settings) / sizeof(settings[0]); i++) {
        NRF24_Status_t st = NRF24_WriteReg(settings[i][0], settings[i][1]);
        if(st != NRF24_OK) {return st;}
    }
    NRF24_Status_t st = NRF24_WriteRegMulti(NRF24_REG_TX_ADDR, address, ADDR_WIDTH);
    if(st != NRF24_OK) {return st;}
    return NRF24_WriteRegMulti(NRF24_REG_RX_ADDR_P0, address, ADDR_WIDTH);
}

static NRF24_Status_t checkReadBack(void) {
    uint8_t ch = 0, aw = 0;
    uint8_t addr[ADDR_WIDTH] = {0};

    NRF24_Status_t st = NRF24_ReadReg(NRF24_REG_RF_CH, &ch);
    if(st == NRF24_OK) {st = NRF24_ReadReg(NRF24_REG_SETUP_AW, &aw);}
    if(st == NRF24_OK) {st = NRF24_ReadRegMulti(NRF24_REG_RX_ADDR_P0, addr, ADDR_WIDTH);}
    if(st != NRF24_OK) {return st;}
    if(ch != RADIO_CHANNEL || aw != SETUP_AW_5_BYTES || memcmp(addr, address, ADDR_WIDTH) != 0) {
        return NRF24_ERR_NOT_FOUND;
    }
    return NRF24_OK;
}

static NRF24_Status_t powerUp(NRF24_Role_t role) {
    uint8_t config = CONFIG_POWERED_DOWN | CONFIG_PWR_UP;
    if(role == NRF24_ROLE_RX) {config |= CONFIG_PRIM_RX;}

    NRF24_Status_t st = transfer(CMD_FLUSH_TX, NULL, NULL, 0, NULL);
    if(st == NRF24_OK) {st = transfer(CMD_FLUSH_RX, NULL, NULL, 0, NULL);}
    if(st == NRF24_OK) {st = NRF24_ClearIrqFlags();}
    if(st == NRF24_OK) {st = NRF24_WriteReg(NRF24_REG_CONFIG, config);}
    if(st != NRF24_OK) {return st;}

    waitUs(NRF24_POWERUP_US);
    if(role == NRF24_ROLE_RX) {ceHigh();}
    return NRF24_OK;
}

NRF24_Status_t NRF24_Init(SPI_HandleTypeDef *hspi, NRF24_Role_t role) {
    if(hspi == NULL || role > NRF24_ROLE_RX) {return NRF24_ERR_PARAM;}
    spi = hspi;
    my_role = role;
    ceLow();
    csnHigh();
    startCycleCounter();

    NRF24_Status_t st = writeSettings();
    if(st == NRF24_OK) {st = checkReadBack();}
    if(st == NRF24_OK) {st = powerUp(role);}
    return st;
}

NRF24_Status_t NRF24_StartSend(const uint8_t *payload, uint8_t len) {
    if(payload == NULL || len != RADIO_PAYLOAD_SIZE) {return NRF24_ERR_PARAM;}
    if(spi == NULL || my_role != NRF24_ROLE_TX) {return NRF24_ERR_NOT_READY;}

    NRF24_Status_t st = transfer(CMD_W_TX_PAYLOAD, payload, NULL, len, NULL);
    if(st != NRF24_OK) {return st;}

    uint32_t start = DWT->CYCCNT;
    ceHigh();
    while(elapsedUs(start) < NRF24_CE_PULSE_US) {}
    ceLow();
    return NRF24_OK;
}

static NRF24_Status_t txResult(uint8_t status) {
    if(status & NRF24_STATUS_TX_DS) {return NRF24_OK;}
    if(status & NRF24_STATUS_MAX_RT) {return NRF24_ERR_MAX_RT;}
    return NRF24_ERR_TIMEOUT;
}

static void endTx(NRF24_Status_t result) {
    NRF24_ClearIrqFlags();
    if(result != NRF24_OK) {transfer(CMD_FLUSH_TX, NULL, NULL, 0, NULL);}
}

NRF24_Status_t NRF24_FinishSend(void) {
    uint8_t status = 0;
    NRF24_Status_t st = NRF24_GetStatus(&status);
    if(st == NRF24_OK) {st = txResult(status);}
    endTx(st);
    return st;
}

NRF24_Status_t NRF24_Send(const uint8_t *payload, uint8_t len) {
    uint32_t start = DWT->CYCCNT;
    NRF24_Status_t st = NRF24_StartSend(payload, len);
    if(st != NRF24_OK) {return st;}

    st = NRF24_ERR_TIMEOUT;
    while(elapsedUs(start) < NRF24_TX_TIMEOUT_US) {
        uint8_t status = 0;
        if(NRF24_GetStatus(&status) != NRF24_OK) {
            st = NRF24_ERR_SPI;
            break;
        }
        st = txResult(status);
        if(st != NRF24_ERR_TIMEOUT) {break;}
    }
    endTx(st);
    return st;
}

NRF24_Status_t NRF24_RxAvailable(bool *available) {
    if(available == NULL) {return NRF24_ERR_PARAM;}
    uint8_t fifo = 0;
    NRF24_Status_t st = NRF24_ReadReg(NRF24_REG_FIFO_STATUS, &fifo);
    *available = st == NRF24_OK && (fifo & FIFO_RX_EMPTY) == 0;
    return st;
}

NRF24_Status_t NRF24_ReadPayload(uint8_t *buf, uint8_t len) {
    if(buf == NULL || len != RADIO_PAYLOAD_SIZE) {return NRF24_ERR_PARAM;}
    NRF24_Status_t st = transfer(CMD_R_RX_PAYLOAD, NULL, buf, len, NULL);
    if(st != NRF24_OK) {return st;}
    return NRF24_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_RX_DR);
}

#else
#warning "nrf24.c compiled out: enable SPI2 and label PB12/PA8/PB10 as NRF_CSN/NRF_CE/NRF_IRQ in CubeMX"
NRF24_Status_t NRF24_ReadReg(uint8_t reg, uint8_t *value) {return NRF24_ERR_NOT_READY;}
NRF24_Status_t NRF24_WriteReg(uint8_t reg, uint8_t value) {return NRF24_ERR_NOT_READY;}
NRF24_Status_t NRF24_ReadRegMulti(uint8_t reg, uint8_t *buf, uint8_t len) {return NRF24_ERR_NOT_READY;}
NRF24_Status_t NRF24_WriteRegMulti(uint8_t reg, const uint8_t *buf, uint8_t len) {return NRF24_ERR_NOT_READY;}
NRF24_Status_t NRF24_GetStatus(uint8_t *status) {return NRF24_ERR_NOT_READY;}
NRF24_Status_t NRF24_Send(const uint8_t *payload, uint8_t len) {return NRF24_ERR_NOT_READY;}
NRF24_Status_t NRF24_StartSend(const uint8_t *payload, uint8_t len) {return NRF24_ERR_NOT_READY;}
NRF24_Status_t NRF24_FinishSend(void) {return NRF24_ERR_NOT_READY;}
NRF24_Status_t NRF24_RxAvailable(bool *available) {
    if(available != NULL) {*available = false;}
    return NRF24_ERR_NOT_READY;
}
NRF24_Status_t NRF24_ReadPayload(uint8_t *buf, uint8_t len) {return NRF24_ERR_NOT_READY;}
NRF24_Status_t NRF24_ClearIrqFlags(void) {return NRF24_ERR_NOT_READY;}
NRF24_Status_t NRF24_SetPaLevel(NRF24_PaLevel_t level) {return NRF24_ERR_NOT_READY;}
bool NRF24_IrqPinActive(void) {return false;}
#endif
