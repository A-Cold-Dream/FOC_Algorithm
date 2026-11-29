#include "MT6701CT.h"

#include <stddef.h>

#if (defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED)) || \
    defined(HAL_I2C_MODULE_ENABLED)
static MT6701CT_Result MT6701CT_FromHAL(HAL_StatusTypeDef status)
{
    switch (status) {
        case HAL_OK:      return MT6701CT_OK;
        case HAL_BUSY:    return MT6701CT_BUSY;
        case HAL_TIMEOUT: return MT6701CT_TIMEOUT;
        default:          return MT6701CT_IO_ERROR;
    }
}
#endif

#if defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED)
#define MT6701CT_SSI_MAX_SCK_HZ 15625000U  /* 数据手册规定时钟周期至少 64 ns。 */

static void MT6701CT_DelayCycles(uint32_t cycles)
{
    /* 循环开销只会延长等待，这里保证最短间隔。 */
    for (uint32_t i = 0U; i < cycles; ++i) {
        __NOP();
    }
}

static uint8_t MT6701CT_Crc6(uint32_t data)
{
    uint8_t crc = 0U;

    /* 对 14 位角度和 4 位状态计算 x^6 + x + 1，MSB 先入。 */
    for (int bit = 17; bit >= 0; --bit) {
        uint32_t feedback = (((uint32_t)crc >> 5) ^ (data >> bit)) & 1U;
        crc = (uint8_t)(((uint32_t)crc << 1) & 0x3FU);
        if (feedback != 0U) {
            crc ^= 0x03U;
        }
    }
    return crc;
}

MT6701CT_Result MT6701CT_InitSSI(MT6701CT_Handle *dev, SPI_HandleTypeDef *spi,
                                GPIO_TypeDef *cs_port, uint16_t cs_pin,
                                uint32_t sck_hz, uint32_t timeout_ms)
{
    if (dev == NULL || spi == NULL || spi->Instance == NULL || cs_port == NULL ||
        cs_pin == 0U || (cs_pin & (cs_pin - 1U)) != 0U || sck_hz == 0U) {
        return MT6701CT_INVALID_ARGUMENT;
    }

    const SPI_InitTypeDef *config = &spi->Init;
    const int mode1 = config->CLKPolarity == SPI_POLARITY_LOW &&
                      config->CLKPhase == SPI_PHASE_2EDGE;
    const int mode2 = config->CLKPolarity == SPI_POLARITY_HIGH &&
                      config->CLKPhase == SPI_PHASE_1EDGE;
    if (sck_hz > MT6701CT_SSI_MAX_SCK_HZ || config->Mode != SPI_MODE_MASTER ||
        config->Direction != SPI_DIRECTION_2LINES || config->DataSize != SPI_DATASIZE_8BIT ||
        config->FirstBit != SPI_FIRSTBIT_MSB || config->NSS != SPI_NSS_SOFT ||
        config->CRCCalculation != SPI_CRCCALCULATION_DISABLE ||
        config->TIMode != SPI_TIMODE_DISABLE || (!mode1 && !mode2)) {
        return MT6701CT_INVALID_SPI_CONFIG;
    }

    /* CSN 拉低后至少等 100 ns，末次下降沿后至少保持半个 SCK 周期。 */
    const uint32_t setup_divisor = 10000000U;
    const uint32_t hold_divisor = 2U * sck_hz;
    *dev = (MT6701CT_Handle){
        .timeout_ms = timeout_ms,
        .spi = spi,
        .cs_port = cs_port,
        .cs_pin = cs_pin,
        .cs_setup_cycles = (SystemCoreClock + setup_divisor - 1U) / setup_divisor,
        .cs_hold_cycles = (SystemCoreClock + hold_divisor - 1U) / hold_divisor
    };
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    return MT6701CT_OK;
}

static MT6701CT_Result MT6701CT_DecodeSSI(const uint8_t rx[3], MT6701CT_Sample *sample)
{
    uint32_t frame = ((uint32_t)rx[0] << 16) | ((uint32_t)rx[1] << 8) | rx[2];
    if (MT6701CT_Crc6(frame >> 6) != (frame & 0x3FU)) {
        return MT6701CT_CRC_ERROR;
    }

    sample->raw_angle = (uint16_t)(frame >> 10);
    sample->ssi_status = (uint8_t)((frame >> 6) & 0x0FU);
    return MT6701CT_OK;
}

static MT6701CT_Result MT6701CT_ReadSSI(const MT6701CT_Handle *dev, MT6701CT_Sample *sample)
{
    if (dev->ssi_dma_active || HAL_SPI_GetState(dev->spi) != HAL_SPI_STATE_READY) {
        return MT6701CT_BUSY;
    }

    uint8_t tx[3] = {0U};
    uint8_t rx[3];
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
    MT6701CT_DelayCycles(dev->cs_setup_cycles);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(dev->spi, tx, rx, sizeof(rx),
                                                      dev->timeout_ms);
    MT6701CT_DelayCycles(dev->cs_hold_cycles);
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
    if (status != HAL_OK) {
        return MT6701CT_FromHAL(status);
    }

    return MT6701CT_DecodeSSI(rx, sample);
}

MT6701CT_Result MT6701CT_StartSSI_DMA(MT6701CT_Handle *dev)
{
    if (dev == NULL || dev->spi == NULL || dev->spi->hdmatx == NULL || dev->spi->hdmarx == NULL) {
        return MT6701CT_NOT_INITIALIZED;
    }
    if (dev->ssi_dma_active || HAL_SPI_GetState(dev->spi) != HAL_SPI_STATE_READY) {
        return MT6701CT_BUSY;
    }
    dev->ssi_dma_active = 1U;
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
    MT6701CT_DelayCycles(dev->cs_setup_cycles);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_DMA(dev->spi, dev->ssi_tx, dev->ssi_rx,
                                                          sizeof(dev->ssi_rx));
    if (status != HAL_OK) {
        HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
        dev->ssi_dma_active = 0U;
    }
    return MT6701CT_FromHAL(status);
}

MT6701CT_Result MT6701CT_FinishSSI_DMA(MT6701CT_Handle *dev, HAL_StatusTypeDef status,
                                     MT6701CT_Sample *sample)
{
    if (dev == NULL || !dev->ssi_dma_active) {
        return MT6701CT_NOT_INITIALIZED;
    }
    MT6701CT_DelayCycles(dev->cs_hold_cycles);
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
    MT6701CT_Result result = MT6701CT_FromHAL(status);
    if (status == HAL_OK) {
        result = (sample == NULL) ? MT6701CT_INVALID_ARGUMENT : MT6701CT_DecodeSSI(dev->ssi_rx, sample);
    }
    dev->ssi_dma_active = 0U;
    return result;
}
#endif

#if defined(HAL_I2C_MODULE_ENABLED)
#define MT6701CT_ANGLE_HIGH_REGISTER 0x03U
#define MT6701CT_ANGLE_LOW_REGISTER  0x04U

MT6701CT_Result MT6701CT_InitI2C(MT6701CT_Handle *dev, I2C_HandleTypeDef *i2c,
                                uint8_t address_7bit, uint32_t timeout_ms)
{
    if (dev == NULL || i2c == NULL || i2c->Instance == NULL ||
        (address_7bit != MT6701CT_I2C_ADDR_DEFAULT && address_7bit != MT6701CT_I2C_ADDR_ALT)) {
        return MT6701CT_INVALID_ARGUMENT;
    }

    *dev = (MT6701CT_Handle){
        .timeout_ms = timeout_ms,
        .i2c = i2c,
        .i2c_address_7bit = address_7bit
    };
    return MT6701CT_OK;
}

static MT6701CT_Result MT6701CT_ReadI2C(const MT6701CT_Handle *dev, MT6701CT_Sample *sample)
{
    uint8_t high;
    uint8_t low;
    uint16_t address = (uint16_t)((uint16_t)dev->i2c_address_7bit << 1);

    /* 按数据手册图 20，先单独读 0x03，再读 0x04。 */
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(dev->i2c, address, MT6701CT_ANGLE_HIGH_REGISTER,
                                               I2C_MEMADD_SIZE_8BIT, &high, 1U, dev->timeout_ms);
    if (status != HAL_OK) {
        return MT6701CT_FromHAL(status);
    }
    status = HAL_I2C_Mem_Read(dev->i2c, address, MT6701CT_ANGLE_LOW_REGISTER,
                              I2C_MEMADD_SIZE_8BIT, &low, 1U, dev->timeout_ms);
    if (status != HAL_OK) {
        return MT6701CT_FromHAL(status);
    }

    sample->raw_angle = (uint16_t)(((uint32_t)high << 6) | ((uint32_t)low >> 2));
    sample->ssi_status = 0U;
    return MT6701CT_OK;
}
#endif

MT6701CT_Result MT6701CT_Read(const MT6701CT_Handle *dev, MT6701CT_Sample *sample)
{
    if (dev == NULL || sample == NULL) {
        return MT6701CT_INVALID_ARGUMENT;
    }

#if defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED)
    if (dev->spi != NULL) {
        return MT6701CT_ReadSSI(dev, sample);
    }
#endif
#if defined(HAL_I2C_MODULE_ENABLED)
    if (dev->i2c != NULL) {
        return MT6701CT_ReadI2C(dev, sample);
    }
#endif
    return MT6701CT_NOT_INITIALIZED;
}

float MT6701CT_ToDegrees(uint16_t raw_angle)
{
    return (float)raw_angle * (360.0f / MT6701CT_COUNTS_PER_TURN);
}

float MT6701CT_ToRadians(uint16_t raw_angle)
{
    return (float)raw_angle * (6.283185307179586f / MT6701CT_COUNTS_PER_TURN);
}
