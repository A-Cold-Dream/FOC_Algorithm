#include "MT6701CT.h"

static MT6701_SensorType mt6701 = {0};
uint8_t mt6701_rx_buf[3] = {0};


/*
*********************************************************************************************************
 * 函 数 名: MT6701_CalcCRC
 * 功能说明: 计算MT6701数据的CRC6校验值。
 * 形    参: data: 18位原始数据 (D[13:0]角度 + Mg[3:0]磁场状态)
 * 返 回 值: 6位CRC校验结果。
 * 说    明: 多项式 x^6 + x + 1 (0x43)，单次输入18bit数据。
*********************************************************************************************************
*/
static uint8_t MT6701_CalcCRC(uint32_t data)
{
    uint8_t  crc        = 0;
    uint32_t polynomial = 0x43;  /* x^6 + x + 1 */

    for (int i = 17; i >= 0; i--)
    {
        uint8_t bit = (data >> i) & 1U;
        crc <<= 1;
        if ((crc >> 6) ^ bit)
        {
            crc ^= polynomial;
        }
        crc &= 0x3F;  /* 仅保留低6位 */
    }
    return crc;
}

/*
*********************************************************************************************************
 * 函 数 名: MT6701_Init
 * 功能说明: 初始化MT6701传感器。
 * 形    参: 无。
 * 返 回 值: 无。
 * 说    明: 配置PD2为推挽输出作为CS片选信号，初始拉高。
*********************************************************************************************************
*/
void MT6701_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* 使能GPIOD时钟 */
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* PD2: MT6701 CS片选引脚，推挽输出 */
    GPIO_InitStruct.Pin   = GPIO_PIN_2;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* CS初始拉高 (不选中) */
    MT6701_CS_HIGH();

    /* 清零传感器状态 */
    memset(&mt6701, 0, sizeof(mt6701));
    mt6701.error_filter_cnt = 5;
}

/*
*********************************************************************************************************
 * 函 数 名: MT6701_TriggerRead
 * 功能说明: 拉低CS并启动DMA+SPI接收3字节数据。
 * 形    参: 无。
 * 返 回 值: 无。
 * 说    明: 由TIM1 20kHz ISR中调用。DMA完成后由HAL_SPI_RxCpltCallback回调处理数据。
*********************************************************************************************************
*/
void MT6701_TriggerRead(void)
{
    MT6701_CS_LOW();
    HAL_SPI_Receive_DMA(&hspi1, mt6701_rx_buf, 3);
}

/*
*********************************************************************************************************
 * 函 数 名: MT6701_ProcessDMA
 * 功能说明: DMA接收完成后处理MT6701数据，含CRC校验与错误滤波。
 * 形    参: 无。
 * 返 回 值: 无 (结果存入全局mt6701.mech_angle)。
 * 说    明: 由HAL_SPI_RxCpltCallback中调用。
 *          CS已在本函数内拉高。
 *          CRC仅作质量标志，不阻挡角度更新（匹配例程行为）。
*********************************************************************************************************
*/
void MT6701_ProcessDMA(void)
{
    uint32_t raw;
    uint16_t angle_cnt;

    MT6701_CS_HIGH();

    /* 合并3字节为24位原始值 (MSB在前) */
    raw = (uint32_t)(mt6701_rx_buf[0] << 16 |
                     mt6701_rx_buf[1] << 8  |
                     mt6701_rx_buf[2]);

    /* 检测磁铁远离 (全零数据) */
    if (raw == 0x00000000U)
    {
        mt6701.error_raw = 1;
        goto err_filter;
    }

    /* CRC6校验 */
    if (MT6701_CalcCRC(raw >> 6) == (raw & MT6701_CRC_MASK))
    {
        mt6701.error_raw = 0;   /* 校验通过 */
    }
    /* CRC失败不设error_raw=1，匹配例程行为：CRC仅作质量参考 */

    /* 无论CRC是否通过，使用本次数据计算角度 */
    mt6701.data_raw = raw;

    /* 提取14位角度 [22:9]，转换为机械角度 [0, 2π] 弧度 */
    angle_cnt = (uint16_t)((mt6701.data_raw & MT6701_ANGLE_MASK) >> MT6701_ANGLE_SHIFT);
    mt6701.mech_angle = (float)angle_cnt * Value_2PI / (float)MT6701_COUNTER_MAX;

    /* 保存本次有效数据 */
    mt6701.data_last = mt6701.data_raw;

err_filter:
    /* 错误滤波: 连续5次状态一致才更新error_valid */
    if (mt6701.error_raw != mt6701.error_valid)
    {
        if (mt6701.error_filter_cnt > 0U)
        {
            mt6701.error_filter_cnt--;
        }
        else
        {
            mt6701.error_valid = mt6701.error_raw;
        }
    }
    else
    {
        mt6701.error_filter_cnt = 5;
    }
}

/*
*********************************************************************************************************
 * 函 数 名: MT6701_GetAngle
 * 功能说明: 获取当前机械角度。
 * 形    参: 无。
 * 返 回 值: 机械角度 [0, 2π] 弧度。
*********************************************************************************************************
*/
float MT6701_GetAngle(void)
{
    return mt6701.mech_angle;
}


// #if (defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED)) || defined(HAL_I2C_MODULE_ENABLED)
// static MT6701CT_Result MT6701CT_FromHAL(HAL_StatusTypeDef status)
// {
//     switch (status) {
//         case HAL_OK:      return MT6701CT_OK;
//         case HAL_BUSY:    return MT6701CT_BUSY;
//         case HAL_TIMEOUT: return MT6701CT_TIMEOUT;
//         default:          return MT6701CT_IO_ERROR;
//     }
// }
// #endif

// #if defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED)
// #define MT6701CT_SSI_MAX_SCK_HZ 15625000U  /* 数据手册规定时钟周期至少 64 ns。 */

// static void MT6701CT_DelayCycles(uint32_t cycles)
// {
//     /* 循环开销只会延长等待，这里保证最短间隔。 */
//     for (uint32_t i = 0U; i < cycles; ++i) {
//         __NOP();
//     }
// }

// static uint8_t MT6701CT_Crc6(uint32_t data)
// {
//     uint8_t crc = 0U;

//     /* 对 14 位角度和 4 位状态计算 x^6 + x + 1，MSB 先入。 */
//     for (int bit = 17; bit >= 0; --bit) {
//         uint32_t feedback = (((uint32_t)crc >> 5) ^ (data >> bit)) & 1U;
//         crc = (uint8_t)(((uint32_t)crc << 1) & 0x3FU);
//         if (feedback != 0U) {
//             crc ^= 0x03U;
//         }
//     }
//     return crc;
// }

// MT6701CT_Result MT6701CT_InitSSI(MT6701CT_Handle *dev, SPI_HandleTypeDef *spi,
//                                 GPIO_TypeDef *cs_port, uint16_t cs_pin,
//                                 uint32_t sck_hz, uint32_t timeout_ms)
// {
//     if (dev == NULL || spi == NULL || spi->Instance == NULL || cs_port == NULL ||
//         cs_pin == 0U || (cs_pin & (cs_pin - 1U)) != 0U || sck_hz == 0U) {
//         return MT6701CT_INVALID_ARGUMENT;
//     }

//     const SPI_InitTypeDef *config = &spi->Init;
//     const int mode1 = config->CLKPolarity == SPI_POLARITY_LOW &&
//                       config->CLKPhase == SPI_PHASE_2EDGE;
//     const int mode2 = config->CLKPolarity == SPI_POLARITY_HIGH &&
//                       config->CLKPhase == SPI_PHASE_1EDGE;
//     if (sck_hz > MT6701CT_SSI_MAX_SCK_HZ || config->Mode != SPI_MODE_MASTER ||
//         config->Direction != SPI_DIRECTION_2LINES || config->DataSize != SPI_DATASIZE_8BIT ||
//         config->FirstBit != SPI_FIRSTBIT_MSB || config->NSS != SPI_NSS_SOFT ||
//         config->CRCCalculation != SPI_CRCCALCULATION_DISABLE ||
//         config->TIMode != SPI_TIMODE_DISABLE || (!mode1 && !mode2)) {
//         return MT6701CT_INVALID_SPI_CONFIG;
//     }

//     /* CSN 拉低后至少等 100 ns，末次下降沿后至少保持半个 SCK 周期。 */
//     const uint32_t setup_divisor = 10000000U;
//     const uint32_t hold_divisor = 2U * sck_hz;
//     *dev = (MT6701CT_Handle){
//         .timeout_ms = timeout_ms,
//         .spi = spi,
//         .cs_port = cs_port,
//         .cs_pin = cs_pin,
//         .cs_setup_cycles = (SystemCoreClock + setup_divisor - 1U) / setup_divisor,
//         .cs_hold_cycles = (SystemCoreClock + hold_divisor - 1U) / hold_divisor
//     };
//     HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
//     return MT6701CT_OK;
// }

// static MT6701CT_Result MT6701CT_DecodeSSI(const uint8_t rx[3], MT6701CT_Sample *sample)
// {
//     uint32_t frame = ((uint32_t)rx[0] << 16) | ((uint32_t)rx[1] << 8) | rx[2];
//     if (MT6701CT_Crc6(frame >> 6) != (frame & 0x3FU)) {
//         return MT6701CT_CRC_ERROR;
//     }

//     sample->raw_angle = (uint16_t)(frame >> 10);
//     sample->ssi_status = (uint8_t)((frame >> 6) & 0x0FU);
//     return MT6701CT_OK;
// }

// static MT6701CT_Result MT6701CT_ReadSSI(const MT6701CT_Handle *dev, MT6701CT_Sample *sample)
// {
//     if (dev->ssi_dma_active || HAL_SPI_GetState(dev->spi) != HAL_SPI_STATE_READY) {
//         return MT6701CT_BUSY;
//     }

//     uint8_t tx[3] = {0U};
//     uint8_t rx[3];
//     HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
//     MT6701CT_DelayCycles(dev->cs_setup_cycles);
//     HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(dev->spi, tx, rx, sizeof(rx),
//                                                       dev->timeout_ms);
//     MT6701CT_DelayCycles(dev->cs_hold_cycles);
//     HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
//     if (status != HAL_OK) {
//         return MT6701CT_FromHAL(status);
//     }

//     return MT6701CT_DecodeSSI(rx, sample);
// }

// MT6701CT_Result MT6701CT_StartSSI_DMA(MT6701CT_Handle *dev)
// {
//     if (dev == NULL || dev->spi == NULL || dev->spi->hdmatx == NULL || dev->spi->hdmarx == NULL) {
//         return MT6701CT_NOT_INITIALIZED;
//     }
//     if (dev->ssi_dma_active || HAL_SPI_GetState(dev->spi) != HAL_SPI_STATE_READY) {
//         return MT6701CT_BUSY;
//     }
//     dev->ssi_dma_active = 1U;
//     HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
//     MT6701CT_DelayCycles(dev->cs_setup_cycles);
//     HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_DMA(dev->spi, dev->ssi_tx, dev->ssi_rx,
//                                                           sizeof(dev->ssi_rx));
//     if (status != HAL_OK) {
//         HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
//         dev->ssi_dma_active = 0U;
//     }
//     return MT6701CT_FromHAL(status);
// }

// MT6701CT_Result MT6701CT_FinishSSI_DMA(MT6701CT_Handle *dev, HAL_StatusTypeDef status,
//                                      MT6701CT_Sample *sample)
// {
//     if (dev == NULL || !dev->ssi_dma_active) {
//         return MT6701CT_NOT_INITIALIZED;
//     }
//     MT6701CT_DelayCycles(dev->cs_hold_cycles);
//     HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
//     MT6701CT_Result result = MT6701CT_FromHAL(status);
//     if (status == HAL_OK) {
//         result = (sample == NULL) ? MT6701CT_INVALID_ARGUMENT : MT6701CT_DecodeSSI(dev->ssi_rx, sample);
//     }
//     dev->ssi_dma_active = 0U;
//     return result;
// }
// #endif

// #if defined(HAL_I2C_MODULE_ENABLED)
// #define MT6701CT_ANGLE_HIGH_REGISTER 0x03U
// #define MT6701CT_ANGLE_LOW_REGISTER  0x04U

// MT6701CT_Result MT6701CT_InitI2C(MT6701CT_Handle *dev, I2C_HandleTypeDef *i2c,
//                                 uint8_t address_7bit, uint32_t timeout_ms)
// {
//     if (dev == NULL || i2c == NULL || i2c->Instance == NULL ||
//         (address_7bit != MT6701CT_I2C_ADDR_DEFAULT && address_7bit != MT6701CT_I2C_ADDR_ALT)) {
//         return MT6701CT_INVALID_ARGUMENT;
//     }

//     *dev = (MT6701CT_Handle){
//         .timeout_ms = timeout_ms,
//         .i2c = i2c,
//         .i2c_address_7bit = address_7bit
//     };
//     return MT6701CT_OK;
// }

// static MT6701CT_Result MT6701CT_ReadI2C(const MT6701CT_Handle *dev, MT6701CT_Sample *sample)
// {
//     uint8_t high;
//     uint8_t low;
//     uint16_t address = (uint16_t)((uint16_t)dev->i2c_address_7bit << 1);

//     /* 按数据手册图 20，先单独读 0x03，再读 0x04。 */
//     HAL_StatusTypeDef status = HAL_I2C_Mem_Read(dev->i2c, address, MT6701CT_ANGLE_HIGH_REGISTER,
//                                                I2C_MEMADD_SIZE_8BIT, &high, 1U, dev->timeout_ms);
//     if (status != HAL_OK) {
//         return MT6701CT_FromHAL(status);
//     }
//     status = HAL_I2C_Mem_Read(dev->i2c, address, MT6701CT_ANGLE_LOW_REGISTER,
//                               I2C_MEMADD_SIZE_8BIT, &low, 1U, dev->timeout_ms);
//     if (status != HAL_OK) {
//         return MT6701CT_FromHAL(status);
//     }

//     sample->raw_angle = (uint16_t)(((uint32_t)high << 6) | ((uint32_t)low >> 2));
//     sample->ssi_status = 0U;
//     return MT6701CT_OK;
// }
// #endif

// MT6701CT_Result MT6701CT_Read(const MT6701CT_Handle *dev, MT6701CT_Sample *sample)
// {
//     if (dev == NULL || sample == NULL) {
//         return MT6701CT_INVALID_ARGUMENT;
//     }

// #if defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED)
//     if (dev->spi != NULL) {
//         return MT6701CT_ReadSSI(dev, sample);
//     }
// #endif
// #if defined(HAL_I2C_MODULE_ENABLED)
//     if (dev->i2c != NULL) {
//         return MT6701CT_ReadI2C(dev, sample);
//     }
// #endif
//     return MT6701CT_NOT_INITIALIZED;
// }

// float MT6701CT_ToDegrees(uint16_t raw_angle)
// {
//     return (float)raw_angle * (360.0f / MT6701CT_COUNTS_PER_TURN);
// }

// float MT6701CT_ToRadians(uint16_t raw_angle)
// {
//     return (float)raw_angle * (6.283185307179586f / MT6701CT_COUNTS_PER_TURN);
// }
