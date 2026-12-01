#include "MT6701CT.h"
#include "stm32g474xx.h"

static MT6701_SensorType mt6701 = {0};
uint8_t mt6701_rx_buf[3] = {0};
#define MT6701_POSITION_VALID (1U << 14)
static volatile uint32_t position_frame;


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
    position_frame = 0U;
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
    // 上一帧还在传输时保留片选，等DMA完成再开始下一帧
    if(HAL_SPI_GetState(&hspi1) != HAL_SPI_STATE_READY)
        return;

    MT6701_CS_LOW();
    if(HAL_SPI_Receive_DMA(&hspi1, mt6701_rx_buf, 3) != HAL_OK)
        MT6701_CS_HIGH();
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

    // 在SPI接收完成后合并3个字节，将完整帧交给串口任务读取
    raw = ((uint32_t)mt6701_rx_buf[0] << 16U) |
          ((uint32_t)mt6701_rx_buf[1] << 8U) |
          (uint32_t)mt6701_rx_buf[2];
    mt6701.data_raw = raw;

    // 一次写入帧序号、角度和有效位，供ADC中断读取同一帧
    uint32_t frame = (position_frame & 0xFFFF0000U) + 0x10000U;
    uint8_t crc_ok = (MT6701_CalcCRC(raw >> 6U) == (raw & MT6701_CRC_MASK));
    angle_cnt = (uint16_t)((raw & MT6701_ANGLE_MASK) >> MT6701_ANGLE_SHIFT);
    // Mg[3]为失锁，Mg[1:0]为磁场强弱，Mg[2]为按压状态
    if(crc_ok && (raw & (0x0BU << 6U)) == 0U)
        frame |= MT6701_POSITION_VALID | angle_cnt;
    position_frame = frame;

    /* 检测磁铁远离 (全零数据) */
    if (raw == 0x00000000U)
    {
        mt6701.error_raw = 1;
        goto err_filter;
    }

    /* CRC6校验 */
    if (crc_ok)
    {
        mt6701.error_raw = 0;   /* 校验通过 */
    }
    /* CRC失败不设error_raw=1，匹配例程行为：CRC仅作质量参考 */

    /* 提取14位角度 [23:10]，转换为机械角度 [0, 2π) 弧度 */
    mt6701.mech_angle = (float)angle_cnt * Value_2PI / (float)MT6701_COUNTER_MAX;

    /* 保存本次有效数据 */
    mt6701.data_last = raw;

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


uint32_t MT6701_GetRawFrame(void)
{
    return mt6701.data_raw;
}

uint8_t MT6701_ReadPosition(uint16_t *count, uint16_t *frame_id)
{
    // 给闭环返回经过CRC和磁场状态检查的14位角度及帧序号
    uint32_t frame = position_frame;
    *count = (uint16_t)(frame & (MT6701_COUNTER_MAX - 1U));
    *frame_id = (uint16_t)(frame >> 16U);
    return (frame & MT6701_POSITION_VALID) != 0U;
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if(hspi == &hspi1)
    {
        MT6701_CS_HIGH();
        position_frame = (position_frame & 0xFFFF0000U) + 0x10000U;
    }
}

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if(hspi ->Instance == SPI1)
    {
        MT6701_ProcessDMA();
    }
}

