#ifndef MT6701CT_H
#define MT6701CT_H

#include <string.h>
#include "main.h"
#include "spi.h"

#define Value_2PI                  6.283185307f

//CS片选控制宏
#define MT6701_CS_LOW()            GPIOD ->BSRR = ((uint32_t)GPIO_PIN_2 << 16U)
#define MT6701_CS_HIGH()           GPIOD ->BSRR = GPIO_PIN_2;

//分辨率参数
#define MT6701_RESOLUTION_BITS     (14U)
#define MT6701_COUNTER_MAX         (1U << MT6701_RESOLUTION_BITS)

/*
 * MT6701 SSI 24位数据帧 (MSB先收到):
 *   raw[23:10]  = 14位角度数据
 *   raw[9:6]    = 4位磁场状态
 *   raw[5:0]    = 6位CRC校验值
 */
#define MT6701_CRC_MASK            0x0000003FU
#define MT6701_ANGLE_MASK          0x00FFFC00U
#define MT6701_ANGLE_SHIFT         10U

//传感器状态
typedef struct{
    volatile uint32_t data_raw;//SPI DMA接收完成的24位原始值
    uint32_t data_last;//上一次有效数据
    uint8_t error_raw;//当前错误标志 (1=错误)
    uint8_t error_valid;//滤波后的错误标志
    uint16_t error_filter_cnt;//错误滤波计数器
    volatile float mech_angle;//机械角度 [0, 2π) 弧度
} MT6701_SensorType;

extern uint8_t mt6701_rx_buf[3];

void  MT6701_Init(void);
void  MT6701_TriggerRead(void);         /* 拉低CS + 启动DMA读取，由TIM1 ISR调用 */
void  MT6701_ProcessDMA(void);          /* DMA完成后处理数据，由SPI回调调用 */
float MT6701_GetAngle(void);
uint8_t MT6701_ReadPosition(uint16_t *count, uint16_t *frame_id);
uint32_t MT6701_GetRawFrame(void);      /* 读取SPI DMA接收完成的原始帧 */

#endif
