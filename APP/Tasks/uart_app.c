#include "uart_app.h"
#include "My_FOC.h"
#include "adc_app.h"
#include "motor_control.h"
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

extern osMessageQueueId_t xUartTxQueueHandle;//用于uart_printf
extern osMutexId_t xUartTXMutexHandle;
static TaskHandle_t volatile xUartTxTaskHandle;//等待DMA发送完成的任务

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if(huart == &huart3 && xUartTxTaskHandle != NULL)
    {
        // 在USART3发送完成回调中通知TX_proc继续执行
        vTaskNotifyGiveFromISR(xUartTxTaskHandle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void uart_printf(const char *fmt,...)
{
    char buf[128];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    osMessageQueuePut(xUartTxQueueHandle, buf, 0, osWaitForever);
}

void TX_proc(void)
{
    static char buf[128];
    size_t length = 0U;

// 每次TX_Printf在同一帧末尾追加文本，最后统一交给DMA发送
#define TX_Printf(...) do { \
    if(length < sizeof(buf)) { \
        int n = snprintf(buf + length, sizeof(buf) - length, __VA_ARGS__); \
        length = (n < 0) ? sizeof(buf) : length + (size_t)n; \
    } \
} while(0)

// 电流以A显示，保留三位小数
#define TX_PrintAmp(value) do { \
    long ma = lroundf((value) * 1000.0f); \
    TX_Printf("%c%ld.%03ld,", ma < 0 ? '-' : '+', labs(ma) / 1000L, labs(ma) % 1000L); \
} while(0)

    osMutexAcquire(xUartTXMutexHandle, osWaitForever);

    // MT6701：从同一帧取机械角度、角度计数和三个接收字节
    unsigned long raw = MT6701_GetRawFrame();
    unsigned long count = (raw & MT6701_ANGLE_MASK) >> MT6701_ANGLE_SHIFT;
    unsigned long angle_cdeg = (count * 36000UL + MT6701_COUNTER_MAX / 2U) / MT6701_COUNTER_MAX;

    TX_Printf("%lu.%02lu,", angle_cdeg / 100UL, angle_cdeg % 100UL);
    TX_Printf("%lu,", count);
    TX_Printf("%02lX,%02lX,%02lX\r\n", raw >> 16, (raw >> 8) & 0xFFUL, raw & 0xFFUL);

    // ADC：读取同一组采样，依次打印三相电流、A/B原始值和零偏
    adc_current_sample_t current;
    if(ADC_ReadCurrent(&current))
    {
        TX_PrintAmp(current.ia);
        TX_PrintAmp(current.ib);
        TX_PrintAmp(current.ic);
        TX_Printf("%u,%u,", (unsigned int)current.raw_a, (unsigned int)current.raw_b);
        TX_Printf("%ld,%ld\r\n", lroundf(current.zero_a), lroundf(current.zero_b));
    }
    else
    {
        TX_Printf("ADC1: waiting for valid current samples\r\n");
    }

    // 其他数据的TX_Printf写在这里，下面统一发送

    TX_Printf("%ld\r\n", (long)VBus_Sample);
    // 打印标定和闭环状态、编码器零位和方向、实测转速
    TX_Printf("motor_state=%u zero=%u dir=%d rpm=%ld\r\n", (unsigned)motor_state,
              (unsigned)motor_encoder_zero_raw, (int)motor_encoder_direction,
              lroundf(MotorActSpd_rpm));

    

    // USART3发送整帧，等待DMA发送完成通知
    if(length > 0U && length < sizeof(buf))
    {
        xUartTxTaskHandle = xTaskGetCurrentTaskHandle();
        HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&huart3, (uint8_t *)buf, (uint16_t)length);
        uint32_t notified = (status == HAL_OK) ? ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20U)) : 0U;
        xUartTxTaskHandle = NULL;
        if(status == HAL_OK && notified == 0U)
        {
            HAL_UART_AbortTransmit(&huart3);
            ulTaskNotifyTake(pdTRUE, 0U);
        }
    }
    osMutexRelease(xUartTXMutexHandle);

#undef TX_PrintAmp
#undef TX_Printf
}
