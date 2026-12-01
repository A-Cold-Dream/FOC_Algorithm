#include "uart_app.h"
#include "adc_app.h"
#include <math.h>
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

    // 读取MT6701接收完成的一帧，将14位角度计数换算为机械角度
    uint32_t raw = MT6701_GetRawFrame();
    uint32_t count = (raw & MT6701_ANGLE_MASK) >> MT6701_ANGLE_SHIFT;
    uint32_t angle_cdeg = (count * 36000U + MT6701_COUNTER_MAX / 2U) / MT6701_COUNTER_MAX;

    osMutexAcquire(xUartTXMutexHandle, osWaitForever);

    // 将角度和3个原始字节转为文本，交给USART3 DMA发送
    int length = snprintf(buf, sizeof(buf), "%lu.%02lu,%lu,%02X,%02X,%02X\r\n",//angle deg count rx
                          (unsigned long)(angle_cdeg / 100U),
                          (unsigned long)(angle_cdeg % 100U),
                          (unsigned long)count,
                          (unsigned int)(raw >> 16U),
                          (unsigned int)((raw >> 8U) & 0xFFU),
                          (unsigned int)(raw & 0xFFU));

    if(length > 0 && length < (int)sizeof(buf))
    {
        // 从ADC采样回调获取有效的三相电流和两相零偏，追加到发送缓冲区
        adc_current_sample_t current;
        size_t remaining = sizeof(buf) - (size_t)length;
        int current_length;
        if(ADC_ReadCurrent(&current))
        {
            long ia_ma = lroundf(current.ia * 1000.0f);
            long ib_ma = lroundf(current.ib * 1000.0f);
            long ic_ma = lroundf(current.ic * 1000.0f);
            unsigned long ia_abs = (unsigned long)labs(ia_ma);
            unsigned long ib_abs = (unsigned long)labs(ib_ma);
            unsigned long ic_abs = (unsigned long)labs(ic_ma);

            current_length = snprintf(buf + length, remaining,
                                      "%c%lu.%03lu,%c%lu.%03lu,%c%lu.%03lu,%u,%u,%u,%u\r\n",//Ia  Ib  Ic  raw  zero
                                      ia_ma < 0 ? '-' : '+', ia_abs / 1000U, ia_abs % 1000U,
                                      ib_ma < 0 ? '-' : '+', ib_abs / 1000U, ib_abs % 1000U,
                                      ic_ma < 0 ? '-' : '+', ic_abs / 1000U, ic_abs % 1000U,
                                      (unsigned int)current.raw_a, (unsigned int)current.raw_b,
                                      (unsigned int)(current.zero_a + 0.5f),
                                      (unsigned int)(current.zero_b + 0.5f));
        }
        else
        {
            current_length = snprintf(buf + length, remaining, "ADC1: waiting for valid current samples\r\n");
        }
        if(current_length > 0)
            length += current_length;
    }

    if(length > 0 && length < (int)sizeof(buf))
    {
        // 记录当前任务，DMA启动成功后等待USART3发送完成通知
        xUartTxTaskHandle = xTaskGetCurrentTaskHandle();
        HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&huart3, (uint8_t *)buf, (uint16_t)length);
        uint32_t notified = (status == HAL_OK) ? ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20U)) : 0U;
        xUartTxTaskHandle = NULL;

        // 未收到完成通知时结束本次DMA发送，释放串口给下一条消息
        if(status == HAL_OK && notified == 0U)
        {
            HAL_UART_AbortTransmit(&huart3);
            ulTaskNotifyTake(pdTRUE, 0U);
        }
    }
    osMutexRelease(xUartTXMutexHandle);
}
