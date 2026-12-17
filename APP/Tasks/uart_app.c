#include "uart_app.h"
#include "My_FOC.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern osMutexId_t xUartTXMutexHandle;
static TaskHandle_t volatile xUartTxTaskHandle;//等待DMA发送完成的任务
static char tx_buf[UART_TX_SIZE + 1U];//日志前留一个字符标记文本

static void uart_send_wait(uint16_t len)
{
    // 与usart.c中的fputc共用发送锁，避免同时操作USART3
    if(osMutexAcquire(xUartTXMutexHandle, pdMS_TO_TICKS(1U)) != osOK)
        return;

    // 先记录等待通知的任务，再调用BSP启动DMA发送
    xUartTxTaskHandle = xTaskGetCurrentTaskHandle();
    HAL_StatusTypeDef status = UART_SendDMA((const uint8_t *)tx_buf, len);
    uint32_t done = (status == HAL_OK) ? ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20U)) : 0U;
    xUartTxTaskHandle = NULL;
    if(status == HAL_OK && done == 0U)
    {
        // 发送超时，停止本次DMA并清除迟到的完成通知
        UART_AbortTX();
        ulTaskNotifyTake(pdTRUE, 0U);
    }
    osMutexRelease(xUartTXMutexHandle);
}

static void TX_Wave(const float *data, size_t count)
{
    size_t len = 0U;

    // 按FireWater格式拼接各通道，保留两位小数，最后一个通道后换行
    for(size_t i = 0U; i < count; i++)
    {
        // 工程使用nano.specs，将数值放大100倍后分别输出整数和小数部分
        long value = lroundf(data[i] * 100.0f);
        long num = labs(value);
        char end = (i + 1U == count) ? '\n' : ',';
        int n = snprintf(tx_buf + len, sizeof(tx_buf) - len, "%s%ld.%02ld%c",
                         value < 0 ? "-" : "", num / 100L, num % 100L, end);
        if(n < 0 || (size_t)n >= sizeof(tx_buf) - len)
            return;
        len += (size_t)n;
    }
    uart_send_wait((uint16_t)len);
}

static void TX_proc(void)
{
    // 获取FOC目标转速、实际转速和母线电压，闭环停止后不沿用上次转速
    uint8_t running = RunEnable;
    const float channel[] = {
        running ? MotorSpdRef : 0,          // CH0 目标转速 rpm
        running ? MotorActSpd_rpm : 0.0f,  // CH1 实际转速 rpm
        VBus_Sample,                       // CH2 母线电压 V
    };

    // 调用VOFA+波形发送函数，新增通道直接追加到channel数组
    TX_Wave(channel, sizeof(channel) / sizeof(channel[0]));
}

void uart_proc(void)
{
    // 优先发送一帧波形，每个周期最多取出一条uart_printf日志
    TX_proc();
    if(osMessageQueueGet(MYQUEUEHANDLE, tx_buf + 1, NULL, 0U) != osOK)
        return;

    // 将日志作为单独一行文本发送，避免数字或冒号后的内容被识别为波形
    tx_buf[0] = '#';
    size_t len = strlen(tx_buf + 1) + 1U;
    for(size_t i = 1U; i < len; i++)
    {
        if(tx_buf[i] == ':')
            tx_buf[i] = '=';
        if(tx_buf[i] == '\n' && i + 1U < len)
            tx_buf[i] = ' ';
    }
    if(tx_buf[len - 1U] != '\n')
        tx_buf[len++] = '\n';
    uart_send_wait((uint16_t)len);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    BaseType_t wake = pdFALSE;

    if(huart != MYUART || xUartTxTaskHandle == NULL)
        return;

    // 在串口发送完成回调中通知TelemetryTask继续执行
    vTaskNotifyGiveFromISR(xUartTxTaskHandle, &wake);
    portYIELD_FROM_ISR(wake);
}
