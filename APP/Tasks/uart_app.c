#include "uart_app.h"
#include "can_app.h"
#include "motor_control.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern osMutexId_t xUartTXMutexHandle;
static TaskHandle_t volatile xUartTxTaskHandle;//等待DMA发送完成的任务
static char tx_buf[UART_TX_SIZE + 1U];//日志前留一个字符标记文本
static volatile uint32_t uart_wave_sent;//波形发送完成帧数
static volatile uint32_t uart_wave_drop;//未能发送的波形帧数
static volatile uint32_t uart_tx_timeout;//等待DMA发送完成超时次数

static uint8_t uart_send_wait(uint16_t len)
{
    // 与usart.c中的fputc共用发送锁，避免同时操作USART3
    if(osMutexAcquire(xUartTXMutexHandle, pdMS_TO_TICKS(1U)) != osOK)
        return 0U;

    // 清除上一帧的通知，再启动本帧DMA发送
    ulTaskNotifyTake(pdTRUE, 0U);
    xUartTxTaskHandle = xTaskGetCurrentTaskHandle();
    HAL_StatusTypeDef status = UART_SendDMA((const uint8_t *)tx_buf, len);
    uint32_t done = (status == HAL_OK) ? ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20U)) : 0U;
    xUartTxTaskHandle = NULL;
    if(done == 0U)
    {
        // 持有发送锁时遇到串口忙、启动失败或等待超时，结束本次发送，下周期重发波形
        if(status == HAL_OK)
            uart_tx_timeout++;
        UART_AbortTX();
    }
    osMutexRelease(xUartTXMutexHandle);
    return done != 0U;
}

static uint8_t TX_Wave(const float *data, size_t count)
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
            return 0U;
        len += (size_t)n;
    }
    return uart_send_wait((uint16_t)len);
}

static uint8_t TX_proc(void)
{
    // 获取电机运行信息，保留前三路波形，区分H7请求和G4实际接受的转速
    motor_status_t motor;
    MotorControl_GetStatus(&motor);
    const float channel[] = {
        CAN_GetTargetRPM(),  // CH0 H7目标转速 rpm
        motor.actual_rpm,    // CH1 编码器实际转速 rpm
        motor.vbus,          // CH2 母线电压 V
        motor.target_rpm,    // CH3 电机接受的目标转速 rpm
        motor.state,         // CH4 电机状态
        motor.direction,     // CH5 标定方向
        motor.pwm_enable,    // CH6 PWM输出状态
    };

    // 调用VOFA+波形发送函数，新增通道直接追加到channel数组
    return TX_Wave(channel, sizeof(channel) / sizeof(channel[0]));
}

void uart_proc(void)
{
    // 波形发送失败时跳过日志，下一周期优先发送最新的转速
    if(!TX_proc())
    {
        uart_wave_drop++;
        return;
    }
    uart_wave_sent++;

    // 每个周期最多取出一条uart_printf日志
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
