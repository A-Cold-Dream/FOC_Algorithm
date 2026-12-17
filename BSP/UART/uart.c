#include "uart.h"
#include <stdarg.h>
#include <stdio.h>

HAL_StatusTypeDef UART_SendDMA(const uint8_t *data, uint16_t len)//启动DMA串口发送
{
    return HAL_UART_Transmit_DMA(MYUART, data, len);
}

HAL_StatusTypeDef UART_AbortTX(void)//停止串口发送
{
    return HAL_UART_AbortTransmit(MYUART);
}

void uart_printf(const char *fmt,...)//串口调试打印
{
    char buf[UART_TX_SIZE];
    va_list args;

    // 在调用任务中将调试信息写入本次发送缓冲区
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    // 队列满时丢弃本条日志，不阻塞调用任务
    if(len > 0 && (size_t)len < sizeof(buf))
        osMessageQueuePut(MYQUEUEHANDLE, buf, 0U, 0U);
}
