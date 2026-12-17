#ifndef __UART_H
#define __UART_H

#include "main.h"
#include "usart.h"
#include "cmsis_os.h"

#define MYUART            (&huart3)
#define UART_TX_SIZE      128U    //与xUartTxQueue单条消息大小一致

extern osMessageQueueId_t xUartTxQueueHandle;//外部声明队列句柄
#define MYQUEUEHANDLE     xUartTxQueueHandle

HAL_StatusTypeDef UART_SendDMA(const uint8_t *data, uint16_t len);
HAL_StatusTypeDef UART_AbortTX(void);
void uart_printf(const char *fmt,...);

#endif
