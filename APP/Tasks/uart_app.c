#include "uart_app.h"

extern osMessageQueueId_t xUartTxQueueHandle;
TaskHandle_t xUartTxTaskHandle;

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    BaseType_t xHigherPriorityTaskWoken = pdFAIL;

    if(huart ->Instance == USART3)
    {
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
    HAL_UART_Transmit_DMA(&huart3, mt6701_rx_buf, sizeof(mt6701_rx_buf));
}
