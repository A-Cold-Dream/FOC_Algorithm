#include "can_app.h"

FDCAN_TxHeaderTypeDef TXHeader;
FDCAN_RxHeaderTypeDef RXHeader;
uint8_t Txdata[4] = {0xA0, 0xA1, 0xA2, 0xA3};
uint8_t Rxdata[64];
extern osMessageQueueId_t xCanRxQueueHandle;

void FDCANFilter_Init(void)
{
    //配置滤波器
    FDCAN_FilterTypeDef sFilterConfig;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterID1 = 0x123;
    sFilterConfig.FilterID2 = 0x7FF;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.IdType = FDCAN_STANDARD_ID;

    if(HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK)
        Error_Handler();
    if(HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
        Error_Handler();
    if(HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
        Error_Handler();
    if(HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
        Error_Handler();
}

static HAL_StatusTypeDef CAN_SendData(uint32_t id, const uint8_t data[4])
{
    TXHeader.Identifier = id;
    TXHeader.IdType = FDCAN_STANDARD_ID;
    TXHeader.TxFrameType = FDCAN_DATA_FRAME;
    TXHeader.DataLength = FDCAN_DLC_BYTES_4;
    TXHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TXHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TXHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TXHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TXHeader.MessageMarker = 0;

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TXHeader, data);
}

void CAN_TestProc(void)
{
    // 在CANTask等待一帧，收到后先用0x124回帧，再打印接收数据
    if(osMessageQueueGet(xCanRxQueueHandle, Rxdata, NULL, osWaitForever) != osOK)
        return;

    HAL_StatusTypeDef status = CAN_SendData(0x124, Txdata);

    uart_printf("CAN RX 123: %02X %02X %02X %02X\r\n",
                (unsigned)Rxdata[0], (unsigned)Rxdata[1],
                (unsigned)Rxdata[2], (unsigned)Rxdata[3]);

    if(status != HAL_OK)
        uart_printf("CAN TX enqueue error\r\n");
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if(hfdcan != &hfdcan2 || (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
        return;
    // 从FIFO0依次读取数据，放入队列交给CANTask
    while(HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
    {
        if(HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RXHeader, Rxdata) != HAL_OK)
            return;

        if(RXHeader.DataLength == FDCAN_DLC_BYTES_4)
            osMessageQueuePut(xCanRxQueueHandle, Rxdata, 0, 0);
    }
}
