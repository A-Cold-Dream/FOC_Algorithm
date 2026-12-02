#include "can_app.h"

FDCAN_TxHeaderTypeDef TXHeader;
FDCAN_RxHeaderTypeDef RXHeader;
uint8_t Txdata[8] = {0x00,0x01,0x02,0x03};
uint8_t Rxdata[8];
uint32_t pTxMailbox = 0;

void FDCANFilter_Init(void)
{
    //配置滤波器
    FDCAN_FilterTypeDef sFilterConfig;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterType = FDCAN_FILTER_DUAL;
    sFilterConfig.FilterID1 = 0x00000000;
    sFilterConfig.FilterID2 = 0x00000000;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.IdType = FDCAN_STANDARD_ID;

    if(HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK)
        Error_Handler();
    if(HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
        Error_Handler();
    if(HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
        Error_Handler();
}

void CAN_SeedData(FDCAN_HandleTypeDef *hfdcan)
{
    TXHeader.Identifier = 0x123;
    TXHeader.IdType = FDCAN_STANDARD_ID;
    TXHeader.TxFrameType = FDCAN_DATA_FRAME;
    TXHeader.DataLength = FDCAN_DLC_BYTES_4;
    TXHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TXHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TXHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TXHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TXHeader.MessageMarker = 0;

    if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TXHeader, Txdata) != HAL_OK)
        Error_Handler();
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U)
    {
        if(HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RXHeader, Rxdata) != HAL_OK)
            Error_Handler();
    }
}
