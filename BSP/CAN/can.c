#include "can.h"
#include <string.h>

HAL_StatusTypeDef CAN_Init(uint32_t rx_id)
{
    if(rx_id > 0x7FFU)
        return HAL_ERROR;

    //手动设置CAN过滤器
    FDCAN_FilterTypeDef FilterConfig = {0};
    FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    FilterConfig.FilterType = FDCAN_FILTER_MASK;
    FilterConfig.FilterID1 = rx_id;
    FilterConfig.FilterID2 = 0x7FF;
    FilterConfig.FilterIndex = 0;
    FilterConfig.IdType = FDCAN_STANDARD_ID;

    if(HAL_FDCAN_ConfigFilter(MyFDCAN, &FilterConfig) != HAL_OK)//配置过滤器规则
        return HAL_ERROR;
    if(HAL_FDCAN_ConfigGlobalFilter(MyFDCAN, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)//配置全局过滤规则
        return HAL_ERROR;
    if(HAL_FDCAN_ActivateNotification(MyFDCAN, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)//开启接收通知
        return HAL_ERROR;

    return HAL_FDCAN_Start(MyFDCAN);//启动CAN
}

HAL_StatusTypeDef CAN_Send(const can_frame_t *frame)
{
    if(frame == NULL || frame->id > 0x7FFU || frame->len > sizeof(frame->data))
        return HAL_ERROR;

    const FDCAN_TxHeaderTypeDef txHeader = {
        .Identifier = frame ->id,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = frame ->len,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS
    };

    // G474的发送FIFO固定有3个位置，上一帧还在等待发送时跳过本次反馈
    if(HAL_FDCAN_IsTxBufferMessagePending(MyFDCAN, FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2))
        return HAL_BUSY;

    return HAL_FDCAN_AddMessageToTxFifoQ(MyFDCAN, &txHeader, frame ->data);
}

HAL_StatusTypeDef CAN_Receive(can_frame_t *frame)
{
    FDCAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[64];

    if(frame == NULL)
        return HAL_ERROR;

    if(HAL_FDCAN_GetRxFifoFillLevel(MyFDCAN, FDCAN_RX_FIFO0) == 0U)//检查FIFO是否为空
        return HAL_BUSY;

    if(HAL_FDCAN_GetRxMessage(MyFDCAN, FDCAN_RX_FIFO0, &rxHeader, rxData) != HAL_OK)//CAN接收一帧数据
        return HAL_ERROR;

    //检查是否符合经典 CAN、标准 ID 和数据帧
    if(rxHeader.IdType != FDCAN_STANDARD_ID ||
       rxHeader.RxFrameType != FDCAN_DATA_FRAME ||
       rxHeader.FDFormat != FDCAN_CLASSIC_CAN ||
       rxHeader.DataLength > FDCAN_DLC_BYTES_8)
        return HAL_ERROR;

    //填写结构体
    frame ->rx_tick = HAL_GetTick();
    frame ->id = rxHeader.Identifier;
    frame ->len = rxHeader.DataLength;
    memcpy(frame ->data, rxData, frame ->len);

    return HAL_OK;
}
