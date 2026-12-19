#include "can_app.h"
#include "motor_control.h"
#include "MT6701CT.h"
#include <math.h>
#include <stdlib.h>

static volatile can_rx_t rx_frame;//最近一次收到的H7指令
static uint32_t can_rx_tick;//最近一帧0x123的接收时刻
static uint8_t can_rx_valid;
static volatile uint32_t can_rx_drop;//接收队列已满时丢弃的帧数
static volatile uint32_t can_tx_drop;//反馈未能加入发送FIFO的次数

// 从H7的0x123报文中按小端序取出目标转速、挡位和计数
static void can_unpack(const can_frame_t *frame, can_rx_t *rx)
{
    rx->target_rpm = (uint16_t)frame->data[0] | ((uint16_t)frame->data[1] << 8);
    rx->gear = frame->data[2];
    rx->count = frame->data[3];
}

uint8_t CAN_ReadCommand(can_rx_t *cmd)
{
    // 按CAN接收时刻判断超时，转速和挡位取自同一帧
    taskENTER_CRITICAL();
    if(HAL_GetTick() - can_rx_tick >= CAN_TIMEOUT_MS)
        can_rx_valid = 0U;
    uint8_t valid = can_rx_valid;
    *cmd = rx_frame;
    taskEXIT_CRITICAL();
    return valid;
}

uint16_t CAN_GetTargetRPM(void)
{
    // 串口显示H7下发的目标转速，通信超时后不保留旧值
    can_rx_t cmd;
    return CAN_ReadCommand(&cmd) ? cmd.target_rpm : 0U;
}

// 将实际转速、母线电压和累计圈数按小端序填入0x124报文
static void can_pack(can_frame_t *frame, const can_tx_t *tx)
{
    uint16_t rpm = (uint16_t)tx->actual_rpm;
    frame->id = CAN_TX_ID;
    frame->len = 8U;
    frame->data[0] = (uint8_t)rpm;
    frame->data[1] = (uint8_t)(rpm >> 8);
    frame->data[2] = (uint8_t)tx->bus_voltage;
    frame->data[3] = (uint8_t)(tx->bus_voltage >> 8);
    frame->data[4] = (uint8_t)tx->total_turns;
    frame->data[5] = (uint8_t)(tx->total_turns >> 8);
    frame->data[6] = (uint8_t)(tx->total_turns >> 16);
    frame->data[7] = (uint8_t)(tx->total_turns >> 24);
}

static uint32_t can_total_turns(void)
{
    static uint16_t last_position;
    static uint8_t have_position;
    static uint32_t counts, turns;
    uint16_t position, frame_id;

    // 每20 ms读取MT6701机械位置，首帧和采样恢复后的第一帧只记录起点
    if(!MT6701_ReadPosition(&position, &frame_id))
    {
        have_position = 0U;
        return turns;
    }
    if(have_position)
    {
        // 取跨过零点时的最短位移，正转和反转都累计行程
        uint32_t delta = abs((int32_t)position - last_position);
        if(delta > MT6701_COUNTER_MAX / 2U)
            delta = MT6701_COUNTER_MAX - delta;

        // 不足约1度时保留原起点，避免静止抖动被反复累计成圈数
        if(delta < MT6701_COUNTER_MAX / 360U)
            return turns;

        counts += delta;
        if(counts >= MT6701_COUNTER_MAX)
        {
            counts -= MT6701_COUNTER_MAX;
            turns++;
        }
    }
    last_position = position;
    have_position = 1U;
    return turns;
}

void can_proc(void)
{
    can_frame_t frame;
    can_rx_t cmd;
    can_tx_t tx_frame;
    uint32_t rx_tick = 0U;
    uint8_t received = 0U;

    // 即使H7暂停发帧，也按任务周期累计编码器圈数
    tx_frame.total_turns = can_total_turns();

    // 从队列取出完整CAN帧，同一周期有多条指令时保留最后一条
    while(osMessageQueueGet(xCanRxQueueHandle, &frame, NULL, 0) == osOK)
    {
        if(frame.id == CAN_RX_ID && frame.len == 4U)
        {
            can_unpack(&frame, &cmd);
            rx_tick = frame.rx_tick;
            received = 1U;
        }
    }
    if(!received)
        return;

    // 一次发布最后一帧指令和时间，避免MotorTask读到新转速和旧挡位
    taskENTER_CRITICAL();
    rx_frame = cmd;
    can_rx_tick = rx_tick;
    can_rx_valid = 1U;
    taskEXIT_CRITICAL();

    // 从同一次电机状态中获取实际转速和母线电压，按原0x124格式回传
    motor_status_t motor;
    MotorControl_GetStatus(&motor);
    tx_frame.actual_rpm = (int16_t)lroundf(motor.actual_rpm);
    tx_frame.bus_voltage = (uint16_t)lroundf(motor.vbus * 100.0f);
    can_pack(&frame, &tx_frame);
    if(CAN_Send(&frame) != HAL_OK)
        can_tx_drop++;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if(hfdcan != MyFDCAN || (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
        return;

    // 读取进入中断时FIFO0里已有的帧，逐帧投递给CANTask
    can_frame_t frame = {0};
    uint32_t pending = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0);
    for(uint32_t i = 0; i < pending; i++)
    {
        if(CAN_Receive(&frame) == HAL_OK && osMessageQueuePut(xCanRxQueueHandle, &frame, 0, 0) != osOK)
            can_rx_drop++;
    }
}
