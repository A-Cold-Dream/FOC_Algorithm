#ifndef __CAN_APP_H
#define __CAN_APP_H

#include "can.h"
#include "cmsis_os.h"

#define CAN_RX_ID     0x123U
#define CAN_TX_ID     0x124U
#define CAN_TIMEOUT_MS  100U    // H7每20 ms发一帧，连续100 ms未收到指令则停机

typedef struct{
    uint16_t target_rpm;//目标转速大小，单位rpm
    uint8_t gear;//挡位，0为空挡，1为D挡，2为R挡
    uint8_t count;//报文计数
    uint32_t rx_tick;//G4接收本帧的时刻，单位ms，不占CAN报文字节
} can_rx_t;

typedef struct{
    int16_t actual_rpm;//带方向的实际转速
    uint16_t bus_voltage;//母线电压，单位0.01 V
    uint32_t total_turns;//累计机械圈数
} can_tx_t;

extern osMessageQueueId_t xCanRxQueueHandle;

uint8_t CAN_ReadCommand(can_rx_t *cmd);
uint16_t CAN_GetTargetRPM(void);
void can_proc(void);

#endif
