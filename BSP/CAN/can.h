#ifndef __CAN_H
#define __CAN_H

#include "fdcan.h"
#include <stdint.h>

#define MyFDCAN     (&hfdcan2)

typedef struct{
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
    uint32_t rx_tick;//接收时刻，单位ms，仅供本地判断超时
} can_frame_t;//封装CAN类

HAL_StatusTypeDef CAN_Init(uint32_t rx_id);
HAL_StatusTypeDef CAN_Send(const can_frame_t *frame);
HAL_StatusTypeDef CAN_Receive(can_frame_t *frame);

#endif
