#ifndef __CAN_APP_H
#define __CAN_APP_H

#include "main.h"
#include "fdcan.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "uart_app.h"

extern uint8_t Txdata[4];
extern uint8_t Rxdata[64];

void FDCANFilter_Init(void);
void CAN_TestProc(void);

#endif
