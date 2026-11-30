#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "My_FOC.h"
#include "MT6701CT.h"
#include "adc.h"
#include "spi.h"
#include "tim.h"
#include "stm32g4xx_ll_tim.h"
#include <math.h>
#include <stdlib.h>
#include <stdint.h>

// #define MOTOR_WAVE_CHANNELS 8U

// typedef enum{
//     MOTOR_STOPPED,
//     MOTOR_ALIGNING,
//     MOTOR_ALIGN_RELEASE,
//     MOTOR_RUNNING,
//     MOTOR_ENCODER_ERROR,
//     MOTOR_BUS_ERROR,
//     MOTOR_ALIGN_CURRENT_LIMIT,
//     MOTOR_ALIGN_ERROR,
//     MOTOR_MODEL_REJECTED
// } motor_state_t;

// // 首次启动对齐后得到电角度零位原始计数和编码器方向
// extern volatile uint16_t motor_encoder_zero_raw;
// extern volatile int32_t motor_encoder_direction;
// extern volatile uint16_t motor_encoder_raw;
// extern volatile uint8_t motor_encoder_status;

// // 记录触发编码器故障的原因和状态码，以及控制环收到的有效角度帧数
// extern volatile uint16_t motor_encoder_fault;
// extern volatile uint32_t motor_encoder_samples;
// extern volatile uint32_t model_steps;
// extern volatile motor_state_t motor_state;

// void MotorControl_Init(void);
// void MotorControl_RequestStart(uint16_t rpm);
// void MotorControl_SetCommand(uint16_t rpm,uint8_t run);
// void MotorControl_UpdateBus(void);
// void MotorControl_ReadWave(float data[MOTOR_WAVE_CHANNELS]);

#endif
