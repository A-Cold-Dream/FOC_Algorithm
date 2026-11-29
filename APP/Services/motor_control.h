#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>

#define MOTOR_WAVE_CHANNELS 8U

/* 电角度零位的原始计数和方向。停机时标定，方向填 +1 或 -1。 */
extern volatile uint16_t motor_encoder_zero_raw;
extern volatile int32_t motor_encoder_direction;
extern volatile uint16_t motor_encoder_raw;
extern volatile uint8_t motor_encoder_status;
extern volatile uint32_t model_steps;

void MotorControl_Init(void);
void MotorControl_SetCommand(uint16_t rpm,uint8_t run);
void MotorControl_UpdateBus(void);
void MotorControl_ReadWave(float data[MOTOR_WAVE_CHANNELS]);

#endif
