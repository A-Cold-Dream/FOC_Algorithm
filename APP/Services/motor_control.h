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

void MotorPWM_Enable(void);
void MotorPWM_Disable(void);
void PWM_Init(void);
void MotorPWM_SetDuty(float duty_U,float duty_V,float duty_W);

typedef enum{
    MOTOR_STOPPED,
    MOTOR_ALIGNING,
    MOTOR_ALIGN_RELEASE,
    MOTOR_RUNNING,
    MOTOR_ENCODER_ERROR,
    MOTOR_BUS_ERROR,
    MOTOR_ALIGN_CURRENT_LIMIT,
    MOTOR_ALIGN_ERROR,
    MOTOR_MODEL_REJECTED,
    MOTOR_CURRENT_ERROR,
    MOTOR_ESTOP             // KEY4急停锁定，复位后解除
} motor_state_t;

extern volatile motor_state_t motor_state;
extern volatile uint16_t motor_encoder_zero_raw;
extern volatile int8_t motor_encoder_direction;

void MotorControl_SetSpeed(int16_t rpm);
void MotorControl_EmergencyStop(void);
void MotorControl_Step(uint8_t current_ready);

#endif
