#include "motor_control.h"
#include "My_FOC.h"
#include "MT6701CT.h"
#include "adc.h"
#include "spi.h"
#include "tim.h"
#include "stm32g4xx_ll_tim.h"

#define MOTOR_POLE_PAIRS     7
#define CURRENT_ZERO_SAMPLES 128U
#define SPEED_SAMPLE_STEPS   100U   /* 100 x 50 us = 5 ms */
#define CURRENT_PER_COUNT    (3.3f / (4096.0f * 0.005f * 50.0f))
#define VBUS_PER_COUNT       (3.3f * 16.0f / 4096.0f)
#define ENCODER_FRAME_VALID  (1U << 15)
#define MOTOR_RUN_REQUEST    (1U << 16)

volatile uint16_t motor_encoder_zero_raw;
volatile int32_t motor_encoder_direction;
volatile uint16_t motor_encoder_raw;
volatile uint8_t motor_encoder_status;
volatile uint32_t model_steps;

static MT6701CT_Handle encoder;
static volatile uint32_t encoder_frame;
static volatile uint32_t motor_command = 50U;
static volatile float motor_vbus;
static volatile float motor_wave[MOTOR_WAVE_CHANNELS];

void MotorControl_Init(void)
{
    My_FOC_initialize();
    if(MT6701CT_InitSSI(&encoder, &hspi1, GPIOD, GPIO_PIN_2, 5312500U, 2U) != MT6701CT_OK ||
       HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
       HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK ||
       HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK){
        Error_Handler();
    }

    /* TIM1 先触发采样，MOE 保持关断。 */
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
    LL_TIM_CC_EnableChannel(TIM1, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
                            LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
                            LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N |
                            LL_TIM_CHANNEL_CH4);
    if(HAL_TIM_Base_Start(&htim1) != HAL_OK){
        Error_Handler();
    }
}

void MotorControl_SetCommand(uint16_t rpm,uint8_t run)
{
    motor_command = rpm | (run ? MOTOR_RUN_REQUEST : 0U);
}

void MotorControl_UpdateBus(void)
{
    float volts = 0.0f;
    if(HAL_ADC_Start(&hadc2) == HAL_OK){
        if(HAL_ADC_PollForConversion(&hadc2, 1U) == HAL_OK){
            volts = (float)HAL_ADC_GetValue(&hadc2) * VBUS_PER_COUNT;
        }
        HAL_ADC_Stop(&hadc2);
    }
    motor_vbus = volts;
}

void MotorControl_ReadWave(float data[MOTOR_WAVE_CHANNELS])
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for(uint32_t i = 0; i < MOTOR_WAVE_CHANNELS; i++){
        data[i] = motor_wave[i];
    }
    __set_PRIMASK(primask);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if(hspi == &hspi1){
        MT6701CT_Sample sample;
        uint32_t frame = (encoder_frame & 0xFFFF0000U) + 0x10000U;
        if(MT6701CT_FinishSSI_DMA(&encoder, HAL_OK, &sample) == MT6701CT_OK){
            motor_encoder_raw = sample.raw_angle;
            motor_encoder_status = sample.ssi_status;
            if((sample.ssi_status & (MT6701CT_LOSS_OF_TRACK | MT6701CT_FIELD_MASK)) == 0U){
                frame |= ENCODER_FRAME_VALID | sample.raw_angle;
            }
        }
        encoder_frame = frame;
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if(hspi == &hspi1){
        MT6701CT_FinishSSI_DMA(&encoder, HAL_ERROR, NULL);
        encoder_frame = (encoder_frame & 0xFFFF0000U) + 0x10000U;
    }
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if(hadc != &hadc1){
        return;
    }

    static uint32_t zero_a, zero_b, zero_count;
    static uint32_t last_frame;
    static uint16_t previous_raw;
    static uint8_t have_angle, previous_request, running, pwm_enabled;
    static int32_t speed_delta;
    static uint32_t speed_steps;

    uint32_t frame = encoder_frame;
    uint8_t angle_valid = (frame != last_frame && (frame & ENCODER_FRAME_VALID) != 0U);
    last_frame = frame;
    MT6701CT_StartSSI_DMA(&encoder);

    uint32_t raw_a = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
    uint32_t raw_b = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);
    if(zero_count < CURRENT_ZERO_SAMPLES){
        zero_a += raw_a;
        zero_b += raw_b;
        zero_count++;
        return;
    }

    int32_t direction = motor_encoder_direction;
    if(angle_valid){
        uint16_t raw = (uint16_t)(frame & (MT6701CT_COUNTS_PER_TURN - 1U));
        int32_t angle = ((int32_t)raw - motor_encoder_zero_raw) * MOTOR_POLE_PAIRS;
        angle = (direction == -1) ? -angle : angle;
        ElecAngle_rad = (float)((uint32_t)angle & (MT6701CT_COUNTS_PER_TURN - 1U)) *
                        (6.283185307f / MT6701CT_COUNTS_PER_TURN);
        if(have_angle){
            int32_t delta = (int32_t)((raw - previous_raw + 8192U) & 0x3FFFU) - 8192;
            speed_delta += delta;
            if(++speed_steps == SPEED_SAMPLE_STEPS){
                MotorActSpd_rpm = (float)((direction == -1) ? -speed_delta : speed_delta) *
                                  (60.0f / (MT6701CT_COUNTS_PER_TURN * 0.005f));
                speed_delta = 0;
                speed_steps = 0;
            }
        }
        previous_raw = raw;
        have_angle = 1;
    }
    else{
        have_angle = 0;
        speed_delta = 0;
        speed_steps = 0;
        MotorActSpd_rpm = 0.0f;
    }

    ACurrent_Sample = ((float)zero_a / CURRENT_ZERO_SAMPLES - (float)raw_a) * CURRENT_PER_COUNT;
    BCurrent_Sample = ((float)zero_b / CURRENT_ZERO_SAMPLES - (float)raw_b) * CURRENT_PER_COUNT;
    CCurrent_Sample = -ACurrent_Sample - BCurrent_Sample;
    VBus_Sample = motor_vbus;

    uint32_t command = motor_command;
    uint8_t request = (command & MOTOR_RUN_REQUEST) != 0U;
    if(!request || !angle_valid){
        running = 0;
    }
    else if(!previous_request){
        running = (direction == 1 || direction == -1);
    }
    previous_request = request;
    MotorSpdRef = (int16_t)(command & 0xFFFFU);
    RunEnable = running;

    My_FOC_step();
    ++model_steps;
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1);
    if(SD_MosCtr){
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)(UVoltage_PWM * (float)period));
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)(VVoltage_PWM * (float)period));
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint32_t)(WVoltage_PWM * (float)period));
        if(!pwm_enabled){
            __HAL_TIM_MOE_ENABLE(&htim1);
            pwm_enabled = 1;
        }
    }
    else{
        running = 0;
        pwm_enabled = 0;
        __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, period / 2U);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, period / 2U);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, period / 2U);
    }

    motor_wave[0] = (float)MotorSpdRef;
    motor_wave[1] = MotorActSpd_rpm;
    motor_wave[2] = ElecAngle_rad;
    motor_wave[3] = ACurrent_Sample;
    motor_wave[4] = BCurrent_Sample;
    motor_wave[5] = CCurrent_Sample;
    motor_wave[6] = IqRef_A;
    motor_wave[7] = VBus_Sample;
}
