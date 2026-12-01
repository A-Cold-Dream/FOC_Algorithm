#include "adc_app.h"
#include "motor_control.h"
#include <math.h>
#include <stdint.h>

#define ADC_ZERO_SAMPLES   128U//采满128个数据

static uint16_t current_raw_a, current_raw_b;//ab累加值
static float current_zero_a, current_zero_b;//ab零偏
static volatile uint8_t current_valid;
uint32_t Vbus_buf[ADC_VBUS_SAMPLES];//DMA缓存

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    static uint32_t sum_a, sum_b, sample_count;

    if(hadc != &hadc1)
        return;

    // 从ADC1注入组读取同一轮转换的A、B相原始值
    uint32_t raw_a = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
    uint32_t raw_b = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);
    if(raw_a == 0U || raw_a >= 4096U - 1U ||
       raw_b == 0U || raw_b >= 4096U - 1U)
    {
        current_valid = 0U;
        MotorControl_Step(0U);
        return;
    }

    // PWM关闭时采集128组A、B相原始值，分别取平均作为零偏
    if(sample_count < ADC_ZERO_SAMPLES)
    {
        if((TIM1->BDTR & TIM_BDTR_MOE) == 0U)
        {
            sum_a += raw_a;
            sum_b += raw_b;
            if(++sample_count == ADC_ZERO_SAMPLES)
            {
                current_zero_a = (float)sum_a / ADC_ZERO_SAMPLES;
                current_zero_b = (float)sum_b / ADC_ZERO_SAMPLES;
            }
        }
        return;
    }

    // 按原始值减零偏换算A、B相电流，用两相电流重建C相
    ACurrent_Sample = ((float)raw_a - current_zero_a) * (3.3f / (4096U * 0.005f * 50.0f));//(原始值 − 零偏) × Vref / 4096 / (0.005 × 50) 换算
    BCurrent_Sample = ((float)raw_b - current_zero_b) * (3.3f / (4096U * 0.005f * 50.0f));//(原始值 − 零偏) × Vref / 4096 / (0.005 × 50) 换算
    CCurrent_Sample = -ACurrent_Sample - BCurrent_Sample;//ic = -ia-ib
    current_raw_a = (uint16_t)raw_a;
    current_raw_b = (uint16_t)raw_b;
    current_valid = 1U;

    // 两相电流就绪后，在本次ADC1注入中断执行标定或FOC控制
    MotorControl_Step(1U);
}

uint8_t ADC_ReadCurrent(adc_current_sample_t *sample)
{
    // 在串口任务中取出同一轮采样的原始值、零偏和三相电流
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t valid = current_valid;
    *sample = (adc_current_sample_t){
        .raw_a = current_raw_a,
        .raw_b = current_raw_b,
        .zero_a = current_zero_a,
        .zero_b = current_zero_b,
        .ia = ACurrent_Sample,
        .ib = BCurrent_Sample,
        .ic = CCurrent_Sample
    };
    __set_PRIMASK(primask);
    return valid;
}

static void ADC_VBusRead(const uint32_t *samples)
{
    // 对ADC2刚写完的半个缓冲区求平均，将母线电压换算为V
    uint32_t sum = 0U;
    for(uint32_t i = 0; i < ADC_VBUS_SAMPLES / 2U; i++)
        sum += samples[i];

    VBus_Sample = (float)sum * (3.3f * 16.0f / (4096U * (ADC_VBUS_SAMPLES / 2U)));
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if(hadc == &hadc2)
        ADC_VBusRead(Vbus_buf);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if(hadc == &hadc2)
        ADC_VBusRead(&Vbus_buf[ADC_VBUS_SAMPLES / 2U]);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if(hadc == &hadc2)
        VBus_Sample = 0.0f;
    else if(hadc == &hadc1)
    {
        current_valid = 0U;
        MotorControl_Step(0U);
    }
}
