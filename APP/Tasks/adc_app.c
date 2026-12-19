#include "adc_app.h"
#include "motor_control.h"
#include <math.h>
#include <stdint.h>

#define ADC_ZERO_SAMPLES   128U//采满128个数据

static uint16_t current_raw_a, current_raw_b;//A、B相原始采样值
static float current_zero_a, current_zero_b;//ab零偏
static motor_sample_t Motor;//ADC1同一轮采样传给电机控制的数据
static volatile float bus_voltage;//ADC2最近一次DMA换算的母线电压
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
        Motor.current_valid = 0U;
        MotorControl_Step(&Motor);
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

    // 扣除零偏，按5 mΩ采样电阻和50倍放大换算A、B相电流
    current_raw_a = (uint16_t)raw_a;
    current_raw_b = (uint16_t)raw_b;
    Motor.ia = ((float)raw_a - current_zero_a) * (3.3f / (4096U * 0.005f * 50.0f));
    Motor.ib = ((float)raw_b - current_zero_b) * (3.3f / (4096U * 0.005f * 50.0f));
    Motor.current_valid = 1U;

    // 获取ADC2母线电压和MT6701最近一帧的机械位置、帧序号
    Motor.vbus = bus_voltage;
    Motor.encoder_valid = MT6701_ReadPosition(&Motor.position, &Motor.frame_id);

    // 在ADC1注入完成回调中执行一次标定或FOC控制
    MotorControl_Step(&Motor);
}

uint8_t ADC_ReadCurrent(adc_current_sample_t *sample)
{
    // 在串口任务中取出同一轮采样的原始值、零偏和三相电流
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t valid = Motor.current_valid;
    *sample = (adc_current_sample_t){
        .raw_a = current_raw_a,
        .raw_b = current_raw_b,
        .zero_a = current_zero_a,
        .zero_b = current_zero_b,
        .ia = Motor.ia,
        .ib = Motor.ib,
        .ic = -Motor.ia - Motor.ib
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

    bus_voltage = (float)sum * (3.3f * 16.0f / (4096U * (ADC_VBUS_SAMPLES / 2U)));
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
        bus_voltage = 0.0f;
    else if(hadc == &hadc1)
    {
        Motor.current_valid = 0U;
        MotorControl_Step(&Motor);
    }
}
