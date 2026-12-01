#include "system_init.h"
#include "adc.h"
#include "main.h"
#include "stm32g4xx_hal_adc_ex.h"
#include "stm32g4xx_hal_def.h"



void All_init(void)
{
    //外设初始化
    LED_init();
    MT6701_Init();


    // 关闭TIM1功率PWM，保留内部触发给ADC1采集电流零偏
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);

    // 校准ADC1并启动注入组中断，等待TIM1触发两相采样
    if(HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
       HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)
        Error_Handler();

    //定时器初始化并启动
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    if(HAL_TIM_Base_Start_IT(&htim1) != HAL_OK)
        Error_Handler();
}
