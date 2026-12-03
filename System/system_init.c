#include "system_init.h"


void All_init(void)
{
    //外设初始化
    LED_init();
    MT6701_Init();
    FDCANFilter_Init();


    // 电机PWM初始化
    PWM_Init();
    My_FOC_initialize();

    // 校准ADC1并启动注入组中断，等待TIM1触发两相采样
    if(HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
       HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)
        Error_Handler();
    // 启动ADC2的DMA，将母线电压原始采样写入Vbus_buf
    if(HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK ||
       HAL_ADC_Start_DMA(&hadc2, Vbus_buf, ADC_VBUS_SAMPLES) != HAL_OK)
        Error_Handler();

    //定时器初始化并启动
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    if(HAL_TIM_Base_Start_IT(&htim1) != HAL_OK)
        Error_Handler();
}
