#include "system_init.h"



void All_init(void)
{
    //外设初始化
    LED_init();
    MT6701_Init();


    //定时器初始化并启动
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    if(HAL_TIM_Base_Start_IT(&htim1) != HAL_OK)
        Error_Handler();
}
