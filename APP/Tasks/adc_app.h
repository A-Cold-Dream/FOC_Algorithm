#ifndef __ADC_APP_H
#define __ADC_APP_H

#include "main.h"
#include "adc.h"
#include "stm32g4xx_hal_adc_ex.h"
#include "My_FOC.h"

typedef struct
{
    uint16_t raw_a, raw_b;
    float zero_a, zero_b;
    float ia, ib, ic;
} adc_current_sample_t;

#define ADC_VBUS_SAMPLES 30U
extern uint32_t Vbus_buf[ADC_VBUS_SAMPLES];//DMA缓存

uint8_t ADC_ReadCurrent(adc_current_sample_t *sample);

#endif
