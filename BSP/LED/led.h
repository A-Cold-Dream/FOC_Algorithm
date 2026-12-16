#ifndef __LED_H
#define __LED_H

#include "main.h"

typedef enum{
    LED_1,
    LED_2,
    LED_3,
    LED_NUM
} led_id;

typedef struct{
    GPIO_TypeDef * LED_Port;
    uint16_t       LED_Pin;
    GPIO_PinState  LED_Active;//点亮电平
    uint8_t        LED_State;
} LED_t;

extern LED_t LED_port[LED_NUM];

void LED_init(void);
void LED_ON(LED_t *port);
void LED_OFF(LED_t *port);
void LED_Toggle(LED_t *port);

#endif
