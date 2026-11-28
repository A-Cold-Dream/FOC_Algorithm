#ifndef __LED_H
#define __LED_H

#include "main.h"
#include "gpio.h"
#include "cmsis_os.h"
#include <stdint.h>

#define LED_NUM     3

typedef struct{
    GPIO_TypeDef * LED_Port;
    uint16_t       LED_Pin;
    uint8_t        LED_State;
} LED_t;

extern LED_t LED_port[LED_NUM];

void LED_init(void);
void LED_ON(LED_t *port);
void LED_OFF(LED_t *port);

#endif
