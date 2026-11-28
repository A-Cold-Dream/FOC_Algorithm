#include "led.h"
#include "stm32g4xx_hal_gpio.h"

LED_t LED_port[LED_NUM];

void LED_init(void)
{
    LED_port[0] = (LED_t){
        .LED_Port = GPIOC,
        .LED_Pin = GPIO_PIN_13,
        .LED_State = 0
    };
    LED_port[1] = (LED_t){
        .LED_Port = GPIOC,
        .LED_Pin = GPIO_PIN_14,
        .LED_State = 0
    };
    LED_port[1] = (LED_t){
        .LED_Port = GPIOC,
        .LED_Pin = GPIO_PIN_15,
        .LED_State = 0
    };
}

void LED_ON(LED_t *port)
{
    HAL_GPIO_WritePin(port ->LED_Port, port ->LED_Pin, GPIO_PIN_SET);
    port ->LED_State = 1;
}

void LED_OFF(LED_t *port)
{
    HAL_GPIO_WritePin(port ->LED_Port, port ->LED_Pin, GPIO_PIN_RESET);
    port ->LED_State = 0;
}
