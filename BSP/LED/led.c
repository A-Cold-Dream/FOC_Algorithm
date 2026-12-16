#include "led.h"
#include "stm32g474xx.h"
#include "stm32g4xx_hal_gpio.h"

//LED高电平点亮
LED_t LED_port[LED_NUM] = {
    [LED_1] = {.LED_Port = GPIOC, .LED_Pin = GPIO_PIN_13, .LED_Active = GPIO_PIN_SET},
    [LED_2] = {.LED_Port = GPIOC, .LED_Pin = GPIO_PIN_14, .LED_Active = GPIO_PIN_SET},
    [LED_3] = {.LED_Port = GPIOC, .LED_Pin = GPIO_PIN_15, .LED_Active = GPIO_PIN_SET}
};

void LED_init(void)
{
    for(led_id id = LED_1; id < LED_NUM; id++)
        LED_OFF(&LED_port[id]);
}

void LED_ON(LED_t *port)
{
    HAL_GPIO_WritePin(port ->LED_Port, port ->LED_Pin, port ->LED_Active);
    port ->LED_State = 1;
}

void LED_OFF(LED_t *port)
{
    GPIO_PinState level = (port ->LED_Active == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
    HAL_GPIO_WritePin(port ->LED_Port, port ->LED_Pin, level);
    port ->LED_State = 0;
}

void LED_Toggle(LED_t *port)
{
    if(port ->LED_State)
        LED_OFF(port);
    else
        LED_ON(port);
}
