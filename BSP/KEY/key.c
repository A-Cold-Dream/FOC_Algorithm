#include "key.h"

static key_state_t state = KEY_IDLE;

key_event_t key_scan(GPIO_TypeDef *port,uint16_t pin)
{
    static TickType_t TimeEnter = 0;
    static uint8_t LongPress = 0;
    TickType_t now = xTaskGetTickCount();
    uint8_t key_low = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET);
    key_event_t event = KEY_EVT_NONE;

    switch (state) {
    case KEY_IDLE:
        if(key_low){
            state = KEY_DEBOUNCE_DOWN;
            TimeEnter = now;
        }
    break;
    case KEY_DEBOUNCE_DOWN:
        if((now - TimeEnter) >= pdMS_TO_TICKS(KEY_DEBOUNCE_MS)){
            if(key_low){
                state = KEY_PRESSED;
                LongPress = 0;
            }
            else {
                state = KEY_IDLE;
            }
        }
    break;
    case KEY_PRESSED:
        if(!key_low){
            state = KEY_DEBOUNCE_UP;
            TimeEnter = now;
        }
        else if (!LongPress && (now - TimeEnter) >= pdMS_TO_TICKS(KEY_LONG_MS)) {
            event = KEY_EVT_LONG;
            LongPress = 1;
        }
    break;
    case KEY_DEBOUNCE_UP:
        if((now - TimeEnter) >= pdMS_TO_TICKS(KEY_DEBOUNCE_MS)){
            if(key_low){
                state = KEY_PRESSED;
                TimeEnter = now;
            }
            else {
                state = KEY_IDLE;
                if(!LongPress)
                    event = KEY_EVT_SHORT;
            }
        }
    break;
    }
    return event;
}
