#ifndef __KEY_H
#define __KEY_H

#include "main.h"
#include "gpio.h"
#include "cmsis_os.h"

typedef enum{
    KEY_IDLE,
    KEY_DEBOUNCE_DOWN,
    KEY_PRESSED,
    KEY_DEBOUNCE_UP
} key_state_t;

typedef enum{
    KEY_1,
    KEY_2,
    KEY_3,
    KEY_4,
    KEY_NUM
} key_id_t;

typedef enum{
    KEY_EVT_NONE,
    KEY_EVT_SHORT,
    KEY_EVT_LONG
} key_action_t;

typedef struct{
    key_id_t id;
    key_action_t action;
} key_event_t;

#define KEY_DEBOUNCE_MS     20
#define KEY_LONG_MS         800

key_event_t key_scan(key_id_t id);

#endif
