#ifndef __KEY_H
#define __KEY_H

#include "main.h"

#define KEY_DEBOUNCE_TIME       20U
#define KEY_LONG_PRESS_TIME     200U

typedef enum{
    KEY_1,
    KEY_2,
    KEY_3,
    KEY_4,
    KEY_NUM
} key_id;//按键名

typedef enum{
    KEY_RELEASED,//松开
    KEY_PRESSED//按下
} key_status;//按键状态

typedef enum{
    KEY_EVENT_NONE,
    KEY_EVENT_DOWN,
    KEY_EVENT_UP,
    KEY_EVENT_SHORT,
    KEY_EVENT_LONG
} key_event;//按键事件

typedef struct{
    key_id name;
    GPIO_TypeDef *GPIO;
    uint16_t PIN;
} key_config_t;//按键信息

typedef struct{
    key_config_t config;//按键配置，包含名字和引脚
    key_status status;//按键是否按下
    key_event event;//按键当前事件
    uint8_t last_sample;//上一次采样电平对应的状态
    uint32_t change_time;//电平最后一次变化的时间
    uint32_t press_time;//稳定按下时间
} key_t;//封装按键类

extern key_t KEY[KEY_NUM];

//扫描一路按键，更新稳定状态并返回本次事件
key_event key_scan(key_id id);

#endif
