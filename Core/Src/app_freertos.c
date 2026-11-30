/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "led.h"
#include "key.h"
#include "motor_control.h"
#include "uart_app.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

volatile uint8_t motor_state_text = 0;
static volatile uint8_t motor_key1_seen;

/* USER CODE END Variables */
/* Definitions for MotorTask */
osThreadId_t MotorTaskHandle;
const osThreadAttr_t MotorTask_attributes = {
  .name = "MotorTask",
  .priority = (osPriority_t) osPriorityHigh,
  .stack_size = 128 * 4
};
/* Definitions for KeyTask */
osThreadId_t KeyTaskHandle;
const osThreadAttr_t KeyTask_attributes = {
  .name = "KeyTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for LedTask */
osThreadId_t LedTaskHandle;
const osThreadAttr_t LedTask_attributes = {
  .name = "LedTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 64 * 4
};
/* Definitions for TelemetryTask */
osThreadId_t TelemetryTaskHandle;
const osThreadAttr_t TelemetryTask_attributes = {
  .name = "TelemetryTask",
  .priority = (osPriority_t) osPriorityBelowNormal,
  .stack_size = 128 * 4
};
/* Definitions for xKeyQueue */
osMessageQueueId_t xKeyQueueHandle;
const osMessageQueueAttr_t xKeyQueue_attributes = {
  .name = "xKeyQueue"
};
/* Definitions for xMotorKeyQueue */
osMessageQueueId_t xMotorKeyQueueHandle;
const osMessageQueueAttr_t xMotorKeyQueue_attributes = {
  .name = "xMotorKeyQueue"
};
/* Definitions for xUartTxQueue */
osMessageQueueId_t xUartTxQueueHandle;
const osMessageQueueAttr_t xUartTxQueue_attributes = {
  .name = "xUartTxQueue"
};
/* Definitions for xUartTXMutex */
osMutexId_t xUartTXMutexHandle;
const osMutexAttr_t xUartTXMutex_attributes = {
  .name = "xUartTXMutex"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartMotorTask(void *argument);
void StartKeyTask(void *argument);
void StartLedTask(void *argument);
void StartTelemetryTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of xUartTXMutex */
  xUartTXMutexHandle = osMutexNew(&xUartTXMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of xKeyQueue */
  xKeyQueueHandle = osMessageQueueNew (3, sizeof(key_event_t), &xKeyQueue_attributes);

  /* creation of xMotorKeyQueue */
  xMotorKeyQueueHandle = osMessageQueueNew (8, sizeof(key_event_t), &xMotorKeyQueue_attributes);

  /* creation of xUartTxQueue */
  xUartTxQueueHandle = osMessageQueueNew (8, 128, &xUartTxQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of MotorTask */
  MotorTaskHandle = osThreadNew(StartMotorTask, NULL, &MotorTask_attributes);

  /* creation of KeyTask */
  KeyTaskHandle = osThreadNew(StartKeyTask, NULL, &KeyTask_attributes);

  /* creation of LedTask */
  LedTaskHandle = osThreadNew(StartLedTask, NULL, &LedTask_attributes);

  /* creation of TelemetryTask */
  TelemetryTaskHandle = osThreadNew(StartTelemetryTask, NULL, &TelemetryTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartMotorTask */
/**
  * @brief  Function implementing the MotorTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void *argument)
{
  /* USER CODE BEGIN StartMotorTask */
  // uint16_t rpm = 50;
  // uint8_t run = 0;
  // TickType_t last_vbus = xTaskGetTickCount() - pdMS_TO_TICKS(5);

  /* Infinite loop */
  for(;;)
  {
    // TickType_t now = xTaskGetTickCount();
    // if(now - last_vbus >= pdMS_TO_TICKS(5)){
    //   MotorControl_UpdateBus();
    //   last_vbus = now;
    // }

    // key_event_t event;
    // // 从电机按键队列获取短按事件，更新启动请求或目标转速
    // if(osMessageQueueGet(xMotorKeyQueueHandle, &event, NULL, 0) == osOK &&
    //    event.action == KEY_EVT_SHORT){
    //   switch (event.id) {
    //   case KEY_1:
    //     run = 1;
    //   break;
    //   case KEY_2:
    //     run = 0;
    //   break;
    //   case KEY_3:
    //     if(rpm < 300)
    //       rpm += 10;
    //   break;
    //   case KEY_4:
    //     if(rpm > 0)
    //       rpm -= 10;
    //   break;
    //   default:
    //   break;
    //   }
    //   if(event.id == KEY_1){
    //     // 记录 MotorTask 已收到 KEY1 短按，供串口诊断
    //     motor_key1_seen = 1;
    //     MotorControl_RequestStart(rpm);
    //   }
    //   else{
    //     MotorControl_SetCommand(rpm, run);
    //   }
    // }
    osDelay(1);
  }
  /* USER CODE END StartMotorTask */
}

/* USER CODE BEGIN Header_StartKeyTask */
/**
* @brief Function implementing the KeyTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartKeyTask */
void StartKeyTask(void *argument)
{
  /* USER CODE BEGIN StartKeyTask */

  /* Infinite loop */
  for(;;)
  {
    for(key_id_t id = KEY_1; id < KEY_NUM; id++){
      key_event_t event = key_scan(id);
      if(event.action != KEY_EVT_NONE){
        osMessageQueuePut(xKeyQueueHandle, &event, 0, osWaitForever);
        osMessageQueuePut(xMotorKeyQueueHandle, &event, 0, osWaitForever);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  /* USER CODE END StartKeyTask */
}

/* USER CODE BEGIN Header_StartLedTask */
/**
* @brief Function implementing the LedTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartLedTask */
void StartLedTask(void *argument)
{
  /* USER CODE BEGIN StartLedTask */

  /* Infinite loop */
  for(;;)
  {
    key_event_t event;
    if(osMessageQueueGet(xKeyQueueHandle, &event, NULL, osWaitForever) == osOK &&
       event.action == KEY_EVT_SHORT){
      switch (event.id) {
      case KEY_1:
        LED_ON(&LED_port[0]);
      break;
      case KEY_2:
        LED_OFF(&LED_port[0]);
      break;
      case KEY_3:
        LED_ON(&LED_port[1]);
      break;
      case KEY_4:
        LED_OFF(&LED_port[1]);
      break;
      default:
      break;
      }
    }
  }
  /* USER CODE END StartLedTask */
}

/* USER CODE BEGIN Header_StartTelemetryTask */
/* USER CODE END Header_StartTelemetryTask */
void StartTelemetryTask(void *argument)
{
  /* USER CODE BEGIN StartTelemetryTask */
  //仅用来发送波形数据与打印信息
  char buf[128];

  for(;;)
  {

    int length;
    if (osMessageQueueGet(xUartTxQueueHandle, buf, NULL, 0U) == osOK)
    {
      length = (int)strlen(buf);
    }
    else
    {
      const uint32_t angle_cdeg =
          (uint32_t)(MT6701_GetAngle() * (36000.0f / Value_2PI) + 0.5f);
      length = snprintf(buf, sizeof(buf), "%lu.%02lu\r\n",
                        (unsigned long)(angle_cdeg / 100U),
                        (unsigned long)(angle_cdeg % 100U));
    }

    if (length > 0 && (size_t)length < sizeof(buf))
    {
      HAL_UART_Transmit(&huart3, (uint8_t *)buf, (uint16_t)length, 20U);
    }

    osDelay(50U);
  }
  /* USER CODE END StartTelemetryTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

