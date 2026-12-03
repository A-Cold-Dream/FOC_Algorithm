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
#include "adc_app.h"
#include "can_app.h"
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
  .stack_size = 256 * 4
};
/* Definitions for CANTask */
osThreadId_t CANTaskHandle;
const osThreadAttr_t CANTask_attributes = {
  .name = "CANTask",
  .priority = (osPriority_t) osPriorityNormal1,
  .stack_size = 256 * 4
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
/* Definitions for xCanRxQueue */
osMessageQueueId_t xCanRxQueueHandle;
const osMessageQueueAttr_t xCanRxQueue_attributes = {
  .name = "xCanRxQueue"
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
void StartCANTask(void *argument);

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

  /* creation of xCanRxQueue */
  xCanRxQueueHandle = osMessageQueueNew (4, 4, &xCanRxQueue_attributes);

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

  /* creation of CANTask */
  CANTaskHandle = osThreadNew(StartCANTask, NULL, &CANTask_attributes);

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

  key_event_t event;

  /* Infinite loop */
  for(;;)
  {
     if(osMessageQueueGet(xMotorKeyQueueHandle, &event, NULL, osWaitForever) == osOK &&
       event.action == KEY_EVT_SHORT)
    {
        if(event.id == KEY_1)
        {
            // 发送50 rpm启动请求，ADC1回调先标定零位再接管闭环
            MotorControl_SetSpeed(50);
        }
        else if(event.id == KEY_2)
        {
            // 发送停机请求，由ADC1回调关断功率PWM
            MotorControl_SetSpeed(0);
        }
        else if (event.id == KEY_3) {
            MotorControl_SetSpeed(100);
        }
        else if (event.id == KEY_4) {
            MotorControl_SetSpeed(200);
        }

    }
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
  static char buf[128];
  const TickType_t tx_period = pdMS_TO_TICKS(50U);
  TickType_t last_tx = xTaskGetTickCount() - tx_period;

  for(;;)
  {
    TickType_t now = xTaskGetTickCount();
    TickType_t elapsed = now - last_tx;

    // 每50 ms调用TX_proc发送MT6701角度和原始帧
    if(elapsed >= tx_period)
    {
      last_tx = now;
      TX_proc();
    }
    // 两次DMA发送之间，从uart_printf队列取出文本并发送
    else if(osMessageQueueGet(xUartTxQueueHandle, buf, NULL, tx_period - elapsed) == osOK)
    {
      osMutexAcquire(xUartTXMutexHandle, osWaitForever);
      HAL_UART_Transmit(&huart3, (uint8_t *)buf, (uint16_t)strlen(buf), HAL_MAX_DELAY);
      osMutexRelease(xUartTXMutexHandle);
    }
  }
  /* USER CODE END StartTelemetryTask */
}

/* USER CODE BEGIN Header_StartCANTask */
/**
* @brief Function implementing the CANTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCANTask */
void StartCANTask(void *argument)
{
  /* USER CODE BEGIN StartCANTask */
  /* Infinite loop */
  for(;;)
  {

    CAN_TestProc();

    osDelay(1);
  }
  /* USER CODE END StartCANTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

