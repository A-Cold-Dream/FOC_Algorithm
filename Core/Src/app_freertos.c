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
#define MOTOR_KEY1_ALIGN    (1U << 0)  // KEY1请求零位标定
#define MOTOR_KEY3_TEST     (1U << 1)  // KEY3请求本地闭环测试
#define MOTOR_TEST_RPM      100        // 按住KEY3时的目标转速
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
  .stack_size = 96 * 4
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
  xKeyQueueHandle = osMessageQueueNew (4, sizeof(key_t), &xKeyQueue_attributes);

  /* creation of xUartTxQueue */
  xUartTxQueueHandle = osMessageQueueNew (8, 128, &xUartTxQueue_attributes);

  /* creation of xCanRxQueue */
  xCanRxQueueHandle = osMessageQueueNew (4, sizeof(can_frame_t), &xCanRxQueue_attributes);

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
  TickType_t last_wake = xTaskGetTickCount();
  can_rx_t cmd;
  motor_status_t motor;
  uint8_t zero_frames = 0U;
  uint8_t last_count = 0U;
  uint8_t key3_test = 0U;

  // 上电时KEY4已经按住可能没有下降沿，进入任务先读取一次按键电平
  if(HAL_GPIO_ReadPin(KEY[KEY_4].config.GPIO, KEY[KEY_4].config.PIN) == GPIO_PIN_RESET)
    MotorControl_EmergencyStop();

  /* Infinite loop */
  for(;;)
  {
    // 每1 ms读取KEY1、KEY3按下通知，取走后清除本次按键事件
    uint32_t key_events = 0U;
    xTaskNotifyWait(0U, UINT32_MAX, &key_events, 0U);
    MotorControl_GetStatus(&motor);

    // 保留调试器中的电机状态和KEY1按下记录
    motor_state_text = (uint8_t)motor.state;
    if(key_events & MOTOR_KEY1_ALIGN)
        motor_key1_seen = 1U;

    if(motor.state == MOTOR_STOPPED)
    {
        // 停机时按KEY1直接请求零位标定，标定和释放过程由ADC1回调完成
        zero_frames = 0U;
        if(key_events & MOTOR_KEY1_ALIGN)
            MotorControl_RequestAlign();
    }
    else if(motor.state == MOTOR_READY || motor.state == MOTOR_RUNNING)
    {
        // 标定完成、零速待命时才接受KEY3，避免接管正在运行的CAN指令
        if((key_events & MOTOR_KEY3_TEST) && motor.state == MOTOR_READY && motor.target_rpm == 0)
            key3_test = 1U;

        if(key3_test)
        {
            // 按住KEY3独立测试100 rpm，松手立即给零速，恢复CAN前重新确认两帧零速
            zero_frames = 0U;
            if(HAL_GPIO_ReadPin(KEY[KEY_3].config.GPIO, KEY[KEY_3].config.PIN) == GPIO_PIN_SET)
            {
                key3_test = 0U;
                MotorControl_SetSpeed(0);
            }
            else
                MotorControl_SetSpeed(MOTOR_TEST_RPM);
        }
        // 非本地测试时按原逻辑读取CAN挡位和目标转速
        else if(!CAN_ReadCommand(&cmd) || cmd.gear > 1U || cmd.target_rpm > MOTOR_MAX_RPM ||
                (cmd.gear == 0U && cmd.target_rpm != 0U))
        {
            zero_frames = 0U;
            // 已给速或正在运行时，通信超时或指令异常立即停机，重新按KEY1才可启动
            if(motor.state == MOTOR_RUNNING || motor.target_rpm != 0)
                MotorControl_Disarm();
        }
        else if(cmd.gear == 0U)
        {
            // 正常回空挡保留零位，再挂D挡时重新确认摇杆零速
            zero_frames = 0U;
            MotorControl_SetSpeed(0);
        }
        else if(cmd.target_rpm == 0U)
        {
            // H7空挡强制发零速，挂D挡后用报文计数区分两帧零速指令
            if(motor.state == MOTOR_RUNNING)
                zero_frames = 0U;
            MotorControl_SetSpeed(0);
            if(zero_frames < 2U && (zero_frames == 0U || cmd.count != last_count))
            {
                last_count = cmd.count;
                zero_frames++;
            }
        }
        else if(zero_frames == 2U)
            MotorControl_SetSpeed((int16_t)cmd.target_rpm);
        else
            zero_frames = 0U;
    }
    else
        key3_test = 0U;  // 标定、故障或急停期间不保留测试请求

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1U));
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
  TickType_t last_wake = xTaskGetTickCount();
  // 上电已按住KEY1时先等待松开，防止自动发起标定
  uint8_t key1_released =
      HAL_GPIO_ReadPin(KEY[KEY_1].config.GPIO, KEY[KEY_1].config.PIN) == GPIO_PIN_SET;

  /* Infinite loop */
  for(;;)
  {
    // 每5 ms扫描四个按键，松开消抖完成后按本次按下时长分发事件
    for(key_id id = KEY_1; id < KEY_NUM; id++)
    {
      key_event event = key_scan(id);

      // 按键消抖后用不同通知位区分标定和测试，LED仍使用原来的松手事件队列
      if(id == KEY_1 && event == KEY_EVENT_DOWN && key1_released)
        xTaskNotify((TaskHandle_t)MotorTaskHandle, MOTOR_KEY1_ALIGN, eSetBits);
      else if(id == KEY_3 && event == KEY_EVENT_DOWN)
        xTaskNotify((TaskHandle_t)MotorTaskHandle, MOTOR_KEY3_TEST, eSetBits);

      if(event == KEY_EVENT_UP)
      {
        if(id == KEY_1)
            key1_released = 1U;

        key_t key = KEY[id];
        uint32_t press_ms = HAL_GetTick() - key.press_time;
        key.event = (press_ms < KEY_LONG_PRESS_TIME) ? KEY_EVENT_SHORT : KEY_EVENT_LONG;
        osMessageQueuePut(xKeyQueueHandle, &key, 0, osWaitForever);
      }
    }
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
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
  key_t key;
  /* Infinite loop */
  for(;;)
  {
    // 从按键队列取出短按事件，KEY1、2控制LED1，KEY3、4控制LED2
    if(osMessageQueueGet(xKeyQueueHandle, &key, NULL, osWaitForever) == osOK &&
       key.event == KEY_EVENT_SHORT){
      switch (key.config.name) {
      case KEY_1:
        LED_ON(&LED_port[LED_1]);
      break;
      case KEY_2:
        LED_OFF(&LED_port[LED_1]);
      break;
      case KEY_3:
        LED_ON(&LED_port[LED_2]);
      break;
      case KEY_4:
        LED_OFF(&LED_port[LED_2]);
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
  TickType_t last_wake = xTaskGetTickCount();

  for(;;)
  {
    // 每50 ms先发送VOFA+波形，再处理串口调试队列
    uart_proc();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50U));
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
  // 接收队列创建完成后，配置FDCAN2滤波器并开启FIFO0接收中断
  if(xCanRxQueueHandle == NULL || CAN_Init(CAN_RX_ID) != HAL_OK)
    Error_Handler();

  TickType_t last_wake = xTaskGetTickCount();
  /* Infinite loop */
  for(;;)
  {
    // 每20 ms处理H7下发的报文并回传电机反馈
    can_proc();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20));
  }
  /* USER CODE END StartCANTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  // KEY4下降沿直接急停，和ADC1使用相同抢占优先级，不等待按键队列或松手
  if(GPIO_Pin == KEY[KEY_4].config.PIN)
    MotorControl_EmergencyStop();
}

/* USER CODE END Application */

