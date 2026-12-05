/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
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
#include "remote_control.h"
#include "chassisControl.h"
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

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for RemoteControlTask */
osThreadId_t RemoteControlTaskHandle;
const osThreadAttr_t RemoteControlTask_attributes = {
  .name = "RemoteControlTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ChassisControlTask */
osThreadId_t ChassisControlTaskHandle;
const osThreadAttr_t ChassisControlTask_attributes = {
  .name = "ChassisControlTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for motionCommandQueue */
osMessageQueueId_t motionCommandQueueHandle;
const osMessageQueueAttr_t motionCommandQueue_attributes = {
  .name = "motionCommandQueue"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */


/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartRemoteControlTask(void *argument);
void StartChassisControlTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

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
  /* creation of motionCommandQueue */
  motionCommandQueueHandle = osMessageQueueNew (1, sizeof(MotionCommand_t), &motionCommandQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of RemoteControlTask */
  RemoteControlTaskHandle = osThreadNew(StartRemoteControlTask, NULL, &RemoteControlTask_attributes);

  /* creation of ChassisControlTask */
  ChassisControlTaskHandle = osThreadNew(StartChassisControlTask, NULL, &ChassisControlTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  //  直接挂起
  osThreadSuspend(defaultTaskHandle);
  for(;;)
  {
    osDelay(114514);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartRemoteControlTask */
/**
* @brief Function implementing the RemoteControlTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartRemoteControlTask */
void StartRemoteControlTask(void *argument)
{
  /* USER CODE BEGIN StartRemoteControlTask */
  RemoteControlInit(motionCommandQueueHandle);
  /*
   * 遥控数据在UART中断中解析并写入队列，本任务只负责初始化。
   * 任务函数不能直接返回，否则会进入prvTaskExitError()，
   * 该错误路径会设置BASEPRI并屏蔽USART/DMA中断。
   */
  vTaskDelete(NULL);
  /* USER CODE END StartRemoteControlTask */
}

/* USER CODE BEGIN Header_StartChassisControlTask */
/**
* @brief Function implementing the ChassisControlTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartChassisControlTask */
void StartChassisControlTask(void *argument)
{
  /* USER CODE BEGIN StartChassisControlTask */
  MotionCommand_t motionCommand;
  chassisControlInit();
  /* Infinite loop */
  for(;;)
  {
    if (osMessageQueueGet(motionCommandQueueHandle, &motionCommand, NULL, 0U) == osOK)
    {
        chassisControl_HandleMotionCommand(&motionCommand);
    }
    chassisControl_Update();
    osDelay(1);
  }
  /* USER CODE END StartChassisControlTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

