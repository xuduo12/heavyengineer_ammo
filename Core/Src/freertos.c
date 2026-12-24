/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "Chassis.h"
#include "Data.h"
#include "Gimbal.h"
#include "INS.h"
#include "Ammo.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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
osThreadId INSTaskHandle;
osThreadId ChassisTaskHandle;
osThreadId DataTaskHandle;
osThreadId StatusTaskHandle;
osThreadId GimbalTaskHandle;
osThreadId AmmoTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void INS_Task(void const * argument);
void Chassis_Task(void const * argument);
void Data_Task(void const * argument);
void Status_Task(void const * argument);
void Gimbal_Task(void const * argument);
void Ammo_Task(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* GetTimerTaskMemory prototype (linked to static allocation support) */
void vApplicationGetTimerTaskMemory( StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/* USER CODE BEGIN GET_TIMER_TASK_MEMORY */
static StaticTask_t xTimerTaskTCBBuffer;
static StackType_t xTimerStack[configTIMER_TASK_STACK_DEPTH];

void vApplicationGetTimerTaskMemory( StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize )
{
  *ppxTimerTaskTCBBuffer = &xTimerTaskTCBBuffer;
  *ppxTimerTaskStackBuffer = &xTimerStack[0];
  *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
  /* place for user code */
}
/* USER CODE END GET_TIMER_TASK_MEMORY */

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

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) —— osThreadDef 栈参数单位为“字(4字节)”：1024 字 = 4096 字节 */
  osThreadDef(INSTask, INS_Task, osPriorityBelowNormal, 0, 1024);
  INSTaskHandle = osThreadCreate(osThread(INSTask), NULL);

  /* Chassis 预留：栈参数 256 字(1024B)，create 已注释不建实例（不占堆），启用时解开注释 */
  osThreadDef(ChassisTask, Chassis_Task, osPriorityBelowNormal, 0, 256);
  /* ChassisTaskHandle = osThreadCreate(osThread(ChassisTask), NULL); */

  osThreadDef(DataTask, Data_Task, osPriorityAboveNormal, 0, 1024);
  DataTaskHandle = osThreadCreate(osThread(DataTask), NULL);

  /* Status 预留：栈参数 256 字(1024B)，create 已注释不建实例（不占堆），启用时解开注释 */
  osThreadDef(StatusTask, Status_Task, osPriorityAboveNormal, 0, 256);
  /* StatusTaskHandle = osThreadCreate(osThread(StatusTask), NULL); */

  osThreadDef(GimbalTask, Gimbal_Task, osPriorityAboveNormal, 0, 1024);
  GimbalTaskHandle = osThreadCreate(osThread(GimbalTask), NULL);

  osThreadDef(AmmoTask, Ammo_Task, osPriorityHigh, 0, 1024);
  AmmoTaskHandle = osThreadCreate(osThread(AmmoTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_INS_Task */
/**
  * @brief  Function implementing the INSTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_INS_Task */
__weak void INS_Task(void const * argument)
{
  /* USER CODE BEGIN INS_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(10);
  }
  /* USER CODE END INS_Task */
}

/* USER CODE BEGIN Header_Chassis_Task */
/**
* @brief Function implementing the ChassisTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Chassis_Task */
__weak void Chassis_Task(void const * argument)
{
  /* USER CODE BEGIN Chassis_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(10);
  }
  /* USER CODE END Chassis_Task */
}

/* USER CODE BEGIN Header_Chassis_Task */
/**
* @brief Function implementing the ChassisTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Chassis_Task */
__weak void Chassis_Task(void const * argument)
{
  /* USER CODE BEGIN Chassis_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(10);
  }
  /* USER CODE END Chassis_Task */
}

/* USER CODE BEGIN Header_Data_Task */
/**
* @brief Function implementing the DataTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Data_Task */
__weak void Data_Task(void const * argument)
{
  /* USER CODE BEGIN Data_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(10);
  }
  /* USER CODE END Data_Task */
}

/* USER CODE BEGIN Header_Status_Task */
/**
* @brief Function implementing the StatusTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Status_Task */
__weak void Status_Task(void const * argument)
{
  /* USER CODE BEGIN Status_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(10);
  }
  /* USER CODE END Status_Task */
}

/* USER CODE BEGIN Header_Status_Task */
/**
* @brief Function implementing the StatusTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Status_Task */
__weak void Status_Task(void const * argument)
{
  /* USER CODE BEGIN Status_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(10);
  }
  /* USER CODE END Status_Task */
}

/* USER CODE BEGIN Header_Gimbal_Task */
/**
* @brief Function implementing the GimbalTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Gimbal_Task */
__weak void Gimbal_Task(void const * argument)
{
  /* USER CODE BEGIN Gimbal_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(10);
  }
  /* USER CODE END Gimbal_Task */
}

/* USER CODE BEGIN Header_Ammo_Task */
/**
* @brief Function implementing the AmmoTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Ammo_Task */
__weak void Ammo_Task(void const * argument)
{
  /* USER CODE BEGIN Ammo_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(10);
  }
  /* USER CODE END Ammo_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/**
 * @brief 栈溢出钩子：卡死并关中断，便于调试器断点直接看到越界的任务名 pcTaskName
 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for(;;);
}

/**
 * @brief pvPortMalloc 失败钩子：卡死暴露堆不足
 */
void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  for(;;);
}

/* 供 EmberProbe / 调试器读取的实测余量（由 Data_Task 每 1s 调用 RtosMemMonitor_Update 刷新） */
volatile uint32_t dbg_stack_hwm_words[4]  = {0};  /* 最小剩余栈(字)，下标：[0]INS [1]Data [2]Gimbal [3]Ammo */
volatile uint32_t dbg_free_heap_bytes     = 0;    /* 当前剩余堆字节 */
volatile uint32_t dbg_min_free_heap_bytes = 0;    /* 历史最小剩余堆字节 */

void RtosMemMonitor_Update(void)
{
  const TaskHandle_t handles[4] = {
    (TaskHandle_t)INSTaskHandle, (TaskHandle_t)DataTaskHandle,
    (TaskHandle_t)GimbalTaskHandle, (TaskHandle_t)AmmoTaskHandle
  };
  for (unsigned i = 0; i < 4; i++)
  {
    if (handles[i] != NULL)
      dbg_stack_hwm_words[i] = (uint32_t)uxTaskGetStackHighWaterMark(handles[i]);
  }
  dbg_free_heap_bytes     = (uint32_t)xPortGetFreeHeapSize();
  dbg_min_free_heap_bytes = (uint32_t)xPortGetMinimumEverFreeHeapSize();
}

/* USER CODE END Application */
