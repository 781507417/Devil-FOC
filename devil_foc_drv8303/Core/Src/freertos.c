/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "foc.h"
#include "foc_ext.h"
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
/* Definitions for input_scan_task */
osThreadId_t input_scan_taskHandle;
const osThreadAttr_t input_scan_task_attributes = {
  .name = "input_scan_task",
  .stack_size = 64 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for foc_ext_task */
osThreadId_t foc_ext_taskHandle;
const osThreadAttr_t foc_ext_task_attributes = {
  .name = "foc_ext_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void start_input_scan_task(void *argument);
void start_foc_ext_task(void *argument);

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

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of input_scan_task */
  input_scan_taskHandle = osThreadNew(start_input_scan_task, NULL, &input_scan_task_attributes);

  /* creation of foc_ext_task */
  foc_ext_taskHandle = osThreadNew(start_foc_ext_task, NULL, &foc_ext_task_attributes);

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
  for(;;)
  {
//		g_bldc_motor.speed = (last_pos - g_bldc_motor.position_total)/0.001;
//		last_pos = g_bldc_motor.position_total;
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_start_input_scan_task */
/**
* @brief Function implementing the input_scan_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_start_input_scan_task */
void start_input_scan_task(void *argument)
{
  /* USER CODE BEGIN start_input_scan_task */
	g_foc_ctrl_param.expect_i_d = 0;

  /* Infinite loop */
  for(;;)
  {
		if(HAL_GPIO_ReadPin(KEY_GPIO_Port,KEY_Pin)==GPIO_PIN_RESET)
		{
			g_foc.state = FOC_RUN;
			g_foc_ctrl_param.expect_speed = 0.002;
//			g_foc_ctrl_param.expect_i_q = 0.5;
		}
		else
		{
			g_foc.state = FOC_STOP;
//			auto_current_calibration();
			g_foc_ctrl_param.expect_speed = 0;
			g_foc_ctrl_param.expect_i_q = 0;
			g_current_i_q_pid.i_out = 0;
			g_current_i_d_pid.i_out = 0;
			g_speed_pid.i_out = 0;
		}		
    osDelay(10);
  }
  /* USER CODE END start_input_scan_task */
}

/* USER CODE BEGIN Header_start_foc_ext_task */
/**
* @brief Function implementing the foc_ext_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_start_foc_ext_task */
void start_foc_ext_task(void *argument)
{
  /* USER CODE BEGIN start_foc_ext_task */
  /* Infinite loop */
  for(;;)
  {
		osDelay(1);
  }
  /* USER CODE END start_foc_ext_task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

