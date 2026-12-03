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
#include "as5047.h"
#include "adc.h"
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
extern FOC g_foc;
extern AS5047_HandleTypeDef g_as5047;
extern volatile uint16_t adc_regular_buf[3];
extern volatile bool adc_regular_ready;

/* USER CODE END Variables */
/* Definitions for default_task */
osThreadId_t default_taskHandle;
const osThreadAttr_t default_task_attributes = {
  .name = "default_task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for foc_ctrl_task */
osThreadId_t foc_ctrl_taskHandle;
const osThreadAttr_t foc_ctrl_task_attributes = {
  .name = "foc_ctrl_task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for encode_task */
osThreadId_t encode_taskHandle;
const osThreadAttr_t encode_task_attributes = {
  .name = "encode_task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void start_default_task(void *argument);
void start_foc_ctrl_task(void *argument);
void start_encode_task(void *argument);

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
  /* creation of default_task */
  default_taskHandle = osThreadNew(start_default_task, NULL, &default_task_attributes);

  /* creation of foc_ctrl_task */
  foc_ctrl_taskHandle = osThreadNew(start_foc_ctrl_task, NULL, &foc_ctrl_task_attributes);

  /* creation of encode_task */
  encode_taskHandle = osThreadNew(start_encode_task, NULL, &encode_task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_start_default_task */
/**
  * @brief  Function implementing the default_task thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_start_default_task */
void start_default_task(void *argument)
{
  /* USER CODE BEGIN start_default_task */
  /* Infinite loop */
  for(;;)
  {
		if (adc_regular_ready)
		{
			adc_regular_ready = false;
			if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc_regular_buf, 3U) != HAL_OK)
			{
				adc_regular_ready = true;
			}
		}
    osDelay(1);
  }
  /* USER CODE END start_default_task */
}

/* USER CODE BEGIN Header_start_foc_ctrl_task */
/**
* @brief Function implementing the foc_ctrl_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_start_foc_ctrl_task */
void start_foc_ctrl_task(void *argument)
{
  /* USER CODE BEGIN start_foc_ctrl_task */
  /* 8 位移位历史全为 0/1 才确认按下/释放，得到约 8 ms 的按键消抖。 */
  uint8_t key1_history = 0xFFU;
  uint8_t key2_history = 0xFFU;
  uint8_t key3_history = 0xFFU;
  uint8_t key4_history = 0xFFU;
  bool key4_latched = false;
  float torque_current_a = 2.0f;
  uint32_t next_wake = osKernelGetTickCount();

  for(;;)
  {
		key1_history = (uint8_t)((key1_history << 1) |
			(HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_SET));
		key2_history = (uint8_t)((key2_history << 1) |
			(HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_SET));
		key3_history = (uint8_t)((key3_history << 1) |
			(HAL_GPIO_ReadPin(KEY3_GPIO_Port, KEY3_Pin) == GPIO_PIN_SET));
		key4_history = (uint8_t)((key4_history << 1) |
			(HAL_GPIO_ReadPin(KEY4_GPIO_Port, KEY4_Pin) == GPIO_PIN_SET));

		/* KEY2/KEY3 只改变 q 轴转矩电流的正负，不修改编码器安装方向。 */
		if (key2_history == 0U)
		{
			torque_current_a = 2.0f;
		}
		if (key3_history == 0U)
		{
			torque_current_a = -2.0f;
		}

		if (key1_history == 0U)
		{
			if (foc_get_state(&g_foc) == FOC_STOP)
			{
				(void)foc_ext_start_torque(&g_foc, torque_current_a);
			}
			else if (foc_get_state(&g_foc) == FOC_RUN)
			{
				foc_set_current_targets(&g_foc, 0.0f, torque_current_a);
			}
		}
		else if ((key1_history == 0xFFU) &&
		         (foc_get_state(&g_foc) == FOC_RUN))
		{
			foc_ext_stop(&g_foc);
		}

		if ((key4_history == 0U) && !key4_latched)
		{
			key4_latched = true;
			(void)foc_ext_recalibrate(&g_foc);
		}
		else if (key4_history == 0xFFU)
		{
			key4_latched = false;
		}

		/* 绝对延时避免任务执行时间累积，使按键与指令更新稳定在约 1 kHz。 */
		next_wake += 1U;
		(void)osDelayUntil(next_wake);
  }
  /* USER CODE END start_foc_ctrl_task */
}

/* USER CODE BEGIN Header_start_encode_task */
/**
* @brief Function implementing the encode_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_start_encode_task */
void start_encode_task(void *argument)
{
  /* USER CODE BEGIN start_encode_task */
  float angle_rad;
  uint32_t next_wake = osKernelGetTickCount();

  for(;;)
  {
		if (as5047_read_angle(&g_as5047, &angle_rad) == AS5047_STATUS_OK)
		{
			(void)encoder_update_angle(&g_foc.encoder, angle_rad);
		}
		else
		{
			/* 此处只累计通信错误；20 kHz FOC ISR 会在快照超过 5 ms 未更新时停机。 */
			encoder_note_error(&g_foc.encoder);
		}
		/* 绝对延时保持约 1 kHz 采样节拍，便于速度计算和双编码器顺序扩展。 */
		next_wake += 1U;
		(void)osDelayUntil(next_wake);
  }
  /* USER CODE END start_encode_task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

