/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "cmsis_os.h"
#include "adc.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drv8301.h"
#include "as5047.h"
#include "foc.h"
#include "foc_ext.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  TIM_HandleTypeDef *timer;
  uint32_t phase_a_channel;
  uint32_t phase_b_channel;
  uint32_t phase_c_channel;
  DRV8301_HandleTypeDef *gate_driver;
} MOTOR_PWM_PORT;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
FOC g_foc;
AS5047_HandleTypeDef g_as5047;
DRV8301_HandleTypeDef g_drv8301;

volatile uint16_t adc_regular_buf[3];
volatile uint16_t adc_injected_buf[2];
volatile bool adc_regular_ready;

static MOTOR_PWM_PORT g_motor1_pwm_port = {
	&htim1,
	TIM_CHANNEL_1,
	TIM_CHANNEL_2,
	TIM_CHANNEL_3,
	&g_drv8301
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */
static void motor_pwm_write(void *context, uint16_t phase_a,
                            uint16_t phase_b, uint16_t phase_c);
static bool motor_output_enable(void *context, bool enabled);
static float motor_control_period_s(const TIM_HandleTypeDef *timer);
static bool motor1_peripherals_start(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
	if (hadc->Instance == ADC2)
	{
		adc_regular_ready = true;
	}
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	/* ADC1 与 ADC3 共用中断，CubeMX 生成的 IRQ 会先分发 ADC1、再分发 ADC3。
	 * 因此只在 ADC3 完成时统一读取两相电流，形成唯一且确定的 20 kHz 控制触发点。 */
	if (hadc->Instance != ADC3)
	{
		return;
	}

	adc_injected_buf[0] = (uint16_t)HAL_ADCEx_InjectedGetValue(
		&hadc1, ADC_INJECTED_RANK_1);
	adc_injected_buf[1] = (uint16_t)HAL_ADCEx_InjectedGetValue(
		&hadc3, ADC_INJECTED_RANK_1);
	foc_process_current_sample(&g_foc, adc_injected_buf[0],
		adc_injected_buf[1]);
}

static void motor_pwm_write(void *context, uint16_t phase_a,
                            uint16_t phase_b, uint16_t phase_c)
{
	MOTOR_PWM_PORT *port = (MOTOR_PWM_PORT *)context;
	if ((port == NULL) || (port->timer == NULL))
	{
		return;
	}
	__HAL_TIM_SET_COMPARE(port->timer, port->phase_a_channel, phase_a);
	__HAL_TIM_SET_COMPARE(port->timer, port->phase_b_channel, phase_b);
	__HAL_TIM_SET_COMPARE(port->timer, port->phase_c_channel, phase_c);
}

static bool motor_output_enable(void *context, bool enabled)
{
	MOTOR_PWM_PORT *port = (MOTOR_PWM_PORT *)context;
	if ((port == NULL) || (port->gate_driver == NULL))
	{
		return false;
	}

	if (enabled)
	{
		/* EN_GATE 拉低后 DRV8301 寄存器配置可能丢失；重新使能必须完整配置并校验。 */
		if (port->gate_driver->enabled && port->gate_driver->configured)
		{
			return true;
		}
		return drv8301_configure(port->gate_driver) == HAL_OK;
	}

	port->gate_driver->configured = false;
	return drv8301_set_enabled(port->gate_driver, false) == HAL_OK;
}

static float motor_control_period_s(const TIM_HandleTypeDef *timer)
{
	/* APB2 分频不为 1 时，高级定时器时钟等于 PCLK2 的 2 倍；
	 * 中心对齐 PWM 每周期上下各计数一次，所以周期为 2 * ARR * PSC / TIM_CLK。 */
	uint32_t timer_clock_hz = HAL_RCC_GetPCLK2Freq();
	uint32_t hclk_hz = HAL_RCC_GetHCLKFreq();
	uint32_t period_counts;
	uint32_t prescaler;

	if ((timer == NULL) || (timer->Instance == NULL))
	{
		return 0.0f;
	}
	if (timer_clock_hz < hclk_hz)
	{
		timer_clock_hz *= 2U;
	}
	period_counts = __HAL_TIM_GET_AUTORELOAD(timer);
	prescaler = timer->Instance->PSC + 1U;
	if ((timer_clock_hz == 0U) || (period_counts == 0U))
	{
		return 0.0f;
	}
	return (2.0f * (float)period_counts * (float)prescaler) /
	       (float)timer_clock_hz;
}

static bool motor1_peripherals_start(void)
{
	if ((HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK) ||
	    (HAL_ADCEx_InjectedStart_IT(&hadc3) != HAL_OK) ||
	    (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc_regular_buf, 3U) != HAL_OK) ||
	    (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) ||
	    (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) ||
	    (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) ||
	    (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) ||
	    (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK) ||
	    (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3) != HAL_OK) ||
	    (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK))
	{
		return false;
	}
	return true;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_SPI3_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  /* USER CODE BEGIN 2 */
	{
		FOC_CONFIG motor1_config;
		float initial_angle;

		foc_config_default(&motor1_config);
		/* 使用 CubeMX 初始化后的 TIM1 实际寄存器计算周期，避免时钟或 ARR 改动后
		 * FOC 参数仍停留在硬编码值。回调上下文只绑定电机 1 的现有硬件资源。 */
		motor1_config.pwm_period_counts = (uint16_t)__HAL_TIM_GET_AUTORELOAD(&htim1);
		motor1_config.control_period_s = motor_control_period_s(&htim1);
		motor1_config.set_pwm = motor_pwm_write;
		motor1_config.set_output_enabled = motor_output_enable;
		motor1_config.pwm_context = &g_motor1_pwm_port;
		/* 将物理时间换算成实际电流环样本数：零偏 1 s、对齐 0.5 s、编码器超时 5 ms。 */
		motor1_config.current_calibration_samples =
			(uint32_t)(1.0f / motor1_config.control_period_s);
		motor1_config.alignment_samples =
			(uint32_t)(0.5f / motor1_config.control_period_s);
		motor1_config.encoder_timeout_ticks =
			(uint32_t)(0.005f / motor1_config.control_period_s);

		if (!as5047_init(&g_as5047, &hspi3, AS5047_CS_GPIO_Port,
		                  AS5047_CS_Pin) ||
		    !drv8301_handle_init(&g_drv8301, &hspi3,
		                         DRV8301_CS_GPIO_Port, DRV8301_CS_Pin,
		                         DRV8301_EN_GATE_GPIO_Port,
		                         DRV8301_EN_GATE_Pin))
		{
			Error_Handler();
		}

		/* 先完成驱动句柄和 FOC 实例配置，再送入编码器初值，最后启动 ADC/PWM。
		 * 这样第一次 ADC 中断到来时，控制对象与位置数据已经处于可用状态。 */
		if (!foc_init(&g_foc, &motor1_config) ||
		    !g_drv8301.configured)
		{
			Error_Handler();
		}

		if (as5047_read_angle(&g_as5047, &initial_angle) == AS5047_STATUS_OK)
		{
			encoder_update_angle(&g_foc.encoder, initial_angle);
		}
		if (!motor1_peripherals_start())
		{
			Error_Handler();
		}
	}
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* Call init function for freertos objects (in freertos.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 160;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM14 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM14) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
