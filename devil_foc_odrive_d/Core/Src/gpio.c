/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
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
#include "gpio.h"

/* USER CODE BEGIN 0 */
#include "board_config.h"

static void init_chip_select(GPIO_TypeDef *port, uint16_t pin)
{
  GPIO_InitTypeDef gpio = {0};
  HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
  gpio.Pin = pin;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(port, &gpio);
}

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
#if BOARD_NFAULT_MONITOR
  __HAL_RCC_GPIOD_CLK_ENABLE();
#endif

  HAL_GPIO_WritePin(DRV8301_EN_GATE_GPIO_Port, DRV8301_EN_GATE_Pin, GPIO_PIN_RESET);
  init_chip_select(DRV8301_CS_GPIO_Port, DRV8301_CS_Pin);
  init_chip_select(BOARD_ENCODER_0_CS_PORT, BOARD_ENCODER_0_CS_PIN);
#if BOARD_MOTOR_COUNT == 2U
  init_chip_select(DRV8301_2_CS_GPIO_Port, DRV8301_2_CS_Pin);
  init_chip_select(BOARD_ENCODER_1_CS_PORT, BOARD_ENCODER_1_CS_PIN);
#else

  /* MKS ODrive Mini keys use PA0 through PA3. */
  GPIO_InitStruct.Pin = KEY1_Pin|KEY2_Pin|KEY3_Pin|KEY4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
#endif

  /*Configure GPIO pin : PtPin */
  GPIO_InitStruct.Pin = DRV8301_EN_GATE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DRV8301_EN_GATE_GPIO_Port, &GPIO_InitStruct);

#if BOARD_NFAULT_MONITOR
  /* The shared fault output is active low and has an external pull-up. */
  GPIO_InitStruct.Pin = DRV8301_NFAULT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(DRV8301_NFAULT_GPIO_Port, &GPIO_InitStruct);
#endif

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
