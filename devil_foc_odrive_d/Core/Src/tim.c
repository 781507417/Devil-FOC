/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.c
  * @brief   This file provides code for the configuration
  *          of the TIM instances.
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
/* The board owns timer start and gate enable sequencing. */
#include "tim.h"

TIM_HandleTypeDef htim1;
#if BOARD_MOTOR_COUNT == 2U
TIM_HandleTypeDef htim8;
#endif

static void motor_pwm_init(TIM_HandleTypeDef *timer, TIM_TypeDef *instance)
{
    TIM_MasterConfigTypeDef master = {0};
#if BOARD_MOTOR_COUNT == 2U
    TIM_SlaveConfigTypeDef slave = {0};
#endif
    TIM_OC_InitTypeDef output = {0};
    TIM_BreakDeadTimeConfigTypeDef protection = {0};
    timer->Instance = instance;
    timer->Init.Prescaler = 0U;
    /* CC4 events occur only on the down-counting half of the PWM period. */
    timer->Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
    timer->Init.Period = BOARD_PWM_PERIOD_TICKS;
    timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    timer->Init.RepetitionCounter = 0U;
    timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(timer) != HAL_OK) { Error_Handler(); }
    master.MasterOutputTrigger = (instance == TIM1) ? TIM_TRGO_ENABLE : TIM_TRGO_RESET;
    master.MasterSlaveMode = (instance == TIM1) ? TIM_MASTERSLAVEMODE_ENABLE : TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(timer, &master) != HAL_OK) { Error_Handler(); }
#if BOARD_MOTOR_COUNT == 2U
    if (instance == TIM8)
    {
        /* TIM8 ITR0 is TIM1 TRGO on STM32F405. Arm TIM8 before starting TIM1. */
        slave.SlaveMode = TIM_SLAVEMODE_TRIGGER;
        slave.InputTrigger = TIM_TS_ITR0;
        if (HAL_TIM_SlaveConfigSynchro(timer, &slave) != HAL_OK) { Error_Handler(); }
    }
#endif
    output.OCMode = TIM_OCMODE_PWM1;
    output.Pulse = BOARD_PWM_PERIOD_TICKS / 2U;
    output.OCPolarity = TIM_OCPOLARITY_HIGH;
    output.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    output.OCFastMode = TIM_OCFAST_DISABLE;
    output.OCIdleState = TIM_OCIDLESTATE_RESET;
    output.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if ((HAL_TIM_PWM_ConfigChannel(timer, &output, TIM_CHANNEL_1) != HAL_OK) ||
        (HAL_TIM_PWM_ConfigChannel(timer, &output, TIM_CHANNEL_2) != HAL_OK) ||
        (HAL_TIM_PWM_ConfigChannel(timer, &output, TIM_CHANNEL_3) != HAL_OK))
    {
        Error_Handler();
    }
    if (instance == TIM1)
    {
        /* Both ADC injected sequences share this internal trigger. */
        output.Pulse = BOARD_PWM_TRIGGER_TICKS;
        if (HAL_TIM_PWM_ConfigChannel(timer, &output, TIM_CHANNEL_4) != HAL_OK) { Error_Handler(); }
    }
    /* MOE clear drives both high-side and low-side inputs to their idle levels. */
    protection.OffStateRunMode = TIM_OSSR_ENABLE;
    protection.OffStateIDLEMode = TIM_OSSI_ENABLE;
    protection.LockLevel = TIM_LOCKLEVEL_OFF;
    protection.DeadTime = 10U;
    protection.BreakState = TIM_BREAK_DISABLE;
    protection.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    protection.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(timer, &protection) != HAL_OK) { Error_Handler(); }
    HAL_TIM_MspPostInit(timer);
}

void MX_TIM1_Init(void) { motor_pwm_init(&htim1, TIM1); }
#if BOARD_MOTOR_COUNT == 2U
void MX_TIM8_Init(void) { motor_pwm_init(&htim8, TIM8); }
#endif

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM1) { __HAL_RCC_TIM1_CLK_ENABLE(); }
#if BOARD_MOTOR_COUNT == 2U
    else if (timer->Instance == TIM8) { __HAL_RCC_TIM8_CLK_ENABLE(); }
#endif
}

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *timer)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    if (timer->Instance == TIM1)
    {
        /* M0: A/B/C high = PA8/PA9/PA10; low = PB13/PB14/PB15. */
        gpio.Alternate = GPIO_AF1_TIM1;
        gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
        HAL_GPIO_Init(GPIOA, &gpio);
        gpio.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
        HAL_GPIO_Init(GPIOB, &gpio);
    }
#if BOARD_MOTOR_COUNT == 2U
    else if (timer->Instance == TIM8)
    {
        /* M1: A/B/C high = PC6/PC7/PC8; low = PA7/PB0/PB1. */
        gpio.Alternate = GPIO_AF3_TIM8;
        gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8;
        HAL_GPIO_Init(GPIOC, &gpio);
        gpio.Pin = GPIO_PIN_7;
        HAL_GPIO_Init(GPIOA, &gpio);
        gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
        HAL_GPIO_Init(GPIOB, &gpio);
    }
#endif
}

void HAL_TIM_PWM_MspDeInit(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM1) { __HAL_RCC_TIM1_CLK_DISABLE(); }
#if BOARD_MOTOR_COUNT == 2U
    else if (timer->Instance == TIM8) { __HAL_RCC_TIM8_CLK_DISABLE(); }
#endif
}
