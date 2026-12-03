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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "motor_board.h"
#include "motor_app.h"
#include "motor_transport.h"
#include "usb_device.h"

static osThreadId_t command_thread;
void motor_transport_wake(void)
{
    /* Called by USB IRQ or task; CMSIS flags are ISR-safe at USB priority5. */
    if(command_thread!=NULL && osKernelGetState()==osKernelRunning)
        (void)osThreadFlagsSet(command_thread,1U);
}
static void motor_service_task(void *argument)
{
    (void)argument;
    for (;;) {
        motor_board_service();
        osDelay(1U);
    }
}

static void command_task(void *argument)
{
    (void)argument;
    /* USB CDC is initialized in main() before the scheduler starts. */
    for (;;) {
        motor_app_poll();
        (void)osThreadFlagsWait(1U,osFlagsWaitAny,1U);
    }
}

void MX_FREERTOS_Init(void)
{
    static const osThreadAttr_t service_attributes = {
        /* Flash scan + candidate validation use bounded local buffers. */
        .name = "motor_service", .stack_size = 8192U,
        .priority = osPriorityHigh
    };
    static const osThreadAttr_t command_attributes = {
        /* Two-axis canonical config + stopped motor candidate/status copies. */
        .name = "motor_command", .stack_size = 8192U,
        .priority = osPriorityNormal
    };
    command_thread=osThreadNew(command_task,NULL,&command_attributes);
    if (osThreadNew(motor_service_task, NULL, &service_attributes) == NULL ||
        command_thread == NULL)
        Error_Handler();
}
