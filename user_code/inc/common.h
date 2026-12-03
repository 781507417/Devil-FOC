#ifndef __COMMON_H
#define __COMMON_H

//通用配置文件 用于适配不同系列单片机
#define STM32F4

//库文件引用
#if defined STM32F1
	#include "stm32f1xx_hal.h"
#elif defined STM32F4
	#include "stm32f4xx_hal.h"
#endif

//用户库
#define USE_ALGORITHM_LIB 0


//驱动
//#define DRV8301
//#define DRV8303

#endif
