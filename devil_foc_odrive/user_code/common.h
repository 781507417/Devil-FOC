#ifndef USER_CODE_COMMON_H
#define USER_CODE_COMMON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Select the HAL from the device symbol already supplied by CubeMX/Keil. */
#if defined(STM32F1) || defined(STM32F1xx)
#include "stm32f1xx_hal.h"
#elif defined(STM32F4) || defined(STM32F4xx) || defined(STM32F405xx)
#include "stm32f4xx_hal.h"
#else
#error "Unsupported STM32 family: add the matching HAL include in common.h"
#endif

#ifndef USER_CODE_PI
#define USER_CODE_PI       (3.14159265358979323846f)
#endif

#define USER_CODE_TWO_PI   (2.0f * USER_CODE_PI)

/* No UART is configured by the current CubeMX project. */
#ifndef USE_COMMUNICATION
#define USE_COMMUNICATION  (0U)
#endif

#endif /* USER_CODE_COMMON_H */
