#ifndef BOARD_TEST_SPI_H
#define BOARD_TEST_SPI_H
#include "../mocks/stm32f4xx_hal.h"
extern SPI_HandleTypeDef hspi3;
extern GPIO_TypeDef mock_gpio;
extern GPIO_TypeDef mock_gpioa;
#define GPIOA (&mock_gpioa)
#define GPIO_PIN_2 (1U << 2)
#define GPIO_PIN_3 (1U << 3)
#define AS5047_CS_GPIO_Port (&mock_gpio)
#define AS5047_CS_Pin 1U
#define DRV8301_CS_GPIO_Port (&mock_gpio)
#define DRV8301_CS_Pin 3U
#define DRV8301_2_CS_GPIO_Port (&mock_gpio)
#define DRV8301_2_CS_Pin 4U
#define DRV8301_EN_GATE_GPIO_Port (&mock_gpio)
#define DRV8301_EN_GATE_Pin 5U
#define DRV8301_NFAULT_GPIO_Port (&mock_gpio)
#define DRV8301_NFAULT_Pin 6U
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
#endif
