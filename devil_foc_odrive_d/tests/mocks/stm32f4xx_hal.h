
#ifndef MOCK_HAL_H
#define MOCK_HAL_H
#include <stdint.h>
#define SPI_MODE_MASTER 1
#define SPI_DIRECTION_2LINES 2
#define SPI_DATASIZE_16BIT 16
#define SPI_POLARITY_LOW 0
#define SPI_PHASE_2EDGE 2
#define SPI_FIRSTBIT_MSB 1
typedef struct { uint32_t Mode,Direction,DataSize,CLKPolarity,CLKPhase,FirstBit; } SPI_InitTypeDef;
typedef struct { SPI_InitTypeDef Init; } SPI_HandleTypeDef;
typedef struct { int id; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET,GPIO_PIN_SET } GPIO_PinState;
typedef enum { HAL_OK,HAL_ERROR,HAL_BUSY,HAL_TIMEOUT } HAL_StatusTypeDef;
extern uint32_t test_ipsr;
uint32_t HAL_GetTick(void);
#define __DMB() ((void)0)
#define __get_PRIMASK() (0U)
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#define __NOP() ((void)0)
#define __get_IPSR() (test_ipsr)
void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint16_t pin,GPIO_PinState state);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi,uint8_t *tx,uint8_t *rx,uint16_t len,uint32_t timeout);
#endif
