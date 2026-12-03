#ifndef BOARD_TEST_ADC_H
#define BOARD_TEST_ADC_H
#include "../mocks/stm32f4xx_hal.h"
#undef __get_PRIMASK
#undef __disable_irq
#undef __set_PRIMASK
extern uint32_t mock_primask;
void mock_unlock(uint32_t mask);
#define __get_PRIMASK() mock_primask
#define __disable_irq() (mock_primask = 1U)
#define __set_PRIMASK(x) mock_unlock(x)
typedef struct { uint32_t JDR1,JDR2; } ADC_TypeDef;
typedef struct { ADC_TypeDef *Instance; void *DMA_Handle; } ADC_HandleTypeDef;
extern ADC_TypeDef mock_adc[3];
#define ADC1 (&mock_adc[0])
#define ADC2 (&mock_adc[1])
#define ADC3 (&mock_adc[2])
extern ADC_HandleTypeDef hadc1,hadc2,hadc3;
#define DMA_IT_HT 1
#define __HAL_DMA_DISABLE_IT(a,b) ((void)(a),(void)(b))
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *,uint32_t *,uint32_t);
HAL_StatusTypeDef HAL_ADCEx_InjectedStart_IT(ADC_HandleTypeDef *);
HAL_StatusTypeDef HAL_ADCEx_InjectedStop_IT(ADC_HandleTypeDef *);
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t);
/* 测速用实际主频（RCC 寄存器），mock 直接返回 168 MHz。 */
uint32_t HAL_RCC_GetHCLKFreq(void);
#endif
