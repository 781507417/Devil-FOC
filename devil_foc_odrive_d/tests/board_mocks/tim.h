#ifndef BOARD_TEST_TIM_H
#define BOARD_TEST_TIM_H
#include <stdint.h>
typedef struct { uint32_t CR1,CR2,SMCR,BDTR,CCR1,CCR2,CCR3,EGR,CNT,SR,CCER; } TIM_TypeDef;
extern TIM_TypeDef mock_tim1,mock_tim8;
#define TIM1 (&mock_tim1)
#define TIM8 (&mock_tim8)
#define TIM_BDTR_MOE 1U
#define TIM_BDTR_AOE 2U
#define TIM_CR1_CEN 1U
#define TIM_CR1_DIR 16U
#define TIM_EGR_UG 1U
#define TIM_CCER_CC1E 1U
#define TIM_CCER_CC1NE 2U
#define TIM_CCER_CC2E 4U
#define TIM_CCER_CC2NE 8U
#define TIM_CCER_CC3E 16U
#define TIM_CCER_CC3NE 32U
#define TIM_SMCR_SMS 7U
#define TIM_CR2_MMS 7U
#define TIM_TRGO_RESET 0U
#define TIM_TRGO_OC4REF 1U
#define MODIFY_REG(r,m,v) ((r) = ((r)&~(m))|(v))
typedef struct { uint32_t CYCCNT,CTRL; } mock_dwt_t;
typedef struct { uint32_t DEMCR; } mock_debug_t;
extern mock_dwt_t mock_dwt;
extern mock_debug_t mock_debug;
extern uint32_t SystemCoreClock;
#define DWT (&mock_dwt)
#define CoreDebug (&mock_debug)
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_CYCCNTENA_Msk 1U
#endif
