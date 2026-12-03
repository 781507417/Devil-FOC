#ifndef TEST_FLASH_HAL_H
#define TEST_FLASH_HAL_H
#include <stdint.h>
typedef enum { HAL_OK=0, HAL_ERROR=1 } HAL_StatusTypeDef;
typedef struct { uint32_t TypeErase, Banks, Sector, NbSectors, VoltageRange; } FLASH_EraseInitTypeDef;
typedef struct { volatile uint32_t CR, SR, DR; } RNG_TypeDef;
RNG_TypeDef *test_rng(void);
#define RNG (test_rng())
#define RNG_CR_RNGEN 4u
#define RNG_SR_DRDY 1u
#define RNG_SR_CECS 2u
#define RNG_SR_SECS 4u
#define RNG_SR_CEIS 32u
#define RNG_SR_SEIS 64u
#define FLASH_TYPEPROGRAM_WORD 2u
#define FLASH_TYPEERASE_SECTORS 0u
#define FLASH_SECTOR_10 10u
#define FLASH_SECTOR_11 11u
#define FLASH_VOLTAGE_RANGE_3 2u
#define FLASH_FLAG_EOP 1u
#define FLASH_FLAG_OPERR 2u
#define FLASH_FLAG_WRPERR 16u
#define FLASH_FLAG_PGAERR 32u
#define FLASH_FLAG_PGPERR 64u
#define FLASH_FLAG_PGSERR 128u
#define __HAL_FLASH_CLEAR_FLAG(x) ((void)(x))
#define __HAL_RCC_RNG_CLK_ENABLE() ((void)0)
#define __HAL_RCC_RNG_CLK_DISABLE() ((void)0)
HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASH_Lock(void);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type,uint32_t address,uint64_t data);
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *init,uint32_t *error);
void FLASH_FlushCaches(void);
#endif
