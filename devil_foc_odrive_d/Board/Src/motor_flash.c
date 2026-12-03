#include "motor_flash.h"
#include "stm32f4xx_hal.h"
#include <stddef.h>
#include <string.h>

#define CONFIG_FLASH_BASE 0x080c0000u
#define RNG_POLL_LIMIT 1000000u
#define RNG_ERROR_MASK (RNG_SR_CECS | RNG_SR_SECS | RNG_SR_CEIS | RNG_SR_SEIS)

static bool flash_read(void *context,uint32_t offset,void *data,uint32_t length) {
    (void)context;
    if(data==NULL || offset>MOTOR_CONFIG_STORE_REGION_SIZE ||
       length>MOTOR_CONFIG_STORE_REGION_SIZE-offset)return false;
    memcpy(data,(const void *)(uintptr_t)(CONFIG_FLASH_BASE+offset),length);
    return true;
}
static void clear_flash_errors(void) {
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
        FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
}
static bool flash_program(void *context,uint32_t offset,uint32_t value) {
    bool ok=false; HAL_StatusTypeDef lock_status; (void)context;
    if((offset&3u)==0 && offset<=MOTOR_CONFIG_STORE_REGION_SIZE-4u) {
        if(HAL_FLASH_Unlock()==HAL_OK) {
            clear_flash_errors();
            ok=HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,CONFIG_FLASH_BASE+offset,value)==HAL_OK;
            /* HAL flushes after erase, but this HAL version does not flush
             * after polling program. The scanner already cached erased slots. */
            FLASH_FlushCaches();
        }
    }
    lock_status=HAL_FLASH_Lock();
    return ok && lock_status==HAL_OK;
}
static bool flash_erase(void *context,uint32_t sector) {
    FLASH_EraseInitTypeDef init; uint32_t error=0xffffffffu;
    bool ok=false; HAL_StatusTypeDef lock_status; (void)context;
    if(sector<2u && HAL_FLASH_Unlock()==HAL_OK) {
        memset(&init,0,sizeof(init));
        init.TypeErase=FLASH_TYPEERASE_SECTORS;
        init.Sector=sector==0?FLASH_SECTOR_10:FLASH_SECTOR_11;
        init.NbSectors=1; init.VoltageRange=FLASH_VOLTAGE_RANGE_3;
        clear_flash_errors();
        ok=HAL_FLASHEx_Erase(&init,&error)==HAL_OK && error==0xffffffffu;
    }
    lock_status=HAL_FLASH_Lock();
    return ok && lock_status==HAL_OK;
}
motor_config_store_backend_t motor_flash_backend(void) {
    motor_config_store_backend_t backend={NULL,flash_read,flash_program,flash_erase};
    return backend;
}

uint32_t motor_flash_boot_id(void) {
    uint32_t count,value=0;
    __HAL_RCC_RNG_CLK_ENABLE();
    RNG->CR=0u;
    RNG->SR=0u; /* Clear latched seed/clock interrupt flags before enabling. */
    RNG->CR=RNG_CR_RNGEN;
    for(count=0;count<RNG_POLL_LIMIT;++count) {
        uint32_t status=RNG->SR;
        if((status&RNG_ERROR_MASK)!=0)break;
        if((status&RNG_SR_DRDY)!=0) {
            uint32_t candidate=RNG->DR;
            if((RNG->SR&RNG_ERROR_MASK)!=0)break;
            if(candidate!=0) { value=candidate; break; }
        }
    }
    RNG->CR=0u;
    __HAL_RCC_RNG_CLK_DISABLE();
    return value;
}
