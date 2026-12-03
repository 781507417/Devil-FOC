#include "motor_flash.h"
#include "stm32f4xx_hal.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if(!(x)) {fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);} } while(0)
static unsigned locks,unlocks,writes,erases;
static int unlock_error,write_error,erase_error,lock_error;
static int stale_cache;
static uint32_t last_address,last_sector;
static RNG_TypeDef rng;
static uint32_t rng_status=RNG_SR_DRDY,rng_value=0x76543210u;
RNG_TypeDef *test_rng(void) { rng.SR=rng_status; rng.DR=rng_value; return &rng; }
HAL_StatusTypeDef HAL_FLASH_Unlock(void) { ++unlocks; return unlock_error?HAL_ERROR:HAL_OK; }
HAL_StatusTypeDef HAL_FLASH_Lock(void) { ++locks; return lock_error?HAL_ERROR:HAL_OK; }
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type,uint32_t address,uint64_t data) {
    CHECK(type==FLASH_TYPEPROGRAM_WORD && data==0x12345678u); ++writes; last_address=address;
    stale_cache=1; return write_error?HAL_ERROR:HAL_OK;
}
void FLASH_FlushCaches(void) { stale_cache=0; }
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *init,uint32_t *error) {
    CHECK(init->TypeErase==FLASH_TYPEERASE_SECTORS && init->NbSectors==1 && init->VoltageRange==FLASH_VOLTAGE_RANGE_3);
    ++erases; last_sector=init->Sector; *error=erase_error?init->Sector:0xffffffffu;
    return erase_error?HAL_ERROR:HAL_OK;
}
int main(void) {
    motor_config_store_backend_t b=motor_flash_backend(); uint8_t out; unsigned before;
    CHECK(!b.program_word(b.context,1,0x12345678u) && writes==0 && locks==1);
    CHECK(!b.program_word(b.context,262144,0x12345678u) && writes==0 && locks==2);
    CHECK(!b.erase_sector(b.context,2) && erases==0 && locks==3);
    CHECK(!b.read(b.context,262144,&out,1));
    CHECK(!b.read(b.context,0xffffffffu,&out,1));
    CHECK(!b.read(b.context,0,NULL,1));
    CHECK(b.program_word(b.context,0,0x12345678u) && last_address==0x080c0000u);
    CHECK(!stale_cache); /* Subsequent journal readback must observe new bits. */
    CHECK(b.program_word(b.context,262140,0x12345678u) && last_address==0x080ffffcu);
    CHECK(b.erase_sector(b.context,0) && last_sector==10);
    CHECK(b.erase_sector(b.context,1) && last_sector==11);
    before=locks; unlock_error=1; CHECK(!b.program_word(b.context,0,0x12345678u)); CHECK(locks==before+1); unlock_error=0;
    before=locks; write_error=1; CHECK(!b.program_word(b.context,0,0x12345678u)); CHECK(locks==before+1); write_error=0;
    before=locks; erase_error=1; CHECK(!b.erase_sector(b.context,0)); CHECK(locks==before+1); erase_error=0;
    lock_error=1; CHECK(!b.program_word(b.context,0,0x12345678u)); lock_error=0;
    CHECK(motor_flash_boot_id()==0x76543210u);
    rng_status=RNG_SR_DRDY|RNG_SR_SECS; CHECK(motor_flash_boot_id()==0);
    rng_status=RNG_SR_DRDY|RNG_SR_CECS; CHECK(motor_flash_boot_id()==0);
    rng_status=RNG_SR_DRDY|RNG_SR_SEIS; CHECK(motor_flash_boot_id()==0);
    rng_status=0; CHECK(motor_flash_boot_id()==0);
    rng_status=RNG_SR_DRDY; rng_value=0; CHECK(motor_flash_boot_id()==0);
    CHECK((rng.CR&RNG_CR_RNGEN)==0);
    puts("Flash backend address, lock, error and RNG tests passed.");return 0;
}
