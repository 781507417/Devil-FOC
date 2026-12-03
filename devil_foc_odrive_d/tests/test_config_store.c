#include "motor_config_store.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#x); exit(1); } } while (0)
static uint8_t flash_bytes[MOTOR_CONFIG_STORE_REGION_SIZE];
static uint8_t snapshot[MOTOR_CONFIG_STORE_REGION_SIZE];
static long cut_after = -1, steps;
static unsigned programs, erases;
static int read_fail;
static const uint8_t old_payload[8] = {1,2,3,4,5,6,7,8};
static const uint8_t new_payload[8] = {9,10,11,12,13,14,15,16};

/* Real NOR semantics: programming only clears bits; sector erase can stop at
 * any word, leaving arbitrary erased prefixes. Cut keeps failing until reboot. */
static int step(void) { if (cut_after >= 0 && steps >= cut_after) return 0; ++steps; return 1; }
static bool read_bytes(void *ctx,uint32_t off,void *out,uint32_t size) {
    (void)ctx; CHECK(off <= sizeof(flash_bytes) && size <= sizeof(flash_bytes)-off);
    if (read_fail) return false;
    memcpy(out,flash_bytes+off,size); return true;
}
static bool program(void *ctx,uint32_t off,uint32_t value) {
    unsigned i; (void)ctx; CHECK((off&3u)==0 && off+4<=sizeof(flash_bytes));
    ++programs;
    if (!step()) return false;
    for(i=0;i<4;++i) { uint8_t b=(uint8_t)(value>>(8*i)); CHECK((flash_bytes[off+i]&b)==b); flash_bytes[off+i]&=b; }
    return true;
}
static bool erase(void *ctx,uint32_t sector) {
    uint32_t i; (void)ctx; CHECK(sector<2); ++erases;
    for(i=sector*MOTOR_CONFIG_STORE_SECTOR_SIZE;i<(sector+1)*MOTOR_CONFIG_STORE_SECTOR_SIZE;i+=4) {
        if (!step()) return false;
        memset(flash_bytes+i,255,4);
    }
    return true;
}
static bool validate(void *ctx,const uint8_t *p,uint16_t n) {
    (void)ctx; return n==8 && p[0]!=0;
}
static bool any_payload(void *ctx,const uint8_t *p,uint16_t n) { (void)ctx; (void)p; return n>0; }
static motor_config_store_t store = {{NULL,read_bytes,program,erase},3u,0x12345678u,1};
static void reset(void) { memset(flash_bytes,255,sizeof(flash_bytes)); cut_after=-1; steps=0; programs=erases=0; read_fail=0; }
static motor_config_store_result_t save(const uint8_t *p,motor_config_store_info_t *info) {
    return motor_config_store_save(&store,p,8,validate,NULL,info);
}
static void expect_load(const uint8_t *p) {
    uint8_t out[8]={0}; uint16_t n=0;
    CHECK(motor_config_store_load(&store,out,8,&n,validate,NULL,NULL)==MOTOR_CONFIG_STORE_OK);
    CHECK(n==8 && memcmp(out,p,8)==0);
}
static void put32(uint8_t *p,uint32_t v) { unsigned i; for(i=0;i<4;++i)p[i]=(uint8_t)(v>>(i*8)); }
/* Independent fixture CRC, checked against the published IEEE check vector. */
static uint32_t crc_update(uint32_t crc,const uint8_t *p,unsigned n) {
    unsigned i,j; for(i=0;i<n;++i) { crc^=p[i]; for(j=0;j<8;++j)crc=(crc>>1)^((crc&1)?0xedb88320u:0); } return crc;
}
static void fix_crc(uint8_t *slot) {
    unsigned len=(unsigned)slot[14]|((unsigned)slot[15]<<8);
    uint32_t c=crc_update(0xffffffffu,slot,20);
    c=crc_update(c,slot+24,len); put32(slot+20,~c);
}

/* Removing save, writing padded C structs or accepting duplicates must fail. */
static void test_roundtrip_and_unchanged(void) {
    motor_config_store_info_t info; unsigned before; reset();
    CHECK(save(old_payload,&info)==MOTOR_CONFIG_STORE_OK); CHECK(info.has_record && info.generation==1);
    expect_load(old_payload);
    CHECK(flash_bytes[4]==3 && flash_bytes[8]==0x78 && flash_bytes[9]==0x56);
    CHECK(flash_bytes[12]==1 && flash_bytes[14]==8 && flash_bytes[16]==1);
    before=programs; CHECK(save(old_payload,&info)==MOTOR_CONFIG_STORE_UNCHANGED);
    CHECK(programs==before && erases==0);
}
/* A corrupt or semantically invalid newest record may never hide a valid old one. */
static void test_fallback_dirty_and_incompatible(void) {
    uint8_t out[8]; uint16_t n=77; motor_config_store_info_t info; motor_config_store_t other;
    reset(); CHECK(motor_config_store_load(&store,out,8,&n,validate,NULL,&info)==MOTOR_CONFIG_STORE_EMPTY); CHECK(n==77);
    CHECK(save(old_payload,NULL)==MOTOR_CONFIG_STORE_OK); CHECK(save(new_payload,NULL)==MOTOR_CONFIG_STORE_OK);
    flash_bytes[1024+24]^=1;
    CHECK(motor_config_store_load(&store,out,8,&n,validate,NULL,&info)==MOTOR_CONFIG_STORE_OK);
    CHECK(info.fallback && info.corrupt_records==1 && memcmp(out,old_payload,8)==0);
    CHECK(save(new_payload,NULL)==MOTOR_CONFIG_STORE_OK); /* Must skip dirty slot. */
    expect_load(new_payload);
    flash_bytes[2048+24]=0; fix_crc(flash_bytes+2048);
    CHECK(motor_config_store_load(&store,out,8,&n,validate,NULL,&info)==MOTOR_CONFIG_STORE_OK);
    CHECK(info.fallback && info.rejected_records==1 && memcmp(out,old_payload,8)==0);
    other=store; other.board_signature++; CHECK(motor_config_store_load(&other,out,8,&n,validate,NULL,&info)==MOTOR_CONFIG_STORE_INCOMPATIBLE);
    other=store; other.schema++; CHECK(motor_config_store_load(&other,out,8,&n,validate,NULL,NULL)==MOTOR_CONFIG_STORE_INCOMPATIBLE);
    other=store; other.axis_count=2; CHECK(motor_config_store_load(&other,out,8,&n,validate,NULL,NULL)==MOTOR_CONFIG_STORE_INCOMPATIBLE);
    reset(); flash_bytes[0]=0; CHECK(motor_config_store_load(&store,out,8,&n,validate,NULL,&info)==MOTOR_CONFIG_STORE_CORRUPT);
}
/* Stopping at each program boundary must retain old or complete new payload. */
static void test_interrupted_append(void) {
    long count,k; uint8_t out[8]; uint16_t n;
    reset(); CHECK(save(old_payload,NULL)==MOTOR_CONFIG_STORE_OK); memcpy(snapshot,flash_bytes,sizeof(snapshot));
    steps=0; CHECK(save(new_payload,NULL)==MOTOR_CONFIG_STORE_OK); count=steps;
    for(k=0;k<=count;++k) {
        memcpy(flash_bytes,snapshot,sizeof(snapshot)); steps=0; cut_after=k;
        (void)save(new_payload,NULL); cut_after=-1; /* reboot */
        CHECK(motor_config_store_load(&store,out,8,&n,validate,NULL,NULL)==MOTOR_CONFIG_STORE_OK);
        CHECK(memcmp(out,old_payload,8)==0 || memcmp(out,new_payload,8)==0);
        CHECK(save(new_payload,NULL)==MOTOR_CONFIG_STORE_OK || memcmp(out,new_payload,8)==0);
        expect_load(new_payload);
    }
    printf("append power-cut boundaries: %ld\n",count+1);
}
/* Recycling the old sector first loses the only committed record during erase. */
static void test_full_sector_and_every_erase_boundary(void) {
    unsigned i; long k,count; uint8_t out[8]; uint16_t n; motor_config_store_info_t info;
    reset(); CHECK(save(old_payload,NULL)==MOTOR_CONFIG_STORE_OK);
    for(i=1;i<128;++i) { memcpy(flash_bytes+i*1024,flash_bytes,1024); put32(flash_bytes+i*1024+16,i+1); fix_crc(flash_bytes+i*1024); }
    memset(flash_bytes+MOTOR_CONFIG_STORE_SECTOR_SIZE,0,MOTOR_CONFIG_STORE_SECTOR_SIZE);
    memcpy(snapshot,flash_bytes,sizeof(snapshot)); steps=0;
    CHECK(save(new_payload,&info)==MOTOR_CONFIG_STORE_OK); CHECK(info.record_offset==MOTOR_CONFIG_STORE_SECTOR_SIZE && info.generation==129); count=steps;
    for(k=0;k<=count;++k) {
        memcpy(flash_bytes,snapshot,sizeof(snapshot)); steps=0; cut_after=k;
        (void)save(new_payload,NULL); cut_after=-1;
        CHECK(motor_config_store_load(&store,out,8,&n,validate,NULL,NULL)==MOTOR_CONFIG_STORE_OK);
        CHECK(memcmp(out,old_payload,8)==0 || memcmp(out,new_payload,8)==0);
    }
    printf("sector erase/program power-cut boundaries: %ld\n",count+1);
}
/* Signed or ordinary unsigned comparisons pick the wrong generation at wrap. */
static void test_wrap_and_validation(void) {
    motor_config_store_info_t info; uint8_t out[960],large[961]; uint16_t n=0;
    reset(); CHECK(save(old_payload,NULL)==MOTOR_CONFIG_STORE_OK); put32(flash_bytes+16,0xffffffffu); fix_crc(flash_bytes);
    CHECK(save(new_payload,&info)==MOTOR_CONFIG_STORE_OK); CHECK(info.generation==0); expect_load(new_payload);
    CHECK(motor_config_store_load(&store,out,7,&n,validate,NULL,&info)==MOTOR_CONFIG_STORE_BUFFER_TOO_SMALL && n==8);
    read_fail=1; CHECK(save(old_payload,NULL)==MOTOR_CONFIG_STORE_IO_ERROR); read_fail=0; expect_load(new_payload);
    memset(large,42,sizeof(large));
    CHECK(motor_config_store_save(&store,large,961,any_payload,NULL,NULL)==MOTOR_CONFIG_STORE_INVALID_ARGUMENT);
    reset(); CHECK(motor_config_store_save(&store,large,960,any_payload,NULL,NULL)==MOTOR_CONFIG_STORE_OK);
    CHECK(motor_config_store_load(&store,out,960,&n,any_payload,NULL,NULL)==MOTOR_CONFIG_STORE_OK && n==960 && memcmp(out,large,960)==0);
    large[0]=0; reset(); CHECK(save(large,NULL)==MOTOR_CONFIG_STORE_INVALID_PAYLOAD); CHECK(programs==0);
}
int main(void) {
    CHECK(~crc_update(0xffffffffu,(const uint8_t *)"123456789",9)==0xcbf43926u);
    test_roundtrip_and_unchanged(); test_fallback_dirty_and_incompatible(); test_interrupted_append();
    test_wrap_and_validation(); test_full_sector_and_every_erase_boundary();
    puts("Config store tests passed."); return 0;
}
