#include "motor_config_store.h"
#include <string.h>

/* Explicit LE ABI: magic:0, schema:4, board:8, axes:u16:12, length:u16:14,
 * generation:16, IEEE CRC32:20, payload:24, commit:1020.
 * CRC covers bytes 0..19 and payload, excluding CRC, padding and commit. */
#define RECORD_MAGIC 0x31474643u
#define RECORD_COMMIT 0x434f4d54u
#define HEADER_SIZE 24u
#define COMMIT_OFFSET 1020u
#define NO_SLOT 0xffffffffu

typedef struct {
    motor_config_store_info_t info;
    uint8_t payload[MOTOR_CONFIG_STORE_MAX_PAYLOAD];
    uint32_t free_slot[2];
    uint32_t latest_generation;
    bool has_generation;
} scan_result_t;

static uint16_t get16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1]<<8)); }
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
}
static void put16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void put32(uint8_t *p,uint32_t v) {
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24);
}
static bool newer(uint32_t a,uint32_t b) { return a!=b && (uint32_t)(a-b)<0x80000000u; }
static uint32_t crc_add(uint32_t crc,const uint8_t *p,uint32_t size) {
    uint32_t i; unsigned bit;
    for(i=0;i<size;++i) {
        crc^=p[i];
        for(bit=0;bit<8;++bit) crc=(crc>>1)^((crc&1u)?0xedb88320u:0u);
    }
    return crc;
}
static uint32_t record_crc(const uint8_t *slot,uint16_t length) {
    return ~crc_add(crc_add(0xffffffffu,slot,20u),slot+HEADER_SIZE,length);
}
static bool erased(const uint8_t *data) {
    uint32_t i; for(i=0;i<MOTOR_CONFIG_STORE_SLOT_SIZE;++i) if(data[i]!=0xffu)return false;
    return true;
}
static bool valid_store(const motor_config_store_t *s,motor_config_store_validator_t validator) {
    return s!=NULL && s->axis_count!=0 && s->backend.read!=NULL && validator!=NULL;
}

static motor_config_store_result_t scan(const motor_config_store_t *s,
    motor_config_store_validator_t validator,void *context,scan_result_t *result) {
    uint8_t slot[MOTOR_CONFIG_STORE_SLOT_SIZE];
    uint32_t off; bool nonempty=false;
    memset(result,0,sizeof(*result));
    result->free_slot[0]=result->free_slot[1]=NO_SLOT;
    for(off=0;off<MOTOR_CONFIG_STORE_REGION_SIZE;off+=MOTOR_CONFIG_STORE_SLOT_SIZE) {
        uint32_t generation; uint16_t length; uint32_t sector=off/MOTOR_CONFIG_STORE_SECTOR_SIZE;
        if(!s->backend.read(s->backend.context,off,slot,sizeof(slot)))return MOTOR_CONFIG_STORE_IO_ERROR;
        if(erased(slot)) {
            if(result->free_slot[sector]==NO_SLOT)result->free_slot[sector]=off;
            continue;
        }
        nonempty=true;
        if(get32(slot+COMMIT_OFFSET)!=RECORD_COMMIT) {
            ++result->info.dirty_slots; ++result->info.corrupt_records; continue;
        }
        length=get16(slot+14);
        if(get32(slot)!=RECORD_MAGIC || length==0 || length>MOTOR_CONFIG_STORE_MAX_PAYLOAD ||
           get32(slot+20)!=record_crc(slot,length)) {
            ++result->info.corrupt_records; continue;
        }
        if(get32(slot+4)!=s->schema || get32(slot+8)!=s->board_signature || get16(slot+12)!=s->axis_count) {
            ++result->info.incompatible_records; continue;
        }
        generation=get32(slot+16);
        if(!result->has_generation || newer(generation,result->latest_generation)) {
            result->has_generation=true; result->latest_generation=generation;
        }
        if(!validator(context,slot+HEADER_SIZE,length)) { ++result->info.rejected_records; continue; }
        ++result->info.valid_records;
        if(!result->info.has_record || newer(generation,result->info.generation)) {
            memcpy(result->payload,slot+HEADER_SIZE,length);
            result->info.has_record=true; result->info.generation=generation;
            result->info.payload_length=length; result->info.record_offset=off;
        }
    }
    /* Conservative recovery indicator: corrupted metadata cannot establish
     * whether an unusable record was newer or older than the selected one. */
    result->info.fallback=result->info.has_record &&
        (result->info.corrupt_records!=0 || result->info.rejected_records!=0);
    if(result->info.has_record)return MOTOR_CONFIG_STORE_OK;
    if(!nonempty)return MOTOR_CONFIG_STORE_EMPTY;
    if(result->info.rejected_records!=0)return MOTOR_CONFIG_STORE_INVALID_PAYLOAD;
    if(result->info.incompatible_records!=0)return MOTOR_CONFIG_STORE_INCOMPATIBLE;
    return MOTOR_CONFIG_STORE_CORRUPT;
}

motor_config_store_result_t motor_config_store_load(const motor_config_store_t *s,
    uint8_t *payload,uint16_t capacity,uint16_t *length,motor_config_store_validator_t validator,
    void *context,motor_config_store_info_t *info) {
    scan_result_t found; motor_config_store_result_t status;
    if(info!=NULL)memset(info,0,sizeof(*info));
    if(!valid_store(s,validator) || payload==NULL || length==NULL)return MOTOR_CONFIG_STORE_INVALID_ARGUMENT;
    status=scan(s,validator,context,&found);
    if(info!=NULL)*info=found.info;
    if(status!=MOTOR_CONFIG_STORE_OK)return status;
    if(capacity<found.info.payload_length) { *length=found.info.payload_length; return MOTOR_CONFIG_STORE_BUFFER_TOO_SMALL; }
    memcpy(payload,found.payload,found.info.payload_length); *length=found.info.payload_length;
    return MOTOR_CONFIG_STORE_OK;
}

/* Scan and readback scratch are never simultaneously live. */
static bool write_record(const motor_config_store_t *s,uint32_t off,uint8_t *record,uint16_t length) {
    uint8_t check[MOTOR_CONFIG_STORE_SLOT_SIZE]; uint32_t i;
    uint32_t end=(HEADER_SIZE+(uint32_t)length+3u)&~3u;
    for(i=0;i<end;i+=4u) {
        if(!s->backend.program_word(s->backend.context,off+i,get32(record+i)))return false;
    }
    if(!s->backend.read(s->backend.context,off,check,sizeof(check)) || memcmp(check,record,sizeof(check))!=0)return false;
    if(!s->backend.program_word(s->backend.context,off+COMMIT_OFFSET,RECORD_COMMIT))return false;
    put32(record+COMMIT_OFFSET,RECORD_COMMIT);
    return s->backend.read(s->backend.context,off,check,sizeof(check)) && memcmp(check,record,sizeof(check))==0;
}

motor_config_store_result_t motor_config_store_save(const motor_config_store_t *s,
    const uint8_t *payload,uint16_t length,motor_config_store_validator_t validator,
    void *context,motor_config_store_info_t *info) {
    /* The selected old payload is no longer needed after duplicate detection.
     * Reuse its scratch for the outgoing record to bound the service stack. */
    union { scan_result_t found; uint8_t record[MOTOR_CONFIG_STORE_SLOT_SIZE]; } scratch;
    motor_config_store_result_t status; uint32_t sector,off,generation;
    if(info!=NULL)memset(info,0,sizeof(*info));
    if(!valid_store(s,validator) || s->backend.program_word==NULL || s->backend.erase_sector==NULL ||
       payload==NULL || length==0 || length>MOTOR_CONFIG_STORE_MAX_PAYLOAD)return MOTOR_CONFIG_STORE_INVALID_ARGUMENT;
    if(!validator(context,payload,length))return MOTOR_CONFIG_STORE_INVALID_PAYLOAD;
    status=scan(s,validator,context,&scratch.found);
    if(info!=NULL)*info=scratch.found.info;
    if(status==MOTOR_CONFIG_STORE_IO_ERROR)return status;
    if(scratch.found.info.has_record && scratch.found.info.payload_length==length && memcmp(scratch.found.payload,payload,length)==0)
        return MOTOR_CONFIG_STORE_UNCHANGED;
    generation=scratch.found.has_generation?scratch.found.latest_generation+1u:1u;
    sector=scratch.found.info.has_record?scratch.found.info.record_offset/MOTOR_CONFIG_STORE_SECTOR_SIZE:0u;
    off=scratch.found.free_slot[sector];
    if(off==NO_SLOT) {
        sector^=1u;
        /* Never reclaim the sector holding the only known-good record. */
        if(!s->backend.erase_sector(s->backend.context,sector))return MOTOR_CONFIG_STORE_IO_ERROR;
        off=sector*MOTOR_CONFIG_STORE_SECTOR_SIZE;
    }
    memset(scratch.record,0xff,sizeof(scratch.record));
    put32(scratch.record,RECORD_MAGIC); put32(scratch.record+4,s->schema); put32(scratch.record+8,s->board_signature);
    put16(scratch.record+12,s->axis_count); put16(scratch.record+14,length); put32(scratch.record+16,generation);
    memcpy(scratch.record+HEADER_SIZE,payload,length); put32(scratch.record+20,record_crc(scratch.record,length));
    if(!write_record(s,off,scratch.record,length))return MOTOR_CONFIG_STORE_IO_ERROR;
    if(info!=NULL) {
        info->generation=generation; info->record_offset=off; info->payload_length=length;
        info->has_record=true; info->fallback=false;
    }
    return MOTOR_CONFIG_STORE_OK;
}
