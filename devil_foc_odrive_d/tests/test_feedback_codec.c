#include "motor_feedback.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL line%d: %s\n",__LINE__,#x); exit(1); } } while(0)
int main(void)
{
    /* Independent struct.pack('<30f')/zlib fixture, not a codec round-trip. */
    static const unsigned char expected[128]={
        1,2,1,0,128,0,0,0,
        0,0,128,63,0,0,0,64,0,0,64,64,0,0,128,64,0,0,160,64,
        0,0,192,64,0,0,224,64,0,0,0,65,0,0,16,65,0,0,32,65,
        0,0,48,65,0,0,64,65,0,0,80,65,0,0,96,65,0,0,112,65,
        0,0,128,65,0,0,136,65,0,0,144,65,0,0,152,65,0,0,160,65,
        0,0,168,65,0,0,176,65,0,0,184,65,0,0,192,65,0,0,200,65,
        0,0,208,65,0,0,216,65,0,0,224,65,0,0,232,65,0,0,240,65};
    motor_feedback_config_t config;
    unsigned char encoded[128];
    unsigned i;
    memset(&config,0,sizeof(config)); config.source=2; config.observer=1;
    for(i=0;i<30;i++) config.values[i]=(float)(i+1);
    memset(encoded,0xa5,sizeof(encoded));
    motor_feedback_encode_config(&config,encoded);
    CHECK(memcmp(encoded,expected,128)==0);
    CHECK(motor_feedback_config_crc(&config)==0x07AEB28BU);
    memset(&config,0,sizeof(config));
    CHECK(motor_feedback_config_crc(&config)==0x477B8B4FU);
    config.values[29]=-0.0f;
    motor_feedback_encode_config(&config,encoded);
    CHECK(encoded[127]==0x80); /* exact IEEE bits, no hidden normalization */
    puts("PASS: canonical128-byte sensorless config and independent CRC32 golden fixtures.");
    return 0;
}
