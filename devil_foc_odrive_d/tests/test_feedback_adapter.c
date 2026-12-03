#include "motor_feedback_adapter.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL line%d: %s\n",__LINE__,#x); exit(1); } } while(0)
int main(void)
{
    const foc_feedback_config_t named={
        .source=FOC_FEEDBACK_SENSORLESS,.observer=FOC_OBSERVER_FLUX_PLL,
        .resistance_ohm=1,.inductance_h=2,.flux_linkage_wb=3,
        .smo_gain_v=4,.smo_boundary_a=5,.smo_filter_hz=6,
        .flux_gain_per_s=7,.pll_bandwidth_rad_s=8,.pll_damping=9,
        .align_current_a=10,.align_time_s=11,.align_voltage_v=12,
        .if_current_a=13,.acceleration_rad_s2=14,.takeover_speed_rad_s=15,.minimum_speed_rad_s=16,
        .qualify_time_s=17,.blend_time_s=18,.startup_timeout_s=19,.loss_time_s=20,
        .minimum_bemf_v=21,.maximum_phase_error_rad=22,.maximum_relative_speed_error=23,.maximum_residual_a=24,
        .maximum_if_angle_error_rad=25,.maximum_flux_relative_error=26,.maximum_saturation_ratio=27,
        .current_slew_a_s=28,.angle_correction_rad_s=29,.maximum_bus_relative_step=30};
    motor_feedback_config_t config, decoded, saved;
    foc_feedback_config_t restored;
    uint8_t bytes[128], original[128];
    unsigned i;
    motor_feedback_from_foc(&named,&config);
    CHECK(config.source==2 && config.observer==1);
    for(i=0;i<30;i++) CHECK(config.values[i]==(float)(i+1));
    CHECK(motor_feedback_config_crc(&config)==0x07AEB28BU);
    CHECK(motor_feedback_to_foc(&config,&restored));
    /* Check each named field independently: this is not just a round trip. */
    CHECK(restored.resistance_ohm==1 && restored.inductance_h==2 && restored.flux_linkage_wb==3);
    CHECK(restored.smo_gain_v==4 && restored.smo_boundary_a==5 && restored.smo_filter_hz==6);
    CHECK(restored.flux_gain_per_s==7 && restored.pll_bandwidth_rad_s==8 && restored.pll_damping==9);
    CHECK(restored.align_current_a==10 && restored.align_time_s==11 && restored.align_voltage_v==12);
    CHECK(restored.if_current_a==13 && restored.acceleration_rad_s2==14 && restored.takeover_speed_rad_s==15 && restored.minimum_speed_rad_s==16);
    CHECK(restored.qualify_time_s==17 && restored.blend_time_s==18 && restored.startup_timeout_s==19 && restored.loss_time_s==20);
    CHECK(restored.minimum_bemf_v==21 && restored.maximum_phase_error_rad==22 && restored.maximum_relative_speed_error==23 && restored.maximum_residual_a==24);
    CHECK(restored.maximum_if_angle_error_rad==25 && restored.maximum_flux_relative_error==26 && restored.maximum_saturation_ratio==27);
    CHECK(restored.current_slew_a_s==28 && restored.angle_correction_rad_s==29 && restored.maximum_bus_relative_step==30);
    motor_feedback_encode_config(&config,bytes); memcpy(original,bytes,128);
    CHECK(motor_feedback_decode_config(bytes,&decoded));
    CHECK(decoded.source==2 && decoded.observer==1);
    for(i=0;i<30;i++) CHECK(decoded.values[i]==(float)(i+1));
    saved=decoded;
    /* Every canonical header byte except valid enums is checked, including
     * both reserved bytes and both bytes of the little-endian length. */
    for(i=0;i<8;i++) {
        memcpy(bytes,original,128); bytes[i]=0xFF;
        CHECK(!motor_feedback_decode_config(bytes,&decoded));
        CHECK(memcmp(&decoded,&saved,sizeof(saved))==0);
    }
    for(i=0;i<30;i++) {
        unsigned offset=8+4*i;
        memcpy(bytes,original,128);
        bytes[offset]=0; bytes[offset+1]=0; bytes[offset+2]=0x80; bytes[offset+3]=0x7F;
        CHECK(!motor_feedback_decode_config(bytes,&decoded)); /* +Inf */
        bytes[offset+2]=0xC0;
        CHECK(!motor_feedback_decode_config(bytes,&decoded)); /* qNaN */
    }
    config.source=3; CHECK(!motor_feedback_to_foc(&config,&restored));
    config.source=0; config.observer=2; CHECK(!motor_feedback_to_foc(&config,&restored));
    config.observer=0; memset(config.values,0,sizeof(config.values));
    {
        uint32_t invalid=0xFF800000UL;
        foc_feedback_config_t previous=restored;
        memcpy(&config.values[7],&invalid,4);
        CHECK(!motor_feedback_to_foc(&config,&restored)); /* -Inf */
        CHECK(memcmp(&restored,&previous,sizeof(restored))==0);
        invalid=0x7FC00000UL; memcpy(&config.values[7],&invalid,4);
        CHECK(!motor_feedback_to_foc(&config,&restored)); /* qNaN */
        config.values[7]=0;
    }
    CHECK(motor_feedback_to_foc(&config,&restored)); /* incomplete encoder model */
    CHECK(restored.source==FOC_FEEDBACK_ENCODER && restored.resistance_ohm==0);
    motor_feedback_encode_config(&config,bytes);
    CHECK(motor_feedback_decode_config(bytes,&decoded));
    CHECK(!motor_feedback_to_foc(NULL,&restored) && !motor_feedback_to_foc(&config,NULL));
    CHECK(!motor_feedback_decode_config(NULL,&decoded) && !motor_feedback_decode_config(bytes,NULL));
    puts("PASS: explicit30-field adapter, canonical header/reserved/enum/finiteness checks, incomplete encoder model, failed decode preserves output.");
    return 0;
}
