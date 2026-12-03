#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "motor_pwm_feedback.h"
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
/* Independent switching-edge oracle: integrate high-side conduction at timer
 * tick midpoints from a rank's sample to its next sample. No production helper. */
static float pulse_area(unsigned old_ccr,unsigned new_ccr,unsigned rank_delay) {
    unsigned i; float area=0.0f;
    for(i=0;i<8400U;++i) {
        float t=4300.0f+(float)rank_delay+(float)i+0.5f;
        float phase=t>=8400.0f?t-8400.0f:t;
        float counter=phase<=4200.0f?phase:8400.0f-phase;
        unsigned compare=t<8400.0f?old_ccr:new_ccr;
        if(counter<(float)compare) area+=1.0f;
    }
    return area/8400.0f;
}
int main(void) {
    motor_pwm_feedback_t h;
    motor_pwm_voltage_t v;
    const uint16_t first[3]={630U,2100U,3570U}, second[3]={1470U,3150U,1260U};
    float da,db,dc;
    unsigned rank;
    CHECK(motor_pwm_feedback_aperture_ok(4200U,4100U,3570U,8U,15U,12U,3U,2U));
    CHECK(!motor_pwm_feedback_aperture_ok(4200U,3800U,3570U,8U,15U,12U,3U,2U));
    CHECK(motor_pwm_feedback_write_window(4200U,1000U,900U,true,true,336U,100U));
    CHECK(!motor_pwm_feedback_write_window(4200U,1000U,900U,true,true,336U,8500U));
    CHECK(!motor_pwm_feedback_write_window(4200U,400U,330U,true,true,336U,70U));
    CHECK(!motor_pwm_feedback_write_window(4200U,400U,20U,true,false,336U,420U));
    motor_pwm_feedback_reset(&h);
    CHECK(motor_pwm_feedback_sample(&h,false,24.0f,1U,8400U,4200U,&v)==MOTOR_PWM_WARMUP);
    CHECK(motor_pwm_feedback_commit(&h,first,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,2U,16800U,4200U,&v)==MOTOR_PWM_WARMUP);
    CHECK(motor_pwm_feedback_commit(&h,second,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,3U,25200U,4200U,&v)==MOTOR_PWM_VALID);
    for(rank=0U;rank<2U;++rank) {
        unsigned delay=rank==0U?84U:300U;
        da=pulse_area(first[0],second[0],delay);
        db=pulse_area(first[1],second[1],delay);
        dc=pulse_area(first[2],second[2],delay);
        CHECK(fabsf(v.alpha_v-24.0f*(2.0f*da-db-dc)/3.0f)<0.00001f);
        CHECK(fabsf(v.beta_v-24.0f*(db-dc)/sqrtf(3.0f))<0.00001f);
    }
    /* No fresh PWM write and a missing ADC epoch cannot reuse old voltage. */
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,4U,33600U,4200U,&v)==MOTOR_PWM_INVALID);
    CHECK(!motor_pwm_feedback_commit(&h,second,4200U,false));
    motor_pwm_feedback_reset(&h);
    CHECK(motor_pwm_feedback_commit(&h,first,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,4U,33600U,4200U,&v)==MOTOR_PWM_WARMUP);
    CHECK(motor_pwm_feedback_commit(&h,second,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,6U,50400U,4200U,&v)==MOTOR_PWM_INVALID);
    motor_pwm_feedback_reset(&h);
    CHECK(motor_pwm_feedback_commit(&h,first,4200U,false));
    CHECK(!motor_pwm_feedback_commit(&h,second,4200U,false)); /* duplicate output per sample */
    motor_pwm_feedback_reset(&h);
    CHECK(motor_pwm_feedback_commit(&h,first,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,0xffffffffU,0xffffe000U,4200U,&v)==MOTOR_PWM_WARMUP);
    CHECK(motor_pwm_feedback_commit(&h,second,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,0U,208U,4200U,&v)==MOTOR_PWM_VALID);
    CHECK(motor_pwm_feedback_sample(&h,false,24.0f,1U,8608U,4200U,&v)==MOTOR_PWM_WARMUP);
    CHECK(motor_pwm_feedback_commit(&h,first,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,2U,17008U,4200U,&v)==MOTOR_PWM_WARMUP);
    CHECK(motor_pwm_feedback_commit(&h,second,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,NAN,3U,25408U,4200U,&v)==MOTOR_PWM_INVALID);
    motor_pwm_feedback_reset(&h);
    CHECK(motor_pwm_feedback_commit(&h,first,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,20.0f,1U,8400U,4200U,&v)==MOTOR_PWM_WARMUP);
    CHECK(motor_pwm_feedback_commit(&h,second,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,2U,16800U,4200U,&v)==MOTOR_PWM_VALID);
    da=(20.0f*first[0]+24.0f*second[0])/8400.0f;
    db=(20.0f*first[1]+24.0f*second[1])/8400.0f;
    dc=(20.0f*first[2]+24.0f*second[2])/8400.0f;
    CHECK(fabsf(v.alpha_v-(2.0f*da-db-dc)/3.0f)<0.00001f);
    CHECK(fabsf(v.bus_relative_step-.2f)<0.00001f);
    CHECK(motor_pwm_feedback_commit(&h,second,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,3U,34000U,4200U,&v)==MOTOR_PWM_INVALID);
    motor_pwm_feedback_reset(&h);
    CHECK(motor_pwm_feedback_commit(&h,first,4200U,true));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,1U,8400U,4200U,&v)==MOTOR_PWM_WARMUP);
    CHECK(motor_pwm_feedback_commit(&h,second,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,2U,16800U,4200U,&v)==MOTOR_PWM_VALID && v.saturated);
    CHECK(motor_pwm_feedback_commit(&h,second,4200U,false));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,3U,25200U,4200U,&v)==MOTOR_PWM_VALID && !v.saturated);
    CHECK(motor_pwm_feedback_commit(&h,second,4200U,true));
    CHECK(motor_pwm_feedback_sample(&h,true,24.0f,4U,33600U,4200U,&v)==MOTOR_PWM_VALID && v.saturated);
    puts("PWM feedback tests passed: two-rank switching area, edge guards, warmup, missing samples/writes, wrap, bus segments.");
    return 0;
}
