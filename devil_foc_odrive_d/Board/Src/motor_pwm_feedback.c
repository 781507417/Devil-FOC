#include "motor_pwm_feedback.h"
#include <float.h>
#include <math.h>
#include <string.h>

void motor_pwm_feedback_reset(motor_pwm_feedback_t *h)
{ if(h!=NULL) memset(h,0,sizeof(*h)); }

bool motor_pwm_feedback_aperture_ok(uint16_t arr,uint16_t trigger,uint16_t max_ccr,
    uint16_t ratio,uint16_t sample,uint16_t conversion,uint16_t latency,uint8_t ranks)
{
    uint64_t last;
    if(arr==0U || trigger>arr || max_ccr>=trigger || ratio==0U || ranks==0U || sample==0U)
        return false;
    last=((uint64_t)(ranks-1U)*(sample+conversion)+sample+latency)*ratio;
    return last<(uint32_t)(trigger-max_ccr);
}

bool motor_pwm_feedback_write_window(uint16_t arr,uint32_t before,uint32_t after,
    bool before_down,bool after_down,uint16_t guard,uint32_t elapsed_cycles)
{
    return arr!=0U && guard<arr && before_down && after_down &&
        before<=arr && after<=before && after>guard && elapsed_cycles<before-guard;
}

bool motor_pwm_feedback_commit(motor_pwm_feedback_t *h,const uint16_t ccr[3],uint16_t arr,bool saturated)
{
    unsigned i;
    if(h==NULL || ccr==NULL || arr==0U) return false;
    if(h->invalid || h->pending_valid) { h->invalid=true; return false; }
    for(i=0U;i<3U;++i) if(ccr[i]>arr) { h->invalid=true; return false; }
    memcpy(h->pending,ccr,sizeof(h->pending)); h->pending_valid=true;
    h->pending_saturated=saturated;
    return true;
}

uint8_t motor_pwm_feedback_sample(motor_pwm_feedback_t *h,bool gate_on,float bus,
    uint32_t epoch,uint32_t cycle,uint16_t arr,motor_pwm_voltage_t *v)
{
    uint8_t state;
    unsigned i;
    float phase[3];
    bool bad;
    if(h==NULL || v==NULL || arr==0U) return MOTOR_PWM_INVALID;
    memset(v,0,sizeof(*v));
    bad=h->invalid || !(bus>0.0f && bus<=FLT_MAX);
    if(h->sampled) {
        uint32_t elapsed=cycle-h->sample_cycle;
        /* Accepted ADC interrupts can jitter by <=10% of a PWM period. A
         * missing period cannot silently become one observer integration. */
        if(epoch-h->epoch!=1U || elapsed<2U*arr-arr/5U || elapsed>2U*arr+arr/5U)
            bad=true;
    }
    h->epoch=epoch; h->sample_cycle=cycle; h->sampled=true;
    if(!gate_on) {
        h->previous_valid=false; h->pending_valid=false; h->invalid=false;
        h->previous_bus=bus;
        return MOTOR_PWM_WARMUP;
    }
    if(bad || !h->pending_valid) {
        h->invalid=true; h->previous_valid=false;
        return MOTOR_PWM_INVALID;
    }
    state=h->previous_valid?MOTOR_PWM_VALID:MOTOR_PWM_WARMUP;
    if(h->previous_valid) {
        /* The two half-pulses have distinct CCR and bus estimates. Their
         * sum is voltage-time area, not a blended requested d/q vector. */
        for(i=0U;i<3U;++i)
            phase[i]=(h->previous_bus*h->previous[i]+bus*h->pending[i])/(2.0f*arr);
        v->alpha_v=(2.0f*phase[0]-phase[1]-phase[2])/3.0f;
        v->beta_v=(phase[1]-phase[2])*0.5773502691896258f;
        v->bus_relative_step=fabsf(bus-h->previous_bus)/h->previous_bus;
        v->saturated=h->previous_saturated || h->pending_saturated;
    }
    memcpy(h->previous,h->pending,sizeof(h->previous));
    h->previous_bus=bus; h->previous_valid=true; h->pending_valid=false;
    h->previous_saturated=h->pending_saturated;
    return state;
}
