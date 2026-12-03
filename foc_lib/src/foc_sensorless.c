#include "foc_sensorless.h"
#include <math.h>
#include <string.h>
#include <stddef.h>
#define PI 3.14159265358979323846f
#define TWO_PI 6.28318530717958647692f
static float bound(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
static float wrap(float x){while(x>PI)x-=TWO_PI;while(x<-PI)x+=TWO_PI;return x;}
static float approach(float x,float y,float step){return x+bound(y-x,-step,step);}
void foc_sensorless_begin(foc_sensorless_t *s,int8_t direction,bool calibrate)
{
    if(s==NULL)return;
    memset(s,0,sizeof(*s));s->direction=direction;
    s->phase=calibrate?FOC_SENSORLESS_CALIBRATE:FOC_SENSORLESS_ALIGN;
}
void foc_sensorless_abort(foc_sensorless_t *s,foc_sensorless_reason_t reason)
{
    if(s==NULL)return;
    s->phase=reason==FOC_SENSORLESS_REASON_STOP?FOC_SENSORLESS_IDLE:FOC_SENSORLESS_FAILED;
    s->reason=reason;s->locked=false;s->d_target_a=0.0f;s->q_target_a=0.0f;
    s->qualified_s=0.0f;
}
static void phase(foc_sensorless_t *s,foc_sensorless_phase_t p){s->phase=p;s->phase_time_s=0.0f;}
/* Timeout failures are classified by the dominant failing gate so the host
 * can distinguish a reversed drive from an unobservable slow rotor. */
static foc_sensorless_reason_t classify_timeout(const foc_sensorless_t *s)
{
    if(s->direction_fail_s>0.5f*s->elapsed_s)return FOC_SENSORLESS_REASON_DIRECTION;
    if(s->speed_fail_s>0.5f*s->elapsed_s)return FOC_SENSORLESS_REASON_SPEED;
    return FOC_SENSORLESS_REASON_TIMEOUT;
}
void foc_sensorless_step(foc_sensorless_t *s,const foc_feedback_config_t *c,
                         const foc_observer_output_t *o,float dt,bool calibrated,
                         bool voltage_valid,float saturation,float bus_step,float requested)
{
    bool good;
    float error;
    if(s==NULL||c==NULL||o==NULL||s->phase==FOC_SENSORLESS_IDLE||s->phase==FOC_SENSORLESS_FAILED)return;
    /* CALIBRATE does not consume the startup budget: it is bounded by its own
     * sample count and its failure latches a fault instead of timing out. */
    if(s->phase!=FOC_SENSORLESS_CALIBRATE){
        s->elapsed_s+=dt;s->phase_time_s+=dt;
        if(s->phase!=FOC_SENSORLESS_CLOSED && s->elapsed_s>c->startup_timeout_s){
            foc_sensorless_abort(s,classify_timeout(s));return;
        }
    }
    if(s->phase==FOC_SENSORLESS_CALIBRATE){
        if(calibrated)phase(s,FOC_SENSORLESS_ALIGN);
        return;
    }
    if(o->numeric_fault){foc_sensorless_abort(s,FOC_SENSORLESS_REASON_NUMERIC);return;}
    if(s->phase==FOC_SENSORLESS_ALIGN){
        s->d_target_a=approach(s->d_target_a,c->align_current_a,c->current_slew_a_s*dt);
        if(s->phase_time_s>=c->align_time_s){
            phase(s,FOC_SENSORLESS_IF);
            /* Re-express the stationary alignment vector as signed q current.
             * The physical alpha-beta current vector remains continuous while
             * the I/f reference starts a quarter turn behind the field. */
            s->forced_angle_rad=-(float)s->direction*PI*0.5f;
            s->control_angle_rad=s->forced_angle_rad;
            s->q_target_a=(float)s->direction*s->d_target_a;s->d_target_a=0.0f;
        }
        return;
    }
    if(s->phase!=FOC_SENSORLESS_CLOSED){
        s->forced_speed_rad_s=approach(s->forced_speed_rad_s,(float)s->direction*c->takeover_speed_rad_s,
                                      c->acceleration_rad_s2*dt);
        s->forced_angle_rad=wrap(s->forced_angle_rad+s->forced_speed_rad_s*dt);
    }
    error=wrap(o->angle_rad-s->forced_angle_rad);
    good=voltage_valid&&o->valid&&o->direction_valid&&o->direction==s->direction &&
       o->speed_rad_s*(float)s->direction>=c->minimum_speed_rad_s && o->phase_dot>0.0f &&
       fabsf(o->phase_error_rad)<=c->maximum_phase_error_rad && saturation<=c->maximum_saturation_ratio &&
       bus_step<=c->maximum_bus_relative_step;
    if(s->phase!=FOC_SENSORLESS_CLOSED)good=good&&fabsf(error)<=c->maximum_if_angle_error_rad &&
       fabsf(o->speed_rad_s-s->forced_speed_rad_s)<=c->maximum_relative_speed_error*c->takeover_speed_rad_s;
    /* Account only while the rotation sense is captured; ALIGN/CALIBRATE
     * rotors carry no meaningful direction information. */
    if(!good && s->phase>=FOC_SENSORLESS_IF && s->phase<=FOC_SENSORLESS_BLEND){
        if(o->direction_valid && o->direction!=s->direction)s->direction_fail_s+=dt;
        else if(o->direction_valid && (float)o->direction*o->speed_rad_s<c->minimum_speed_rad_s)
            s->speed_fail_s+=dt;
    }
    if(s->phase==FOC_SENSORLESS_IF && fabsf(s->forced_speed_rad_s)>=c->takeover_speed_rad_s-dt*c->acceleration_rad_s2*0.5f)
        phase(s,FOC_SENSORLESS_QUALIFY);
    if(s->phase==FOC_SENSORLESS_QUALIFY){
        if(good)s->qualified_s+=dt;else s->qualified_s=0.0f;
        if(s->qualified_s>=c->qualify_time_s)phase(s,FOC_SENSORLESS_BLEND);
    }
    if(s->phase==FOC_SENSORLESS_BLEND){
        if(!good){foc_sensorless_abort(s,FOC_SENSORLESS_REASON_BLEND);return;}
        /* Integrate forced motion, then slew the shortest correction. The
         * correction persists across samples and never jumps at completion. */
        s->control_angle_rad=wrap(s->control_angle_rad+s->forced_speed_rad_s*dt);
        s->control_angle_rad=wrap(s->control_angle_rad+bound(wrap(o->angle_rad-s->control_angle_rad),
           -c->angle_correction_rad_s*dt,c->angle_correction_rad_s*dt));
        s->q_target_a=approach(s->q_target_a,requested,c->current_slew_a_s*dt);
        if(s->phase_time_s>=c->blend_time_s && fabsf(wrap(o->angle_rad-s->control_angle_rad))<=
            c->angle_correction_rad_s*dt*2.0f){phase(s,FOC_SENSORLESS_CLOSED);s->locked=true;}
    } else if(s->phase==FOC_SENSORLESS_CLOSED){
        if(good)s->loss_s=0.0f;else s->loss_s+=dt;
        if(s->loss_s+dt*0.01f>=c->loss_time_s){foc_sensorless_abort(s,FOC_SENSORLESS_REASON_LOSS);return;}
        s->control_angle_rad=wrap(o->angle_rad);
        s->q_target_a=approach(s->q_target_a,requested,c->current_slew_a_s*dt);
        s->relative_angle_rad+=o->speed_rad_s*dt;
    } else {
        s->control_angle_rad=s->forced_angle_rad;
        s->q_target_a=approach(s->q_target_a,(float)s->direction*c->if_current_a,c->current_slew_a_s*dt);
    }
}
