#include "foc_observer.h"
#include <math.h>
#include <string.h>
#include <stddef.h>
#include <float.h>
#define PI 3.14159265358979323846f
#define TWO_PI 6.28318530717958647692f
static bool finite_value(float x) { return x==x && x<=FLT_MAX && x>=-FLT_MAX; }
static float bound(float x,float lo,float hi) { return x<lo?lo:(x>hi?hi:x); }
static float wrap(float x) { while(x>PI)x-=TWO_PI; while(x<-PI)x+=TWO_PI; return x; }
static bool positive(float x) { return finite_value(x) && x>0.0f; }
static void sincos_value(const foc_observer_t *o,float angle,float *sn,float *cs)
{
    if(o->sincos!=NULL)o->sincos(angle,sn,cs);
    else {*sn=sinf(angle);*cs=cosf(angle);}
}
/* Seventh-order central polynomial plus half-angle reduction. Maximum error
 * is below 8e-5 rad on [-1,1], including the endpoints. No libm asin in ISR. */
static float asin_small(float x){float q=x*x;return x*(1.0f+q*(1.0f/6.0f+q*(3.0f/40.0f+q*(5.0f/112.0f))));}
static float phase_angle(float x)
{
    float a=fabsf(bound(x,-1.0f,1.0f));
    float r=a<=0.5f?asin_small(a):PI*0.5f-2.0f*asin_small(sqrtf(0.5f*(1.0f-a)));
    return x<0.0f?-r:r;
}
void foc_feedback_default_config(foc_feedback_config_t *c)
{
    if(c==NULL)return;
    memset(c,0,sizeof(*c));
    c->source=FOC_FEEDBACK_ENCODER; c->observer=FOC_OBSERVER_SMO_PLL;
    c->smo_gain_v=10.0f; c->smo_boundary_a=1.0f; c->smo_filter_hz=500.0f;
    c->flux_gain_per_s=20.0f; c->pll_bandwidth_rad_s=100.0f; c->pll_damping=0.70710678f;
    c->align_current_a=0.5f; c->align_time_s=0.5f; c->align_voltage_v=2.0f;
    c->if_current_a=1.0f; c->acceleration_rad_s2=200.0f;
    c->takeover_speed_rad_s=150.0f; c->minimum_speed_rad_s=80.0f;
    c->qualify_time_s=0.1f; c->blend_time_s=0.2f; c->startup_timeout_s=5.0f; c->loss_time_s=0.02f;
    c->minimum_bemf_v=0.2f; c->maximum_phase_error_rad=0.25f;
    c->maximum_relative_speed_error=0.2f; c->maximum_residual_a=0.3f;
    c->maximum_if_angle_error_rad=1.2f; c->maximum_flux_relative_error=0.35f;
    c->maximum_saturation_ratio=0.3f; c->current_slew_a_s=10.0f;
    c->angle_correction_rad_s=30.0f; c->maximum_bus_relative_step=0.2f;
}
bool foc_feedback_config_valid(const foc_feedback_config_t *c,float dt,uint8_t pairs,
                               float current,float voltage,float speed)
{
    const float *values;
    unsigned n;
    bool model;
    if(c==NULL || (unsigned)c->source>(unsigned)FOC_FEEDBACK_SENSORLESS ||
       (unsigned)c->observer>(unsigned)FOC_OBSERVER_FLUX_PLL || !positive(dt))return false;
    /* All floats have the same type and declaration order; use explicit member
     * addresses through a local array, not pointer arithmetic across members. */
    { const float v[30]={c->resistance_ohm,c->inductance_h,c->flux_linkage_wb,
      c->smo_gain_v,c->smo_boundary_a,c->smo_filter_hz,c->flux_gain_per_s,c->pll_bandwidth_rad_s,
      c->pll_damping,c->align_current_a,c->align_time_s,c->align_voltage_v,c->if_current_a,
      c->acceleration_rad_s2,c->takeover_speed_rad_s,c->minimum_speed_rad_s,c->qualify_time_s,
      c->blend_time_s,c->startup_timeout_s,c->loss_time_s,c->minimum_bemf_v,c->maximum_phase_error_rad,
      c->maximum_relative_speed_error,c->maximum_residual_a,c->maximum_if_angle_error_rad,
      c->maximum_flux_relative_error,c->maximum_saturation_ratio,c->current_slew_a_s,
      c->angle_correction_rad_s,c->maximum_bus_relative_step};
      values=v;
      for(n=0;n<30U;n++)if(!finite_value(values[n]) || values[n]<0.0f)return false;
    }
    model=positive(c->resistance_ohm)&&positive(c->inductance_h)&&positive(c->flux_linkage_wb);
    if(c->source==FOC_FEEDBACK_ENCODER && !model)return true;
    if(!model || !pairs || !positive(current)||!positive(voltage)||!positive(speed))return false;
    return c->resistance_ohm<=1000.0f && c->inductance_h<=10.0f && c->flux_linkage_wb<=10.0f &&
      c->smo_gain_v>c->minimum_bemf_v && positive(c->smo_boundary_a) && positive(c->smo_filter_hz) &&
      TWO_PI*c->smo_filter_hz*dt<=0.5f &&
      (1.0f-expf(-c->resistance_ohm*dt/c->inductance_h))/c->resistance_ohm*
        c->smo_gain_v/c->smo_boundary_a<=1.5f &&
      positive(c->flux_gain_per_s) && c->flux_gain_per_s*dt<=0.1f &&
      positive(c->pll_bandwidth_rad_s) && c->pll_bandwidth_rad_s*dt<=0.2f &&
      c->pll_damping>=0.2f && c->pll_damping<=2.0f &&
      positive(c->align_current_a) && c->align_current_a<=current && c->align_time_s>=dt &&
      positive(c->align_voltage_v) && c->align_voltage_v<=voltage &&
      positive(c->if_current_a) && c->if_current_a<=current && positive(c->acceleration_rad_s2) &&
      c->takeover_speed_rad_s>c->minimum_speed_rad_s && c->minimum_speed_rad_s>0.0f &&
      c->takeover_speed_rad_s<speed*(float)pairs && speed*(float)pairs*dt<=0.2f &&
      speed*(float)pairs<=100000.0f &&
      c->qualify_time_s>=dt && c->blend_time_s>=dt && c->loss_time_s>=dt &&
      c->startup_timeout_s>c->align_time_s+c->takeover_speed_rad_s/c->acceleration_rad_s2+
         c->qualify_time_s+c->blend_time_s && c->startup_timeout_s<=3600.0f &&
      positive(c->minimum_bemf_v) && c->maximum_phase_error_rad>0.0f && c->maximum_phase_error_rad<1.0f &&
      c->maximum_relative_speed_error>0.0f && c->maximum_relative_speed_error<1.0f &&
      positive(c->maximum_residual_a) && c->maximum_if_angle_error_rad>0.0f &&
      c->maximum_if_angle_error_rad<PI*0.5f && c->maximum_flux_relative_error>0.0f &&
      c->maximum_flux_relative_error<1.0f && c->maximum_saturation_ratio>0.0f &&
      c->maximum_saturation_ratio<=1.0f && positive(c->current_slew_a_s) &&
      positive(c->angle_correction_rad_s) && c->angle_correction_rad_s*dt<=0.2f &&
      c->maximum_bus_relative_step>0.0f && c->maximum_bus_relative_step<1.0f;
}
bool foc_observer_init(foc_observer_t *o,const foc_feedback_config_t *c,float dt,
                        int8_t direction,float initial_angle)
{
    foc_feedback_config_t candidate;
    if(o==NULL || c==NULL || !positive(dt) || !positive(c->resistance_ohm) ||
       !positive(c->inductance_h) || !positive(c->flux_linkage_wb) ||
       !finite_value(initial_angle) || (direction!=0 && direction!=1 && direction!=-1))return false;
    candidate=*c;candidate.source=FOC_FEEDBACK_SENSORLESS;
    if(!foc_feedback_config_valid(&candidate,dt,1U,1000000.0f,10000.0f,
        fminf(100000.0f,0.2f/dt)))return false;
    memset(o,0,sizeof(*o)); o->config=*c; o->dt=dt; o->expected_direction=direction;
    o->rl_decay=expf(-c->resistance_ohm*dt/c->inductance_h);
    o->rl_input=(1.0f-o->rl_decay)/c->resistance_ohm;
    o->filter_alpha=1.0f-expf(-TWO_PI*c->smo_filter_hz*dt);
    o->pll_kp=2.0f*c->pll_damping*c->pll_bandwidth_rad_s;
    o->pll_ki=c->pll_bandwidth_rad_s*c->pll_bandwidth_rad_s;
    o->output.angle_rad=fmodf(initial_angle,TWO_PI);
    o->flux_alpha=c->flux_linkage_wb*cosf(initial_angle);
    o->flux_beta=c->flux_linkage_wb*sinf(initial_angle);
    o->output.direction=direction; o->initialized=true;
    return true;
}
static void invalidate(foc_observer_t *o,bool numeric)
{
    if(numeric) {
        foc_feedback_config_t c=o->config;
        float dt=o->dt;int8_t direction=o->expected_direction;
        void (*callback)(float,float*,float*)=o->sincos;
        (void)foc_observer_init(o,&c,dt,direction,0.0f);
        o->sincos=callback;
    }
    o->output.valid=false; o->output.direction_valid=false;
    o->output.numeric_fault=numeric; o->have_previous=false;
    o->have_vector=false; o->valid_time=0.0f; o->direction_time=0.0f;
    o->direction_motion=0.0f;o->direction_absolute_motion=0.0f;o->seeded=false;
}
void foc_observer_step(foc_observer_t *o,float ia,float ib,const foc_applied_voltage_t *v)
{
    const foc_feedback_config_t *c;
    float ea,eb,ra,rb,mag,cs,sn,phase,dot,omega,flux_mag;
    if(o==NULL || !o->initialized)return;
    if(v==NULL || v->state!=FOC_VOLTAGE_VALID){invalidate(o,false);return;}
    if(!finite_value(ia)||!finite_value(ib)||!finite_value(v->alpha_v)||!finite_value(v->beta_v)){
        invalidate(o,true);return;
    }
    o->output.numeric_fault=false;
    c=&o->config; omega=o->output.speed_rad_s;
    /* Strictly independent one-interval prediction: no current-sample EMF in
     * this equation. Exponential R-L integration holds last estimated EMF. */
    if(o->have_previous) {
        float pa=o->rl_decay*o->previous_i_alpha+o->rl_input*(v->alpha_v-o->previous_emf_alpha);
        float pb=o->rl_decay*o->previous_i_beta+o->rl_input*(v->beta_v-o->previous_emf_beta);
        float residual=sqrtf((pa-ia)*(pa-ia)+(pb-ib)*(pb-ib));
        if(!finite_value(residual)){invalidate(o,true);return;}
        o->residual_filtered+=bound(o->dt*200.0f,0.0f,1.0f)*(residual-o->residual_filtered);
    } else {
        o->current_alpha=ia;o->current_beta=ib;
        if(c->observer==FOC_OBSERVER_FLUX_PLL) {
            o->flux_alpha=c->flux_linkage_wb*cosf(o->output.angle_rad)+c->inductance_h*ia;
            o->flux_beta=c->flux_linkage_wb*sinf(o->output.angle_rad)+c->inductance_h*ib;
        }
    }
    o->output.residual_a=o->residual_filtered;
    if(c->observer==FOC_OBSERVER_SMO_PLL) {
        float za,zb,g,ac,as,fa,fb;
        o->current_alpha=o->rl_decay*o->current_alpha+o->rl_input*(v->alpha_v-o->injection_alpha);
        o->current_beta=o->rl_decay*o->current_beta+o->rl_input*(v->beta_v-o->injection_beta);
        za=c->smo_gain_v*bound((o->current_alpha-ia)/c->smo_boundary_a,-1.0f,1.0f);
        zb=c->smo_gain_v*bound((o->current_beta-ib)/c->smo_boundary_a,-1.0f,1.0f);
        o->emf_alpha+=o->filter_alpha*(za-o->emf_alpha);
        o->emf_beta+=o->filter_alpha*(zb-o->emf_beta);
        /* Actual discrete transfer functions, rather than continuous atan
         * approximations, compensate injection and LPF phase at signed omega. */
        sincos_value(o,omega*o->dt,&sn,&cs);
        g=o->rl_input*c->smo_gain_v/c->smo_boundary_a;
        ac=(1.0f-(o->rl_decay-g)*cs)/g; as=(o->rl_decay-g)*sn/g;
        fa=ac*o->emf_alpha-as*o->emf_beta; fb=as*o->emf_alpha+ac*o->emf_beta;
        ac=(1.0f-(1.0f-o->filter_alpha)*cs)/o->filter_alpha;
        as=(1.0f-o->filter_alpha)*sn/o->filter_alpha;
        ea=ac*fa-as*fb; eb=as*fa+ac*fb;
        /* The model injection uses unfiltered z, not compensated EMF. */
        o->injection_alpha=za; o->injection_beta=zb;
        o->previous_emf_alpha=ea; o->previous_emf_beta=eb;
        /* Residual needs compensated physical EMF, kept separately below. */
        flux_mag=0.0f;
        ra=ea; rb=eb;
    } else {
        float eta_a,eta_b,ratio,correction;
        float old_ia=o->have_previous?o->previous_i_alpha:ia;
        float old_ib=o->have_previous?o->previous_i_beta:ib;
        o->flux_alpha+=o->dt*(v->alpha_v-0.5f*c->resistance_ohm*(ia+old_ia));
        o->flux_beta+=o->dt*(v->beta_v-0.5f*c->resistance_ohm*(ib+old_ib));
        eta_a=o->flux_alpha-c->inductance_h*ia; eta_b=o->flux_beta-c->inductance_h*ib;
        ratio=(eta_a*eta_a+eta_b*eta_b)/(c->flux_linkage_wb*c->flux_linkage_wb);
        correction=bound(c->flux_gain_per_s*(1.0f-ratio)*o->dt,-0.1f,0.1f);
        o->flux_alpha+=correction*eta_a; o->flux_beta+=correction*eta_b;
        ra=o->flux_alpha-c->inductance_h*ia; rb=o->flux_beta-c->inductance_h*ib;
        flux_mag=sqrtf(ra*ra+rb*rb);
        ea=-omega*rb; eb=omega*ra;
        o->emf_alpha=ea;o->emf_beta=eb;
        o->previous_emf_alpha=ea;o->previous_emf_beta=eb;
    }
    mag=sqrtf(ra*ra+rb*rb);
    if(c->observer==FOC_OBSERVER_SMO_PLL)
        flux_mag=mag/(fabsf(omega)>1.0f?fabsf(omega):1.0f);
    if(!finite_value(mag)||mag>10000.0f || !finite_value(flux_mag) ||
       fabsf(o->flux_alpha)>c->flux_linkage_wb*20.0f+c->inductance_h*fabsf(ia) ||
       fabsf(o->flux_beta)>c->flux_linkage_wb*20.0f+c->inductance_h*fabsf(ib)){
        invalidate(o,true);return;
    }
    /* Direction capture is from vector rotation only, never iq or encoder.
     * Flux and EMF have the same rotation sense. A continuous 20 ms and
     * 0.1 rad accumulated motion are required before selecting a sign. */
    if(o->have_vector && mag>0.000001f) {
        float cross=(o->previous_vector_alpha*rb-o->previous_vector_beta*ra)/mag;
        float rotation=bound(cross,-1.0f,1.0f);
        o->direction_motion+=rotation;o->direction_absolute_motion+=fabsf(rotation);
        o->direction_time+=o->dt;
        if(o->direction_time>=0.02f) {
            if(fabsf(o->direction_motion)>=0.1f &&
               fabsf(o->direction_motion)>=0.6f*o->direction_absolute_motion) {
                int8_t captured=o->direction_motion>0.0f?1:-1;
                if(!o->output.direction_valid || captured!=o->output.direction) {
                    o->seeded=false;
                    o->output.speed_rad_s=o->direction_motion/o->direction_time;
                    omega=o->output.speed_rad_s;
                }
                o->output.direction=captured;
                o->output.direction_valid=o->expected_direction==0 || captured==o->expected_direction;
            } else {o->output.direction_valid=false;o->valid_time=0.0f;}
            o->direction_motion=0.0f;o->direction_absolute_motion=0.0f;o->direction_time=0.0f;
        }
    }
    if(mag>0.000001f){
        o->previous_vector_alpha=ra/mag;o->previous_vector_beta=rb/mag;o->have_vector=true;
        ra/=mag;rb/=mag;
    }
    if(c->observer==FOC_OBSERVER_SMO_PLL) {
        float tmp=ra;
        int8_t direction=o->expected_direction?o->expected_direction:o->output.direction;
        /* e = direction*|e|*J rotor. */
        ra=rb*(float)direction;rb=-tmp*(float)direction;
        /* e represents interval-average angle, advance half an interval. */
        /* Valid operating increments are small; these Taylor terms have
         * <2e-8 error for |omega*dt/2| <= .1 rad. Larger acquisition values
         * use the port's fast sincos implementation. */
        if(fabsf(omega*o->dt)<=0.2f) {
            float h=omega*o->dt*0.5f,q=h*h;
            cs=1.0f-q*0.5f+q*q/24.0f;sn=h*(1.0f-q/6.0f+q*q/120.0f);
        } else sincos_value(o,omega*o->dt*0.5f,&sn,&cs);
        tmp=ra;ra=cs*tmp-sn*rb;rb=sn*tmp+cs*rb;
    }
    sincos_value(o,o->output.angle_rad,&sn,&cs);
    phase=-ra*sn+rb*cs;dot=ra*cs+rb*sn;
    if(!finite_value(phase)||!finite_value(dot)){invalidate(o,true);return;}
    /* A pi equilibrium must actively unlock; atan2 is used only once when
     * acquiring/reacquiring, never in the normal 20 kHz tracking path. */
    if(!o->seeded && o->output.direction_valid && mag>0.000001f){
        o->output.angle_rad=atan2f(rb,ra);o->seeded=true;phase=0.0f;dot=1.0f;
    }
    o->output.speed_rad_s=bound(omega+o->pll_ki*phase*o->dt,-100000.0f,100000.0f);
    o->output.angle_rad=wrap(o->output.angle_rad+(o->output.speed_rad_s+o->pll_kp*phase)*o->dt);
    o->output.phase_error_rad=phase_angle(phase);o->output.phase_dot=dot;
    o->output.flux_wb=flux_mag;
    o->output.bemf_v=c->observer==FOC_OBSERVER_SMO_PLL?mag:fabsf(o->output.speed_rad_s)*flux_mag;
    o->output.valid=o->output.direction_valid && o->seeded && dot>0.0f &&
      fabsf(o->output.phase_error_rad)<=c->maximum_phase_error_rad &&
      o->output.bemf_v>=c->minimum_bemf_v &&
      fabsf(flux_mag/c->flux_linkage_wb-1.0f)<=c->maximum_flux_relative_error &&
      o->output.residual_a<=c->maximum_residual_a &&
      o->output.direction*o->output.speed_rad_s>=c->minimum_speed_rad_s;
    if(o->output.valid)o->valid_time+=o->dt;else o->valid_time=0.0f;
    o->previous_i_alpha=ia;o->previous_i_beta=ib;o->have_previous=true;
}
