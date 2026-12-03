/* Read-only production foc_step probe: a held rotor, no physical plant.
 * Encoder remains at 0 rad, 0 rad/s and ADC current remains zero. This tests
 * command generation/reset/integral paths only; q_target is not actual current.
 * No device APIs, source changes, inferred friction, or stability claims.
 */
#include "foc.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DT .00005f
#define SECONDS 12U
#define RATE 20000U

static void pwm(void *p,float a,float b,float c)
{ (void)p;(void)a;(void)b;(void)c; }
static bool enable(void *p,bool on)
{ (void)p;(void)on;return true; }
static void require(int ok,const char *message)
{ if(!ok){fprintf(stderr,"FAIL: %s\n",message);exit(1);} }
static void tick(foc_motor_t *m)
{
    foc_sample_t sample={2048U,2048U,12.0f,false};
    require(foc_update_encoder(m,0.0f,0.0f),"encoder update");
    foc_step(m,&sample);
    require(m->state==FOC_RUNNING && m->faults==0U,"running without fault");
}
static void prepare(foc_motor_t *m,unsigned tuned)
{
    foc_config_t c;
    foc_port_t port={NULL,pwm,enable,NULL};
    foc_default_config(&c);
    c.current_amp_per_count=.005f;
    c.current_filter_alpha=.2f;
    c.current_limit_a=1.0f;c.speed_limit_rad_s=5.0f;c.overcurrent_a=8.0f;
    c.current_loop.kp=.6f;c.current_loop.ki=25.0f;
    if(tuned){c.position_loop.kp=10.0f;c.speed_loop.kp=.4f;c.speed_loop.ki=2.0f;}
    require(foc_init(m,&c,&port),"fixture init");
    m->current_calibrated=true;m->aligned=true;
    m->offset_b=m->offset_c=2048.0f;
    require(foc_update_encoder(m,0.0f,0.0f),"initial encoder");
}
static void run(unsigned tuned,unsigned degrees,unsigned path)
{
    foc_motor_t m;
    const float target=(float)degrees*FOC_PI/180.0f;
    const unsigned checkpoints[]={0U,20U,2000U,10000U,20000U,40000U,100000U,200000U,239999U};
    const char *paths[]={"stop_start","repeat_target_100ms","running_position_step","speed_to_position","stop_restart"};
    double first=-1,threshold01=-1,threshold02=-1,max_error=0;
    unsigned n,cp=0,monotonic_fail=0;
    float prior=0,retained=0;
    prepare(&m,tuned);
    if(path==2U){
        require(foc_set_position(&m,0.0f)&&foc_start(&m),"initial position start");
        for(n=0;n<2000U;n++)tick(&m);
    }else if(path==3U){
        require(foc_set_speed(&m,0.1f)&&foc_start(&m),"initial speed start");
        for(n=0;n<10000U;n++)tick(&m);
        retained=m.speed_ctrl.integral;
    }else if(path==4U){
        require(foc_set_position(&m,target)&&foc_start(&m),"pre-stop position start");
        for(n=0;n<2000U;n++)tick(&m);
        require(m.speed_ctrl.integral>0.0f,"pre-stop integral");
        foc_stop(&m);
        require(m.speed_ctrl.integral==0.0f,"STOP clears integral");
        require(foc_update_encoder(&m,0.0f,0.0f),"restart encoder");
    }
    require(foc_set_position(&m,target),"position target");
    if(m.state==FOC_STOPPED)require(foc_start(&m),"start position");
    require(fabsf(m.speed_ctrl.integral-retained)<1e-6f,"mode switch retention");
    for(n=0;n<SECONDS*RATE;n++){
        float expected,error;
        if(path==1U && n%2000U==0U)require(foc_set_position(&m,target),"repeat target");
        tick(&m);
        if(n==0U)first=m.telemetry.q_target_a;
        if(threshold01<0 && m.telemetry.q_target_a>=.1f)threshold01=n*(double)DT;
        if(threshold02<0 && m.telemetry.q_target_a>=.2f)threshold02=n*(double)DT;
        if(m.telemetry.q_target_a+1e-7f<prior)monotonic_fail++;
        prior=m.telemetry.q_target_a;
        expected=retained + m.config.position_loop.kp*target*
            (m.config.speed_loop.kp+m.config.speed_loop.ki*.001f*(float)(n/20U+1U));
        if(expected<.9f){
            error=fabsf(expected-m.telemetry.q_target_a);
            if(error>max_error)max_error=error;
        }
        if(cp<sizeof(checkpoints)/sizeof(checkpoints[0]) && n==checkpoints[cp]){
            printf("sample,%s,%u,%s,%.8g,%.9g,%.9g\n",tuned?"measured":"default",degrees,paths[path],n*(double)DT,m.telemetry.q_target_a,m.speed_ctrl.integral);
            cp++;
        }
    }
    printf("summary,%s,%u,%s,%.9g,%.9g,%.9g,%.9g,%.9g,%u\n",tuned?"measured":"default",degrees,paths[path],first,threshold01,threshold02,retained,max_error,monotonic_fail);
    require(monotonic_fail==0U,"held-rotor target must not lose integral");
    require(max_error<.0002,"unsaturated cascade must match P-times-PI");
    require(threshold01>=0.0,"nonzero Ki must eventually exceed 0.1 A requested");
    foc_stop(&m);
    require(m.speed_ctrl.integral==0.0f && !m.output_enabled,"final STOP");
}
int main(void)
{
    unsigned tuned,d,path;
    const unsigned degrees[]={1U,3U,5U};
    puts("# sample,profile,step_deg,path,seconds,q_target_a,speed_integral_a");
    puts("# summary,profile,step_deg,path,first_q_target_a,reach_0.1_a_s,reach_0.2_a_s,initial_retained_integral_a,max_formula_error_a,nonmonotonic_ticks");
    for(tuned=0U;tuned<2U;tuned++)for(d=0U;d<3U;d++)for(path=0U;path<5U;path++)run(tuned,degrees[d],path);
    return 0;
}
