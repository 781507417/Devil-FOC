#include "motor_tuning.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846f
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)

/* Plant fixture: instantaneous open-D tracking; closed-loop slew limited at
   1rad/s, steady error/current depend on actual offset error. This exercises
   the production trajectory and timing, not a stability model of real gains. */
typedef struct {
    motor_tuning_t engine;
    motor_tuning_input_t in;
    int direction;
    float pp;
    float offset, raw_continuous, optimum_delta;
    bool frozen, no_follow, bad_return, no_converge, bad_verify, jitter;
    bool variable_cadence;
    unsigned sample_divider, ticks, next_sample_tick, cadence_index;
} plant_t;
static float wrap(float a) { a = fmodf(a, 2.0f * PI); return a < 0 ? a + 2.0f * PI : a; }
static float diff(float a, float b) { float d = wrap(a-b); return d > PI ? d-2*PI : d; }
static motor_tuning_config_t config(void)
{
    motor_tuning_config_t c;
    memset(&c, 0, sizeof(c));
    c.original_pole_pairs=5; c.original_direction=1; c.original_offset_rad=2;
    c.original_offset_valid=true; c.align_current_a=.8f; c.align_voltage_v=2;
    c.current_limit_a=2; c.current_trip_a=3; c.speed_limit_rad_s=10;
    c.bus_min_v=6; c.bus_max_v=30; c.modulation_voltage_v=10;
    c.encoder_timeout_us=10000;
    return c;
}
static void init(plant_t *p, int direction)
{
    motor_tuning_config_t c=config();
    memset(p,0,sizeof(*p)); p->direction=direction; p->pp=7; p->offset=.4f;
    p->sample_divider=1; p->raw_continuous=(float)direction*p->offset/7;
    p->in.raw_angle_rad=wrap(p->raw_continuous); p->in.bus_voltage_v=12;
    p->in.adc_valid=true; p->in.host_lease_ok=true; p->in.tracking_valid=true;
    p->in.encoder_fresh=true; p->in.dt_s=.001f;
    CHECK(motor_tuning_start(&p->engine,&c,&p->in));
}
static void tick(plant_t *p)
{
    const motor_tuning_output_t *o=motor_tuning_get_output(&p->engine);
    float previous=p->raw_continuous, current=.1f;
    if (!p->frozen && !p->no_follow && o->mode==MOTOR_TUNING_OPEN_D) {
        float electrical=(float)p->direction*p->raw_continuous*(float)p->pp-p->offset;
        p->raw_continuous += (float)p->direction*diff(o->d_angle_rad,electrical)/(float)p->pp;
    } else if (!p->frozen && o->mode==MOTOR_TUNING_CLOSED_POSITION) {
        float error_offset=diff(o->offset_rad,p->offset+p->optimum_delta);
        float pos=(float)p->direction*p->raw_continuous;
        float desired=o->position_target_rad;
        bool returning=p->engine.status.segment==1 || p->engine.status.segment==3;
        if ((p->bad_return && returning) || (!returning &&
            (p->no_converge || (p->bad_verify && p->engine.status.phase==MOTOR_TUNING_VERIFY)))) desired += .04f;
        else desired += .005f*fabsf(error_offset);
        pos += fmaxf(-.001f,fminf(.001f,diff(desired,pos)));
        p->raw_continuous=(float)p->direction*pos;
        current=.15f+fabsf(error_offset);
    }
    if (p->jitter) p->raw_continuous += p->ticks%2 ? .001f : -.001f;
    p->in.now_us+=1000; p->ticks++;
    p->in.encoder_fresh=p->ticks % p->sample_divider==0;
    if (p->variable_cadence) {
        static const unsigned intervals[]={2U,4U,1U,3U,8U,2U,10U,4U};
        p->in.encoder_fresh=p->ticks>=p->next_sample_tick;
        if(p->in.encoder_fresh) {
            p->next_sample_tick=p->ticks+intervals[p->cadence_index%8U];
            ++p->cadence_index;
        }
    }
    if (p->in.encoder_fresh) {
        p->in.encoder_sample_us=p->in.now_us;
        p->in.raw_angle_rad=wrap(p->raw_continuous);
        p->in.raw_speed_rad_s=(p->raw_continuous-previous)*1000;
    }
    p->in.phase_current_a[0]=current; p->in.phase_current_a[1]=-current;
    motor_tuning_step(&p->engine,&p->in);
}
static void run(plant_t *p)
{
    unsigned i;
    for(i=0;i<121000 && p->engine.status.state==MOTOR_TUNING_RUNNING;i++) tick(p);
    CHECK(p->engine.status.state!=MOTOR_TUNING_RUNNING);
}
/* Catches unsigned displacement, q/d confusion, committing last scanned angle,
   skipped verification and scoring only current without bidirectional tracking. */
static void success_both_directions_and_selected_best(void)
{
    int d;
    for(d=-1;d<=1;d+=2) {
        plant_t p; init(&p,d); p.optimum_delta=.1f; run(&p);
        CHECK(p.engine.status.state==MOTOR_TUNING_COMMIT_READY);
        CHECK(p.engine.result.pole_pairs==7); CHECK(p.engine.result.direction==d);
        CHECK(fabsf(diff(p.engine.result.identified_offset_rad,.4f))<.002f);
        CHECK(p.engine.result.best_index==4);
        CHECK(fabsf(diff(p.engine.result.best_offset_rad,.5f))<.002f);
        CHECK(p.engine.result.verification.valid);
        CHECK(p.engine.result.verification.positive_return.steady_samples>=80);
        CHECK(p.engine.result.verification.negative_return.elapsed_s>=.1f);
        CHECK(p.engine.output.mode==MOTOR_TUNING_DISABLED);
        CHECK(p.engine.output.offset_rad==p.engine.result.best_offset_rad);
    }
}
static void failures_disable_outputs(void)
{
    plant_t p; init(&p,1); p.no_follow=true; run(&p);
    CHECK(p.engine.status.reason==MOTOR_TUNING_NO_FOLLOW);
    init(&p,1); p.frozen=true; p.in.encoder_fresh=false;
    p.sample_divider=1000; run(&p);
    CHECK(p.engine.status.reason==MOTOR_TUNING_STALE);
    init(&p,1); tick(&p); p.in.now_us+=1000; p.in.encoder_sample_us=500;
    p.in.encoder_fresh=true; motor_tuning_step(&p.engine,&p.in);
    CHECK(p.engine.status.reason==MOTOR_TUNING_STALE);
    init(&p,1); p.sample_divider=11; run(&p);
    CHECK(p.engine.status.reason==MOTOR_TUNING_STALE);
    init(&p,1); p.optimum_delta=.3f; run(&p);
    CHECK(p.engine.status.reason==MOTOR_TUNING_RANGE);
    init(&p,1); p.bad_return=true; run(&p);
    CHECK(p.engine.status.reason==MOTOR_TUNING_RETURN_FAILED);
    init(&p,1); p.no_converge=true; run(&p);
    CHECK(p.engine.status.reason==MOTOR_TUNING_NO_CANDIDATE);
    init(&p,1); p.bad_verify=true; run(&p);
    CHECK(p.engine.status.reason==MOTOR_TUNING_VERIFY_FAILED);
    init(&p,1); p.pp=7.4f; run(&p);
    CHECK(p.engine.status.reason==MOTOR_TUNING_UNCERTAIN_PP);
    /* ±0.001 rad（≈2.6 LSB）量化抖动在8ms抽取后必须容忍：
       旧逐拍差分把它算成反向运动，会在真实跟随良好的电机上误报 NO_FOLLOW。 */
    init(&p,1); p.jitter=true; run(&p);
    CHECK(p.engine.status.state==MOTOR_TUNING_COMMIT_READY);
    CHECK(p.engine.result.pole_pairs==7);
    /* 但"转子不动 + 同样的抖动"仍必须拒绝：净行程不足，不能靠噪声冒充跟随。 */
    init(&p,1); p.no_follow=true; p.jitter=true; run(&p);
    CHECK(p.engine.status.reason==MOTOR_TUNING_NO_FOLLOW);
    CHECK(p.engine.output.mode==MOTOR_TUNING_DISABLED);
}
static void boundary_preconditions_travel_and_clock_wrap(void)
{
    plant_t p; motor_tuning_config_t c=config();
    init(&p,1); c.motor=1;
    CHECK(!motor_tuning_start(&p.engine,&c,&p.in));
    CHECK(p.engine.output.mode==MOTOR_TUNING_DISABLED);
    init(&p,1); p.in.adc_valid=false; tick(&p);
    CHECK(p.engine.status.reason==MOTOR_TUNING_PRECONDITION);
    init(&p,1); p.in.bus_voltage_v=NAN; tick(&p);
    CHECK(p.engine.status.reason==MOTOR_TUNING_PRECONDITION);
    init(&p,1);
    while(p.engine.status.phase!=MOTOR_TUNING_FINE_SCAN) tick(&p);
    p.in.now_us+=1000; p.in.encoder_sample_us=p.in.now_us;
    p.in.encoder_fresh=true; p.in.raw_angle_rad+=.62f;
    motor_tuning_step(&p.engine,&p.in);
    CHECK(p.engine.status.reason==MOTOR_TUNING_TRAVEL);
    init(&p,-1); c=config(); c.identify_only=true;
    p.in.now_us=0xFFFF0000U; p.in.encoder_sample_us=p.in.now_us;
    CHECK(motor_tuning_start(&p.engine,&c,&p.in)); run(&p);
    CHECK(p.engine.status.state==MOTOR_TUNING_COMMIT_READY);
    CHECK(p.engine.status.elapsed_ms>4400U && p.engine.status.elapsed_ms<4600U);
    init(&p,1); run(&p);
    CHECK(p.engine.result.best_index==0 && p.engine.status.state==MOTOR_TUNING_COMMIT_READY);
    /* Fractional feedback ratio models a small systematic tracking error.
       After 1 electrical turn raw=(2*pi+.4)/7.02. Accepted integer 7 gives
       offset .380960; using the floating estimate would incorrectly give .4.
       (Rotation amount follows ROTATE_US*ROTATE_REV_PER_S in motor_tuning.c;
       slower identification rotation was required because cogging motors
       cannot follow 1 electrical rev/s and report NO_FOLLOW.) */
    init(&p,1); p.pp=7.02f; c=config(); c.identify_only=true;
    CHECK(motor_tuning_start(&p.engine,&c,&p.in)); run(&p);
    CHECK(p.engine.status.state==MOTOR_TUNING_COMMIT_READY);
    CHECK(fabsf(p.engine.result.best_offset_rad-.380960f)<.002f);
}
/* Fixed physical windows are independent of encoder update frequency;
   replayed timestamps still never count as new measurements. */
static void fixed_windows_and_no_replayed_samples(void)
{
    plant_t p;
    init(&p,1);
    while(p.engine.status.phase!=MOTOR_TUNING_FINE_SCAN) tick(&p);
    p.sample_divider=4;
    run(&p);
    CHECK(p.engine.status.state==MOTOR_TUNING_COMMIT_READY);
    CHECK(p.engine.result.verification.positive.elapsed_s>=.1f);
    init(&p,1);
    while(p.engine.status.phase!=MOTOR_TUNING_OFFSET_HOLD) tick(&p);
    p.sample_divider=4; run(&p);
    CHECK(p.engine.status.state==MOTOR_TUNING_COMMIT_READY);
    init(&p,1);
    { unsigned k; for(k=0;k<11;k++) {
        p.in.now_us+=1000; p.in.encoder_fresh=true;
        motor_tuning_step(&p.engine,&p.in);
    } }
    CHECK(p.engine.status.reason==MOTOR_TUNING_STALE);
    init(&p,1); p.in.now_us+=11000;
    motor_tuning_step(&p.engine,&p.in);
    CHECK(p.engine.status.reason==MOTOR_TUNING_TIMEOUT);
}
static void encoder_cadence_and_progress(void)
{
    const unsigned periods[]={1U,2U,4U,10U};
    unsigned k;
    int d;
    for(d=-1;d<=1;d+=2) for(k=0U;k<4U;++k) {
        plant_t p;
        uint8_t progress=0U;
        bool advanced_identify=false, visited_hold=false, visited_scan=false, visited_verify=false;
        init(&p,d);p.sample_divider=periods[k];
        while(p.engine.status.state==MOTOR_TUNING_RUNNING) {
            tick(&p);
            CHECK(p.engine.status.progress_pct>=progress && p.engine.status.progress_pct<=95U);
            progress=p.engine.status.progress_pct;
            if(p.engine.status.phase==MOTOR_TUNING_IDENTIFY && progress>10U) advanced_identify=true;
            if(p.engine.status.phase==MOTOR_TUNING_OFFSET_HOLD) { visited_hold=true; CHECK(progress>=18U); }
            if(p.engine.status.phase==MOTOR_TUNING_FINE_SCAN) { visited_scan=true; CHECK(progress>=20U); }
            if(p.engine.status.phase==MOTOR_TUNING_VERIFY) { visited_verify=true; CHECK(progress>=80U); }
        }
        CHECK(p.engine.status.state==MOTOR_TUNING_COMMIT_READY && progress==95U);
        CHECK(advanced_identify && visited_hold && visited_scan && visited_verify);
        CHECK(p.engine.result.pole_pairs==7U && p.engine.result.direction==d);
        /* The net displacement and elapsed interval must share endpoints;
           8 fresh samples at10ms must not add uncounted pre-window motion. */
        CHECK(fabsf(p.engine.result.estimated_pole_pairs-7.0f)<.002f);
        CHECK(p.engine.result.verification.positive.steady_samples>=8U);
    }
    for(d=-1;d<=1;d+=2) {
        plant_t p;init(&p,d);p.variable_cadence=true;run(&p);
        CHECK(p.engine.status.state==MOTOR_TUNING_COMMIT_READY);
        CHECK(fabsf(p.engine.result.estimated_pole_pairs-7.0f)<.002f);
        init(&p,d);p.variable_cadence=true;p.jitter=true;run(&p);
        CHECK(p.engine.status.state==MOTOR_TUNING_COMMIT_READY);
        CHECK(p.engine.result.pole_pairs==7U && p.engine.result.direction==d);
        init(&p,d);p.variable_cadence=true;p.no_follow=true;p.jitter=true;run(&p);
        CHECK(p.engine.status.reason==MOTOR_TUNING_NO_FOLLOW);
    }
    {
        plant_t p;motor_tuning_config_t c=config();
        init(&p,1);c.encoder_timeout_us=5000U;
        CHECK(motor_tuning_start(&p.engine,&c,&p.in));
        p.sample_divider=10;run(&p);
        CHECK(p.engine.status.reason==MOTOR_TUNING_STALE && p.engine.status.elapsed_ms<=6U);
    }
    {
        plant_t p;uint8_t progress;
        init(&p,1);while(p.in.now_us<1500000U) tick(&p);
        progress=p.engine.status.progress_pct;p.in.fault=true;tick(&p);
        CHECK(p.engine.status.state==MOTOR_TUNING_FAILED);
        CHECK(p.engine.status.progress_pct==progress && progress>10U && progress<95U);
    }
    {
        plant_t p;motor_tuning_config_t c=config();
        init(&p,-1);p.sample_divider=10U;c.identify_only=true;
        p.in.now_us=0xffff0000U;p.in.encoder_sample_us=p.in.now_us;
        CHECK(motor_tuning_start(&p.engine,&c,&p.in));run(&p);
        CHECK(p.engine.status.state==MOTOR_TUNING_COMMIT_READY && p.engine.status.progress_pct==95U);
        CHECK(p.engine.result.pole_pairs==7U && p.engine.result.direction==-1);
        CHECK(fabsf(p.engine.result.estimated_pole_pairs-7.0f)<.002f);
    }
}
static void duplicate_encoder_events_do_not_complete_windows(void)
{
    unsigned phase;
    for(phase=MOTOR_TUNING_OFFSET_HOLD;phase<=MOTOR_TUNING_FINE_SCAN;++phase) {
        plant_t p;unsigned k;uint32_t samples;
        init(&p,1);
        while(p.engine.status.phase!=(motor_tuning_phase_t)phase ||
            !(phase==MOTOR_TUNING_OFFSET_HOLD?p.engine.hold_active:p.engine.stable_active)) tick(&p);
        samples=phase==MOTOR_TUNING_OFFSET_HOLD?p.engine.hold_samples:p.engine.stable_samples;
        for(k=0U;k<9U;++k) {
            p.in.now_us+=1000U;p.in.encoder_fresh=true;
            motor_tuning_step(&p.engine,&p.in);
            CHECK(p.engine.status.state==MOTOR_TUNING_RUNNING);
            CHECK((phase==MOTOR_TUNING_OFFSET_HOLD?p.engine.hold_samples:p.engine.stable_samples)==samples);
        }
        p.in.now_us+=2000U;motor_tuning_step(&p.engine,&p.in);
        CHECK(p.engine.status.reason==MOTOR_TUNING_STALE);
    }
}
static void cancel_each_phase_and_hardware_limits(void)
{
    motor_tuning_phase_t phase;
    for(phase=MOTOR_TUNING_IDENTIFY;phase<=MOTOR_TUNING_VERIFY;phase++) {
        plant_t p; init(&p,1);
        while(p.engine.status.state==MOTOR_TUNING_RUNNING && p.engine.status.phase!=phase) tick(&p);
        CHECK(p.engine.status.phase==phase);
        motor_tuning_cancel(&p.engine,MOTOR_TUNING_USER_CANCEL);
        CHECK(p.engine.status.state==MOTOR_TUNING_CANCELLED);
        CHECK(p.engine.output.mode==MOTOR_TUNING_DISABLED);
    }
    { plant_t p; init(&p,1); p.in.fault=true; tick(&p);
      CHECK(p.engine.status.reason==MOTOR_TUNING_HARDWARE_FAULT); }
    { plant_t p; init(&p,1); p.in.host_lease_ok=false; tick(&p);
      CHECK(p.engine.status.reason==MOTOR_TUNING_HOST_TIMEOUT); }
    { plant_t p; init(&p,1); p.in.raw_speed_rad_s=25;
      motor_tuning_step(&p.engine,&p.in); CHECK(p.engine.status.reason==MOTOR_TUNING_OVERSPEED); }
    { plant_t p; init(&p,1); p.in.phase_current_a[0]=4;
      motor_tuning_step(&p.engine,&p.in); CHECK(p.engine.status.reason==MOTOR_TUNING_OVERCURRENT); }
}
int main(void)
{
    { plant_t p; motor_tuning_config_t c=config(); init(&p,-1); c.identify_only=true;
      CHECK(motor_tuning_start(&p.engine,&c,&p.in)); run(&p);
      CHECK(p.engine.status.state==MOTOR_TUNING_COMMIT_READY);
      CHECK(p.engine.result.direction==-1 && p.engine.result.pole_pairs==7);
      CHECK(p.engine.result.best_index==255U);
      CHECK(fabsf(diff(p.engine.result.best_offset_rad,.4f))<.002f); }
    success_both_directions_and_selected_best(); failures_disable_outputs();
    fixed_windows_and_no_replayed_samples();
    encoder_cadence_and_progress();
    duplicate_encoder_events_do_not_complete_windows();
    boundary_preconditions_travel_and_clock_wrap();
    cancel_each_phase_and_hardware_limits(); puts("tuning tests passed"); return 0;
}
