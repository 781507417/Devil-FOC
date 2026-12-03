#include "foc.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL %s:%d %s\n",__FILE__,__LINE__,#x); exit(1); } } while (0)
static foc_config_t configured(void) {
    foc_config_t c; foc_default_config(&c);
    c.feedback.source=FOC_FEEDBACK_SENSORLESS;
    c.feedback.resistance_ohm=0.5f;c.feedback.inductance_h=0.001f;c.feedback.flux_linkage_wb=0.01f;
    return c;
}
static float angle_error(float x) { while(x>FOC_PI)x-=FOC_TWO_PI;while(x<-FOC_PI)x+=FOC_TWO_PI;return x; }
static void test_estimator(int algo,int direction,float noise) {
    foc_config_t c=configured();foc_observer_t o;
    double sq=0.0,ss=0.0;unsigned k,good=0;float angle=1.3f;
    const float speed=300.0f*(float)direction,dt=0.00005f;
    c.feedback.observer=(foc_observer_algorithm_t)algo;
    CHECK(foc_config_valid(&c));
    CHECK(foc_observer_init(&o,&c.feedback,dt,0,0.0f));
    for(k=0;k<60000U;k++) {
        foc_applied_voltage_t v;
        float mid=angle+speed*dt*0.5f;
        angle=angle_error(angle+speed*dt);
        /* Independent constant-current terminal experiment: di/dt=0, v=Ri+e.
         * Reference angle is retained here and never fed to the estimator. */
        v.alpha_v=0.1f-0.01f*speed*sinf(mid);v.beta_v=-0.05f+0.01f*speed*cosf(mid);
        v.epoch=k;v.state=FOC_VOLTAGE_VALID;v.saturated=false;
        foc_observer_step(&o,0.2f+noise*sinf(k*2.414f),-0.1f+noise*cosf(k*1.9f),&v);
        if(k>=40000U) {
            float e=angle_error(o.output.angle_rad-angle);
            sq+=e*e;ss+=(o.output.speed_rad_s-speed)*(o.output.speed_rad_s-speed);
            if(o.output.valid)good++;
        }
    }
    printf("observer %d dir %d RMS %.6f speed %.4f%% valid %u/20000 residual %.5f\n",algo,direction,sqrt(sq/20000),100.0*sqrt(ss/20000)/300.0,good,o.output.residual_a);
    CHECK(good==20000U);CHECK(sqrt(sq/20000)<=0.10);CHECK(sqrt(ss/20000)/300.0<=0.05);
}
static void test_lifecycle(void) {
    foc_config_t c=configured();foc_sensorless_t s;foc_observer_output_t o={0};unsigned k;
    const float dt=c.current_period_s;
    foc_sensorless_begin(&s,1,true);
    CHECK(s.phase==FOC_SENSORLESS_CALIBRATE);
    for(k=0;k<100;k++)foc_sensorless_step(&s,&c.feedback,&o,dt,false,false,0,0,1);
    CHECK(s.phase==FOC_SENSORLESS_CALIBRATE);
    for(k=0;k<100000 && s.phase!=FOC_SENSORLESS_CLOSED;k++) {
        o.valid=true;o.direction_valid=true;o.direction=1;o.speed_rad_s=s.forced_speed_rad_s;
        o.angle_rad=s.forced_angle_rad;o.phase_dot=1;
        foc_sensorless_step(&s,&c.feedback,&o,dt,true,true,0,0,1);
        CHECK(fabsf(s.q_target_a)<=c.current_limit_a);
        CHECK(s.phase!=FOC_SENSORLESS_FAILED);
    }
    CHECK(s.phase==FOC_SENSORLESS_CLOSED && s.locked);
    /* A bad CLOSED sample must debounce, never resume open-loop. */
    o.valid=false;
    for(k=0;k<399;k++)foc_sensorless_step(&s,&c.feedback,&o,dt,true,true,0,0,1);
    CHECK(s.phase==FOC_SENSORLESS_CLOSED);
    for(k=0;k<3;k++)foc_sensorless_step(&s,&c.feedback,&o,dt,true,true,0,0,1);
    CHECK(s.phase==FOC_SENSORLESS_FAILED && s.reason==FOC_SENSORLESS_REASON_LOSS);
    foc_sensorless_begin(&s,-1,false);s.phase=FOC_SENSORLESS_BLEND;
    foc_sensorless_step(&s,&c.feedback,&o,dt,true,true,0,0,-1);
    CHECK(s.phase==FOC_SENSORLESS_FAILED && s.reason==FOC_SENSORLESS_REASON_BLEND);
}
static void pwm(void *p,float a,float b,float c){(void)p;(void)a;(void)b;(void)c;}
static bool enable(void *p,bool yes){*(bool*)p=yes;return true;}
static void test_timeout_classification(void) {
    foc_config_t c=configured();foc_sensorless_t s;foc_observer_output_t o={0};unsigned k;
    const float dt=c.current_period_s;
    /* Captured rotation sense opposing the request classifies DIRECTION. */
    foc_sensorless_begin(&s,1,false);
    o.valid=true;o.direction_valid=true;o.direction=-1;o.speed_rad_s=-100.0f;
    o.angle_rad=0.0f;o.phase_dot=1.0f;
    for(k=0;k<300000U && s.phase!=FOC_SENSORLESS_FAILED;k++)
        foc_sensorless_step(&s,&c.feedback,&o,dt,true,true,0,0,1);
    CHECK(s.phase==FOC_SENSORLESS_FAILED && s.reason==FOC_SENSORLESS_REASON_DIRECTION);
    CHECK(s.elapsed_s>c.feedback.startup_timeout_s-dt*2.0f);
    /* Correct sense but never above the minimum speed classifies SPEED. */
    foc_sensorless_begin(&s,1,false);
    o.direction=1;o.speed_rad_s=10.0f;
    for(k=0;k<300000U && s.phase!=FOC_SENSORLESS_FAILED;k++)
        foc_sensorless_step(&s,&c.feedback,&o,dt,true,true,0,0,1);
    CHECK(s.phase==FOC_SENSORLESS_FAILED && s.reason==FOC_SENSORLESS_REASON_SPEED);
    /* CALIBRATE never consumes the startup budget: a long calibration that
     * is still below its own sample bound must not time out here. */
    foc_sensorless_begin(&s,1,true);
    for(k=0;k<400000U;k++)foc_sensorless_step(&s,&c.feedback,&o,dt,false,false,0,0,1);
    CHECK(s.phase==FOC_SENSORLESS_CALIBRATE && s.elapsed_s==0.0f);
}
static void test_alignment_current_failure(void) {
    foc_config_t c=configured();foc_motor_t m;bool enabled=false;unsigned k;
    foc_port_t port={&enabled,pwm,enable,NULL};
    foc_sample_t sample={2048,2048,24.0f,false};
    foc_applied_voltage_t v={0,0,0,FOC_VOLTAGE_VALID,false};
    c.calibration_samples=4;c.current_loop.kp=3.0f;c.current_loop.ki=1500.0f;
    c.feedback.align_voltage_v=0.01f;c.feedback.align_time_s=0.05f;
    CHECK(foc_init(&m,&c,&port));
    CHECK(foc_config_valid(&c));
    CHECK(foc_start_sensorless(&m,FOC_MODE_SPEED,30,1,true));
    for(k=0;k<4U;k++)foc_step(&m,&sample);
    CHECK(m.current_calibrated && m.sensorless_active);
    for(k=0;k<2000U && m.state!=FOC_FAULTED;k++) {
        v.epoch=(uint32_t)k;foc_feed_applied_voltage(&m,&v);foc_step(&m,&sample);
    }
    /* A starved alignment loop must fail with ALIGNMENT, not a later
     * generic timeout, and the bridge must be off. */
    CHECK(m.state==FOC_FAULTED && (m.faults&FOC_FAULT_SENSORLESS));
    CHECK(m.sensorless.phase==FOC_SENSORLESS_FAILED);
    CHECK(m.sensorless.reason==FOC_SENSORLESS_REASON_ALIGNMENT);
    CHECK(!enabled);
}
static void test_alignment_current_window(void) {
    foc_config_t c=configured();foc_motor_t m;bool enabled=false;unsigned k;
    foc_port_t port={&enabled,pwm,enable,NULL};
    foc_sample_t sample={2028,2028,24.0f,false};
    foc_applied_voltage_t v={0,0,0,FOC_VOLTAGE_VALID,false};
    c.current_amp_per_count=0.01f;
    c.feedback.align_current_a=0.4f;
    c.feedback.align_time_s=0.06f;
    CHECK(foc_init(&m,&c,&port));
    m.current_calibrated=true;m.offset_b=m.offset_c=2048.0f;
    CHECK(foc_start_sensorless(&m,FOC_MODE_SPEED,30,1,false));
    for(k=0;k<1500U && m.sensorless.phase==FOC_SENSORLESS_ALIGN;k++) {
        if (m.sensorless.phase_time_s+3.0f*c.current_period_s>=c.feedback.align_time_s)
            sample.phase_b_adc=sample.phase_c_adc=2043U;
        v.epoch=(uint32_t)k;foc_feed_applied_voltage(&m,&v);foc_step(&m,&sample);
    }
    CHECK(m.state==FOC_RUNNING && m.sensorless.phase==FOC_SENSORLESS_IF && enabled);
    CHECK(sample.phase_b_adc==2043U && m.sensorless.align_current_samples>100U);
    foc_stop(&m);CHECK(!enabled);
}

static void test_start_and_guards(void) {
    foc_config_t c=configured();foc_motor_t m;bool enabled=false;unsigned k;
    foc_port_t port={&enabled,pwm,enable,NULL};
    foc_sample_t sample={2048,2048,24.0f,false};
    foc_applied_voltage_t v={0,0,1,FOC_VOLTAGE_WARMUP,false};
    c.calibration_samples=4;
    CHECK(foc_init(&m,&c,&port));
    CHECK(!foc_start_sensorless(&m,FOC_MODE_SPEED,30,1,false));CHECK(!enabled);
    CHECK(!foc_start_sensorless(&m,FOC_MODE_POSITION,30,1,true));CHECK(!enabled);
    CHECK(foc_start_sensorless(&m,FOC_MODE_SPEED,30,1,true));
    CHECK(!foc_start(&m));
    for(k=0;k<4;k++)foc_step(&m,&sample);
    CHECK(m.current_calibrated && m.sensorless_active && m.target==30);
    foc_feed_applied_voltage(&m,&v);foc_step(&m,&sample);
    CHECK(enabled && m.state==FOC_RUNNING);
    v.epoch=2U;v.state=FOC_VOLTAGE_VALID;
    foc_feed_applied_voltage(&m,&v);foc_step(&m,&sample);
    CHECK(m.sensorless.phase==FOC_SENSORLESS_ALIGN && !m.observer.have_previous);
    /* No feed/replayed interval must request bridge-off at next sample. */
    foc_step(&m,&sample);
    CHECK(!enabled && m.state==FOC_FAULTED && (m.faults&FOC_FAULT_SENSORLESS));
    CHECK(foc_clear_fault(&m));CHECK(foc_start_sensorless(&m,FOC_MODE_CURRENT,1,1,false));
    foc_stop(&m);CHECK(!m.sensorless_active && m.sensorless.phase==FOC_SENSORLESS_IDLE);
    CHECK(!enabled && m.target==0);
    m.current_calibrated=false;
    CHECK(foc_start_sensorless(&m,FOC_MODE_SPEED,30,1,true));
    foc_step(&m,&sample);CHECK(m.state==FOC_CALIBRATING);
    foc_stop(&m);
    for(k=0;k<10;k++)foc_step(&m,&sample);
    CHECK(m.state==FOC_STOPPED&&!m.current_calibrated&&!m.sensorless_active&&!enabled);
}
static void test_observer_rejects_unsafe_model_and_numeric(void) {
    foc_config_t c=configured();foc_observer_t o;foc_applied_voltage_t v={0,0,1,FOC_VOLTAGE_VALID,false};
    c.feedback.smo_boundary_a=0;
    CHECK(!foc_observer_init(&o,&c.feedback,c.current_period_s,1,0));
    c=configured();CHECK(foc_observer_init(&o,&c.feedback,c.current_period_s,1,0));
    foc_observer_step(&o,0,0,&v);
    foc_observer_step(&o,FLT_MAX,FLT_MAX,&v);
    CHECK(o.output.numeric_fault && !o.output.valid);
    CHECK(isfinite(o.output.residual_a) && isfinite(o.output.angle_rad));
    foc_observer_step(&o,0,0,&v);CHECK(!o.output.numeric_fault && !o.output.valid);
}
static void test_shadow_reversal_and_pi(int algo) {
    foc_config_t c=configured();foc_observer_t o;unsigned k,valid=0;float angle=0;
    c.feedback.observer=(foc_observer_algorithm_t)algo;
    CHECK(foc_observer_init(&o,&c.feedback,c.current_period_s,0,0));
    for(k=0;k<80000U;k++) {
        float speed=k<40000U?300.0f:-300.0f,mid=angle+speed*c.current_period_s*0.5f;
        foc_applied_voltage_t v={-0.01f*speed*sinf(mid),0.01f*speed*cosf(mid),k,FOC_VOLTAGE_VALID,false};
        angle=angle_error(angle+speed*c.current_period_s);
        foc_observer_step(&o,0,0,&v);
        if(k==42000U)CHECK(o.output.valid && fabsf(o.output.speed_rad_s+300.0f)<15.0f);
        if(k>=60000U && o.output.valid)valid++;
    }
    CHECK(valid==20000U && o.output.direction==-1);
    CHECK(fabsf(angle_error(o.output.angle_rad-angle))<0.1f);
    /* Correct cross-product sign alone must not certify a pi equilibrium. */
    o.output.angle_rad=angle_error(o.output.angle_rad+FOC_PI);
    {
        float mid=angle-300*c.current_period_s*0.5f;
        foc_applied_voltage_t v={3*sinf(mid),-3*cosf(mid),80000,FOC_VOLTAGE_VALID,false};
        foc_observer_step(&o,0,0,&v);CHECK(!o.output.valid && o.output.phase_dot<0);
    }
}
int main(void) {
    foc_config_t c;
    foc_default_config(&c);
    c.feedback.source=FOC_FEEDBACK_SENSORLESS;
    /* Missing per-phase motor model must never enable an observer/bridge. */
    CHECK(!foc_config_valid(&c));
    test_estimator(0,1,0);test_estimator(0,-1,0);test_estimator(1,1,0);test_estimator(1,-1,0);
    test_estimator(0,1,0.03f);test_estimator(1,-1,0.03f);
    test_lifecycle();
    test_timeout_classification();
    test_alignment_current_failure();
    test_alignment_current_window();
    test_start_and_guards();
    test_observer_rejects_unsafe_model_and_numeric();
    test_shadow_reversal_and_pi(0);test_shadow_reversal_and_pi(1);
    puts("sensorless config validation passed");
    return 0;
}
