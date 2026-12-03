/* Focused offline cascade diagnosis, NOT a full physical motor simulation.
 * Real foc_step position/speed controllers drive a declared first-order Iq
 * actuator. PWM voltage is not the actuator input in this diagnostic. Encoder
 * feedback is ideal, current resolution is deliberately fine, and there is no
 * measurement noise, isolating static friction, integral growth and history.
 */
#include "foc.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DT .00005
#define PI2 6.2831853071795864769
#define DEG (PI2/360.)
#define CHECK(x) do{if(!(x)){fprintf(stderr,"fixture failure line %d: %s\n",__LINE__,#x);exit(2);}}while(0)
typedef struct {
    double angle,speed,iq,static_a,kinetic_a,accel,drag,actuator_fraction;
    unsigned stuck,enabled,breakaways;
} plant_t;
typedef struct {
    foc_motor_t m;plant_t p;foc_sample_t sample;
} fixture_t;

static void pwm(void *context,float a,float b,float c) {
    (void)context;CHECK(isfinite(a)&&isfinite(b)&&isfinite(c));
    CHECK(a>=0&&a<=1&&b>=0&&b<=1&&c>=0&&c<=1);
}
static bool enable(void *context,bool on) {((plant_t*)context)->enabled=on;return true;}
static double wrap(double a){return remainder(a,PI2);}
static void mechanical(plant_t *p) {
    double drive=p->iq,friction,a,next,stop_time;
    if(p->stuck||fabs(p->speed)<1e-10) {
        if(fabs(drive)<=p->static_a) {p->speed=0;p->stuck=1;return;}
        p->stuck=0;if(p->static_a>0)p->breakaways++;
        friction=copysign(p->kinetic_a,drive);
    } else friction=copysign(p->kinetic_a,p->speed);
    a=p->accel*(drive-friction)-p->drag*p->speed;
    next=p->speed+a*DT;
    if(p->speed*next<=0&&fabs(p->speed)>0&&fabs(drive)<=p->static_a) {
        /* Integrate only to the zero-speed crossing, then static friction holds. */
        stop_time=-p->speed/a;
        if(stop_time<0)stop_time=0;
        if(stop_time>DT)stop_time=DT;
        p->angle+=p->speed*stop_time+.5*a*stop_time*stop_time;
        p->speed=0;p->stuck=1;
    } else {
        p->angle+=p->speed*DT+.5*a*DT*DT;
        p->speed=next;
    }
}
static void model_invariants(void) {
    plant_t p;unsigned i;double angle;
    memset(&p,0,sizeof(p));p.stuck=1;p.static_a=.1;p.kinetic_a=.06;p.accel=600;p.drag=10;p.iq=.05;
    for(i=0;i<20000;i++)mechanical(&p);
    CHECK(p.angle==0&&p.speed==0&&p.stuck&&p.breakaways==0);
    p.iq=.2;for(i=0;i<100;i++)mechanical(&p);
    CHECK(p.angle>0&&p.speed>0&&!p.stuck&&p.breakaways==1);
    p.iq=0;for(i=0;i<20000;i++)mechanical(&p);
    CHECK(p.speed==0&&p.stuck);angle=p.angle;
    for(i=0;i<20000;i++)mechanical(&p);
    CHECK(p.angle==angle);
    p.iq=-.2;for(i=0;i<100;i++)mechanical(&p);
    CHECK(p.angle<angle&&p.speed<0&&!p.stuck&&p.breakaways==2);
}
static void init(fixture_t *f,int profile,double static_a) {
    foc_config_t c;foc_port_t port;
    memset(f,0,sizeof(*f));foc_default_config(&c);
    c.current_period_s=(float)DT;c.current_amp_per_count=.0001f;c.adc_max_count=65535;
    c.current_loop.algo=FOC_CTRL_PID;c.current_loop.kp=.6f;c.current_loop.ki=25;c.current_loop.kd=0;
    c.speed_loop.algo=FOC_CTRL_PID;c.speed_loop.kp=profile?.4f:.02f;c.speed_loop.ki=profile?2.f:.2f;c.speed_loop.kd=0;
    c.position_loop.algo=FOC_CTRL_PID;c.position_loop.kp=profile?10.f:5.f;c.position_loop.ki=0;c.position_loop.kd=0;
    c.current_filter_alpha=.2f;c.current_limit_a=1;c.overcurrent_a=2;c.speed_limit_rad_s=5;
    c.bus_min_v=8;c.bus_max_v=30;c.torque_constant_nm_per_a=0;c.pole_pairs=7;c.encoder_direction=1;
    f->p.angle=1.;f->p.static_a=static_a;f->p.kinetic_a=.6*static_a;
    f->p.accel=600;f->p.drag=10;f->p.stuck=1;f->p.actuator_fraction=1-exp(-DT/.001);
    port.context=&f->p;port.set_pwm=pwm;port.set_enabled=enable;port.sincos=NULL;
    CHECK(foc_init(&f->m,&c,&port));
    f->m.current_calibrated=true;f->m.aligned=true;f->m.offset_b=32768;f->m.offset_c=32768;f->m.electrical_offset_rad=0;
    f->sample.bus_voltage_v=12;f->sample.driver_fault=false;
    CHECK(foc_update_encoder(&f->m,(float)f->p.angle,0));
}
static void tick(fixture_t *f) {
    double theta,alpha,beta,b,c,command=f->p.enabled?f->m.telemetry.q_target_a:0;
    f->p.iq+=f->p.actuator_fraction*(command-f->p.iq);
    mechanical(&f->p);
    CHECK(isfinite(f->p.angle)&&isfinite(f->p.speed)&&isfinite(f->p.iq));
    CHECK(fabs(f->p.iq)<1.1&&fabs(f->p.speed)<30);
    theta=7*f->p.angle;
    alpha=-f->p.iq*sin(theta);beta=f->p.iq*cos(theta);
    b=-alpha/2+sqrt(3.)*beta/2;c=-alpha/2-sqrt(3.)*beta/2;
    f->sample.phase_b_adc=(uint16_t)lround(32768+b/.0001);
    f->sample.phase_c_adc=(uint16_t)lround(32768+c/.0001);
    CHECK(foc_update_encoder(&f->m,(float)f->p.angle,(float)f->p.speed));
    foc_step(&f->m,&f->sample);
    CHECK(f->m.faults==0);
}
static void start(fixture_t *f,double target) {
    CHECK(f->m.state==FOC_STOPPED);
    CHECK(foc_set_position(&f->m,(float)target));CHECK(foc_start(&f->m));
}
static void protection_invariants(void) {
    fixture_t f;unsigned i;
    init(&f,0,.1);start(&f,1.1);
    for(i=0;i<100;i++)tick(&f);
    foc_stop(&f.m);
    CHECK(!f.p.enabled&&f.m.state==FOC_STOPPED);
    CHECK(f.m.telemetry.duty_a==0&&f.m.telemetry.duty_b==0&&f.m.telemetry.duty_c==0);
    CHECK(f.m.speed_ctrl.integral==0&&f.m.position_ctrl.integral==0);
    start(&f,1.1);f.m.q_ctrl.integral=NAN;
    foc_step(&f.m,&f.sample);
    CHECK((f.m.faults&FOC_FAULT_NUMERIC)!=0&&!f.p.enabled);
    CHECK(f.m.telemetry.duty_a==0&&f.m.telemetry.duty_b==0&&f.m.telemetry.duty_c==0);
}
static double run_history(fixture_t *f,int history,int direction) {
    unsigned k;const unsigned two_seconds=40000U;
    if(history==0)return 0;
    start(f,1+direction*90*DEG);
    for(k=0;k<two_seconds;k++)tick(f);
    CHECK(foc_set_position(&f->m,1));
    for(k=0;k<two_seconds;k++)tick(f);
    if(history==2) {
        foc_stop(&f->m);
        for(k=0;k<40000;k++) {
            tick(f);
            if(k>=2000&&fabs(f->p.speed)<1e-4)break;
        }
        CHECK(fabs(f->p.speed)<1e-4);
        return (k+1)*DT;
    }
    return 0;
}
static void scenario(const char *name,int profile,int history,int direction,double degrees,double static_a,
                     double seconds,const char *directory,int trace_enabled) {
    fixture_t f;unsigned i,n,tail_n=0,limit_n=0,integral_limit_n=0,stuck_n=0,tail_stuck_n=0,breakaways0;FILE *trace=NULL;
    double anchor,target,first_motion=-1,first_release=-1,first_tol=-1,settled_at=-1;
    double consecutive_tol=0,tail_sum=0,tail_sq=0,peak_speed=0,peak_iq=0;
    double integral_before,integral_at_motion=0,integral_min,integral_max,history_error;
    double e_at_1=0,e_at_3=0,e_at_5=0,iq_initial,position_integral_final,final_error;
    double stopped_dwell,tail_min=1e30,tail_max=-1e30,tail_peak_speed=0;
    char path[2048];
    init(&f,profile,static_a);stopped_dwell=run_history(&f,history,direction);
    history_error=wrap(1-f.p.angle)/DEG;
    anchor=f.p.angle;target=anchor+direction*degrees*DEG;
    if(f.m.state==FOC_RUNNING)CHECK(foc_set_position(&f.m,(float)target));else start(&f,target);
    integral_before=f.m.speed_ctrl.integral;integral_min=integral_max=integral_before;
    iq_initial=f.p.iq;breakaways0=f.p.breakaways;
    if(trace_enabled) {
        CHECK(snprintf(path,sizeof(path),"%s/%s.csv",directory,name)>0);
        trace=fopen(path,"w");CHECK(trace!=NULL);
        fprintf(trace,"time_s,error_deg,position_deg,speed_rad_s,iq_target_a,iq_actual_a,speed_integral_a,stuck\n");
    }
    n=(unsigned)lround(seconds/DT);
    for(i=0;i<n;i++) {
        double time=(i+1)*DT,error;
        tick(&f);error=wrap(target-f.p.angle)/DEG;
        if(first_release<0&&f.p.breakaways>breakaways0)first_release=time;
        if(first_motion<0&&fabs(f.p.angle-anchor)>=.05*DEG) {
            first_motion=time;integral_at_motion=f.m.speed_ctrl.integral;
        }
        if(fabs(error)<=.1) {
            if(first_tol<0)first_tol=time;
            consecutive_tol+=DT;
            if(consecutive_tol>=.2&&settled_at<0)settled_at=time-.2;
        } else {consecutive_tol=0;settled_at=-1;}
        if(fabs(f.m.telemetry.q_target_a)>=.999)limit_n++;
        if(fabs(f.m.speed_ctrl.integral)>=.999)integral_limit_n++;
        if(f.p.stuck)stuck_n++;
        if(fabs(f.p.speed)>peak_speed)peak_speed=fabs(f.p.speed);
        if(fabs(f.p.iq)>peak_iq)peak_iq=fabs(f.p.iq);
        if(f.m.speed_ctrl.integral<integral_min)integral_min=f.m.speed_ctrl.integral;
        if(f.m.speed_ctrl.integral>integral_max)integral_max=f.m.speed_ctrl.integral;
        if(i==19999)e_at_1=error;
        if(i==59999)e_at_3=error;
        if(i==99999)e_at_5=error;
        if(i>=n-20000) {
            tail_sum+=error;tail_sq+=error*error;tail_n++;
            if(error<tail_min)tail_min=error;
            if(error>tail_max)tail_max=error;
            if(f.p.stuck)tail_stuck_n++;
            if(fabs(f.p.speed)>tail_peak_speed)tail_peak_speed=fabs(f.p.speed);
        }
        if(trace&&i%100==0)fprintf(trace,"%.6g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%u\n",time,error,
            (f.p.angle-anchor)/DEG,f.p.speed,f.m.telemetry.q_target_a,f.p.iq,f.m.speed_ctrl.integral,f.p.stuck);
    }
    if(trace)fclose(trace);
    final_error=wrap(target-f.p.angle)/DEG;position_integral_final=f.m.position_ctrl.integral;
    printf("{\"case\":\"%s\",\"profile\":%d,\"history\":%d,\"direction\":%d,\"step_deg\":%.6g,\"static_a\":%.6g,\"seconds\":%.6g,\"first_release_s\":%.9g,\"first_motion_005deg_s\":%.9g,\"first_within_01deg_s\":%.9g,\"settled_final_01deg_s\":%.9g,\"error_at_1_3_5s_deg\":[%.9g,%.9g,%.9g],\"final_error_deg\":%.9g,\"tail_mean_deg\":%.9g,\"tail_rmse_deg\":%.9g,\"speed_integral_before_a\":%.9g,\"speed_integral_at_motion_a\":%.9g,\"speed_integral_final_a\":%.9g,\"speed_integral_range_a\":[%.9g,%.9g],\"position_integral_final\":%.9g,\"iq_before_a\":%.9g,\"peak_iq_a\":%.9g,\"peak_speed_rad_s\":%.9g,\"current_limit_fraction\":%.9g,\"stuck_fraction\":%.9g,\"breakaways\":%u,\"history_error_deg\":%.9g",
       name,profile,history,direction,degrees,static_a,seconds,first_release,first_motion,first_tol,settled_at,
       e_at_1,e_at_3,e_at_5,final_error,tail_sum/(tail_n?tail_n:1),sqrt(tail_sq/(tail_n?tail_n:1)),
       integral_before,integral_at_motion,f.m.speed_ctrl.integral,integral_min,integral_max,position_integral_final,
       iq_initial,peak_iq,peak_speed,(double)limit_n/n,(double)stuck_n/n,f.p.breakaways-breakaways0,history_error);
    printf(",\"final_speed_rad_s\":%.9g,\"final_iq_a\":%.9g,\"tail_error_range_deg\":[%.9g,%.9g],\"tail_peak_speed_rad_s\":%.9g,\"tail_stuck_fraction\":%.9g,\"speed_integral_limit_fraction\":%.9g,\"stopped_dwell_s\":%.9g}",
        f.p.speed,f.p.iq,tail_min,tail_max,tail_peak_speed,(double)tail_stuck_n/tail_n,
        (double)integral_limit_n/n,stopped_dwell);
    foc_stop(&f.m);CHECK(!f.p.enabled&&f.m.telemetry.duty_a==0&&f.m.telemetry.duty_b==0&&f.m.telemetry.duty_c==0);
    CHECK(f.m.speed_ctrl.integral==0&&f.m.position_ctrl.integral==0);
    puts("");fflush(stdout);
}
int main(int argc,char **argv) {
    char line[1024],name[200];int profile,history,direction,trace;double degrees,static_a,seconds;unsigned count=0;
    CHECK(argc==2);model_invariants();protection_invariants();
    while(fgets(line,sizeof(line),stdin)) {
        if(line[0]=='#')continue;
        CHECK(sscanf(line,"%199s %d %d %d %lf %lf %lf %d",name,&profile,&history,&direction,&degrees,&static_a,&seconds,&trace)==8);
        CHECK((profile==0||profile==1)&&history>=0&&history<=2&&(direction==1||direction==-1));
        CHECK(degrees>0&&degrees<=5&&static_a>=0&&static_a<=.200001&&seconds>=5&&seconds<=12);
        scenario(name,profile,history,direction,degrees,static_a,seconds,argv[1],trace);count++;
    }
    return count?0:1;
}
