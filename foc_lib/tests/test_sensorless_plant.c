/* Independent alpha-beta PMSM. Plant truth never enters production feedback.
 * Double precision midpoint integration at 10x control rate, not the observer's
 * discrete R-L equation. Torque is computed in the plant rotor frame. */
#include "foc.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#define CHECK(x) do { if(!(x)){fprintf(stderr,"FAIL plant line %d: %s\n",__LINE__,#x);exit(1);} }while(0)
typedef struct { double ia,ib,theta,omega; } physical_t;
typedef struct { physical_t x; double duty[3],bus,load;bool enabled; } plant_t;
static void pwm(void *ctx,float a,float b,float c){plant_t*p=ctx;p->duty[0]=a;p->duty[1]=b;p->duty[2]=c;}
static bool enabled(void *ctx,bool on){((plant_t*)ctx)->enabled=on;return true;}
static physical_t derivative(physical_t x,double va,double vb,double load) {
    physical_t d;
    double omega_e=7.0*x.omega;
    double iq=-x.ia*sin(x.theta)+x.ib*cos(x.theta);
    d.ia=(va-0.5*x.ia+0.01*omega_e*sin(x.theta))/0.001;
    d.ib=(vb-0.5*x.ib-0.01*omega_e*cos(x.theta))/0.001;
    d.omega=(0.105*iq-load-0.0006*x.omega)/0.0004;
    d.theta=omega_e;return d;
}
static void advance(plant_t *p,double dt,double va,double vb) {
    unsigned j;
    for(j=0;j<10;j++) {
        const double h=dt/10;physical_t a=derivative(p->x,va,vb,p->load),mid=p->x,b;
        mid.ia+=h*a.ia/2;mid.ib+=h*a.ib/2;mid.omega+=h*a.omega/2;mid.theta+=h*a.theta/2;
        b=derivative(mid,va,vb,p->load);
        p->x.ia+=h*b.ia;p->x.ib+=h*b.ib;p->x.omega+=h*b.omega;p->x.theta+=h*b.theta;
        p->x.theta=remainder(p->x.theta,6.28318530717958647692);
    }
}
static double error_angle(double a){return remainder(a,6.28318530717958647692);}
static int cmp(const void*a,const void*b){double x=*(const double*)a,y=*(const double*)b;return (x>y)-(x<y);}
static void scenario(int algo,int direction,int mode,int current_algo,int speed_algo,double initial,int variant) {
    plant_t p;foc_config_t c;foc_motor_t m;foc_port_t port;
    unsigned k,n=0;double sq=0,ss=0,errors[20000],peak_i=0,peak_v=0,max_jump=0,last_angle=0;
    bool was_closed=false;double first_closed=-1;unsigned bad_tick=0;bool saw_bad=false;
    memset(&p,0,sizeof(p));p.bus=24;p.load=direction*0.02;p.x.theta=initial;
    port.context=&p;port.set_pwm=pwm;port.set_enabled=enabled;port.sincos=NULL;
    foc_default_config(&c);
    c.adc_max_count=65535;c.current_amp_per_count=0.001f;c.current_limit_a=2;c.overcurrent_a=5;
    c.current_loop.kp=3;c.current_loop.ki=1500;
    c.current_loop.b0=1000;c.current_loop.wc=1500;c.current_loop.wo=4000;
    c.current_loop.k_switch=6;c.current_loop.phi=0.5f;
    if(current_algo==FOC_CTRL_SMC)c.current_loop.kp=6;
    c.current_loop.algo=(foc_ctrl_algo_t)current_algo;
    c.speed_loop.algo=(foc_ctrl_algo_t)speed_algo;
    c.speed_loop.kp=0.1f;c.speed_loop.ki=1.0f;
    c.speed_loop.b0=262.5f;c.speed_loop.wc=30;c.speed_loop.wo=100;
    c.speed_loop.k_switch=0.5f;c.speed_loop.phi=1;
    c.feedback.source=FOC_FEEDBACK_SENSORLESS;c.feedback.observer=(foc_observer_algorithm_t)algo;
    c.feedback.resistance_ohm=0.5f;c.feedback.inductance_h=0.001f;c.feedback.flux_linkage_wb=0.01f;
    c.feedback.if_current_a=0.6f;c.feedback.align_current_a=0.6f;
    c.feedback.maximum_residual_a=0.3f;
    c.feedback.maximum_if_angle_error_rad=1.5f;
    c.feedback.qualify_time_s=0.4f;
    c.feedback.align_time_s=1.5f;c.feedback.startup_timeout_s=8.0f;
    if(variant==1){c.feedback.resistance_ohm*=1.1f;c.feedback.inductance_h*=1.15f;c.feedback.flux_linkage_wb*=0.95f;}
    if(variant==2)c.current_amp_per_count=0.01f;
    if(variant==7)c.feedback.flux_linkage_wb=0.001f;
    if(variant==8){p.x.omega=0.2;p.load=direction*0.005;c.feedback.if_current_a=0.3f;}
    if(variant==30){c.speed_loop.kp=0;c.speed_loop.ki=0;c.speed_loop.k_switch=0;}
    CHECK(foc_init(&m,&c,&port));m.current_calibrated=true;m.offset_b=32768;m.offset_c=32768;
    CHECK(foc_start_sensorless(&m,(foc_mode_t)mode,(mode==FOC_MODE_SPEED?30.0f:0.45f)*direction,(int8_t)direction,false));
    for(k=0;k<((variant==7||variant==8||variant==9||variant==31)?180000U:120000U);k++) {
        foc_sample_t sample;foc_applied_voltage_t v;double va=0,vb=0,bphase,cphase,e;
        if(p.enabled){va=p.bus*(2*p.duty[0]-p.duty[1]-p.duty[2])/3;
            vb=p.bus*(p.duty[1]-p.duty[2])/sqrt(3.0);}
        if(variant==3 && k==70000U){p.bus=22;p.load=direction*0.024;}
        if(variant==4 && k>=80000U){p.x.omega=0.0;}
        if(variant==6)advance(&p,c.current_period_s,va-0.05*(p.x.ia>0?1:-1),vb-0.05*(p.x.ib>0?1:-1));
        else advance(&p,c.current_period_s,va,vb);
        if(variant==4 && k>=80000U)p.x.omega=0.0;
        bphase=-p.x.ia/2+sqrt(3.0)*p.x.ib/2;cphase=-p.x.ia/2-sqrt(3.0)*p.x.ib/2;
        CHECK(fabs(bphase)<30 && fabs(cphase)<30);
        if(variant==2){bphase+=0.003*sin(k*2.414)+0.003;cphase+=0.003*cos(k*1.9)-0.002;}
        sample.phase_b_adc=(uint16_t)lround(32768+bphase/c.current_amp_per_count);
        sample.phase_c_adc=(uint16_t)lround(32768+cphase/c.current_amp_per_count);
        sample.bus_voltage_v=(float)p.bus;sample.driver_fault=false;
        v.alpha_v=(float)va;v.beta_v=(float)vb;v.epoch=k;v.state=k<2?FOC_VOLTAGE_WARMUP:FOC_VOLTAGE_VALID;
        v.saturated=variant==31;
        foc_feed_applied_voltage(&m,&v);foc_step(&m,&sample);
        if(variant>=12&&variant<=16&&m.sensorless.phase==(foc_sensorless_phase_t)(variant-10)) {
            foc_feedback_status_t status;
            if(m.sensorless.phase==FOC_SENSORLESS_CLOSED) {
                float target=m.target;
                CHECK(!foc_set_speed(&m,-target));CHECK(m.target==target);
                CHECK(!foc_set_speed(&m,0.1f*direction));
                CHECK(!foc_set_position(&m,1.0f));CHECK(!foc_set_torque(&m,0.01f));
                CHECK(foc_set_speed(&m,0));
            } else foc_stop(&m);
            foc_get_feedback_status(&m,&status);
            CHECK(!p.enabled&&!status.locked&&!status.valid&&status.phase==FOC_SENSORLESS_IDLE);
            CHECK(m.target==0&&!m.sensorless_active&&m.state==FOC_STOPPED);
            sample.driver_fault=false;foc_step(&m,&sample);
            CHECK(!p.enabled&&m.state==FOC_STOPPED);
            printf("plant algo%d dir%d STOP phase%d no continuation\n",algo,direction,variant-10);return;
        }
        if(variant>=22&&variant<=26&&m.sensorless.phase==(foc_sensorless_phase_t)(variant-20)) {
            sample.driver_fault=true;v.epoch++;foc_feed_applied_voltage(&m,&v);foc_step(&m,&sample);
            CHECK(!p.enabled&&m.state==FOC_FAULTED&&(m.faults&FOC_FAULT_DRIVER));
            printf("plant algo%d dir%d hard fault phase%d one accepted sample\n",algo,direction,variant-20);return;
        }
        if(variant==4 && k>=80000U && !m.observer.output.valid && !saw_bad){bad_tick=k;saw_bad=true;}
        if(m.state==FOC_FAULTED && (variant==4 || variant==7 || variant==8 || variant==9 || variant==31)) {
            CHECK(!p.enabled);
            if(variant==4){CHECK(was_closed&&saw_bad);CHECK(k-bad_tick<=(unsigned)ceil(c.feedback.loss_time_s/c.current_period_s)+1U);}
            else {CHECK(!was_closed);CHECK(m.sensorless.reason==FOC_SENSORLESS_REASON_TIMEOUT||
                m.sensorless.reason==FOC_SENSORLESS_REASON_DIRECTION||m.sensorless.reason==FOC_SENSORLESS_REASON_SPEED);CHECK(k*c.current_period_s<=c.feedback.startup_timeout_s+c.current_period_s);}
            printf("plant variant%d algo%d dir%d safe refusal reason%d t%.4f false_lock0\n",variant,algo,direction,m.sensorless.reason,k*c.current_period_s);
            return;
        }
        if(m.state==FOC_FAULTED){fprintf(stderr,"scenario fail alg%d dir%d mode%d ctrl%d/%d t%.3f phase%d reason%d truew%.3f est%.3f err%.3f valid%d bemf%.3f flux%.4f residual%.4f\n",
            algo,direction,mode,current_algo,speed_algo,k*c.current_period_s,m.sensorless.phase,m.sensorless.reason,
            p.x.omega,m.observer.output.speed_rad_s,error_angle(m.observer.output.angle_rad-p.x.theta),m.observer.output.valid,
            m.observer.output.bemf_v,m.observer.output.flux_wb,m.observer.output.residual_a);
            fprintf(stderr,"quality iferror%.4f relspeed%.3f phase%.4f dot%.4f saturation%.4f forced%.4f\n",error_angle(m.observer.output.angle_rad-m.sensorless.forced_angle_rad),fabs(m.observer.output.speed_rad_s-m.sensorless.forced_speed_rad_s)/c.feedback.takeover_speed_rad_s,m.observer.output.phase_error_rad,m.observer.output.phase_dot,m.feedback_saturation_ratio,m.sensorless.forced_angle_rad);
            CHECK(m.state!=FOC_FAULTED);}
        if(fabs(p.x.ia)>peak_i)peak_i=fabs(p.x.ia);
        if(hypot(va,vb)>peak_v)peak_v=hypot(va,vb);
        if(k>0&&m.sensorless.phase>=FOC_SENSORLESS_BLEND){double jump=fabs(error_angle(m.telemetry.electrical_angle_rad-last_angle));if(jump>max_jump)max_jump=jump;}
        last_angle=m.telemetry.electrical_angle_rad;
        if(m.sensorless.phase==FOC_SENSORLESS_CLOSED){CHECK(variant!=31);if(m.observer.output.valid)CHECK(fabs(error_angle(m.observer.output.angle_rad-p.x.theta))<FOC_PI/2);if(!was_closed){first_closed=k*c.current_period_s;was_closed=true;}
            if(k>=100000U && n<20000U){CHECK(m.observer.output.valid);e=error_angle(m.observer.output.angle_rad-p.x.theta);errors[n]=fabs(e);sq+=e*e;
                e=(m.observer.output.speed_rad_s-7*p.x.omega)/(7*p.x.omega);ss+=e*e;n++;}}
    }
    if(!was_closed || n!=20000U)fprintf(stderr,"end notclosed alg%d dir%d var%d initial%.2f phase%d q%.3f forced%.2f speed%.2f true%.2f valid%d iferror%.3f\n",algo,direction,variant,initial,m.sensorless.phase,m.sensorless.qualified_s,m.sensorless.forced_speed_rad_s,m.observer.output.speed_rad_s,p.x.omega,m.observer.output.valid,error_angle(m.observer.output.angle_rad-m.sensorless.forced_angle_rad));
    CHECK(was_closed&&n==20000U);qsort(errors,n,sizeof(double),cmp);
    printf("plant variant%d algo%d dir%+d mode%d ctrl%d/%d initial%.2f lock%.3f RMS%.5f P95%.5f speed%.3f%% peakI%.3f peakV%.3f jump%.5f\n",
       variant,algo,direction,mode,current_algo,speed_algo,initial,first_closed,sqrt(sq/n),errors[19000],100*sqrt(ss/n),peak_i,peak_v,max_jump);
    CHECK(sqrt(sq/n)<=0.10&&errors[19000]<=0.20&&sqrt(ss/n)<=0.05);
    CHECK(peak_i<c.overcurrent_a&&peak_v<c.bus_max_v/sqrt(3.0));
}
int main(int argc,char **argv){
    int a,d,i,j;
    (void)argv;
    if(argc>3){scenario(0,1,FOC_MODE_SPEED,0,0,1,31);return 0;}
    if(argc>2){scenario(0,1,FOC_MODE_CURRENT,0,0,1,30);return 0;}
    if(argc==1)for(a=0;a<2;a++)for(d=-1;d<=1;d+=2)for(i=0;i<3;i++) {
        scenario(a,d,FOC_MODE_CURRENT,i,0,1.0,0);
        for(j=0;j<3;j++)scenario(a,d,FOC_MODE_SPEED,i,j,1.0,0);
    }
    for(a=0;a<2;a++)for(d=-1;d<=1;d+=2) {
        scenario(a,d,FOC_MODE_SPEED,0,0,-2.3,9);
        scenario(a,d,FOC_MODE_SPEED,0,0,0,1);
        scenario(a,d,FOC_MODE_SPEED,0,0,1,2);
        scenario(a,d,FOC_MODE_SPEED,0,0,1,3);
        scenario(a,d,FOC_MODE_SPEED,0,0,1,4);
        scenario(a,d,FOC_MODE_SPEED,0,0,1,6);
        scenario(a,d,FOC_MODE_SPEED,0,0,1,7);
        scenario(a,d,FOC_MODE_SPEED,0,0,2.3,8);
        scenario(a,d,FOC_MODE_CURRENT,0,0,1,30);
        scenario(a,d,FOC_MODE_SPEED,0,0,1,31);
        for(i=12;i<=16;i++)scenario(a,d,FOC_MODE_SPEED,0,0,1,i);
        for(i=22;i<=26;i++)scenario(a,d,FOC_MODE_SPEED,0,0,1,i);
    }
    return 0;
}
