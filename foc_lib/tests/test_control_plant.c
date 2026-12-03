/* Offline robustness experiment, not motor parameter identification.
 * Production foc_step -> SVPWM -> quantized delayed duty -> independent
 * alpha/beta R-L plant. Mechanical gain is acceleration/A, never a claimed Kt/J.
 * Input/output are text rows/JSON lines; no hardware or operating-system APIs.
 * See tools/control_plant_sweep.py for the fixed input schema and scenarios.
 */
#include "foc.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DT 0.00005
#define PI2 6.2831853071795864769
#define ROOT3 1.7320508075688772935
#define N_FIELDS 41
typedef struct {
    double ia, ib, angle, speed, duty[3], history[4][3], active[3];
    double r, l, accel, drag, load, cog, ke, noise_scale, noise_b, noise_c;
    double encoder_previous, encoder_speed;
    double peak_current, peak_speed;
    unsigned delay, encoder_ticks, noise_ticks;
    uint32_t rng;
    int enabled, locked_rotor, numeric_bad;
} plant_t;
typedef struct {
    unsigned n, tail_n[2], current_limited, circle_limited, envelope_limited, tail_current_limited[2],tail_circle_limited[2],tail_envelope_limited[2];
    double err2, tail_err2[2], tail_err[2], last_error, peak_current, peak_speed;
    double current_error2, measured_current_error2;
} metric_t;

static double maximum(double a,double b) {return a>b?a:b;}
static double wrap(double x) {return remainder(x,PI2);}
static double noise(plant_t *p) {
    double sum=0;unsigned i;
    /* Twelve independent uniform draws: deterministic approximate normal. */
    for(i=0;i<12;i++) {
        p->rng^=p->rng<<13;p->rng^=p->rng>>17;p->rng^=p->rng<<5;
        sum+=(double)p->rng/4294967296.0;
    }
    return sum-6;
}
static void pwm(void *ctx,float a,float b,float c) {
    plant_t *p=ctx;
    p->duty[0]=round((double)a*4200)/4200;
    p->duty[1]=round((double)b*4200)/4200;
    p->duty[2]=round((double)c*4200)/4200;
}
static bool bridge(void *ctx,bool enabled) {((plant_t*)ctx)->enabled=enabled;return true;}

static void advance(plant_t *p,double duration,double time) {
    unsigned j;
    double decay=exp(-p->r*(duration/4)/p->l);
    /* Analytic electrical decay avoids Euler instability in the 10-uH cases.
     * Four substeps per half-period resolve rotor/EMF/mechanical coupling. */
    for(j=0;j<4;j++) {
        double h=duration/4, theta=7*p->angle, sn=sin(theta),cs=cos(theta);
        double va=p->enabled?12*(2*p->active[0]-p->active[1]-p->active[2])/3:0;
        double vb=p->enabled?12*(p->active[1]-p->active[2])/ROOT3:0;
        double ea=-p->ke*p->speed*sn, eb=p->ke*p->speed*cs;
        double iq=-p->ia*sn+p->ib*cs;
        /* Current-equivalent friction/angle/load are explicit stress hypotheses.
         * tanh smooths zero velocity; this is not identified static friction. */
        double resistance=p->load*tanh(p->speed/.1)+p->cog*sin(14*p->angle);
        double imposed=time>.7?0.05:0;
        double acceleration=p->accel*(iq-resistance-imposed)-p->drag*p->speed;
        p->ia=p->ia*decay+(va-ea)*(1-decay)/p->r;
        p->ib=p->ib*decay+(vb-eb)*(1-decay)/p->r;
        if(!p->locked_rotor) {
            p->angle+=p->speed*h+acceleration*h*h/2;
            p->speed+=acceleration*h;
        }
        if(!isfinite(p->ia)||!isfinite(p->ib)||!isfinite(p->angle)||!isfinite(p->speed)) {
            p->numeric_bad=1;return;
        }
        p->peak_current=maximum(p->peak_current,maximum(fabs(p->ia),
            maximum(fabs(-p->ia/2+ROOT3*p->ib/2),fabs(-p->ia/2-ROOT3*p->ib/2))));
        p->peak_speed=maximum(p->peak_speed,fabs(p->speed));
    }
}
static uint16_t adc(double value,double offset) {
    double x=round(offset+value/0.08058606833219528);
    if(x<0)x=0;
    if(x>4095)x=4095;
    return (uint16_t)x;
}
static void current_sample(plant_t *p,foc_sample_t *s,unsigned tick) {
    if(tick%p->noise_ticks==0) {
        double shared=noise(p)*sqrt(.8252111344);
        double independent=sqrt(1-.8252111344);
        p->noise_b=p->noise_scale*.1363*(shared+independent*noise(p));
        p->noise_c=p->noise_scale*.1512*(shared+independent*noise(p));
    }
    s->phase_b_adc=adc(-p->ia/2+ROOT3*p->ib/2+p->noise_b,1988.380249);
    s->phase_c_adc=adc(-p->ia/2-ROOT3*p->ib/2+p->noise_c,2020.519043);
    s->bus_voltage_v=12;s->driver_fault=false;
}
static void encoder(plant_t *p,foc_motor_t *m,unsigned tick) {
    if(tick%p->encoder_ticks==0) {
        double angle=round((p->angle+.00065*noise(p))*16384/PI2)*PI2/16384;
        double speed=tick==0?0:(angle-p->encoder_previous)/(p->encoder_ticks*DT);
        p->encoder_speed+=.2*(speed-p->encoder_speed);
        p->encoder_previous=angle;
        (void)foc_update_encoder(m,(float)angle,(float)p->encoder_speed);
    }
}
static void config_loop(foc_ctrl_cfg_t *c,int algo,const double *v) {
    c->algo=(foc_ctrl_algo_t)algo;
    c->b0=(float)v[0];c->wc=(float)v[1];c->wo=(float)v[2];
    c->kp=(float)v[3];c->ki=(float)v[4];c->kd=0;
    c->k_switch=(float)v[5];c->phi=(float)v[6];
}
static int run(char *name,const double *a) {
    plant_t p;foc_config_t c;foc_motor_t m;foc_port_t port;foc_sample_t sample;
    metric_t result;unsigned tick,total,midpoint,seed=(unsigned)a[16];
    int mode=(int)a[0],ca=(int)a[1],sa=(int)a[2],pa=(int)a[3];
    const char *reason="complete";double duration=a[38],target,start=a[15];
    int ok=1,stop_ok;unsigned fault=0;double tail_bias[2],tail_rms[2],tail_std[2];
    memset(&p,0,sizeof(p));memset(&result,0,sizeof(result));
    p.r=a[4];p.l=a[5];p.accel=a[6];p.drag=a[7];p.load=a[8];p.cog=a[9];p.ke=a[10];
    p.encoder_ticks=(unsigned)lround(a[11]*.001/DT);p.delay=(unsigned)a[12];
    p.noise_scale=a[13];p.noise_ticks=(unsigned)a[14];p.angle=start;p.rng=seed?seed:1;
    p.locked_rotor=mode==0;
    if(!(p.r>0&&p.l>0&&p.encoder_ticks>0&&p.delay<=2&&p.noise_ticks>0&&duration>0))return 0;
    foc_default_config(&c);
    c.current_period_s=(float)DT;c.current_amp_per_count=0.08058606833219528f;c.adc_max_count=4095;
    c.current_filter_alpha=.2f;c.current_limit_a=1;c.overcurrent_a=8;c.speed_limit_rad_s=5;
    c.bus_min_v=8;c.bus_max_v=30;c.modulation_limit=.65f;c.pole_pairs=7;c.encoder_direction=1;
    c.torque_constant_nm_per_a=0;c.encoder_timeout_ticks=1000;
    config_loop(&c.current_loop,ca,a+17);config_loop(&c.speed_loop,sa,a+24);config_loop(&c.position_loop,pa,a+31);
    port.context=&p;port.set_pwm=pwm;port.set_enabled=bridge;port.sincos=NULL;
    if(!foc_init(&m,&c,&port))return 0;
    /* Isolate loop behavior from calibration/alignment; known plant angle zero. */
    m.current_calibrated=true;m.aligned=true;m.offset_b=1988.380249f;m.offset_c=2020.519043f;
    m.electrical_offset_rad=0;
    encoder(&p,&m,0);
    target=mode==0?.2:(mode==2?3:start+.35);
    if(!(mode==0?foc_set_current(&m,(float)target):mode==2?foc_set_speed(&m,(float)target):foc_set_position(&m,(float)target)))return 0;
    if(!foc_start(&m))return 0;
    total=(unsigned)lround(duration/DT);midpoint=total/2;
    for(tick=0;tick<total;tick++) {
        double time=tick*DT,iq,error,physical_peak;unsigned j,leg=tick<midpoint?0:1;
        unsigned prior_saturation=m.telemetry.saturation_count;
        int envelope;
        if(tick==midpoint) {
            target=mode==0?-.2:(mode==2?-3:start+a[39]);
            ok=mode==0?foc_set_current(&m,(float)target):mode==2?foc_set_speed(&m,(float)target):foc_set_position(&m,(float)target);
            if(!ok){reason="target_rejected";break;}
        }
        advance(&p,DT/2,time);
        if(p.numeric_bad){reason="nonfinite";ok=0;break;}
        if(p.peak_current>10){reason="physical_current_bound";ok=0;break;}
        if(p.peak_speed>30){reason="speed_bound";ok=0;break;}
        encoder(&p,&m,tick);
        current_sample(&p,&sample,tick);
        foc_step(&m,&sample);
        for(j=3;j>0;j--)memcpy(p.history[j],p.history[j-1],sizeof(p.active));
        memcpy(p.history[0],p.duty,sizeof(p.active));
        memcpy(p.active,p.history[p.delay],sizeof(p.active));
        advance(&p,DT/2,time+DT/2);
        if(p.numeric_bad){reason="nonfinite";ok=0;break;}
        iq=-p.ia*sin(7*p.angle)+p.ib*cos(7*p.angle);
        error=mode==0?target-iq:(mode==2?target-p.speed:wrap(target-p.angle));
        physical_peak=maximum(fabs(p.ia),maximum(fabs(-p.ia/2+ROOT3*p.ib/2),fabs(-p.ia/2-ROOT3*p.ib/2)));
        result.peak_current=p.peak_current;
        result.peak_speed=p.peak_speed;
        result.err2+=error*error;result.last_error=error;result.n++;
        result.current_error2+=(m.telemetry.q_target_a-iq)*(m.telemetry.q_target_a-iq);
        result.measured_current_error2+=(m.telemetry.q_target_a-m.telemetry.q_current_a)*(m.telemetry.q_target_a-m.telemetry.q_current_a);
        if(fabs(m.telemetry.q_target_a)>=.999)result.current_limited++;
        if(m.telemetry.saturation_count>result.circle_limited)result.circle_limited=m.telemetry.saturation_count;
        envelope=(m.telemetry.d_voltage_v*m.telemetry.d_voltage_v+m.telemetry.q_voltage_v*m.telemetry.q_voltage_v)
            >=(12*.65/ROOT3)*(12*.65/ROOT3)*.998001;
        if(envelope)result.envelope_limited++;
        if(tick%midpoint>midpoint-(unsigned)lround(.3/DT)) {
            result.tail_err2[leg]+=error*error;result.tail_err[leg]+=error;result.tail_n[leg]++;
            if(fabs(m.telemetry.q_target_a)>=.999)result.tail_current_limited[leg]++;
            if(m.telemetry.saturation_count>prior_saturation)result.tail_circle_limited[leg]++;
            if(envelope)result.tail_envelope_limited[leg]++;
        }
        if(m.state!=FOC_RUNNING){reason="core_fault";ok=0;fault=m.faults;break;}
        if(!isfinite(error)||!isfinite(p.speed)||!isfinite(p.ia)||!isfinite(p.ib)) {reason="nonfinite";ok=0;break;}
        if(p.peak_speed>30){reason="speed_bound";ok=0;break;}
        if(p.peak_current>10||physical_peak>10){reason="physical_current_bound";ok=0;break;}
    }
    foc_stop(&m);
    stop_ok=!p.enabled&&m.state==FOC_STOPPED&&m.telemetry.duty_a==0&&m.telemetry.duty_b==0&&m.telemetry.duty_c==0;
    /* A fault remains latched, so STOPPED is not mandatory in that path. */
    if(fault)stop_ok=!p.enabled&&m.telemetry.duty_a==0&&m.telemetry.duty_b==0&&m.telemetry.duty_c==0;
    for(tick=0;tick<2;tick++) {
        tail_bias[tick]=result.tail_err[tick]/maximum(result.tail_n[tick],1);
        tail_rms[tick]=sqrt(result.tail_err2[tick]/maximum(result.tail_n[tick],1));
        tail_std[tick]=sqrt(maximum(0,tail_rms[tick]*tail_rms[tick]-tail_bias[tick]*tail_bias[tick]));
    }
    printf("{\"case\":\"%s\",\"mode\":%d,\"current\":%d,\"speed\":%d,\"position\":%d,\"bounded\":%s,\"reason\":\"%s\",\"faults\":%u,\"stop_ok\":%s,\"seconds\":%.6g,\"rmse\":%.9g,\"tail_rmse\":%.9g,\"tail_abs_bias\":%.9g,\"tail_leg_samples\":[%u,%u],\"tail_leg_bias\":[%.9g,%.9g],\"tail_leg_rmse\":[%.9g,%.9g],\"tail_leg_std\":[%.9g,%.9g],\"tail_leg_current_limit_fraction\":[%.9g,%.9g],\"tail_leg_circle_limit_fraction\":[%.9g,%.9g],\"tail_leg_voltage_envelope_fraction\":[%.9g,%.9g],\"final_error\":%.9g,\"peak_current\":%.9g,\"peak_speed\":%.9g,\"iq_rmse\":%.9g,\"measured_iq_rmse\":%.9g,\"current_limit_fraction\":%.9g,\"circle_limit_fraction\":%.9g,\"voltage_envelope_fraction\":%.9g}\n",
       name,mode,ca,sa,pa,ok?"true":"false",reason,fault,stop_ok?"true":"false",result.n*DT,
       sqrt(result.err2/maximum(result.n,1)),maximum(tail_rms[0],tail_rms[1]),maximum(fabs(tail_bias[0]),fabs(tail_bias[1])),
       result.tail_n[0],result.tail_n[1],tail_bias[0],tail_bias[1],tail_rms[0],tail_rms[1],tail_std[0],tail_std[1],
       (double)result.tail_current_limited[0]/maximum(result.tail_n[0],1),(double)result.tail_current_limited[1]/maximum(result.tail_n[1],1),
       (double)result.tail_circle_limited[0]/maximum(result.tail_n[0],1),(double)result.tail_circle_limited[1]/maximum(result.tail_n[1],1),
       (double)result.tail_envelope_limited[0]/maximum(result.tail_n[0],1),(double)result.tail_envelope_limited[1]/maximum(result.tail_n[1],1),result.last_error,
       p.peak_current,p.peak_speed,sqrt(result.current_error2/maximum(result.n,1)),sqrt(result.measured_current_error2/maximum(result.n,1)),
       (double)result.current_limited/maximum(result.n,1),(double)result.circle_limited/maximum(result.n,1),(double)result.envelope_limited/maximum(result.n,1));
    fflush(stdout);
    return stop_ok;
}
int main(void) {
    char line[4096];unsigned count=0;
    while(fgets(line,sizeof(line),stdin)) {
        char *token,*name;double values[N_FIELDS-1];unsigned i=0;
        name=strtok(line," \t\r\n");if(!name||name[0]=='#')continue;
        while((token=strtok(NULL," \t\r\n"))!=NULL&&i<N_FIELDS-1)values[i++]=strtod(token,NULL);
        if(i!=N_FIELDS-1){fprintf(stderr,"bad input field count %u (wanted %d)\n",i,N_FIELDS-1);return 2;}
        if(!run(name,values)){fprintf(stderr,"fixture/setup/STOP failure in %s\n",name);return 3;}
        ++count;
    }
    return count?0:4;
}
