#include "motor_tuning.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define PI 3.14159265358979323846f
#define TWO_PI (2.0f * PI)
#define RAMP_US 250000U
/* 辨识旋转速率（电角度 rev/s）。1.0 rev/s 时高齿槽电机拖不住：实测单调性比
 * 0.967 临界、多次打滑报 NO_FOLLOW（转子每 π 电角度被另一极吸走）。
 * 0.25 rev/s 给转子约 4 倍力矩余量。角度推进与极对数估算共用同一速率常量。 */
#define ROTATE_REV_PER_S 0.25f
#define ROTATE_RAD_PER_US (TWO_PI * ROTATE_REV_PER_S * 1.0e-6f)
/* 14-bit encoder quantization can exceed a1ms displacement. Use at least8ms
 * between travel differences, independent of the encoder callback frequency. */
#define TRAVEL_WINDOW_US 8000U
#define MAX_ENCODER_GAP_US 10000U
#define ROTATE_US 4000000U
#define DISCARD_US 1000000U
#define HOLD_US 200000U
#define STABLE_US 100000U
#define SEGMENT_US 2000000U
/* Coverage is checked in device time AND independent encoder samples. These
 * minima allow the existing10ms maximum gap; they do not assume a1kHz task.
 * A stricter configured stale limit remains authoritative in protection(). */
#define MEASURE_MIN_SAMPLES ((ROTATE_US-DISCARD_US)/MAX_ENCODER_GAP_US*4U/5U)
#define HOLD_MIN_SAMPLES (HOLD_US/MAX_ENCODER_GAP_US*4U/5U)
#define STABLE_MIN_SAMPLES (STABLE_US/MAX_ENCODER_GAP_US*4U/5U)
#define MEASURE_MIN_SPAN_US (ROTATE_US-DISCARD_US-2U*MAX_ENCODER_GAP_US-TRAVEL_WINDOW_US)

static float minimum(float a, float b) { return a < b ? a : b; }
static float maximum(float a, float b) { return a > b ? a : b; }
static float wrap(float a)
{
    a=fmodf(a,TWO_PI);
    return a < 0.0f ? a+TWO_PI : a;
}
static float difference(float a, float b)
{
    float d=wrap(a-b);
    return d>PI ? d-TWO_PI : d;
}
static void finish(motor_tuning_t *e, motor_tuning_state_t state, motor_tuning_reason_t reason)
{
    e->status.failed_phase=e->status.phase;
    e->status.state=state; e->status.reason=reason;
    e->output.mode=MOTOR_TUNING_DISABLED;
    e->output.d_voltage_v=0.0f; e->output.reset_controller=true;
    if (state==MOTOR_TUNING_COMMIT_READY) {
        e->status.phase=MOTOR_TUNING_DONE;
        e->status.progress_pct=95U;
        e->output.offset_rad=e->result.best_offset_rad;
    }
}
static void update_progress(motor_tuning_t *e, uint32_t now)
{
    uint32_t progress=e->status.progress_pct;
    uint32_t fraction=0U;
    if(e->status.state!=MOTOR_TUNING_RUNNING) return;
    switch(e->status.phase) {
    case MOTOR_TUNING_IDENTIFY:
        fraction=now-e->phase_us;
        if(fraction>RAMP_US+ROTATE_US) fraction=RAMP_US+ROTATE_US;
        progress=10U+8U*fraction/(RAMP_US+ROTATE_US); break;
    case MOTOR_TUNING_OFFSET_HOLD:
        if(e->hold_active) fraction=e->encoder_us-e->hold_us;
        if(fraction>HOLD_US) fraction=HOLD_US;
        progress=18U+2U*fraction/HOLD_US; break;
    case MOTOR_TUNING_FINE_SCAN:
    case MOTOR_TUNING_VERIFY:
        if(e->stable_active) fraction=e->encoder_us-e->stable_us;
        if(fraction>STABLE_US) fraction=STABLE_US;
        fraction=100U*fraction/STABLE_US;
        if(e->status.phase==MOTOR_TUNING_FINE_SCAN)
            progress=20U+60U*((4U*e->status.candidate+e->status.segment)*100U+fraction)/(MOTOR_TUNING_CANDIDATES*400U);
        else progress=80U+15U*(e->status.segment*100U+fraction)/400U;
        break;
    default: break;
    }
    if(progress>95U) progress=95U;
    if(progress>e->status.progress_pct) e->status.progress_pct=(uint8_t)progress;
}
static bool config_valid(const motor_tuning_config_t *c)
{
    return c && c->motor==0 && c->original_pole_pairs>=1 && c->original_pole_pairs<=100 &&
        (c->original_direction==1 || c->original_direction==-1) &&
        isfinite(c->original_offset_rad) && isfinite(c->align_current_a) && c->align_current_a>0 &&
        isfinite(c->align_voltage_v) && c->align_voltage_v>0 &&
        isfinite(c->current_limit_a) && c->current_limit_a>0 &&
        isfinite(c->current_trip_a) && c->current_trip_a>=c->current_limit_a &&
        isfinite(c->speed_limit_rad_s) && c->speed_limit_rad_s>0 &&
        isfinite(c->bus_min_v) && c->bus_min_v>=.1f &&
        isfinite(c->bus_max_v) && c->bus_max_v>c->bus_min_v &&
        isfinite(c->modulation_voltage_v) && c->modulation_voltage_v>0 &&
        c->encoder_timeout_us>0;
}
static bool protection(motor_tuning_t *e, const motor_tuning_input_t *in)
{
    uint32_t timeout=e->config.encoder_timeout_us;
    float speed_limit;
    unsigned k;
    motor_tuning_reason_t reason=MOTOR_TUNING_OK;
    if (timeout>MAX_ENCODER_GAP_US) timeout=MAX_ENCODER_GAP_US;
    /* 辨识阶段正常拖拽转速约 0.2 rad/s；原 8 rad/s 的过速门限会被编码器
     * 速度尖峰（SPI 时标抖动、齿槽释放）误触发。真正的失控（相序镜像等）
     * 实测可达 300 rad/s 以上，20 rad/s 仍能可靠拦截。 */
    speed_limit=minimum(e->config.speed_limit_rad_s,
        e->status.phase>=MOTOR_TUNING_FINE_SCAN ? 5.0f : 20.0f);
    if (in->fault) reason=MOTOR_TUNING_HARDWARE_FAULT;
    else if (!in->host_lease_ok) reason=MOTOR_TUNING_HOST_TIMEOUT;
    else if (!in->adc_valid || !isfinite(in->bus_voltage_v) ||
             in->bus_voltage_v<e->config.bus_min_v || in->bus_voltage_v>e->config.bus_max_v ||
             !isfinite(in->dt_s) || in->dt_s<=0 || in->dt_s>.01f)
        reason=MOTOR_TUNING_PRECONDITION;
    else if (!isfinite(in->raw_angle_rad) || !isfinite(in->raw_speed_rad_s) ||
             in->now_us-in->encoder_sample_us>timeout ||
             (e->have_encoder && in->now_us-e->encoder_us>timeout) ||
             (e->have_encoder && in->encoder_fresh &&
              in->encoder_sample_us-e->encoder_us>0x7FFFFFFFU))
        reason=MOTOR_TUNING_STALE;
    else if (fabsf(in->raw_speed_rad_s)>speed_limit) reason=MOTOR_TUNING_OVERSPEED;
    for(k=0;k<3;k++) {
        if (!isfinite(in->phase_current_a[k])) reason=MOTOR_TUNING_PRECONDITION;
        else if (fabsf(in->phase_current_a[k])>e->config.current_trip_a)
            reason=MOTOR_TUNING_OVERCURRENT;
    }
    if (reason!=MOTOR_TUNING_OK) { finish(e,MOTOR_TUNING_FAILED,reason); return false; }
    return true;
}

bool motor_tuning_start(motor_tuning_t *e, const motor_tuning_config_t *c,
                        const motor_tuning_input_t *in)
{
    if (!e) return false;
    memset(e,0,sizeof(*e));
    e->status.phase=MOTOR_TUNING_PRECHECK;
    e->result.best_index=255U;
    if (!config_valid(c) || !in || !in->encoder_fresh) {
        finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_PRECONDITION); return false;
    }
    e->config=*c;
    if (!protection(e,in)) return false;
    e->status.state=MOTOR_TUNING_RUNNING;
    e->status.phase=MOTOR_TUNING_IDENTIFY;
    e->start_us=in->now_us; e->last_us=in->now_us; e->phase_us=in->now_us;
    e->encoder_us=in->encoder_sample_us; e->have_encoder=true;
    e->previous_raw=wrap(in->raw_angle_rad);
    e->travel_ref_raw=e->previous_raw;
    e->travel_ref_us=in->encoder_sample_us;
    e->output.mode=MOTOR_TUNING_OPEN_D;
    e->output.pole_pairs=c->original_pole_pairs;
    e->output.direction=c->original_direction;
    e->output.offset_rad=c->original_offset_rad;
    /* 辨识拖拽电流上限。原硬编码 1.0 A 对高齿槽电机不足：实测 0.9 A 净行程
     * 落后磁场 15%、单调性仅 0.78（142 次回滑），会污染极对数估算。
     * 提高到 2.0 A 仍由 align_current_a / current_limit_a 双重限制；
     * 过流保护(trip_a)与板级采样保护独立生效。 */
    e->output.current_limit_a=minimum(c->align_current_a,minimum(c->current_limit_a,2.0f));
    e->output.speed_limit_rad_s=minimum(c->speed_limit_rad_s,8.0f);
    e->output.reset_controller=true;
    update_progress(e,in->now_us);
    return true;
}

static void reset_segment(motor_tuning_t *e, uint32_t now)
{
    e->segment_us=now; e->stable_us=now; e->stable_samples=0;
    e->stable_active=false; e->stable_error_sq=0; e->stable_speed_sq=0;
    e->segment_samples=0; e->saturation_samples=0;
    e->segment_current_sq=0; e->segment_peak=0;
}
static float target(const motor_tuning_t *e)
{
    float step=e->status.segment==0 ? .1f : (e->status.segment==2 ? -.1f : 0.0f);
    return wrap(e->result.anchor_rad+step);
}
static void prepare_candidate(motor_tuning_t *e, uint32_t now)
{
    e->output.mode=MOTOR_TUNING_DISABLED;
    e->output.d_voltage_v=0;
    e->output.reset_controller=true;
    e->output.pole_pairs=e->result.pole_pairs;
    e->output.direction=e->result.direction;
    e->output.offset_rad=e->status.phase==MOTOR_TUNING_VERIFY ? e->result.best_offset_rad :
        e->result.candidates[e->status.candidate].offset_rad;
    e->output.current_limit_a=minimum(e->config.current_limit_a,1.0f);
    e->output.speed_limit_rad_s=minimum(e->config.speed_limit_rad_s,5.0f);
    e->status.segment=0; e->candidate_failed=false; e->switch_pending=true;
    reset_segment(e,now);
}
static void begin_scan(motor_tuning_t *e, const motor_tuning_input_t *in)
{
    unsigned k;
    e->result.anchor_rad=wrap((float)e->result.direction*in->raw_angle_rad);
    for(k=0;k<MOTOR_TUNING_CANDIDATES;k++) {
        float delta=k==0 ? 0.0f : .05f*(float)((k+1U)/2U)*(k%2U ? -1.0f : 1.0f);
        e->result.candidates[k].delta_rad=delta;
        e->result.candidates[k].offset_rad=wrap(e->result.identified_offset_rad+delta);
    }
    e->status.phase=MOTOR_TUNING_FINE_SCAN; e->phase_us=in->now_us;
    e->status.candidate=0;
    prepare_candidate(e,in->now_us);
}
static void identify(motor_tuning_t *e, const motor_tuning_input_t *in, bool fresh)
{
    uint32_t elapsed=in->now_us-e->phase_us;
    float voltage=minimum(e->config.align_voltage_v,minimum(3.0f,e->config.modulation_voltage_v));
    /* d-axis vector, not q-axis: electrical=dir*raw*integer_pp-offset. */
    e->output.d_voltage_v=voltage*minimum(1.0f,(float)elapsed/(float)RAMP_US);
    e->output.d_angle_rad=elapsed<=RAMP_US ? 0.0f :
        wrap(ROTATE_RAD_PER_US*(float)(elapsed-RAMP_US));
    if (fresh && elapsed>=RAMP_US+DISCARD_US && elapsed<=RAMP_US+ROTATE_US) {
        if (!e->have_measurement) {
            e->have_measurement=true; e->measure_first_us=in->encoder_sample_us;
            e->measure_last_us=in->encoder_sample_us;
            e->measure_ref_raw=wrap(in->raw_angle_rad);
            e->signed_travel=0.0f; e->absolute_travel=0.0f;
        } else if (in->encoder_sample_us-e->measure_last_us>=TRAVEL_WINDOW_US) {
            float delta=difference(in->raw_angle_rad,e->measure_ref_raw);
            /* This distance ends at exactly measure_last_us. Never include
               pre-window motion or divide by a later unmeasured timestamp. */
            e->signed_travel+=delta; e->absolute_travel+=fabsf(delta);
            e->measure_ref_raw=wrap(in->raw_angle_rad);
            e->measure_last_us=in->encoder_sample_us;
        }
        e->measure_samples++;
    }
    if (elapsed>=RAMP_US+ROTATE_US) {
        float estimate, rounded, electrical;
        e->output.d_angle_rad=0;
        if (e->measure_samples<MEASURE_MIN_SAMPLES ||
            e->measure_last_us-e->measure_first_us<MEASURE_MIN_SPAN_US) {
            finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_SAMPLES); return;
        }
        if (fabsf(e->signed_travel)<.05f || e->absolute_travel<=0 ||
            fabsf(e->signed_travel)/e->absolute_travel<.95f) {
            finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_NO_FOLLOW); return;
        }
        electrical=ROTATE_RAD_PER_US*(float)(e->measure_last_us-e->measure_first_us);
        estimate=electrical/fabsf(e->signed_travel); rounded=floorf(estimate+.5f);
        e->result.estimated_pole_pairs=estimate;
        /* 容差：实测同一台 7 极对电机在 2 A、0.25 rev/s 下估计在 6.76~7.10
         * 之间波动（齿槽使行程非均匀，3 s 窗口不足一个机械周期，相位无法
         * 平均掉）。0.2 的绝对容差会把正确结果拒掉；放宽到 0.3（约 4%）仍能
         * 可靠区分错误极对数——错一档至少差 1.0。 */
        if (rounded<1 || rounded>100 || fabsf(estimate-rounded)>.3f ||
            fabsf(estimate-rounded)>.05f*rounded) {
            finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_UNCERTAIN_PP); return;
        }
        e->result.pole_pairs=(uint8_t)rounded;
        e->result.direction=e->signed_travel>0 ? 1 : -1;
        e->status.phase=MOTOR_TUNING_OFFSET_HOLD; e->phase_us=in->now_us;
    }
}
static void hold(motor_tuning_t *e, const motor_tuning_input_t *in, bool fresh)
{
    if (fresh) {
        float electrical=wrap((float)e->result.direction*wrap(in->raw_angle_rad)*(float)e->result.pole_pairs);
        /* 静置判据：真正的把关是下面的"窗口内角度离散度 ≤0.05 rad"——3 rad/s
         * 持续 200 ms 就会产生 0.6 rad 离散，必被拒。原 0.2 rad/s 的瞬时速度
         * 门限比编码器量化噪声还小（±1 LSB 差分即 0.38 rad/s），会让静止的
         * 电机永远凑不满窗口。故放宽到 3 rad/s，只挡"确实还在转"的情况。 */
        if (fabsf(in->raw_speed_rad_s)>3.0f) e->hold_active=false;
        else {
            float d;
            if (!e->hold_active) {
                e->hold_active=true; e->hold_us=in->encoder_sample_us; e->hold_samples=0;
                e->hold_reference=electrical; e->hold_min=0; e->hold_max=0;
                e->hold_sin=0; e->hold_cos=0;
            }
            d=difference(electrical,e->hold_reference);
            e->hold_min=minimum(e->hold_min,d); e->hold_max=maximum(e->hold_max,d);
            if (e->hold_max-e->hold_min>.05f) e->hold_active=false;
            else {
                e->hold_samples++; e->hold_sin+=sinf(electrical); e->hold_cos+=cosf(electrical);
                if (in->encoder_sample_us-e->hold_us>=HOLD_US && e->hold_samples<HOLD_MIN_SAMPLES) {
                    finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_SAMPLES); return;
                }
                if (in->encoder_sample_us-e->hold_us>=HOLD_US) {
                    e->result.identified_offset_rad=wrap(atan2f(e->hold_sin,e->hold_cos));
                    if (e->config.identify_only) {
                        e->result.best_offset_rad=e->result.identified_offset_rad;
                        e->output.pole_pairs=e->result.pole_pairs;
                        e->output.direction=e->result.direction;
                        finish(e,MOTOR_TUNING_COMMIT_READY,MOTOR_TUNING_OK);
                    } else begin_scan(e,in);
                    return;
                }
            }
        }
    }
    if (in->now_us-e->phase_us>=1000000U)
        finish(e,MOTOR_TUNING_FAILED,e->hold_active && e->hold_samples<HOLD_MIN_SAMPLES ?
               MOTOR_TUNING_SAMPLES : MOTOR_TUNING_OFFSET_UNSTABLE);
}
static bool better(const motor_tuning_candidate_t *a, unsigned ai,
                   const motor_tuning_candidate_t *b, unsigned bi)
{
    float aerr=maximum(a->positive.error_rms_rad,a->negative.error_rms_rad);
    float berr=maximum(b->positive.error_rms_rad,b->negative.error_rms_rad);
    unsigned abin=(unsigned)floorf(aerr/.002f), bbin=(unsigned)floorf(berr/.002f);
    float ac=maximum(a->positive.current_rms_a,a->negative.current_rms_a);
    float bc=maximum(b->positive.current_rms_a,b->negative.current_rms_a);
    float ap=maximum(a->positive.peak_current_a,a->negative.peak_current_a);
    float bp=maximum(b->positive.peak_current_a,b->negative.peak_current_a);
    if (abin!=bbin) return abin<bbin;
    if (ac!=bc) return ac<bc;
    if (ap!=bp) return ap<bp;
    if (fabsf(a->delta_rad)!=fabsf(b->delta_rad)) return fabsf(a->delta_rad)<fabsf(b->delta_rad);
    return ai<bi;
}
static void next_candidate(motor_tuning_t *e, const motor_tuning_input_t *in)
{
    motor_tuning_candidate_t *c;
    unsigned k, best=255U;
    c=e->status.phase==MOTOR_TUNING_VERIFY ? &e->result.verification :
        &e->result.candidates[e->status.candidate];
    c->valid=!e->candidate_failed;
    if (e->status.phase==MOTOR_TUNING_VERIFY) {
        finish(e,e->candidate_failed ? MOTOR_TUNING_FAILED : MOTOR_TUNING_COMMIT_READY,
               e->candidate_failed ? MOTOR_TUNING_VERIFY_FAILED : MOTOR_TUNING_OK);
        return;
    }
    e->status.candidate++;
    if (e->status.candidate<MOTOR_TUNING_CANDIDATES) { prepare_candidate(e,in->now_us); return; }
    for(k=0;k<MOTOR_TUNING_CANDIDATES;k++) {
        if (e->result.candidates[k].valid &&
            (best==255U || better(&e->result.candidates[k],k,&e->result.candidates[best],best))) best=k;
    }
    if (best==255U) { finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_NO_CANDIDATE); return; }
    e->result.best_index=(uint8_t)best;
    e->result.best_offset_rad=e->result.candidates[best].offset_rad;
    if (fabsf(e->result.candidates[best].delta_rad)>.299f) {
        finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_RANGE); return;
    }
    e->status.phase=MOTOR_TUNING_VERIFY; e->phase_us=in->now_us;
    e->result.verification.offset_rad=e->result.best_offset_rad;
    e->result.verification.delta_rad=e->result.candidates[best].delta_rad;
    prepare_candidate(e,in->now_us);
}
static void store_metrics(motor_tuning_t *e, motor_tuning_metrics_t *m, uint32_t now)
{
    m->steady_samples=e->stable_samples; m->current_samples=e->segment_samples;
    m->error_rms_rad=sqrtf(e->stable_error_sq/(float)e->stable_samples);
    m->speed_rms_rad_s=sqrtf(e->stable_speed_sq/(float)e->stable_samples);
    m->current_rms_a=sqrtf(e->segment_current_sq/(float)e->segment_samples);
    m->peak_current_a=e->segment_peak;
    m->saturation_ratio=(float)e->saturation_samples/(float)e->segment_samples;
    m->elapsed_s=(float)(now-e->segment_us)*1.0e-6f;
}
static void scan(motor_tuning_t *e, const motor_tuning_input_t *in, bool fresh)
{
    float current_sq=0, peak=0, error;
    unsigned k;
    bool stable=false, returning=e->status.segment==1U || e->status.segment==3U;
    motor_tuning_candidate_t *c=e->status.phase==MOTOR_TUNING_VERIFY ? &e->result.verification :
        &e->result.candidates[e->status.candidate];
    if (e->switch_pending) {
        e->switch_pending=false; e->output.mode=MOTOR_TUNING_CLOSED_POSITION;
        /* step() cleared the preparation pulse before this transition.
         * The board installs the candidate when closed-loop operation begins. */
        e->output.reset_controller=true;
        e->output.position_target_rad=target(e); reset_segment(e,in->now_us);
    }
    for(k=0;k<3;k++) {
        current_sq+=in->phase_current_a[k]*in->phase_current_a[k]/3.0f;
        peak=maximum(peak,fabsf(in->phase_current_a[k]));
    }
    e->segment_samples++; e->segment_current_sq+=current_sq;
    e->segment_peak=maximum(e->segment_peak,peak);
    if (in->saturated) e->saturation_samples++;
    error=difference(target(e),(float)e->result.direction*in->raw_angle_rad);
    /* 稳定判据：位置误差 ±0.02 rad 已是真正的把关——以 2 rad/s 掠过目标时，
     * 100 ms 窗口内位置就会变化 0.2 rad，必然超限并重置窗口。
     * 原 0.2 rad/s 的瞬时速度门限低于编码器差分噪声（±1 LSB≈0.38 rad/s），
     * 会让静止的轴永远进不了稳定窗口（实机扫描因此报 RETURN_FAILED）。 */
    if (!in->tracking_valid || fabsf(error)>.02f || fabsf(in->raw_speed_rad_s)>3.0f) {
        e->stable_active=false; e->stable_samples=0;
        e->stable_error_sq=0; e->stable_speed_sq=0;
    } else if (fresh) {
        if (!e->stable_active) {
            e->stable_active=true; e->stable_us=in->encoder_sample_us;
            e->stable_samples=0; e->stable_error_sq=0; e->stable_speed_sq=0;
        }
        e->stable_samples++; e->stable_error_sq+=error*error;
        e->stable_speed_sq+=in->raw_speed_rad_s*in->raw_speed_rad_s;
        if (in->encoder_sample_us-e->stable_us>=STABLE_US && e->stable_samples<STABLE_MIN_SAMPLES) {
            finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_SAMPLES); return;
        }
        stable=in->encoder_sample_us-e->stable_us>=STABLE_US;
    }
    if (stable) {
        if (!returning) store_metrics(e,e->status.segment==0 ? &c->positive : &c->negative,in->now_us);
        else store_metrics(e,e->status.segment==1 ? &c->positive_return : &c->negative_return,in->now_us);
        if (e->status.segment==3U || (returning && e->candidate_failed)) {
            next_candidate(e,in); return;
        }
        e->status.segment++; e->output.position_target_rad=target(e);
        reset_segment(e,in->now_us);
    } else if (in->now_us-e->segment_us>=SEGMENT_US) {
        if (returning) { finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_RETURN_FAILED); return; }
        if (e->stable_active && e->stable_samples<STABLE_MIN_SAMPLES) {
            finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_SAMPLES); return;
        }
        e->candidate_failed=true; e->status.segment++;
        e->output.position_target_rad=target(e); reset_segment(e,in->now_us);
    }
}

void motor_tuning_step(motor_tuning_t *e, const motor_tuning_input_t *in)
{
    bool fresh;
    float delta=0;
    if (!e || !in || e->status.state!=MOTOR_TUNING_RUNNING) return;
    e->output.reset_controller=false;
    e->status.elapsed_ms=(in->now_us-e->start_us)/1000U;
    if (in->now_us-e->last_us>10000U || in->now_us-e->start_us>=120000000U) {
        finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_TIMEOUT); return;
    }
    if (!protection(e,in)) return;
    e->last_us=in->now_us;
    fresh=in->encoder_fresh && in->encoder_sample_us!=e->encoder_us;
    if (fresh) {
        e->previous_raw=wrap(in->raw_angle_rad); e->encoder_us=in->encoder_sample_us;
        /* Quantization suppression uses elapsed time, never8 fresh events:
           at10ms feedback the latter would hide80ms of displacement. */
        if (in->encoder_sample_us-e->travel_ref_us>=TRAVEL_WINDOW_US) {
            delta=difference(e->previous_raw,e->travel_ref_raw);
            e->travel_ref_us=in->encoder_sample_us; e->travel_ref_raw=e->previous_raw;
            e->total_travel+=fabsf(delta);
            if (e->status.phase>=MOTOR_TUNING_FINE_SCAN) e->scan_travel+=fabsf(delta);
        }
        if (e->total_travel>12.0f*PI ||
            (e->status.phase<MOTOR_TUNING_FINE_SCAN && e->total_travel>10.0f*PI) ||
            e->scan_travel>8.0f ||
            (e->status.phase>=MOTOR_TUNING_FINE_SCAN &&
             fabsf(difference((float)e->result.direction*in->raw_angle_rad,e->result.anchor_rad))>.5f)) {
            finish(e,MOTOR_TUNING_FAILED,MOTOR_TUNING_TRAVEL); return;
        }
    }
    if (e->status.phase==MOTOR_TUNING_IDENTIFY) identify(e,in,fresh);
    else if (e->status.phase==MOTOR_TUNING_OFFSET_HOLD) hold(e,in,fresh);
    else scan(e,in,fresh);
    update_progress(e,in->now_us);
}
void motor_tuning_cancel(motor_tuning_t *e, motor_tuning_reason_t reason)
{
    if (e && e->status.state==MOTOR_TUNING_RUNNING)
        finish(e,MOTOR_TUNING_CANCELLED,reason==MOTOR_TUNING_HOST_TIMEOUT ? reason : MOTOR_TUNING_USER_CANCEL);
}
const motor_tuning_output_t *motor_tuning_get_output(const motor_tuning_t *e) { return e ? &e->output : NULL; }
const motor_tuning_status_t *motor_tuning_get_status(const motor_tuning_t *e) { return e ? &e->status : NULL; }
const motor_tuning_result_t *motor_tuning_get_result(const motor_tuning_t *e) { return e ? &e->result : NULL; }
