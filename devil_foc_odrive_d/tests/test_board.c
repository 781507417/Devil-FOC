/* Compile the real board implementation, exposing private state only inside
 * this test translation unit. No hardware or simulated SPI success implied. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
/* Avoid the Windows CRT abort dialog in unattended fault-injection tests. */
#undef assert
#define assert(x) do { if (!(x)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
#include "../Board/Src/motor_board.c"
#include "motor_feedback.h"
#include "motor_impedance.h"
#include "motor_current_impedance.h"
#include "motor_runtime_gains.h"
uint32_t mock_primask, test_ipsr, SystemCoreClock = 168000000U;
TIM_TypeDef mock_tim1,mock_tim8;
ADC_TypeDef mock_adc[3];
ADC_HandleTypeDef hadc1={ADC1,0},hadc2={ADC2,0},hadc3={ADC3,0};
SPI_HandleTypeDef hspi3;
GPIO_TypeDef mock_gpio,mock_gpioa;
mock_dwt_t mock_dwt;
mock_debug_t mock_debug;
static bool inspect_publication;
static unsigned unlock_count;
static uint32_t mock_tick;
static bool sampling_ok = true;
static bool fixture_boot;
static bool mock_nfault_high=true;
static unsigned encoder_init_count, driver_init_count;
static bool mock_encoder_ok[BOARD_MOTOR_COUNT];
static float mock_encoder_angle[BOARD_MOTOR_COUNT];
static uint32_t mock_encoder_delay[BOARD_MOTOR_COUNT];
static bool flash_fail;
static bool fault_during_read;
static uint8_t flash_bytes[MOTOR_CONFIG_STORE_REGION_SIZE];
static bool flash_read(void *c,uint32_t o,void *p,uint32_t n) {
    (void)c; if(o>MOTOR_CONFIG_STORE_REGION_SIZE || n>MOTOR_CONFIG_STORE_REGION_SIZE-o) return false;
    if(fault_during_read) { fault_during_read=false; board_fault_set(BOARD_FAULT_BIT_DRIVER); }
    memcpy(p,flash_bytes+o,n); return true;
}
static bool flash_word(void *c,uint32_t o,uint32_t v) {
    uint32_t old; (void)c;
    if(flash_fail || o>MOTOR_CONFIG_STORE_REGION_SIZE-4U || (o&3U)) return false;
    memcpy(&old,flash_bytes+o,4U);
    if((old&v)!=v) return false;
    memcpy(flash_bytes+o,&v,4U); return true;
}
static bool flash_erase(void *c,uint32_t sector) {
    (void)c; if(sector>1U) return false;
    memset(flash_bytes+sector*MOTOR_CONFIG_STORE_SECTOR_SIZE,255,MOTOR_CONFIG_STORE_SECTOR_SIZE); return true;
}
motor_config_store_backend_t motor_flash_backend(void) {
    motor_config_store_backend_t b={NULL,flash_read,flash_word,flash_erase}; return b;
}
uint32_t motor_flash_boot_id(void) { return 0x12345678UL; }
void mock_unlock(uint32_t mask) {
    ++unlock_count;
    if (inspect_publication) {
        /* Every interrupt-enable boundary must see a complete active ident. */
        assert(ident.state == 1U);
        assert(active_job.kind == MOTOR_JOB_TUNE && job_busy());
        assert(!tuning_started && identify_only && ident.reason == 0U);
    }
    mock_primask = mask;
}
uint32_t HAL_GetTick(void) { return mock_tick; }
uint32_t HAL_RCC_GetHCLKFreq(void) { return SystemCoreClock; }
void HAL_Delay(uint32_t n) { (void)n; }
void HAL_GPIO_WritePin(GPIO_TypeDef *p,uint16_t n,GPIO_PinState s) {(void)p;(void)n;(void)s;}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port,uint16_t pin) {
    assert(port==DRV8301_NFAULT_GPIO_Port && pin==DRV8301_NFAULT_Pin);
    return mock_nfault_high?GPIO_PIN_SET:GPIO_PIN_RESET;
}
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *p,uint32_t *d,uint32_t n) {
    assert(p==&hadc2 && d==(uint32_t *)regular_adc && n==BOARD_MOTOR_COUNT+1U);
#if BOARD_MOTOR_COUNT == 2U
    if (fixture_boot) mock_tim8.CR1|=TIM_CR1_CEN; /* TIM1 TRGO starts TIM8 on the board. */
#endif
    return sampling_ok?HAL_OK:HAL_ERROR;
}
HAL_StatusTypeDef HAL_ADCEx_InjectedStart_IT(ADC_HandleTypeDef *p) {(void)p;return sampling_ok?HAL_OK:HAL_ERROR;}
HAL_StatusTypeDef HAL_ADCEx_InjectedStop_IT(ADC_HandleTypeDef *p) {(void)p;return HAL_OK;}
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *p) {(void)p;return HAL_OK;}
bool motor_encoder_init(motor_encoder_t *p,SPI_HandleTypeDef *s,GPIO_TypeDef *g,uint16_t n) {
    if (!fixture_boot) return false;
    assert(encoder_init_count<BOARD_MOTOR_COUNT && p==&encoders[encoder_init_count] && s==&hspi3);
#if BOARD_MOTOR_COUNT == 2U
    assert(g==GPIOA && n==(encoder_init_count==0U?GPIO_PIN_2:GPIO_PIN_3));
#else
    assert(g==AS5047_CS_GPIO_Port && n==AS5047_CS_Pin);
#endif
    ++encoder_init_count;
    return true;
}
bool motor_driver_init(motor_driver_t *p,SPI_HandleTypeDef *s,GPIO_TypeDef *g,uint16_t n) {
    if (!fixture_boot) return false;
    assert(driver_init_count<BOARD_MOTOR_COUNT && p==&drivers[driver_init_count] && s==&hspi3);
    assert(g==DRV8301_CS_GPIO_Port && n==(driver_init_count==0U?DRV8301_CS_Pin:DRV8301_2_CS_Pin));
    ++driver_init_count;
    return true;
}
bool motor_encoder_read(motor_encoder_t *p,float *v) {
    unsigned axis=(unsigned)(p-encoders);
    assert(axis<BOARD_MOTOR_COUNT);
    mock_dwt.CYCCNT+=mock_encoder_delay[axis];
    if(!mock_encoder_ok[axis]) return false;
    *v=mock_encoder_angle[axis]; return true;
}
bool motor_driver_configure(motor_driver_t *p) {(void)p;return fixture_boot;}
bool motor_driver_status(motor_driver_t *p) {(void)p;return false;}
static void reset_board(void) {
    unsigned i;
    memset(&ident,0,sizeof(ident));
    memset(mailboxes,0,sizeof(mailboxes));
    memset(impedance_receipts,0,sizeof(impedance_receipts));
    memset(current_impedance_receipts,0,sizeof(current_impedance_receipts));
    memset(gain_receipts,0,sizeof(gain_receipts));gain_pending=false;
    memset(g_motors,0,sizeof(g_motors));
    memset(&mock_tim1,0,sizeof(mock_tim1));
    memset(&mock_tim8,0,sizeof(mock_tim8));
    memset(&feedback_transaction,0,sizeof(feedback_transaction));
    memset(&electrical,0,sizeof(electrical));
    memset(pwm_feedback,0,sizeof(pwm_feedback));
    memset(pwm_voltage_state,0,sizeof(pwm_voltage_state));
    memset(&mock_dwt,0,sizeof(mock_dwt));
    memset(pwm_sample_window,0,sizeof(pwm_sample_window));
    memset(service_seen,0,sizeof(service_seen));
    memset(encoder_service,0,sizeof(encoder_service));
    memset((void *)g_axis_first_fault,0,sizeof(g_axis_first_fault));
    memset((void *)g_axis_timing,0,sizeof(g_axis_timing));
    memset(mock_encoder_ok,0,sizeof(mock_encoder_ok));
    memset(mock_encoder_delay,0,sizeof(mock_encoder_delay));
    adc_ready_mask=adc_desync_streak=0U; adc_cycle_valid=false;
    mock_nfault_high=true;
    isr_command_ran=false;
    mock_debug.DEMCR=CoreDebug_DEMCR_TRCENA_Msk;
    mock_dwt.CTRL=DWT_CTRL_CYCCNTENA_Msk;
    g_board_fault_reason=0U;
    g_board_first_fault_reason=g_board_first_fault_sample=0U;
    memset(&active_job,0,sizeof(active_job));
    maintenance=false; config_revision=1U; mock_tick=0U;
    board_boot_nonce=0x12345678UL; saved_exists=false; saved_revision_valid=false;
    job_irreversible=false; tuning_started=false; identify_only=false; sampling_ok=true; flash_fail=false; fault_during_read=false;
    memset(flash_bytes,255,sizeof(flash_bytes));
    g_current_sample_count=0U; last_bus_tick=0U; last_adc_tick=0U;
    board_ready=true; bus_ready=true; board_fault=false;
    regular_adc[BOARD_BUS_ADC_INDEX]=1500U; /* ~23 V */
    mock_primask=0U; unlock_count=0U; inspect_publication=false;
    for(i=0;i<BOARD_MOTOR_COUNT;++i) {
        current_adc[i][0]=current_adc[i][1]=2048U;
        foc_default_config(&g_motors[i].config);
        g_motors[i].config.current_period_s=BOARD_CURRENT_PERIOD_S;
        g_motors[i].config.speed_divider=BOARD_CONTROL_HZ/1000U;
        g_motors[i].config.encoder_timeout_ticks=BOARD_CONTROL_HZ/200U;
        g_motors[i].initialized=true;
        g_motors[i].config.modulation_limit=BOARD_MODULATION_LIMIT;
        g_motors[i].config.bus_min_v=8.0f;
        g_motors[i].config.bus_max_v=30.0f;
        g_motors[i].state=FOC_STOPPED;
        g_motors[i].current_calibrated=true;
        g_motors[i].offset_b=g_motors[i].offset_c=2048.0f;
        g_motors[i].encoder_valid=true;
        g_motors[i].port.context=pwm_timers[i];
        g_motors[i].port.set_enabled=enable_pwm;
        g_motors[i].port.set_pwm=write_pwm;
        /* Direct tuning helper tests represent a valid ADC write window. */
        pwm_timers[i]->CNT=BOARD_PWM_PERIOD_TICKS-600U;
        pwm_timers[i]->CR1=TIM_CR1_DIR;
        pwm_sample_window[i].counter=pwm_timers[i]->CNT;
        pwm_sample_window[i].down=pwm_sample_window[i].active=true;
        g_axis_timing[i].min_sample_ticks=g_axis_timing[i].min_write_ticks=UINT32_MAX;
    }
}
static float test_wrap(float a) {
    a=fmodf(a,FOC_TWO_PI); return a<0.0f?a+FOC_TWO_PI:a;
}

static void test_hardware_variant(void) {
    reset_board();
    fixture_boot=true;
    encoder_init_count=driver_init_count=0U;
    assert(motor_board_init());
    fixture_boot=false;
    assert(encoder_init_count==BOARD_MOTOR_COUNT && driver_init_count==BOARD_MOTOR_COUNT);
    assert(fabsf(g_motors[0].config.current_amp_per_count-BOARD_ADC_REFERENCE_V/(4095.0f*BOARD_SHUNT_OHM*BOARD_CURRENT_GAIN))<1e-7f);
    assert(fabsf(g_motors[0].config.current_period_s-BOARD_CURRENT_PERIOD_S)<1e-10f);
#if BOARD_MOTOR_COUNT == 2U
    assert(fabsf(g_motors[0].config.speed_loop.kp-0.20f)<1e-7f && fabsf(g_motors[1].config.speed_loop.ki-0.12f)<1e-7f);
    assert(g_motors[0].config.position_loop.kp==20.0f && g_motors[1].config.position_loop.ki==0.0f);
    assert(g_motors[0].config.speed_limit_rad_s==20.0f);
#else
    assert(fabsf(g_motors[0].config.speed_loop.kp-0.02f)<1e-7f);
    assert(fabsf(g_motors[0].config.speed_loop.ki-0.2f)<1e-7f);
    assert(g_motors[0].config.position_loop.kp==5.0f && g_motors[0].config.speed_limit_rad_s==100.0f);
#endif
    assert(mock_tim1.CR1&TIM_CR1_CEN);
    assert(!(mock_tim1.BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE)));
#if BOARD_MOTOR_COUNT == 2U
    assert(mock_tim8.CR1&TIM_CR1_CEN);
    assert(!(mock_tim8.BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE)));
#else
    assert(mock_tim8.CR1==0U && mock_tim8.CCER==0U);
#endif
    mock_tim8.BDTR=TIM_BDTR_MOE|TIM_BDTR_AOE;
    motor_board_emergency_stop();
#if BOARD_MOTOR_COUNT == 2U
    assert(mock_tim8.BDTR==0U);
#else
    assert(mock_tim8.BDTR==(TIM_BDTR_MOE|TIM_BDTR_AOE));
#endif
}
static float test_delta(float a,float b) {
    float d=test_wrap(a-b); return d>FOC_PI?d-FOC_TWO_PI:d;
}
/* Deterministic integration fixture, not a mechanical-performance model.
 * Open-loop encoder follows the actual PWM vector decoded from timer CCRs;
 * closed-loop response follows the installed FOC target at a bounded speed.
 * This catches skipped candidate installation at the real engine/board seam. */
static void test_complete_board_tuning(int direction, bool save_fails, bool shadow, unsigned encoder_ticks) {
    unsigned tick;
    uint8_t previous_progress=0U;
    bool identify_progressed=false;
    float angle=test_wrap((float)direction*0.4f/7.0f), field=0.0f, previous_field=0.0f;
    reset_board();
    if(shadow) {
        g_motors[0].config.feedback.source=FOC_FEEDBACK_ENCODER_WITH_OBSERVER;
        g_motors[0].config.feedback.resistance_ohm=0.5f;
        g_motors[0].config.feedback.inductance_h=0.001f;
        g_motors[0].config.feedback.flux_linkage_wb=0.005f;
        g_motors[0].config.feedback.if_current_a=1.5f;
        g_motors[0].config.feedback.align_current_a=1.5f;
        assert(foc_config_valid(&g_motors[0].config));
    }
    flash_fail=save_fails;
    g_motors[0].current_calibrated=false; /* one command must also calibrate */
    mailboxes[0].angle=angle; mailboxes[0].speed=0.0f;
    assert(motor_board_job_start(board_boot_nonce,100U,config_revision,MOTOR_JOB_TUNE,0U,0U,1U)==MOTOR_JOB_OK);
    for(tick=0U; tick<700000U && job_busy(); ++tick) {
        foc_motor_t *m=&g_motors[0];
        float phase_current=0.0f;
        mock_tick=tick/(BOARD_CONTROL_HZ/1000U);
        mock_dwt.CYCCNT+=2U*BOARD_PWM_PERIOD_TICKS;
        if((tick%(BOARD_CONTROL_HZ/1000U))==0U) HAL_ADC_ConvCpltCallback(&hadc2);
        if((tick%encoder_ticks)==0U) {
            float encoder_dt=(float)encoder_ticks*BOARD_CURRENT_PERIOD_S;
            float old=angle;
            if(m->output_enabled && m->state==FOC_STOPPED) {
                float a=(float)mock_tim1.CCR1/BOARD_PWM_PERIOD_TICKS;
                float b=(float)mock_tim1.CCR2/BOARD_PWM_PERIOD_TICKS;
                float c=(float)mock_tim1.CCR3/BOARD_PWM_PERIOD_TICKS;
                float alpha=(2.0f*a-b-c)/3.0f, beta=(b-c)*0.577350269f;
                if(alpha*alpha+beta*beta>1e-8f) {
                    float next=atan2f(beta,alpha);
                    field+=test_delta(next,previous_field); previous_field=next;
                    angle=test_wrap((float)direction*(field+0.4f)/7.0f);
                }
            } else if(m->state==FOC_RUNNING) {
                float delta=test_delta((float)m->config.encoder_direction*m->target,angle);
                if(delta>encoder_dt) delta=encoder_dt;
                if(delta< -encoder_dt) delta=-encoder_dt;
                angle=test_wrap(angle+delta);
            }
            mailboxes[0].angle=angle; mailboxes[0].speed=test_delta(angle,old)/encoder_dt;
            mailboxes[0].encoder_pending=true;
            HAL_ADC_ConvCpltCallback(&hadc2);
            if((tick%2000U)==0U) {
                motor_job_status_t status;
                assert(motor_board_job_get(board_boot_nonce,100U,&status)==MOTOR_JOB_OK);
            }
        }
        if(m->output_enabled) phase_current=0.1f+fabsf(test_delta(m->electrical_offset_rad,0.4f));
        mock_adc[0].JDR1=(uint32_t)(2048.0f+phase_current/m->config.current_amp_per_count);
        mock_adc[2].JDR1=(uint32_t)(2048.0f-0.3f*phase_current/m->config.current_amp_per_count);
        mock_adc[0].JDR2=2048U; mock_adc[2].JDR2=2048U;
        HAL_ADCEx_InjectedConvCpltCallback(&hadc1);
        HAL_ADCEx_InjectedConvCpltCallback(&hadc3);
        if((tick%(BOARD_CONTROL_HZ/1000U))==0U) board_job_service();
        assert(active_job.progress>=previous_progress && active_job.progress<=100U);
        previous_progress=active_job.progress;
        if(active_job.stage==MOTOR_STAGE_IDENTIFY && active_job.progress>10U) identify_progressed=true;
    }
    if(active_job.state!=(save_fails?MOTOR_JOB_FAILED:MOTOR_JOB_SUCCEEDED))
        fprintf(stderr,"board tune failed: stage=%u reason=%u engine=%u candidate=%u tick=%u\n",
            active_job.stage,active_job.reason,tuning.status.reason,tuning.status.candidate,tick);
    assert(active_job.state==(save_fails?MOTOR_JOB_FAILED:MOTOR_JOB_SUCCEEDED));
    assert(identify_progressed);
    if(save_fails) assert(active_job.reason==MOTOR_REASON_FLASH);
    assert((active_job.result_flags&(MOTOR_RESULT_RAM|MOTOR_RESULT_FLASH|MOTOR_RESULT_VALID))==(save_fails?9U:11U));
    assert(g_motors[0].config.pole_pairs==7U && g_motors[0].config.encoder_direction==direction);
    assert(fabsf(test_delta(g_motors[0].electrical_offset_rad,0.4f))<0.02f);
    assert(g_motors[0].electrical_offset_rad==tuning.result.best_offset_rad);
    assert(g_motors[0].config.current_limit_a==2.0f && g_motors[0].config.speed_limit_rad_s==100.0f);
    if(shadow) {
        assert(g_motors[0].config.feedback.source==FOC_FEEDBACK_ENCODER_WITH_OBSERVER);
        assert(g_motors[0].config.feedback.if_current_a==1.5f && g_motors[0].config.feedback.align_current_a==1.5f);
    }
    assert(g_motors[0].aligned && g_motors[0].current_calibrated);
    assert(g_motors[0].state==FOC_STOPPED && !g_motors[0].output_enabled && mock_tim1.BDTR==0U);
    assert(motor_board_job_cancel(board_boot_nonce,100U)==MOTOR_JOB_TOO_LATE);
    if(!save_fails) {
        config_boot_load();
        assert(g_motors[0].aligned && !g_motors[0].current_calibrated);
        assert(fabsf(test_delta(g_motors[0].electrical_offset_rad,0.4f))<0.02f);
    }
}
static void test_tuning_elapsed_feedback_guard(void) {
    reset_board();
    assert(motor_board_job_start(board_boot_nonce,100U,config_revision,MOTOR_JOB_TUNE,0U,0U,0U)==MOTOR_JOB_OK);
    mailboxes[0].encoder_pending=true;
    tuning_isr_step();
    assert(tuning_started && job_busy());
    /* Six real milliseconds with just one accepted ADC step must not look
     * like50us of fresh feedback. A new encoder event cannot hide the gap. */
    mock_dwt.CYCCNT+=168U*6000U;
    ++g_current_sample_count;
    mailboxes[0].encoder_pending=true;
    tuning_isr_step();
    assert(active_job.state==MOTOR_JOB_FAILED && active_job.reason==MOTOR_REASON_FEEDBACK);
    assert(!g_motors[0].output_enabled);
    reset_board();
    assert(motor_board_job_start(board_boot_nonce,101U,config_revision,MOTOR_JOB_TUNE,0U,0U,0U)==MOTOR_JOB_OK);
    mock_dwt.CYCCNT+=168U*6000U;
    tuning_isr_step(); /* no first fresh encoder: bounded wait, no excitation */
    assert(active_job.state==MOTOR_JOB_FAILED && active_job.reason==MOTOR_REASON_FEEDBACK);
    assert(!g_motors[0].output_enabled);
    /* DWT wrap is harmless; sub-microsecond remainders are not discarded. */
    mock_dwt.CYCCNT=0xffffff00U;
    assert(tuning_clock_reset());
    mock_dwt.CYCCNT+=167U; assert(tuning_now_us()==0U);
    mock_dwt.CYCCNT+=169U; assert(tuning_now_us()==2U);
    mock_dwt.CYCCNT+=168U*500U; assert(tuning_now_us()==502U);
}
static void feedback_write_candidate(uint32_t txn,const motor_feedback_config_t *config) {
    uint16_t field;
    motor_feedback_receipt_t receipt;
    for(field=1U;field<=32U;++field) {
        uint32_t bits;
        if(field==1U) bits=config->source;
        else if(field==2U) bits=config->observer;
        else memcpy(&bits,&config->values[field-3U],4U);
        assert(motor_board_feedback_field(board_boot_nonce,txn,field,bits,&receipt)==0U);
    }
    assert(receipt.received_bitmap==0xffffffffULL);
}
static void feedback_adc_tick(uint32_t counter) {
    unsigned i;
    mock_tick=(g_current_sample_count+1U)/(BOARD_CONTROL_HZ/1000U);
    mock_dwt.CYCCNT+=2U*BOARD_PWM_PERIOD_TICKS;
    for(i=0;i<BOARD_MOTOR_COUNT;++i) {
        pwm_timers[i]->CNT=counter;pwm_timers[i]->CR1|=TIM_CR1_DIR;
        if(pwm_timers[i]->BDTR&TIM_BDTR_AOE) pwm_timers[i]->BDTR|=TIM_BDTR_MOE;
    }
    mock_adc[0].JDR1=mock_adc[2].JDR1=mock_adc[0].JDR2=mock_adc[2].JDR2=2048U;
    HAL_ADC_ConvCpltCallback(&hadc2);
    HAL_ADCEx_InjectedConvCpltCallback(&hadc1);HAL_ADCEx_InjectedConvCpltCallback(&hadc3);
}
static bool delay_control_once;

static void test_dwt_detach_recovery(void) {
    reset_board();
    CoreDebug->DEMCR=0U;
    DWT->CTRL=0U;
    service_seen[0]=true;
    motor_board_service();
    assert(!board_fault && !service_seen[0]);
    assert((CoreDebug->DEMCR&CoreDebug_DEMCR_TRCENA_Msk) && (DWT->CTRL&DWT_CTRL_CYCCNTENA_Msk));
    DWT->CTRL=0U;
    mock_tim1.BDTR=TIM_BDTR_MOE;
    motor_board_service();
    assert(board_fault && (g_board_fault_reason&BOARD_FAULT_BIT_DEADLINE));
    assert(!(mock_tim1.BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE)));
    board_fault_set(BOARD_FAULT_BIT_NFAULT);
    assert(g_board_first_fault_reason==BOARD_FAULT_BIT_DEADLINE);
    assert(g_board_fault_reason&BOARD_FAULT_BIT_NFAULT);
}

static void test_electrical_sweep(void) {
    motor_electrical_status_t s;
    uint8_t axis=BOARD_MOTOR_COUNT-1U;
    unsigned tick;
    reset_board();
    regular_adc[BOARD_BUS_ADC_INDEX]=784U;
    g_current_isr_max_cycles=0U;
    assert(motor_board_electrical_start(board_boot_nonce,1U,1U,axis,0U,&s)==MOTOR_JOB_BUSY);
    g_current_isr_max_cycles=1000U;
    assert(motor_board_electrical_start(board_boot_nonce,1U,1U,axis,3U,&s)==MOTOR_JOB_BAD_VALUE);
    assert(motor_board_electrical_start(board_boot_nonce,1U,1U,axis,0U,&s)==MOTOR_JOB_OK);
    assert(!motor_board_command(axis,MOTOR_COMMAND_START,0.0f));
    assert(!motor_board_set_parameter(axis,0x0105U,1.0f));
    feedback_adc_tick(1000U);
    assert(g_motors[axis].output_enabled && electrical_running());
    assert(motor_board_command(0U,MOTOR_COMMAND_STOP,0.0f));
    assert(!(pwm_timers[axis]->BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE)));
    assert(motor_board_electrical_start(board_boot_nonce,1U,1U,axis,0U,&s)==MOTOR_JOB_OK);
    assert(s.state==ELECTRICAL_ABORTED && s.reason==ELECTRICAL_STOP);
    assert(motor_board_electrical_start(board_boot_nonce,1U,2U,axis,0U,&s)==MOTOR_JOB_OK);
    for(tick=0U;tick<23000U && electrical_running();++tick) feedback_adc_tick(1000U);
    assert(motor_board_electrical_status(board_boot_nonce,&s)==MOTOR_JOB_OK);
    assert(s.state==ELECTRICAL_DONE && s.points[0].samples==BOARD_CONTROL_HZ/50U && s.points[2].samples==4U*BOARD_CONTROL_HZ/5U);
    /* The same carrier delay has a larger phase at 10 kHz; compare the
     * phasor magnitude, not only its sine projection. */
    assert(hypotf(s.points[0].voltage_sin,s.points[0].voltage_cos)>0.03f*s.points[0].samples);
    assert(hypotf(s.points[0].voltage_sin,s.points[0].voltage_cos)<0.05f*s.points[0].samples);
    assert(s.points[0].current_sin==0.0f);
    assert(g_motors[axis].state==FOC_STOPPED && !g_motors[axis].output_enabled);
    assert(motor_board_electrical_start(board_boot_nonce,1U,3U,axis,0U,&s)==MOTOR_JOB_OK);
    feedback_adc_tick(1000U);
    current_adc[axis][0]=2600U; mock_dwt.CYCCNT+=2U*BOARD_PWM_PERIOD_TICKS;
    pwm_sample_window[axis].cycle=mock_dwt.CYCCNT;
    electrical_step();
    assert(motor_board_electrical_status(board_boot_nonce,&s)==MOTOR_JOB_OK);
    assert(s.state==ELECTRICAL_ABORTED && s.reason==ELECTRICAL_CURRENT);
    assert(!(pwm_timers[axis]->BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE)));
}
static void delayed_control_sincos(float angle,float *s,float *c) {
    board_sincos(angle,s,c);
    if(delay_control_once) {
        delay_control_once=false;
        /* One whole period passes before write_pwm: CNT/DIR alias the
         * accepted sample, and the three CCR stores themselves are fast. */
        mock_dwt.CYCCNT+=2U*BOARD_PWM_PERIOD_TICKS;
    }
}
static void start_encoder_axes(void) {
    unsigned axis;
    reset_board();
    for(axis=0;axis<BOARD_MOTOR_COUNT;++axis) {
        g_motors[axis].aligned=true;
        assert(motor_board_command((uint8_t)axis,MOTOR_COMMAND_START,0.0f));
    }
    feedback_adc_tick(1000U);
    for(axis=0;axis<BOARD_MOTOR_COUNT;++axis) {
        assert(!board_fault && g_motors[axis].output_enabled);
        assert(g_axis_timing[axis].min_sample_ticks==1000U && g_axis_timing[axis].min_write_ticks==1000U);
    }
}
static void assert_all_gates_off(uint32_t reason) {
    unsigned axis;
    assert(board_fault && (g_board_fault_reason&reason));
    for(axis=0;axis<BOARD_MOTOR_COUNT;++axis)
        assert(!(pwm_timers[axis]->BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE)));
}
static void test_encoder_deadline_and_sampling(void) {
    unsigned axis;
    uint32_t count;
    /* Exercise a missed write on either axis with its peer already running. */
    for(axis=0;axis<BOARD_MOTOR_COUNT;++axis) {
        start_encoder_axes();
        g_motors[axis].port.sincos=delayed_control_sincos;
        delay_control_once=true;
        assert(motor_board_command((uint8_t)axis,MOTOR_COMMAND_CURRENT,0.1f));
        feedback_adc_tick(1000U);
        assert(!delay_control_once);
        assert_all_gates_off(BOARD_FAULT_BIT_DEADLINE);
        assert(g_board_deadline_trace[1]==axis);
        assert(g_axis_timing[axis].max_cycles>=2U*BOARD_PWM_PERIOD_TICKS);
    }
    start_encoder_axes();
    feedback_adc_tick(100U);
    assert_all_gates_off(BOARD_FAULT_BIT_DEADLINE);
    start_encoder_axes();
    isr_command_ran=true;
    mock_dwt.CYCCNT=(SystemCoreClock/1000000U)*BOARD_ISR_BUDGET_US+1U;
    motor_board_check_deadline(0U);
    assert_all_gates_off(BOARD_FAULT_BIT_DEADLINE);
    start_encoder_axes();
    active_job.kind=MOTOR_JOB_TUNE; active_job.state=MOTOR_JOB_RUNNING;
    mock_dwt.CYCCNT=(SystemCoreClock/1000000U)*BOARD_ISR_BUDGET_US+1U;
    motor_board_check_deadline(0U);
    assert_all_gates_off(BOARD_FAULT_BIT_DEADLINE);
    start_encoder_axes();
    count=g_current_sample_count;
    HAL_ADCEx_InjectedConvCpltCallback(&hadc1);
    HAL_ADCEx_InjectedConvCpltCallback(&hadc1);
    assert_all_gates_off(BOARD_FAULT_BIT_ADC);
    assert(g_current_sample_count==count);
    start_encoder_axes();
    HAL_ADCEx_InjectedConvCpltCallback(&hadc1);
    mock_dwt.CYCCNT+=BOARD_PWM_PERIOD_TICKS/2U+1U;
    HAL_ADCEx_InjectedConvCpltCallback(&hadc3);
    assert_all_gates_off(BOARD_FAULT_BIT_ADC);
    start_encoder_axes();
    mock_dwt.CYCCNT+=2U*BOARD_PWM_PERIOD_TICKS;
    feedback_adc_tick(1000U);
    assert_all_gates_off(BOARD_FAULT_BIT_SAMPLE);
    reset_board();
    mock_dwt.CYCCNT=UINT32_MAX-3U*BOARD_PWM_PERIOD_TICKS;
    feedback_adc_tick(1000U);
    for(axis=0;axis<BOARD_MOTOR_COUNT;++axis) {
        g_motors[axis].aligned=true;
        assert(motor_board_command((uint8_t)axis,MOTOR_COMMAND_START,0.0f));
    }
    feedback_adc_tick(1000U); /* normal DWT wrap must not trip the cadence */
    feedback_adc_tick(1000U);
    assert(!board_fault);
#if BOARD_NFAULT_MONITOR
    mock_nfault_high=false;
    feedback_adc_tick(1000U);
    assert_all_gates_off(BOARD_FAULT_BIT_NFAULT);
#endif
}
static void test_axis_overcurrent_capture(void) {
    unsigned axis;
    for(axis=0;axis<BOARD_MOTOR_COUNT;++axis) {
        uint32_t first_sample;
        start_encoder_axes();
        g_motors[axis].target=0.2f;
        mock_dwt.CYCCNT+=2U*BOARD_PWM_PERIOD_TICKS;
        if(axis==0U) mock_adc[0].JDR1=4000U;
        else mock_adc[0].JDR2=4000U;
        HAL_ADCEx_InjectedConvCpltCallback(&hadc1);
        HAL_ADCEx_InjectedConvCpltCallback(&hadc3);
        assert(g_motors[axis].faults&FOC_FAULT_OVERCURRENT);
        assert(!g_motors[axis].output_enabled);
        assert(g_axis_first_fault[axis].faults&FOC_FAULT_OVERCURRENT);
        assert(g_axis_first_fault[axis].raw_b==4000U && g_axis_first_fault[axis].raw_c==2048U);
        assert(fabsf(g_axis_first_fault[axis].target-0.2f)<1e-7f);
        first_sample=g_axis_first_fault[axis].sample_count;
        feedback_adc_tick(1000U);
        assert(g_axis_first_fault[axis].sample_count==first_sample && g_axis_first_fault[axis].raw_b==4000U);
#if BOARD_MOTOR_COUNT == 2U
        assert(!g_motors[1U-axis].faults && g_motors[1U-axis].output_enabled);
#endif
    }
}
static void encoder_service_sample(uint32_t cycle) {
    mock_dwt.CYCCNT=cycle;
    last_adc_tick=last_bus_tick=mock_tick;
    motor_board_service();
}
static void test_encoder_service_isolation(void) {
    unsigned axis,tick;
    uint32_t cycle=UINT32_MAX-50000U;
    reset_board();
    for(axis=0;axis<BOARD_MOTOR_COUNT;++axis) {
        mock_encoder_ok[axis]=true;
        mock_encoder_angle[axis]=FOC_TWO_PI-0.002f-(float)axis;
    }
    encoder_service_sample(cycle);
    for(axis=0;axis<BOARD_MOTOR_COUNT;++axis) {
        assert(mailboxes[axis].encoder_pending && mailboxes[axis].speed==0.0f);
        mailboxes[axis].encoder_pending=false;
        g_motors[axis].state=FOC_RUNNING;
        mock_encoder_angle[axis]=axis==0?0.002f:mock_encoder_angle[axis]+0.004f;
    }
    cycle+=168000U; encoder_service_sample(cycle);
    for(axis=0;axis<BOARD_MOTOR_COUNT;++axis)
        assert(mailboxes[axis].encoder_pending && fabsf(mailboxes[axis].speed-0.8f)<0.001f);
    mailboxes[0].encoder_pending=false;
    mock_encoder_angle[0]=2.0f; /* valid-parity but impossible motion */
    cycle+=168000U; encoder_service_sample(cycle);
    assert(!mailboxes[0].encoder_pending && encoder_service[0].rejected_jumps==1U);
    assert(fabsf(encoder_service[0].angle-0.002f)<1e-7f);
#if BOARD_MOTOR_COUNT == 2U
    assert(mailboxes[1].encoder_pending && encoder_service[1].rejected_jumps==0U);
#endif
    mock_encoder_angle[0]=0.004f;
    cycle+=168000U; encoder_service_sample(cycle);
    assert(mailboxes[0].encoder_pending && encoder_service[0].rejected_jumps==1U);
    mailboxes[0].encoder_pending=false;
    mock_encoder_delay[0]=168001U;
    cycle+=168000U; encoder_service_sample(cycle);
    assert(!mailboxes[0].encoder_pending && encoder_service[0].rejected_reads==1U);
#if BOARD_MOTOR_COUNT == 2U
    assert(mailboxes[1].encoder_pending && encoder_service[1].rejected_reads==0U);
#endif
    /* Missing samples must expire even when the other encoder remains live. */
    start_encoder_axes();
    for(tick=0;tick<g_motors[0].config.encoder_timeout_ticks+2U;++tick) {
#if BOARD_MOTOR_COUNT == 2U
        mailboxes[1].encoder_pending=true;
        mailboxes[1].angle=0.0f; mailboxes[1].speed=0.0f;
#endif
        feedback_adc_tick(1000U);
    }
    assert(g_motors[0].faults&FOC_FAULT_ENCODER);
    assert(g_axis_first_fault[0].faults&FOC_FAULT_ENCODER);
    assert(g_axis_first_fault[0].raw_b==2048U && g_axis_first_fault[0].raw_c==2048U);
    assert(!g_motors[0].output_enabled && !(mock_tim1.BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE)));
#if BOARD_MOTOR_COUNT == 2U
    assert(g_motors[1].output_enabled && !g_motors[1].faults);
#endif
}
static void test_running_commands(void) {
    unsigned n,k;
    const motor_command_t commands[]={MOTOR_COMMAND_TORQUE,MOTOR_COMMAND_SPEED,MOTOR_COMMAND_POSITION,MOTOR_COMMAND_SPEED,MOTOR_COMMAND_TORQUE};
    const foc_mode_t modes[]={FOC_MODE_TORQUE,FOC_MODE_SPEED,FOC_MODE_POSITION,FOC_MODE_SPEED,FOC_MODE_TORQUE};
    const float values[]={0.1f,1.0f,0.1f,-1.0f,-0.1f};
    reset_board();
    g_motors[0].aligned=true;g_motors[0].config.torque_constant_nm_per_a=0.2f;
    assert(motor_board_command(0U,MOTOR_COMMAND_START,0.0f));
    feedback_adc_tick(1000U);
    assert(g_motors[0].state==FOC_RUNNING && g_motors[0].output_enabled);
    for(n=0U;n<sizeof(commands)/sizeof(commands[0]);++n) {
        assert(motor_board_command(0U,commands[n],values[n]));
        for(k=0U;k<25U;++k) {
            mailboxes[0].angle=0.0f;mailboxes[0].speed=0.0f;mailboxes[0].encoder_pending=true;
            feedback_adc_tick(1000U);
            assert(g_motors[0].state==FOC_RUNNING && g_motors[0].output_enabled && !board_fault);
        }
        assert(mailboxes[0].command_ok && g_motors[0].mode==modes[n]);
        assert(fabsf(g_motors[0].target-values[n])<1e-6f);
        assert(fabsf(g_motors[0].telemetry.q_target_a)<=g_motors[0].config.current_limit_a);
    }
    assert(config_revision==1U); /* runtime targets are not persistent config */
    assert(motor_board_command(0U,MOTOR_COMMAND_STOP,0.0f));
    feedback_adc_tick(1000U);
    assert(g_motors[0].state==FOC_STOPPED && !g_motors[0].output_enabled);
}
static void test_impedance_commands(void) {
    foc_impedance_target_t target={0.2f,0.0f,0.01f,0.5f,0.02f,10.0f,0.2f};
    motor_impedance_status_t status;
    uint32_t count;
    unsigned axis;
    reset_board();
    assert(motor_board_capabilities() & (1UL << 12));
    g_motors[0].config.torque_constant_nm_per_a=0.2f;
    assert(motor_board_capabilities()&MOTOR_CAP_IMPEDANCE);
    assert(motor_board_impedance_get(0U,0U,&status)==MOTOR_JOB_SESSION);
    assert(motor_board_impedance_get(board_boot_nonce,BOARD_MOTOR_COUNT,&status)==MOTOR_JOB_BAD_MOTOR);
    assert(motor_board_impedance_set(board_boot_nonce,1U,99U,0U,&target,&status)==MOTOR_JOB_REVISION);
    assert(motor_board_impedance_set(board_boot_nonce,0U,1U,0U,&target,&status)==MOTOR_JOB_BAD_VALUE);
    mailboxes[0].command_pending=true;
    assert(motor_board_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_BUSY);
    mailboxes[0].command_pending=false;
    assert(motor_board_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(status.last_request_id==1U && status.revision==1U && (status.flags&MOTOR_IMPEDANCE_TARGET_VALID));
    assert(!(status.flags&MOTOR_IMPEDANCE_ACTIVE) && !g_motors[0].output_enabled);
    assert(status.q_target_a==0.0f && status.torque_command_nm==0.0f);
    count=mailboxes[0].command_count;
    assert(motor_board_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(mailboxes[0].command_count==count);
    target.stiffness_nm_rad=0.6f;
    assert(motor_board_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_BAD_VALUE);
    target.stiffness_nm_rad=NAN;
    assert(motor_board_impedance_set(board_boot_nonce,2U,1U,0U,&target,&status)==MOTOR_JOB_BAD_VALUE);
    assert(g_motors[0].impedance_target.stiffness_nm_rad==0.5f);
    target.stiffness_nm_rad=0.5f;
    g_motors[0].aligned=true;
    assert(motor_board_command(0U,MOTOR_COMMAND_START,0.0f));
    feedback_adc_tick(1000U);
    assert(motor_board_impedance_get(board_boot_nonce,0U,&status)==MOTOR_JOB_OK);
    assert((status.flags&MOTOR_IMPEDANCE_ACTIVE) && status.mode==FOC_MODE_IMPEDANCE);
    target.stiffness_nm_rad=0.8f;
    assert(motor_board_impedance_set(board_boot_nonce,2U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    feedback_adc_tick(1000U);
    assert(g_motors[0].state==FOC_RUNNING && g_motors[0].output_enabled && config_revision==1U);
    assert(motor_board_command(0U,MOTOR_COMMAND_STOP,0.0f));
    assert(motor_board_impedance_set(board_boot_nonce,3U,1U,0U,&target,&status)==MOTOR_JOB_BUSY);
    feedback_adc_tick(1000U);
    assert(motor_board_impedance_get(board_boot_nonce,0U,&status)==MOTOR_JOB_OK);
    assert(status.last_request_id==2U && !(status.flags&MOTOR_IMPEDANCE_TARGET_VALID));
    assert(status.target.stiffness_nm_rad==0.0f && status.target.position_rad==0.0f);
    /* A delayed duplicate must not resurrect an old impedance after STOP. */
    assert(motor_board_impedance_set(board_boot_nonce,2U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(!(status.flags&MOTOR_IMPEDANCE_TARGET_VALID) && !g_motors[0].output_enabled);
    assert(motor_board_command(0U,MOTOR_COMMAND_START,0.0f));
    feedback_adc_tick(1000U);
    assert(!mailboxes[0].command_ok && !g_motors[0].output_enabled);
    for(axis=0U;axis<BOARD_MOTOR_COUNT;++axis) {
        g_motors[axis].config.torque_constant_nm_per_a=0.2f;
        assert(motor_board_impedance_set(board_boot_nonce,10U+axis,1U,(uint8_t)axis,&target,&status)==MOTOR_JOB_OK);
        assert(status.motor==axis && status.last_request_id==10U+axis);
    }
    active_job.state=MOTOR_JOB_RUNNING;
    assert(motor_board_impedance_set(board_boot_nonce,20U,1U,0U,&target,&status)==MOTOR_JOB_BUSY);
    active_job.state=MOTOR_JOB_IDLE;
    g_motors[0].config.feedback.source=FOC_FEEDBACK_SENSORLESS;
    assert(motor_board_impedance_set(board_boot_nonce,20U,1U,0U,&target,&status)==MOTOR_JOB_BAD_VALUE);
    reset_board();
    g_motors[0].config.torque_constant_nm_per_a=0.2f;
    assert(motor_board_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(motor_board_set_parameter(0U,0x0108U,0.25f));
    assert(config_revision==2U);
    assert(motor_board_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(status.revision==2U && !(status.flags&MOTOR_IMPEDANCE_TARGET_VALID));
    assert(motor_board_impedance_set(board_boot_nonce,2U,1U,0U,&target,&status)==MOTOR_JOB_REVISION);
    feedback_transaction.active=true;
    assert(motor_board_impedance_set(board_boot_nonce,2U,2U,0U,&target,&status)==MOTOR_JOB_BUSY);
    feedback_transaction.active=false;
    assert(motor_board_impedance_set(board_boot_nonce,2U,2U,0U,&target,&status)==MOTOR_JOB_OK);
    /* Gate faults may stop ADC updates; clear the intent immediately rather
     * than waiting for foc_step to observe the latched board fault. */
    g_motors[0].aligned=true;
    motor_board_emergency_stop();
    assert(!g_motors[0].impedance_target_valid && g_motors[0].impedance_target.stiffness_nm_rad==0.0f);
    assert(motor_board_impedance_get(board_boot_nonce,0U,&status)==MOTOR_JOB_OK);
    assert(status.state==FOC_FAULTED && !(status.flags&(MOTOR_IMPEDANCE_TARGET_VALID|MOTOR_IMPEDANCE_ACTIVE)));
    assert(!(status.flags&MOTOR_IMPEDANCE_ALIGNED));
    assert(status.target.torque_limit_nm==0.0f && status.q_target_a==0.0f);
    assert(motor_board_impedance_set(board_boot_nonce,3U,2U,0U,&target,&status)==MOTOR_JOB_BUSY);
}
static void test_current_impedance_commands(void) {
    foc_current_impedance_target_t target={0.2f,0.0f,0.01f,0.5f,0.02f,10.0f,0.2f};
    motor_current_impedance_status_t status;
    uint32_t count;
    unsigned axis;
    reset_board();
    assert(motor_board_capabilities() & (1UL << 12));
    assert(motor_board_capabilities()&MOTOR_CAP_CURRENT_IMPEDANCE);
    assert(motor_board_current_impedance_get(0U,0U,&status)==MOTOR_JOB_SESSION);
    assert(motor_board_current_impedance_get(board_boot_nonce,BOARD_MOTOR_COUNT,&status)==MOTOR_JOB_BAD_MOTOR);
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,99U,0U,&target,&status)==MOTOR_JOB_REVISION);
    assert(motor_board_current_impedance_set(board_boot_nonce,0U,1U,0U,&target,&status)==MOTOR_JOB_BAD_VALUE);
    mailboxes[0].command_pending=true;
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_BUSY);
    mailboxes[0].command_pending=false;
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(status.last_request_id==1U && status.revision==1U && (status.flags&MOTOR_CURRENT_IMPEDANCE_TARGET_VALID));
    assert(!(status.flags&MOTOR_CURRENT_IMPEDANCE_ACTIVE) && !g_motors[0].output_enabled);
    assert(status.q_target_a==0.0f && status.current_command_a==0.0f);
    count=mailboxes[0].command_count;
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(mailboxes[0].command_count==count);
    target.stiffness_a_rad=0.6f;
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_BAD_VALUE);
    target.stiffness_a_rad=NAN;
    assert(motor_board_current_impedance_set(board_boot_nonce,2U,1U,0U,&target,&status)==MOTOR_JOB_BAD_VALUE);
    assert(g_motors[0].current_impedance_target.stiffness_a_rad==0.5f);
    target.stiffness_a_rad=0.5f;
    g_motors[0].aligned=true;
    assert(motor_board_command(0U,MOTOR_COMMAND_START,0.0f));
    feedback_adc_tick(1000U);
    assert(motor_board_current_impedance_get(board_boot_nonce,0U,&status)==MOTOR_JOB_OK);
    assert((status.flags&MOTOR_CURRENT_IMPEDANCE_ACTIVE) && status.mode==FOC_MODE_CURRENT_IMPEDANCE);
    target.stiffness_a_rad=0.8f;
    assert(motor_board_current_impedance_set(board_boot_nonce,2U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    feedback_adc_tick(1000U);
    assert(g_motors[0].state==FOC_RUNNING && g_motors[0].output_enabled && config_revision==1U);
    assert(motor_board_command(0U,MOTOR_COMMAND_STOP,0.0f));
    assert(motor_board_current_impedance_set(board_boot_nonce,3U,1U,0U,&target,&status)==MOTOR_JOB_BUSY);
    feedback_adc_tick(1000U);
    assert(motor_board_current_impedance_get(board_boot_nonce,0U,&status)==MOTOR_JOB_OK);
    assert(status.last_request_id==2U && !(status.flags&MOTOR_CURRENT_IMPEDANCE_TARGET_VALID));
    assert(status.target.stiffness_a_rad==0.0f && status.target.position_rad==0.0f);
    /* A delayed duplicate must not resurrect an old current_impedance after STOP. */
    assert(motor_board_current_impedance_set(board_boot_nonce,2U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(!(status.flags&MOTOR_CURRENT_IMPEDANCE_TARGET_VALID) && !g_motors[0].output_enabled);
    assert(motor_board_command(0U,MOTOR_COMMAND_START,0.0f));
    feedback_adc_tick(1000U);
    assert(!mailboxes[0].command_ok && !g_motors[0].output_enabled);
    for(axis=0U;axis<BOARD_MOTOR_COUNT;++axis) {
        assert(motor_board_current_impedance_set(board_boot_nonce,10U+axis,1U,(uint8_t)axis,&target,&status)==MOTOR_JOB_OK);
        assert(status.motor==axis && status.last_request_id==10U+axis);
    }
    active_job.state=MOTOR_JOB_RUNNING;
    assert(motor_board_current_impedance_set(board_boot_nonce,20U,1U,0U,&target,&status)==MOTOR_JOB_BUSY);
    active_job.state=MOTOR_JOB_IDLE;
    g_motors[0].config.feedback.source=FOC_FEEDBACK_SENSORLESS;
    assert(motor_board_current_impedance_set(board_boot_nonce,20U,1U,0U,&target,&status)==MOTOR_JOB_BAD_VALUE);
    reset_board();
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(motor_board_set_parameter(0U,0x0107U,50.0f));
    assert(config_revision==2U);
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(status.revision==2U && !(status.flags&MOTOR_CURRENT_IMPEDANCE_TARGET_VALID));
    assert(motor_board_current_impedance_set(board_boot_nonce,2U,1U,0U,&target,&status)==MOTOR_JOB_REVISION);
    feedback_transaction.active=true;
    assert(motor_board_current_impedance_set(board_boot_nonce,2U,2U,0U,&target,&status)==MOTOR_JOB_BUSY);
    feedback_transaction.active=false;
    assert(motor_board_current_impedance_set(board_boot_nonce,2U,2U,0U,&target,&status)==MOTOR_JOB_OK);
    /* Gate faults may stop ADC updates; clear the intent immediately rather
     * than waiting for foc_step to observe the latched board fault. */
    g_motors[0].aligned=true;
    g_motors[0].current_impedance_integral_rad_s=0.25f;
    motor_board_emergency_stop();
    assert(!g_motors[0].current_impedance_target_valid && g_motors[0].current_impedance_target.stiffness_a_rad==0.0f);
    assert(g_motors[0].current_impedance_integral_rad_s==0.0f);
    assert(motor_board_current_impedance_get(board_boot_nonce,0U,&status)==MOTOR_JOB_OK);
    assert(status.state==FOC_FAULTED && !(status.flags&(MOTOR_CURRENT_IMPEDANCE_TARGET_VALID|MOTOR_CURRENT_IMPEDANCE_ACTIVE)));
    assert(!(status.flags&MOTOR_CURRENT_IMPEDANCE_ALIGNED));
    assert(status.target.current_limit_a==0.0f && status.q_target_a==0.0f);
    assert(motor_board_current_impedance_set(board_boot_nonce,3U,2U,0U,&target,&status)==MOTOR_JOB_BUSY);
}
static void test_current_impedance_separation_and_interlocks(void) {
    foc_current_impedance_target_t target={-0.1f,0.0f,0.0f,0.5f,0.02f,10.0f,0.2f};
    foc_impedance_target_t nm={0.2f,0.0f,0.0f,0.5f,0.02f,10.0f,0.2f};
    motor_current_impedance_status_t status;
    motor_impedance_status_t old;
    motor_runtime_gains_status_t gains;
    float values[3]={0.6f,25.0f,0.0f};
    uint8_t payload_before[CONFIG_PAYLOAD_LENGTH],payload_after[CONFIG_PAYLOAD_LENGTH];
    board_config_snapshot_t snapshot;
    uint32_t count;
    reset_board();
    assert(g_motors[0].config.torque_constant_nm_per_a==0.0f);
    config_snapshot(&snapshot);
    config_encode_from(&snapshot,payload_before);
    assert(motor_board_current_impedance_get(board_boot_nonce,0U,NULL)==MOTOR_JOB_BAD_VALUE);
    assert(motor_board_current_impedance_set(0U,1U,1U,0U,&target,&status)==MOTOR_JOB_SESSION);
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,BOARD_MOTOR_COUNT,&target,&status)==MOTOR_JOB_BAD_MOTOR);
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,NULL,&status)==MOTOR_JOB_BAD_VALUE);
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,NULL)==MOTOR_JOB_BAD_VALUE);
    maintenance=true;
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_BUSY);
    maintenance=false;
    ident.state=MOTOR_IDENT_RUNNING;
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_BUSY);
    ident.state=MOTOR_IDENT_IDLE;
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(status.mode==FOC_MODE_CURRENT_IMPEDANCE && status.target.position_rad>6.0f);
    config_snapshot(&snapshot);
    config_encode_from(&snapshot,payload_after);
    assert(memcmp(payload_before,payload_after,sizeof(payload_before))==0 && config_revision==1U);
    assert(motor_board_impedance_get(board_boot_nonce,0U,&old)==MOTOR_JOB_OK);
    assert(old.mode==FOC_MODE_CURRENT_IMPEDANCE && !(old.flags&3U));
    assert(old.target.torque_limit_nm==0.0f && old.torque_command_nm==0.0f);
    count=mailboxes[0].command_count;
    target.velocity_rad_s=-0.0f;
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_BAD_VALUE);
    target.velocity_rad_s=0.0f;
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,2U,0U,&target,&status)==MOTOR_JOB_BAD_VALUE);
    assert(mailboxes[0].command_count==count);
    g_motors[0].config.torque_constant_nm_per_a=0.2f;
    assert(motor_board_impedance_set(board_boot_nonce,1U,1U,0U,&nm,&old)==MOTOR_JOB_OK);
    assert(motor_board_current_impedance_get(board_boot_nonce,0U,&status)==MOTOR_JOB_OK);
    assert(status.mode==FOC_MODE_IMPEDANCE && !(status.flags&3U));
    assert(status.target.current_limit_a==0.0f && status.current_command_a==0.0f);
    /* Delayed duplicates cannot change the active control law in either direction. */
    assert(motor_board_current_impedance_set(board_boot_nonce,1U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(status.mode==FOC_MODE_IMPEDANCE && !(status.flags&3U));
    assert(motor_board_current_impedance_set(board_boot_nonce,2U,1U,0U,&target,&status)==MOTOR_JOB_OK);
    assert(motor_board_impedance_set(board_boot_nonce,1U,1U,0U,&nm,&old)==MOTOR_JOB_OK);
    assert(old.mode==FOC_MODE_CURRENT_IMPEDANCE && !(old.flags&3U));
    g_motors[0].config.torque_constant_nm_per_a=0.0f;
    g_motors[0].aligned=true;
    assert(motor_board_command(0U,MOTOR_COMMAND_START,0.0f));
    feedback_adc_tick(1000U);
    assert(g_motors[0].state==FOC_RUNNING && g_motors[0].output_enabled);
    assert(motor_board_current_impedance_get(board_boot_nonce,0U,&status)==MOTOR_JOB_OK);
    assert((status.flags&3U)==3U && status.current_command_a==status.q_target_a);
    assert(motor_board_runtime_gains_set(board_boot_nonce,10U,1U,0U,1U,0U,values,&gains)==MOTOR_JOB_BUSY);
    assert(motor_board_runtime_gains_set(board_boot_nonce,10U,1U,0U,2U,0U,values,&gains)==MOTOR_JOB_BUSY);
    assert(motor_board_runtime_gains_set(board_boot_nonce,10U,1U,0U,0U,0U,values,&gains)==MOTOR_JOB_OK);
    assert(motor_board_current_impedance_set(board_boot_nonce,3U,1U,0U,&target,&status)==MOTOR_JOB_BUSY);
    feedback_adc_tick(1000U);
    assert(config_revision==2U && g_motors[0].current_impedance_target_valid);
    assert(g_motors[0].state==FOC_RUNNING && g_motors[0].output_enabled);
    /* New runtime gains preserve an active target; stale new writes still fail. */
    assert(motor_board_current_impedance_set(board_boot_nonce,3U,1U,0U,&target,&status)==MOTOR_JOB_REVISION);
    bus_ready=false;
    assert(motor_board_current_impedance_set(board_boot_nonce,3U,2U,0U,&target,&status)==MOTOR_JOB_BUSY);
    bus_ready=true; mock_tick=last_adc_tick+3U;
    assert(motor_board_current_impedance_set(board_boot_nonce,3U,2U,0U,&target,&status)==MOTOR_JOB_BUSY);
}
static void test_feedback_transactions(void) {
    motor_feedback_receipt_t receipt;
    motor_feedback_page_t page;
    motor_feedback_config_t candidate,readback;
    motor_feedback_status_t status;
    foc_feedback_config_t model;
    uint8_t block[128];
    unsigned i;
    uint32_t revision;
    reset_board();
    assert(motor_board_feedback_begin(0U,1U,1U,0U,1U,&receipt)==MOTOR_JOB_SESSION);
    assert(motor_board_feedback_begin(board_boot_nonce,1U,2U,0U,1U,&receipt)==MOTOR_JOB_REVISION);
    mailboxes[BOARD_MOTOR_COUNT-1U].command_pending=true;
    assert(motor_board_feedback_begin(board_boot_nonce,1U,1U,0U,1U,&receipt)==MOTOR_JOB_BUSY);
    mailboxes[BOARD_MOTOR_COUNT-1U].command_pending=false;
    assert(motor_board_feedback_read(board_boot_nonce,1U,0U,0U,&page)==0U && page.length==96U);
    memcpy(block,page.data,96U);
    assert(motor_board_feedback_read(board_boot_nonce,1U,0U,1U,&page)==0U && page.length==32U);
    memcpy(block+96U,page.data,32U);
    assert(motor_feedback_decode_config(block,&candidate) && candidate.source==MOTOR_FEEDBACK_ENCODER);
    assert(candidate.values[0]==0.0f && candidate.values[1]==0.0f && candidate.values[2]==0.0f);
    assert(motor_board_feedback_begin(board_boot_nonce,1U,1U,0U,1U,&receipt)==0U);
    assert(!motor_board_set_parameter(0U,0x0101U,1.0f));
    assert(!motor_board_command(0U,MOTOR_COMMAND_START,0.0f));
    assert(motor_board_job_start(board_boot_nonce,99U,1U,MOTOR_JOB_SAVE,0U,0U,0U)==MOTOR_JOB_BUSY);
    assert(motor_board_feedback_field(board_boot_nonce,1U,3U,0x7fc00000U,&receipt)==MOTOR_JOB_BAD_VALUE);
    assert(motor_board_feedback_field(board_boot_nonce,1U,1U,2U,&receipt)==0U);
    candidate.source=2U;
    assert(motor_board_feedback_finish(board_boot_nonce,1U,1U,motor_feedback_config_crc(&candidate)^1U,&receipt)==MOTOR_JOB_BAD_VALUE);
    assert(motor_board_feedback_query(board_boot_nonce,1U,&receipt)==0U && receipt.state==MOTOR_FB_TXN_STAGING && receipt.reason==MOTOR_FB_REASON_CRC);
    assert(motor_board_feedback_finish(board_boot_nonce,1U,1U,motor_feedback_config_crc(&candidate),&receipt)==MOTOR_JOB_BAD_VALUE);
    assert(config_revision==1U && g_motors[0].config.feedback.source==FOC_FEEDBACK_ENCODER);
    assert(motor_board_feedback_query(board_boot_nonce,1U,&receipt)==0U && receipt.reason==MOTOR_FB_REASON_CONFIG);
    assert(motor_board_command(0U,MOTOR_COMMAND_STOP,0.0f));
    assert(motor_board_feedback_query(board_boot_nonce,1U,&receipt)==0U && receipt.state==MOTOR_FB_TXN_ABORTED);
    mailboxes[0].command_pending=false;
    foc_feedback_default_config(&model);
    model.source=FOC_FEEDBACK_SENSORLESS;model.resistance_ohm=0.5f;
    model.inductance_h=0.001f;model.flux_linkage_wb=0.005f;
    motor_feedback_from_foc(&model,&candidate);
    assert(motor_board_feedback_begin(board_boot_nonce,2U,1U,0U,1U,&receipt)==0U);
    feedback_write_candidate(2U,&candidate);
    assert(motor_board_feedback_finish(board_boot_nonce,2U,1U,motor_feedback_config_crc(&candidate),&receipt)==0U);
    assert(receipt.state==MOTOR_FB_TXN_APPLIED && receipt.current_revision==2U);
    assert(g_motors[0].config.feedback.source==FOC_FEEDBACK_SENSORLESS);
    assert(motor_board_feedback_read(board_boot_nonce,1U,0U,1U,&page)==MOTOR_JOB_REVISION);
    assert(motor_board_feedback_begin(board_boot_nonce,3U,2U,0U,1U,&receipt)==0U);
    assert(motor_board_feedback_finish(board_boot_nonce,3U,1U,motor_feedback_config_crc(&candidate),&receipt)==0U);
    assert(receipt.state==MOTOR_FB_TXN_UNCHANGED && config_revision==2U);
    assert(motor_board_feedback_begin(board_boot_nonce,4U,2U,0U,1U,&receipt)==0U);
    mock_tick=4999U;
    assert(motor_board_feedback_finish(board_boot_nonce,4U,1U,motor_feedback_config_crc(&candidate)^1U,&receipt)==MOTOR_JOB_BAD_VALUE);
    mock_tick=5000U;
    assert(motor_board_feedback_query(board_boot_nonce,0U,&receipt)==0U && receipt.state==MOTOR_FB_TXN_EXPIRED);
    assert(motor_board_feedback_begin(board_boot_nonce,5U,2U,0U,1U,&receipt)==0U);
    ++config_revision; /* e.g. newly invalidated persisted zero, never silently overwrite */
    assert(motor_board_feedback_finish(board_boot_nonce,5U,1U,motor_feedback_config_crc(&candidate),&receipt)==MOTOR_JOB_REVISION);
    assert(motor_board_feedback_query(board_boot_nonce,5U,&receipt)==0U && receipt.state==MOTOR_FB_TXN_REJECTED);
    assert(!feedback_busy());
    mock_tick=0U;revision=config_revision;
    g_motors[0].encoder_valid=false;
    assert(!motor_board_command(0U,MOTOR_COMMAND_START,0.0f));
    assert(!motor_board_command(0U,MOTOR_COMMAND_ALIGN,0.0f));
    assert(!motor_board_command(0U,MOTOR_COMMAND_POSITION,1.0f));
    assert(!motor_board_identify_start());
    assert(motor_board_job_start(board_boot_nonce,10U,revision,MOTOR_JOB_TUNE,0U,0U,0U)==MOTOR_JOB_BAD_VALUE);
    assert(motor_board_sensorless_start(board_boot_nonce,revision,0U,FOC_MODE_POSITION,1.0f,0U,&status)==MOTOR_JOB_BAD_VALUE);
    assert(motor_board_sensorless_start(board_boot_nonce,revision,0U,FOC_MODE_SPEED,30.0f,0U,&status)==0U);
    assert(status.flags&MOTOR_FB_ACTIVE);
    assert(status.run_id==1U && !(status.flags&MOTOR_FB_VALID_REFERENCE));
    assert(!g_motors[0].output_enabled);
    assert(motor_board_sensorless_start(board_boot_nonce,revision,0U,FOC_MODE_SPEED,30.0f,0U,&status)==MOTOR_JOB_BUSY);
    for(i=0U;i<4U;++i) feedback_adc_tick(1000U);
    assert(!board_fault && g_motors[0].output_enabled && g_motors[0].state==FOC_RUNNING);
    assert(pwm_voltage_state[0]==MOTOR_PWM_VALID);
    assert(motor_board_feedback_begin(board_boot_nonce,6U,revision,0U,1U,&receipt)==MOTOR_JOB_BUSY);
    assert(motor_board_command(0U,MOTOR_COMMAND_SPEED,40.0f));
    assert(motor_board_command(0U,MOTOR_COMMAND_STOP,0.0f));
    feedback_adc_tick(1000U);
    assert(!g_motors[0].output_enabled && g_motors[0].state==FOC_STOPPED && !g_motors[0].sensorless_active);
    assert(motor_board_sensorless_start(board_boot_nonce,revision,0U,FOC_MODE_SPEED,30.0f,0U,&status)==0U);
    feedback_adc_tick(100U); /* late preload must close gate even in command runs */
    assert(board_fault && !(mock_tim1.BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE)));
    assert(g_board_fault_reason&BOARD_FAULT_BIT_DEADLINE);
    assert(motor_board_feedback_status(board_boot_nonce,0U,&status)==0U && status.reason==MOTOR_FB_FAILURE_TIMING);
    reset_board();
    g_motors[0].config.feedback=model;
    g_motors[0].port.sincos=delayed_control_sincos;
    assert(motor_board_sensorless_start(board_boot_nonce,config_revision,0U,FOC_MODE_SPEED,30.0f,0U,&status)==0U);
    mailboxes[0].command_pending=true;
    mailboxes[0].command=MOTOR_COMMAND_SPEED;mailboxes[0].value=30.0f;
    delay_control_once=true;
    feedback_adc_tick(1000U);
    assert(!delay_control_once && isr_command_ran);
    assert(board_fault && (g_board_fault_reason&BOARD_FAULT_BIT_DEADLINE));
    assert(!(mock_tim1.BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE)));
    reset_board();
    motor_feedback_from_foc(&g_motors[0].config.feedback,&readback);
    assert(readback.source==MOTOR_FEEDBACK_ENCODER);
}
static void test_current_impedance_ki_config(void) {
    const uint16_t id=MOTOR_PARAM_CURRENT_IMPEDANCE_KI;
    uint8_t payload[CONFIG_PAYLOAD_LENGTH];
    board_config_snapshot_t decoded;
    unsigned axis;
    float actual;
    reset_board();
    assert(LOOP_PARAMS_LEN==27U && DIRECT_PARAMS_LEN==23U);
    for(axis=0U;axis<BOARD_MOTOR_COUNT;++axis) {
        float gain=0.125f + (float)axis;
        assert(motor_board_get_parameter((uint8_t)axis,id,&actual) && actual==0.0f);
        g_motors[axis].current_impedance_integral_rad_s=0.25f;
        assert(motor_board_set_parameter((uint8_t)axis,id,gain));
        assert(g_motors[axis].current_impedance_integral_rad_s==0.0f);
        assert(motor_board_get_parameter((uint8_t)axis,id,&actual) && actual==gain);
    }
    assert(config_revision==1U+BOARD_MOTOR_COUNT);
    assert(!motor_board_set_parameter(0U,id,NAN));
    assert(!motor_board_set_parameter(0U,id,INFINITY));
    assert(!motor_board_set_parameter(0U,id,-0.01f));
    assert(!motor_board_set_parameter(0U,id,1000.01f));
    assert(config_revision==1U+BOARD_MOTOR_COUNT);
    g_motors[BOARD_MOTOR_COUNT-1U].output_enabled=true;
    assert(!motor_board_set_parameter(0U,id,1.0f));
    g_motors[BOARD_MOTOR_COUNT-1U].output_enabled=false;
    assert(config_encode(payload)==8U+402U*BOARD_MOTOR_COUNT);
    assert(config_decode(payload,sizeof(payload),&decoded));
    for(axis=0U;axis<BOARD_MOTOR_COUNT;++axis)
        assert(decoded.config[axis].current_impedance_ki_a_s_rad==0.125f+(float)axis);
    assert(!config_decode(payload,sizeof(payload)-6U,&decoded));
    payload[0]=4U;
    assert(!config_decode(payload,sizeof(payload),&decoded));
    payload[0]=3U; payload[1]=0U;
    assert(!config_decode(payload,sizeof(payload),&decoded));
    payload[1]=BOARD_MOTOR_COUNT; payload[2]=44U;
    assert(!config_decode(payload,sizeof(payload),&decoded));
    payload[2]=45U; payload[8U+268U]=0x31U; /* Global filter is not allowed here. */
    assert(!config_decode(payload,sizeof(payload),&decoded));
    payload[8U+268U]=0x30U; /* Duplicate the previous ID. */
    assert(!config_decode(payload,sizeof(payload),&decoded));
}

#if BOARD_MOTOR_COUNT > 1
static void test_dual_sensorless_start(void) {
    foc_feedback_config_t model;
    motor_feedback_status_t status;
    reset_board();
    foc_feedback_default_config(&model);
    model.source=FOC_FEEDBACK_SENSORLESS;
    model.resistance_ohm=0.5f;
    model.inductance_h=0.001f;
    model.flux_linkage_wb=0.005f;
    g_motors[0].config.feedback=model;
    g_motors[1].config.feedback=model;
    assert(motor_board_sensorless_start(board_boot_nonce,config_revision,0U,
        FOC_MODE_SPEED,30.0f,0U,&status)==MOTOR_JOB_OK);
    assert(motor_board_sensorless_start(board_boot_nonce,config_revision,1U,
        FOC_MODE_SPEED,30.0f,0U,&status)==MOTOR_JOB_BUSY);
    g_motors[0].sensorless.phase=FOC_SENSORLESS_CLOSED;
    g_motors[0].output_enabled=true;
    mock_tim1.BDTR|=TIM_BDTR_MOE;
    g_motors[0].observer.output.valid=true;
    pwm_voltage_state[0]=MOTOR_PWM_VALID;
    g_motors[1].current_calibrated=false;
    assert(motor_board_sensorless_start(board_boot_nonce,config_revision,1U,
        FOC_MODE_SPEED,30.0f,MOTOR_FB_START_CALIBRATE,&status)==MOTOR_JOB_BUSY);
    g_motors[1].current_calibrated=true;
    assert(!motor_board_set_parameter(1U,0x0103U,0.1f));
    mailboxes[0].command_pending=true;
    assert(motor_board_sensorless_start(board_boot_nonce,config_revision,1U,
        FOC_MODE_SPEED,30.0f,0U,&status)==MOTOR_JOB_BUSY);
    mailboxes[0].command_pending=false;
    assert(motor_board_sensorless_start(board_boot_nonce,config_revision,1U,
        FOC_MODE_SPEED,30.0f,0U,&status)==MOTOR_JOB_OK);
    assert(g_motors[0].sensorless.phase==FOC_SENSORLESS_CLOSED && g_motors[0].output_enabled);
    assert(g_motors[1].sensorless_active && !g_motors[1].output_enabled);
    motor_board_emergency_stop();
    assert(!(mock_tim1.BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE)));
    assert(!(mock_tim8.BDTR&(TIM_BDTR_MOE|TIM_BDTR_AOE)));
}
#endif

static void test_feedback_legacy_migration(uint8_t version) {
    uint8_t old[CONFIG_PAYLOAD_LENGTH],latest[CONFIG_PAYLOAD_LENGTH];
    motor_config_store_t store;
    motor_config_store_info_t info;
    motor_config_status_t status;
    uint16_t length;
    unsigned axis;
    reset_board();store=config_store();
    g_motors[0].config.current_loop.kp=0.75f;
    g_motors[0].aligned=true;g_motors[0].electrical_offset_rad=0.6f;
    g_motors[0].config.feedback.align_current_a=0.25f;
    (void)config_encode(latest);
    memcpy(old,latest,8U); old[0]=version; old[2]=44U;
    for(axis=0U;axis<BOARD_MOTOR_COUNT;++axis) {
        memcpy(old+8U+268U*axis,latest+8U+274U*axis,268U);
        g_motors[axis].config.current_impedance_ki_a_s_rad=0.4f+(float)axis;
    }
    length=8U+268U*BOARD_MOTOR_COUNT;
    if(version==2U) {
        memcpy(old+length,latest+8U+274U*BOARD_MOTOR_COUNT,128U*BOARD_MOTOR_COUNT);
        length+=128U*BOARD_MOTOR_COUNT;
    }
    assert(motor_config_store_save(&store,old,length,config_payload_valid,NULL,&info)==MOTOR_CONFIG_STORE_OK);
    g_motors[0].config.feedback.source=FOC_FEEDBACK_SENSORLESS;
    g_motors[0].config.feedback.resistance_ohm=0.5f;
    config_boot_load();
    assert(g_motors[0].state==FOC_STOPPED && !g_motors[0].current_calibrated);
    assert(g_motors[0].config.current_loop.kp==0.75f && g_motors[0].aligned);
    assert(g_motors[0].config.feedback.source==FOC_FEEDBACK_ENCODER && g_motors[0].config.feedback.resistance_ohm==0.0f);
    if(version==2U) assert(g_motors[0].config.feedback.align_current_a==0.25f);
    for(axis=0U;axis<BOARD_MOTOR_COUNT;++axis)
        assert(g_motors[axis].config.current_impedance_ki_a_s_rad==0.0f);
    motor_board_config_status(&status);
    assert(status.schema==3U && !(status.flags&1U) && status.generation==1U);
    assert(status.saved_revision==status.ram_revision);
    assert(saved_payload[0]==3U);
    assert(motor_config_store_load(&store,latest,sizeof(latest),&length,config_payload_valid,NULL,&info)==MOTOR_CONFIG_STORE_OK);
    assert(latest[0]==version && info.generation==1U);
    assert(motor_board_job_start(board_boot_nonce,1U,config_revision,MOTOR_JOB_SAVE,0U,0U,0U)==0U);
    mock_tick=25U;board_job_service();assert(active_job.state==MOTOR_JOB_SUCCEEDED);
    assert(motor_config_store_load(&store,latest,sizeof(latest),&length,config_payload_valid,NULL,&info)==MOTOR_CONFIG_STORE_OK);
    assert(latest[0]==3U && length==CONFIG_PAYLOAD_LENGTH && info.generation==2U);
    config_boot_load();motor_board_config_status(&status);
    assert(!(status.flags&1U) && status.generation==2U);
    latest[8U+274U*BOARD_MOTOR_COUNT+3U]=1U; /* canonical reserved byte */
    assert(!config_payload_valid(NULL,latest,length));
}
static void test_runtime_gain_commands(void) {
    float values[3]={0.5f,0.7f,0.01f}, original;
    motor_runtime_gains_status_t s;
    foc_ctrl_t d,q;
    uint32_t count;
    reset_board();
    original=g_motors[0].config.current_loop.kp;
    assert(motor_board_runtime_gains_set(board_boot_nonce,1,1,0,0,0,values,&s)==0);
    assert(s.request_state==MOTOR_GAIN_QUEUED && s.applied_revision==0 && config_revision==1);
    assert(g_motors[0].config.current_loop.kp==original);
    assert(!motor_board_set_parameter(0,0x0101,0.4f));
    assert(!motor_board_command(0,MOTOR_COMMAND_START,0));
    assert(motor_board_runtime_gains_set(board_boot_nonce,2,1,0,0,0,values,&s)==MOTOR_JOB_BUSY);
    g_motors[0].d_ctrl.integral=0.8f;g_motors[0].q_ctrl.z2=0.4f;
    d=g_motors[0].d_ctrl;q=g_motors[0].q_ctrl;
    isr_command_ran=false;
    feedback_adc_tick(1000);
    assert(motor_board_runtime_gains_get(board_boot_nonce,1,0,0,&s)==0);
    assert(s.request_state==MOTOR_GAIN_APPLIED && s.applied_revision==2 && s.current_revision==2);
    assert(s.applied_sample_count==1 && (s.flags&MOTOR_GAIN_CURRENT_MATCHES));
    assert(g_motors[0].config.current_loop.kp==0.5f && !isr_command_ran);
    assert(memcmp(&d,&g_motors[0].d_ctrl,sizeof(d))==0 && memcmp(&q,&g_motors[0].q_ctrl,sizeof(q))==0);
    count=g_current_sample_count;
    assert(motor_board_runtime_gains_set(board_boot_nonce,1,1,0,0,0,values,&s)==0);
    assert(s.applied_sample_count==count && config_revision==2);
    values[0]=0.6f;
    assert(motor_board_runtime_gains_set(board_boot_nonce,1,1,0,0,0,values,&s)==MOTOR_JOB_BAD_VALUE);
    assert(motor_board_runtime_gains_set(board_boot_nonce,2,1,0,0,0,values,&s)==MOTOR_JOB_REVISION);
    values[0]=0.5f;
    assert(motor_board_runtime_gains_set(board_boot_nonce,2,2,0,0,0,values,&s)==0);
    feedback_adc_tick(1000);
    assert(motor_board_runtime_gains_get(board_boot_nonce,2,0,0,&s)==0);
    assert(s.request_state==MOTOR_GAIN_APPLIED && (s.flags&MOTOR_GAIN_UNCHANGED) && config_revision==2);
    values[0]=0.6f;
    assert(motor_board_runtime_gains_set(board_boot_nonce,3,2,0,0,0,values,&s)==0);
    assert(motor_board_command(0,MOTOR_COMMAND_STOP,0));
    assert(motor_board_runtime_gains_get(board_boot_nonce,3,0,0,&s)==0);
    assert(s.request_state==MOTOR_GAIN_CANCELLED && s.reason==MOTOR_REASON_CANCEL);
    feedback_adc_tick(1000);
    assert(g_motors[0].config.current_loop.kp==0.5f && config_revision==2);
    assert(motor_board_runtime_gains_set(board_boot_nonce,3,2,0,0,0,values,&s)==0);
    assert(s.request_state==MOTOR_GAIN_CANCELLED);
    assert(motor_board_runtime_gains_set(board_boot_nonce,4,2,0,0,0,values,&s)==0);
    motor_board_emergency_stop();
    assert(motor_board_runtime_gains_get(board_boot_nonce,4,0,0,&s)==0 && s.request_state==MOTOR_GAIN_CANCELLED);
    reset_board();
    assert(motor_board_runtime_gains_get(0,0,0,0,&s)==MOTOR_JOB_SESSION);
    assert(motor_board_runtime_gains_get(board_boot_nonce,0,BOARD_MOTOR_COUNT,0,&s)==MOTOR_JOB_BAD_MOTOR);
    assert(motor_board_runtime_gains_get(board_boot_nonce,0,0,3,&s)==MOTOR_JOB_BAD_VALUE);
    assert(motor_board_runtime_gains_get(board_boot_nonce,42,0,0,&s)==MOTOR_JOB_NOT_FOUND);
    assert(motor_board_runtime_gains_set(board_boot_nonce,0,1,0,0,0,values,&s)==MOTOR_JOB_BAD_VALUE);
    values[0]=NAN;
    assert(motor_board_runtime_gains_set(board_boot_nonce,1,1,0,0,0,values,&s)==MOTOR_JOB_BAD_VALUE);
    values[0]=0.5f;
    assert(motor_board_runtime_gains_set(board_boot_nonce,1,1,0,0,1,values,&s)==MOTOR_JOB_BAD_VALUE);
    assert(motor_board_runtime_gains_set(board_boot_nonce,1,1,0,0,0,values,&s)==0);
    ++config_revision;
    feedback_adc_tick(1000);
    assert(motor_board_runtime_gains_get(board_boot_nonce,1,0,0,&s)==0 && s.request_state==MOTOR_GAIN_REJECTED);
    assert(s.reason==MOTOR_REASON_REVISION);
    reset_board();
    assert(motor_board_runtime_gains_set(board_boot_nonce,1,1,0,0,0,values,&s)==0);
    mock_tick=3;HAL_ADC_ConvCpltCallback(&hadc2);
    HAL_ADCEx_InjectedConvCpltCallback(&hadc1);HAL_ADCEx_InjectedConvCpltCallback(&hadc3);
    assert(motor_board_runtime_gains_get(board_boot_nonce,1,0,0,&s)==0 && s.request_state==MOTOR_GAIN_CANCELLED);
    assert(config_revision==1);
    reset_board();
    g_motors[0].state=FOC_RUNNING;g_motors[0].output_enabled=true;
    g_motors[0].mode=FOC_MODE_IMPEDANCE;
    assert(motor_board_runtime_gains_set(board_boot_nonce,1,1,0,1,0,values,&s)==MOTOR_JOB_BUSY);
    g_motors[0].config.feedback.source=FOC_FEEDBACK_SENSORLESS;
    assert(motor_board_runtime_gains_set(board_boot_nonce,1,1,0,0,0,values,&s)==MOTOR_JOB_BUSY);
#if BOARD_MOTOR_COUNT > 1
    reset_board();g_motors[1].faults=FOC_FAULT_DRIVER;
    assert(motor_board_runtime_gains_set(board_boot_nonce,1,1,0,0,0,values,&s)==MOTOR_JOB_BUSY);
#endif
    reset_board();
    g_motors[0].aligned=true;
    assert(foc_set_speed(&g_motors[0],0.0f));assert(foc_start(&g_motors[0]));
    feedback_adc_tick(1000);
    g_motors[0].speed_count=5U;g_motors[0].speed_ctrl.integral=0.25f;
    g_motors[0].telemetry.q_target_a=0.125f;
    d=g_motors[0].speed_ctrl;
    assert(motor_board_runtime_gains_set(board_boot_nonce,7,1,0,1,0,values,&s)==0);
    feedback_adc_tick(1000);
    assert(g_motors[0].state==FOC_RUNNING && g_motors[0].output_enabled);
    assert(g_motors[0].speed_count==6 && g_motors[0].telemetry.q_target_a==0.125f);
    assert(memcmp(&d,&g_motors[0].speed_ctrl,sizeof(d))==0);
    assert(motor_board_runtime_gains_get(board_boot_nonce,7,0,1,&s)==0);
    assert(s.request_state==MOTOR_GAIN_APPLIED && (s.flags&MOTOR_GAIN_ACTIVE));
    reset_board();
}

int main(void) {
    float value, nominal=BOARD_ADC_REFERENCE_V/(4095.0f*BOARD_SHUNT_OHM*BOARD_CURRENT_GAIN);
    test_hardware_variant();
    reset_board();
    test_runtime_gain_commands();
    assert((motor_board_capabilities() & MOTOR_CAP_SENSORLESS) != 0U);
    test_feedback_transactions();
    test_running_commands();
    test_impedance_commands();
    test_current_impedance_commands();
    test_current_impedance_separation_and_interlocks();
    test_current_impedance_ki_config();
    test_dwt_detach_recovery();
    test_electrical_sweep();
#if BOARD_MOTOR_COUNT > 1
    test_dual_sensorless_start();
#endif
    test_feedback_legacy_migration(1U);
    test_feedback_legacy_migration(2U);
    reset_board();
    assert(motor_board_command(0U,MOTOR_COMMAND_START,0.0f));
    assert(motor_board_command(0U,MOTOR_COMMAND_STOP,0.0f));
    feedback_adc_tick(1000U);
    assert(g_motors[0].state==FOC_STOPPED && !g_motors[0].output_enabled && !mailboxes[0].command_pending);
    {
        uint8_t payload[1024];
        uint16_t length;
        board_config_snapshot_t decoded;
        reset_board();
        g_motors[0].electrical_offset_rad=1.25f;
        g_motors[0].aligned=false;
        length=config_encode(payload);
        assert(length==8U+402U*BOARD_MOTOR_COUNT);
        assert(config_decode(payload,length,&decoded));
        assert(!decoded.aligned[0] && decoded.offset[0]==1.25f);
        payload[8U+4U+2U]=0U; /* current Kp becomes NaN, leave other fields intact */
        payload[8U+4U+3U]=0U;
        payload[8U+4U+4U]=0xC0U;
        payload[8U+4U+5U]=0x7FU;
        assert(!config_decode(payload,length,&decoded));
        assert(g_motors[0].config.current_loop.kp==0.5f);
    }
    {
        motor_config_status_t config_status;
        motor_job_status_t job_status;
        reset_board();
        board_boot_nonce=0x12345678UL;
        assert(motor_board_job_start(board_boot_nonce,1U,99U,MOTOR_JOB_SAVE,0U,0U,0U)==MOTOR_JOB_REVISION);
        assert(!job_busy());
        mailboxes[0].command_pending=true;
        assert(motor_board_job_start(board_boot_nonce,1U,1U,MOTOR_JOB_SAVE,0U,0U,0U)==MOTOR_JOB_BUSY);
        mailboxes[0].command_pending=false;
        assert(motor_board_job_start(board_boot_nonce,1U,1U,MOTOR_JOB_SAVE,0U,0U,0U)==MOTOR_JOB_OK);
        assert(!motor_board_set_parameter(0,0x0101U,1.0f));
        assert(motor_board_job_get(board_boot_nonce,1U,&job_status)==MOTOR_JOB_OK);
        assert(job_status.state==MOTOR_JOB_RUNNING);
        assert(motor_board_job_start(board_boot_nonce,1U,1U,MOTOR_JOB_SAVE,0U,0U,0U)==MOTOR_JOB_OK);
        assert(motor_board_job_start(board_boot_nonce,1U,1U,MOTOR_JOB_LOAD,0U,0U,0U)==MOTOR_JOB_BAD_VALUE);
        assert(motor_board_job_cancel(board_boot_nonce,1U)==MOTOR_JOB_OK);
        assert(motor_board_job_get(board_boot_nonce,1U,&job_status)==MOTOR_JOB_OK);
        assert(job_status.state==MOTOR_JOB_CANCELLED);
        motor_board_config_status(&config_status);
        assert(!config_status.busy && config_status.ram_revision==1U);
        /* Real store/board integration: save confirmation, dirty RAM, atomic
         * load and mandatory current recalibration with trusted offset kept. */
        reset_board();
        assert(motor_board_set_electrical_offset(0,1.25f));
        assert(motor_board_job_start(board_boot_nonce,2U,config_revision,MOTOR_JOB_SAVE,0U,0U,0U)==MOTOR_JOB_OK);
        mock_tick=25U; board_job_service();
        assert(active_job.state==MOTOR_JOB_SUCCEEDED);
        assert((active_job.result_flags&MOTOR_RESULT_FLASH)!=0U);
        assert(mock_tim1.BDTR==0U && !maintenance);
        assert(motor_board_set_parameter(0,0x0101U,1.0f));
        motor_board_config_status(&config_status); assert(config_status.flags&1U);
        assert(motor_board_job_start(board_boot_nonce,3U,config_revision,MOTOR_JOB_LOAD,0U,0U,0U)==MOTOR_JOB_OK);
        mock_tick=50U; board_job_service();
        assert(active_job.state==MOTOR_JOB_SUCCEEDED);
        assert(g_motors[0].config.current_loop.kp==0.5f);
        assert(g_motors[0].aligned && g_motors[0].electrical_offset_rad==1.25f);
        assert(!g_motors[0].current_calibrated && !g_motors[0].output_enabled);
        motor_board_config_status(&config_status); assert(!(config_status.flags&1U));
        {
            uint32_t unchanged_revision=config_revision;
            assert(motor_board_job_start(board_boot_nonce,4U,config_revision,MOTOR_JOB_LOAD,0U,0U,0U)==MOTOR_JOB_OK);
            mock_tick=75U; board_job_service();
            assert(active_job.state==MOTOR_JOB_SUCCEEDED && config_revision==unchanged_revision);
        }
        /* Reinitializing from the same Flash cannot restore running state or
         * ADC offsets, but preserves only the independent valid zero angle. */
        g_motors[0].config.current_loop.kp=2.0f;
        g_motors[0].current_calibrated=true;
        config_boot_load();
        assert(g_motors[0].config.current_loop.kp==0.5f && !g_motors[0].current_calibrated);
        assert(g_motors[0].aligned && g_motors[0].state==FOC_STOPPED);
    }
    /* Configuration is a transaction: no write can pass a queued START,
     * violate cross-field limits, or leave a stale commutation calibration. */
    reset_board();
    mailboxes[0].command_pending=true;
    mailboxes[0].command=MOTOR_COMMAND_START;
    assert(!motor_board_set_parameter(0,0x0101U,1.0f));
    assert(g_motors[0].config.current_loop.kp==0.5f);
    reset_board();
    assert(!motor_board_set_parameter(0,0x0105U,0.25f));
    assert(g_motors[0].config.current_limit_a==2.0f);
    assert(!motor_board_set_parameter(0,0x010EU,0.0f));
    assert(!motor_board_set_parameter(0,0x0110U,0.0f));
    assert(!motor_board_set_parameter(0,0x012FU,65536.0f));
    g_motors[0].aligned=true;
    assert(motor_board_set_parameter(0,0x0109U,8.0f));
    assert(!g_motors[0].aligned);
#if BOARD_MOTOR_COUNT > 1
    g_motors[1].state=FOC_RUNNING;
    assert(!motor_board_set_parameter(0,0x0131U,0.5f));
#endif
    reset_board();
    assert(motor_board_set_parameter(0,0x0128U,nominal));
    assert(motor_board_get_parameter(0,0x0128U,&value) && value==nominal);
    assert(motor_board_set_parameter(0,0x0128U,1.0f));
    assert(!motor_board_set_parameter(0,0x0128U,1.001f));
    assert(!motor_board_set_parameter(0,0x0128U,0.5e-7f));
    assert(!motor_board_set_parameter(0,0x0128U,INFINITY));
    assert(!motor_board_set_electrical_offset(0,INFINITY));
    assert(!motor_board_set_electrical_offset(0,-INFINITY));
    assert(!motor_board_set_electrical_offset(0,NAN));
    assert(!g_motors[0].aligned);
    assert(motor_board_set_electrical_offset(0,-1.0f));
    assert(fabsf(g_motors[0].electrical_offset_rad-(FOC_TWO_PI-1.0f))<1e-5f);

    /* ---- 参数表驱动行为：交叉约束 / 整数性 / 只读 / 标志位 ----
     * 注：比较字面量选二进制可精确表示的值（1.5/1.75/29.5…），
     *     避免 32 位 MinGW x87 扩展精度下 value==1.6f 恒假的陷阱。 */
    reset_board();
    /* 电流限幅 ≤ 过流阈值（默认 2/4） */
    assert(!motor_board_set_parameter(0,0x0105U,9.0f));   /* 超过过流阈值 */
    assert(motor_board_set_parameter(0,0x0105U,1.5f));
    assert(!motor_board_set_parameter(0,0x0106U,1.25f));  /* 过流须 ≥ 限幅 */
    assert(motor_board_set_parameter(0,0x0106U,1.75f));
    assert(motor_board_get_parameter(0,0x0105U,&value) && value==1.5f);
    assert(motor_board_get_parameter(0,0x0106U,&value) && value==1.75f);
    /* 母线窗口 min < max */
    assert(!motor_board_set_parameter(0,0x010EU,30.0f));  /* 须 < bus_max */
    assert(motor_board_set_parameter(0,0x010EU,29.0f));
    assert(!motor_board_set_parameter(0,0x010FU,29.0f));  /* 须 > bus_min */
    assert(motor_board_set_parameter(0,0x010FU,29.5f));
    /* 开区间下限：限幅/阈值必须 > 0 */
    assert(!motor_board_set_parameter(0,0x0107U,0.0f));
    assert(motor_board_set_parameter(0,0x0107U,0.1f));
    /* 整数性：极对数 / 速度分频 */
    assert(!motor_board_set_parameter(0,0x0109U,7.5f));
    assert(motor_board_set_parameter(0,0x0109U,11.0f));
    assert(motor_board_get_parameter(0,0x0109U,&value) && value==11.0f);
    assert(!motor_board_set_parameter(0,0x0129U,20.5f));
    assert(motor_board_set_parameter(0,0x0129U,25.0f));
    /* 编码器方向：仅 ±1，禁 0 */
    assert(!motor_board_set_parameter(0,0x010AU,0.0f));
    assert(!motor_board_set_parameter(0,0x010AU,2.0f));
    assert(motor_board_set_parameter(0,0x010AU,-1.0f));
    /* 只读诊断：板级同样拒绝 */
    assert(!motor_board_set_parameter(0,0x012BU,1.0f));
    assert(!motor_board_set_parameter(0,0x012DU,1.0f));
    /* 电角度零位：范围 [0, 2π)，写入即标记已对齐 */
    g_motors[0].aligned=false;
    assert(!motor_board_set_parameter(0,0x012AU,FOC_TWO_PI));
    assert(!motor_board_set_parameter(0,0x012AU,-0.1f));
    assert(motor_board_set_parameter(0,0x012AU,1.25f));
    assert(g_motors[0].aligned);
    assert(motor_board_get_parameter(0,0x012AU,&value) && fabsf(value-1.25f)<1e-6f);
    /* 环路算法枚举仅 0/1/2 */
    assert(motor_board_set_parameter(0,0x0117U,2.0f));
    assert(!motor_board_set_parameter(0,0x0117U,1.5f));
    assert(motor_board_get_parameter(0,0x0117U,&value) && value==2.0f);
    /* 未知 ID */
    assert(!motor_board_set_parameter(0,0x0199U,1.0f));
    assert(!motor_board_get_parameter(0,0x0199U,&value));
    /* 运行中拒绝写参数 */
    g_motors[0].state=FOC_RUNNING;
    assert(!motor_board_set_parameter(0,0x0105U,1.0f));
    g_motors[0].state=FOC_STOPPED;

    reset_board();
    inspect_publication=true;
    assert(motor_board_identify_start());
    inspect_publication=false;
    assert(unlock_count==1U); /* No unlocked validation/publication gap. */
    ident.result_pp=9.0f;
    assert(!motor_board_identify_start() && ident.result_pp==9.0f);
    assert(!motor_board_set_parameter(0,0x0128U,nominal));
    assert(!motor_board_command(0,MOTOR_COMMAND_START,0.0f));
    g_motors[0].output_enabled=true; mock_tim1.BDTR=TIM_BDTR_MOE|TIM_BDTR_AOE;
    assert(motor_board_command(0,MOTOR_COMMAND_STOP,0.0f));
    assert(ident.state==3U && ident.reason==5U);
    assert(!g_motors[0].output_enabled && mock_tim1.BDTR==0U);
    assert(!mailboxes[0].command_pending && mailboxes[0].command_ok && mailboxes[0].command_count==1U);
    assert(!motor_board_identify_start()); /* rollback requires fresh encoder */
    reset_board(); bus_ready=false; assert(!motor_board_identify_start());
    reset_board(); regular_adc[BOARD_BUS_ADC_INDEX]=100U; assert(!motor_board_identify_start());
    reset_board(); regular_adc[BOARD_BUS_ADC_INDEX]=3000U; assert(!motor_board_identify_start());
    reset_board();
    assert(!ident_bus_valid(NAN) && !ident_bus_valid(INFINITY));
    assert(!ident_bus_valid(0.0f));
    assert(ident_bus_valid(8.0f) && ident_bus_valid(30.0f));
    assert(!ident_bus_valid(7.99f) && !ident_bus_valid(30.01f));
    assert(motor_board_identify_start()); regular_adc[BOARD_BUS_ADC_INDEX]=3000U;
    tuning_isr_step(); assert(ident.state==3U && ident.reason==1U && mock_tim1.BDTR==0U);
    reset_board(); assert(motor_board_identify_start()); regular_adc[BOARD_BUS_ADC_INDEX]=100U;
    tuning_isr_step(); assert(ident.state==3U && ident.reason==1U);
    reset_board(); assert(motor_board_identify_start()); board_fault=true;
    tuning_isr_step(); assert(ident.state==3U && !g_motors[0].output_enabled);
    reset_board(); mailboxes[BOARD_MOTOR_COUNT-1].command_pending=true;
    assert(!motor_board_identify_start());
    reset_board(); g_motors[BOARD_MOTOR_COUNT-1].state=FOC_RUNNING;
    assert(!motor_board_identify_start());
    reset_board(); assert(motor_board_identify_start()); current_adc[0][0]=0U;
    tuning_isr_step();
    assert(active_job.state==MOTOR_JOB_FAILED && (g_motors[0].faults&FOC_FAULT_ADC));
    assert(!g_motors[0].output_enabled);
    reset_board(); assert(motor_board_identify_start()); current_adc[0][1]=4095U;
    tuning_isr_step();
    assert(active_job.state==MOTOR_JOB_FAILED && (g_motors[0].faults&FOC_FAULT_ADC));
    reset_board(); assert(motor_board_identify_start());
    mailboxes[0].encoder_pending=true; current_adc[0][0]=4000U;
    tuning_isr_step();
    assert(active_job.reason==MOTOR_REASON_OVERCURRENT && (g_motors[0].faults&FOC_FAULT_OVERCURRENT));
    reset_board();
    assert(motor_board_job_start(board_boot_nonce,91U,config_revision,MOTOR_JOB_SAVE,0U,0U,0U)==MOTOR_JOB_OK);
    mock_tick=25U; board_job_service(); assert(active_job.state==MOTOR_JOB_SUCCEEDED);
    assert(motor_board_set_parameter(0,0x0101U,1.0f));
    assert(motor_board_job_start(board_boot_nonce,92U,config_revision,MOTOR_JOB_LOAD,0U,0U,0U)==MOTOR_JOB_OK);
    fault_during_read=true; mock_tick=50U; board_job_service();
    assert(active_job.state==MOTOR_JOB_FAILED && board_fault);
    assert(g_motors[0].config.current_loop.kp==1.0f && !g_motors[0].output_enabled);
    reset_board();
    assert(motor_board_job_start(board_boot_nonce,93U,config_revision,MOTOR_JOB_SAVE,0U,0U,0U)==MOTOR_JOB_OK);
    fault_during_read=true; mock_tick=25U; board_job_service();
    assert(active_job.state==MOTOR_JOB_FAILED && active_job.reason==MOTOR_REASON_RECOVERY);
    assert(active_job.result_flags&MOTOR_RESULT_FLASH); /* truthful committed record */
    assert(board_fault && !g_motors[0].output_enabled);
    test_encoder_deadline_and_sampling();
    test_axis_overcurrent_capture();
    test_encoder_service_isolation();
    test_tuning_elapsed_feedback_guard();
    test_complete_board_tuning(1,false,false,BOARD_CONTROL_HZ/1000U);
    test_complete_board_tuning(-1,false,false,BOARD_CONTROL_HZ/1000U);
    test_complete_board_tuning(1,true,false,BOARD_CONTROL_HZ/1000U);
    test_complete_board_tuning(1,false,true,BOARD_CONTROL_HZ/1000U);
    test_complete_board_tuning(1,false,false,BOARD_CONTROL_HZ/250U);
    test_complete_board_tuning(-1,false,false,BOARD_CONTROL_HZ/250U);
    reset_board();
    g_motors[0].config.alignment_ticks=1U; /* accelerate real core alignment */
    mailboxes[0].angle=0.2f; mailboxes[0].speed=0.0f; mailboxes[0].encoder_pending=true;
    assert(motor_board_command(0,MOTOR_COMMAND_ALIGN,0.0f));
    mock_adc[0].JDR1=mock_adc[2].JDR1=1984U; /* Ia ≈0.516 A, established d current */
    mock_adc[0].JDR2=mock_adc[2].JDR2=2048U;
    HAL_ADCEx_InjectedConvCpltCallback(&hadc1); HAL_ADCEx_InjectedConvCpltCallback(&hadc3);
    if(!g_motors[0].aligned) fprintf(stderr,"align fixture state=%u faults=%lu ok=%u board=%u count=%lu\n",(unsigned)g_motors[0].state,(unsigned long)g_motors[0].faults,mailboxes[0].command_ok,board_fault,(unsigned long)g_motors[0].alignment_count);
    assert(g_motors[0].aligned);
    assert(config_revision==2U);
    puts("PASS: board configuration transactions, Flash save/load/boot, command ownership, legacy identification and full autotune with candidate application, best commit and save.");
    return 0;
}
