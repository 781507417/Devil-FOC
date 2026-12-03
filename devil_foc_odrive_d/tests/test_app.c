
#include "motor_app.h"
#include "motor_board.h"
#include "motor_protocol.h"
#include "motor_jobs.h"
#include "motor_feedback.h"
#include "motor_impedance.h"
#include "motor_current_impedance.h"
#include "motor_runtime_gains.h"
#include "motor_transport.h"
#include "usbd_cdc_if.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
/* Deterministic finite test failure; never open a Windows assert dialog. */
#undef assert
#define assert(x) do { if (!(x)) { fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#x); exit(1); } } while (0)
uint32_t test_ipsr;
static uint32_t mock_tick;
uint32_t HAL_GetTick(void) { return mock_tick; }
void motor_transport_wake(void) { }
static USBD_CDC_HandleTypeDef cdc;
USBD_HandleTypeDef hUsbDeviceFS={&cdc,USBD_STATE_CONFIGURED};
static char transcript[60000];
static size_t transcript_len;
static uint8_t *owned;
static uint16_t owned_len;
static uint32_t owned_token;
static char owned_copy[512];
static unsigned accepted,last_motor;
static motor_command_t last_command;
static float last_value;
static bool board_busy;
static foc_mode_t mock_mode=FOC_MODE_SPEED;
static unsigned busy_returns;
static float mock_param_value=7.5f;
static bool param_fail;
static unsigned get_calls,set_calls;
static uint16_t last_pid;
static float last_pval;
static uint32_t mock_boot=0x12345678U, mock_caps=31U;
uint8_t motor_board_electrical_status(uint32_t boot, motor_electrical_status_t *status)
{
    if (boot != mock_boot) return MOTOR_JOB_SESSION;
    memset(status,0,sizeof(*status));
    status->boot=boot;
    return MOTOR_JOB_OK;
}
uint8_t motor_board_electrical_start(uint32_t boot, uint32_t revision, uint32_t request,
    uint8_t motor, uint8_t level, motor_electrical_status_t *status)
{
    uint8_t code=motor_board_electrical_status(boot,status);
    if (code != MOTOR_JOB_OK) return code;
    if (revision != 1U) return MOTOR_JOB_REVISION;
    status->request=request; status->motor=motor; status->level=level; status->state=1U;
    status->points[0].hz=40U;
    return MOTOR_JOB_OK;
}
static uint8_t job_error,candidate_error;
static uint8_t feedback_error;
static uint8_t impedance_error;
static unsigned impedance_sets,impedance_gets;
static uint32_t impedance_boot,impedance_request,impedance_revision;
static uint8_t impedance_motor,impedance_flags=15U;
static foc_impedance_target_t impedance_target;
static void impedance_status_value(uint8_t motor,motor_impedance_status_t *out) {
 memset(out,0,sizeof(*out));
 out->boot_id=0x12345678U; out->revision=0x11223344U; out->last_request_id=0x89ABCDEFU;
 out->motor=motor; out->mode=4; out->state=FOC_RUNNING; out->flags=impedance_flags;
 if(impedance_flags&MOTOR_IMPEDANCE_TARGET_VALID) {
  out->target=(foc_impedance_target_t){1.0f,-2.0f,0.5f,4.0f,0.25f,16.0f,1.0f};
 }
 if(impedance_flags&MOTOR_IMPEDANCE_ACTIVE) {
  out->position_error_rad=-0.5f; out->q_target_a=0.75f;
  out->torque_command_nm=0.375f; out->speed_rad_s=-8.0f;
 }
}
uint8_t motor_board_impedance_set(uint32_t boot,uint32_t request,uint32_t revision,
 uint8_t motor,const foc_impedance_target_t *target,motor_impedance_status_t *out) {
 impedance_sets++; impedance_boot=boot; impedance_request=request;
 impedance_revision=revision; impedance_motor=motor; impedance_target=*target;
 if(impedance_error) return impedance_error;
 if(boot!=0x12345678U) return MOTOR_CODE_SESSION;
 if(motor>=BOARD_MOTOR_COUNT) return MOTOR_CODE_MOTOR;
 if(!isfinite(target->position_rad)||!isfinite(target->velocity_rad_s)||
    !isfinite(target->torque_ff_nm)||!isfinite(target->stiffness_nm_rad)||
    !isfinite(target->damping_nm_s_rad)||!isfinite(target->velocity_limit_rad_s)||
    !isfinite(target->torque_limit_nm)) return MOTOR_CODE_VALUE;
 impedance_status_value(motor,out); return 0;
}
uint8_t motor_board_impedance_get(uint32_t boot,uint8_t motor,motor_impedance_status_t *out) {
 impedance_gets++; impedance_boot=boot; impedance_motor=motor;
 if(impedance_error) return impedance_error;
 if(boot!=0x12345678U) return MOTOR_CODE_SESSION;
 if(motor>=BOARD_MOTOR_COUNT) return MOTOR_CODE_MOTOR;
 impedance_status_value(motor,out); return 0;
}
static uint8_t current_impedance_error;
static unsigned current_impedance_sets,current_impedance_gets;
static uint32_t current_impedance_boot,current_impedance_request,current_impedance_revision;
static uint8_t current_impedance_motor,current_impedance_flags=15U;
static foc_current_impedance_target_t current_impedance_target;
static void current_impedance_status_value(uint8_t motor,motor_current_impedance_status_t *out) {
 memset(out,0,sizeof(*out));
 out->boot_id=0x12345678U; out->revision=0x11223344U; out->last_request_id=0x89ABCDEFU;
 out->motor=motor; out->mode=5; out->state=FOC_RUNNING; out->flags=current_impedance_flags;
 if(current_impedance_flags&MOTOR_CURRENT_IMPEDANCE_TARGET_VALID) {
  out->target=(foc_current_impedance_target_t){1.0f,-2.0f,0.5f,4.0f,0.25f,16.0f,1.0f};
 }
 if(current_impedance_flags&MOTOR_CURRENT_IMPEDANCE_ACTIVE) {
  out->position_error_rad=-0.5f; out->q_target_a=0.75f;
  out->current_command_a=0.75f; out->speed_rad_s=-8.0f;
 }
}
uint8_t motor_board_current_impedance_set(uint32_t boot,uint32_t request,uint32_t revision,
 uint8_t motor,const foc_current_impedance_target_t *target,motor_current_impedance_status_t *out) {
 current_impedance_sets++; current_impedance_boot=boot; current_impedance_request=request;
 current_impedance_revision=revision; current_impedance_motor=motor; current_impedance_target=*target;
 if(current_impedance_error) return current_impedance_error;
 if(boot!=0x12345678U) return MOTOR_CODE_SESSION;
 if(motor>=BOARD_MOTOR_COUNT) return MOTOR_CODE_MOTOR;
 if(!isfinite(target->position_rad)||!isfinite(target->velocity_rad_s)||
    !isfinite(target->current_ff_a)||!isfinite(target->stiffness_a_rad)||
    !isfinite(target->damping_a_s_rad)||!isfinite(target->velocity_limit_rad_s)||
    !isfinite(target->current_limit_a)) return MOTOR_CODE_VALUE;
 current_impedance_status_value(motor,out); return 0;
}
uint8_t motor_board_current_impedance_get(uint32_t boot,uint8_t motor,motor_current_impedance_status_t *out) {
 current_impedance_gets++; current_impedance_boot=boot; current_impedance_motor=motor;
 if(current_impedance_error) return current_impedance_error;
 if(boot!=0x12345678U) return MOTOR_CODE_SESSION;
 if(motor>=BOARD_MOTOR_COUNT) return MOTOR_CODE_MOTOR;
 current_impedance_status_value(motor,out); return 0;
}
static uint8_t gain_error;
static unsigned gain_sets,gain_gets;
static uint32_t gain_args[6];
static float gain_values[3];
static void gain_status(motor_runtime_gains_status_t *s) {
 memset(s,0,sizeof(*s));
 s->boot_id=0x12345678U;s->request_id=0x89abcdefU;s->expected_revision=0x11223344U;
 s->applied_revision=0x11223345U;s->current_revision=0x11223346U;s->applied_sample_count=0x01020304U;
 s->motor=0;s->loop=1;s->current_algo=2;s->request_state=2;s->reason=0;s->flags=5;s->requested_algo=2;
 s->requested_values[0]=0.5f;s->requested_values[1]=1.0f;s->requested_values[2]=0.25f;
 s->current_values[0]=0.75f;s->current_values[1]=2.0f;s->current_values[2]=0.125f;
}
uint8_t motor_board_runtime_gains_set(uint32_t boot,uint32_t request,uint32_t revision,
 uint8_t motor,uint8_t loop,uint8_t algorithm,const float values[3],motor_runtime_gains_status_t *s) {
 gain_sets++;gain_args[0]=boot;gain_args[1]=request;gain_args[2]=revision;
 gain_args[3]=motor;gain_args[4]=loop;gain_args[5]=algorithm;memcpy(gain_values,values,sizeof(gain_values));
 if(gain_error) return gain_error;
 gain_status(s);return 0;
}
uint8_t motor_board_runtime_gains_get(uint32_t boot,uint32_t request,
 uint8_t motor,uint8_t loop,motor_runtime_gains_status_t *s) {
 gain_gets++;gain_args[0]=boot;gain_args[1]=request;gain_args[3]=motor;gain_args[4]=loop;
 if(gain_error) return gain_error;
 gain_status(s);return 0;
}
static unsigned feedback_calls, feedback_starts;
static uint32_t feedback_args[7];
static bool feedback_available=true;
static void feedback_status_value(motor_feedback_status_t *out) {
 unsigned i;
 memset(out,0,sizeof(*out));
 out->boot_id=0x12345678U; out->revision=0x11223344U; out->run_id=0x89ABCDEFU;
 out->source=2; out->observer=1; out->phase=6; out->flags=0xFF;
 out->reason=5; out->mode=2; out->source_mask=7; out->observer_mask=3;
 out->elapsed_ms=0x01020304U; out->locked_ms=0x05060708U;
 for(i=0;i<15;i++) out->values[i]=(float)(i+1);
}
static uint8_t feedback_guard(uint32_t boot) {
 feedback_calls++;
 if(feedback_error) return feedback_error;
 return boot==0x12345678U?0:9;
}
static void feedback_receipt_value(motor_feedback_receipt_t *out) {
 memset(out,0,sizeof(*out));
 out->boot_id=0x12345678U; out->txn_id=0x89ABCDEFU;
 out->base_revision=0x11223344U; out->current_revision=0x55667788U;
 out->candidate_crc=0x01020304U; out->received_bitmap=0x0102030405060708ULL;
 out->state=1; out->reason=7; out->motor=0; out->schema=1;
}
uint8_t motor_board_feedback_status(uint32_t boot,uint8_t motor,motor_feedback_status_t *out) {
 uint8_t code=feedback_guard(boot); feedback_args[0]=motor;
 if(code) return code;
 feedback_status_value(out); return 0;
}
bool motor_board_feedback_telemetry(uint8_t motor,motor_feedback_telemetry_t *out) {
 unsigned i; (void)motor;
 if(!feedback_available) return false;
 for(i=0;i<8;i++) out->values[i]=i==3?NAN:(float)(i+1);
 /* Startup diagnostics mirror internal status slots 13/14. */
 out->values[8]=14.0f; out->values[9]=15.0f;
 return true;
}
uint8_t motor_board_feedback_begin(uint32_t boot,uint32_t txn,uint32_t rev,uint8_t motor,uint8_t schema,motor_feedback_receipt_t *out) {
 uint8_t code=feedback_guard(boot);
 feedback_args[0]=txn; feedback_args[1]=rev; feedback_args[2]=motor; feedback_args[3]=schema;
 if(code) return code;
 feedback_receipt_value(out); return 0;
}
uint8_t motor_board_feedback_field(uint32_t boot,uint32_t txn,uint16_t field,uint32_t bits,motor_feedback_receipt_t *out) {
 uint8_t code=feedback_guard(boot);
 feedback_args[0]=txn; feedback_args[1]=field; feedback_args[2]=bits;
 if(code) return code;
 feedback_receipt_value(out); return 0;
}
uint8_t motor_board_feedback_finish(uint32_t boot,uint32_t txn,uint8_t op,uint32_t crc,motor_feedback_receipt_t *out) {
 uint8_t code=feedback_guard(boot);
 feedback_args[0]=txn; feedback_args[1]=op; feedback_args[2]=crc;
 if(code) return code;
 feedback_receipt_value(out); return 0;
}
uint8_t motor_board_feedback_query(uint32_t boot,uint32_t txn,motor_feedback_receipt_t *out) {
 uint8_t code=feedback_guard(boot); feedback_args[0]=txn;
 if(code) return code;
 feedback_receipt_value(out); return 0;
}
uint8_t motor_board_feedback_read(uint32_t boot,uint32_t rev,uint8_t motor,uint8_t page,motor_feedback_page_t *out) {
 unsigned i; uint8_t code=feedback_guard(boot);
 feedback_args[0]=rev; feedback_args[1]=motor; feedback_args[2]=page;
 if(code) return code;
 memset(out,0,sizeof(*out)); out->boot_id=boot; out->revision=rev;
 out->motor=motor; out->schema=1; out->page=page; out->pages=2;
 out->length=page==0?96:32;
 for(i=0;i<out->length;i++) out->data[i]=(uint8_t)(page*96+i);
 return 0;
}
uint8_t motor_board_sensorless_start(uint32_t boot,uint32_t rev,uint8_t motor,uint8_t mode,float target,uint8_t flags,motor_feedback_status_t *out) {
 uint8_t code=feedback_guard(boot); uint32_t bits; memcpy(&bits,&target,4);
 feedback_args[0]=rev; feedback_args[1]=motor; feedback_args[2]=mode;
 feedback_args[3]=bits; feedback_args[4]=flags;
 if(code) return code;
 feedback_starts++; feedback_status_value(out); return 0;
}
static motor_job_status_t mock_job={0x12345678U,0x89ABCDEFU,1,0,3,8,0,12,13,100,0x01020304U,0x11223344U,9};
static motor_config_status_t mock_config={0x12345678U,0x11223344U,0x55667788U,0x01020304U,3,7,2,3,1};
uint32_t motor_board_boot_id(void) { return mock_boot; }
uint32_t motor_board_capabilities(void) { return mock_caps; }
uint8_t motor_board_job_start(uint32_t boot,uint32_t id,uint32_t revision,uint8_t kind,uint8_t motor,uint8_t preset,uint8_t flags) {
 if(job_error) return job_error;
 if(boot!=0x12345678U || id!=0x89ABCDEFU || revision!=0x11223344U) return MOTOR_JOB_SESSION;
 if(motor!=0 || preset!=0 || flags!=(kind==MOTOR_JOB_TUNE?1U:0U)) return MOTOR_JOB_BAD_VALUE;
 mock_job.kind=kind; return 0;
}
uint8_t motor_board_job_get(uint32_t boot,uint32_t id,motor_job_status_t *status) {
 if(job_error) return job_error;
 if(boot!=0x12345678U || (id!=0 && id!=0x89ABCDEFU)) return MOTOR_JOB_SESSION;
 *status=mock_job; return 0;
}
uint8_t motor_board_job_cancel(uint32_t boot,uint32_t id) {
 if(job_error) return job_error;
 return boot==0x12345678U && id==0x89ABCDEFU?0:MOTOR_JOB_SESSION;
}
void motor_board_config_status(motor_config_status_t *status) { *status=mock_config; }
uint8_t motor_board_apply_algorithms(uint32_t boot,uint32_t revision,uint8_t motor,uint8_t current,uint8_t speed,uint8_t position) {
 if(job_error) return job_error;
 return boot==0x12345678U && revision==0x11223344U && motor==0 && current==2 && speed==1 && position==0?0:MOTOR_JOB_BAD_VALUE;
}
uint8_t motor_board_job_result(uint32_t boot,uint32_t id,motor_job_result_t *result) {
 static const motor_job_result_t value={7,1,8,1,13,-1,1,0.5f,1.0f,8.0f,0.25f,2.0f,4.0f,16.0f,0x01020304U};
 if(job_error) return job_error;
 if(boot!=0x12345678U || id!=0x89ABCDEFU) return MOTOR_JOB_SESSION;
 *result=value; return 0;
}
uint8_t motor_board_job_candidate(uint32_t boot,uint32_t id,uint8_t index,motor_job_candidate_t *candidate) {
 static const motor_job_candidate_t value={12,1,4,0.5f,0.25f,2.0f,4.0f,16.0f,1.0f,0x01020304U,0x11223344U};
 if(job_error) return job_error;
 if(candidate_error) return candidate_error;
 if(boot!=0x12345678U || id!=0x89ABCDEFU || (index!=0 && index!=12)) return MOTOR_JOB_BAD_VALUE;
 *candidate=value; candidate->index=index; return 0;
}
uint8_t CDC_Transmit_FS(uint8_t *buffer,uint16_t length) {
 if(cdc.TxState) { busy_returns++; return USBD_BUSY; }
 assert(length<=512);
 owned=buffer; owned_len=length; memcpy(owned_copy,buffer,length);
 cdc.TxState=1;
 return USBD_OK;
}
bool motor_usb_configured(void) { return hUsbDeviceFS.dev_state==USBD_STATE_CONFIGURED; }
bool motor_usb_busy(void) { return cdc.TxState!=0; }
bool motor_usb_submit(uint8_t *data,uint16_t length,uint32_t token) { owned_token=token; return CDC_Transmit_FS(data,length)==USBD_OK; }
bool motor_board_command(uint8_t motor,motor_command_t command,float value) {
 if(board_busy) return false;
 assert(motor<2);
 accepted++; last_motor=motor; last_command=command; last_value=value;
 return true;
}
bool motor_board_status(uint8_t motor,motor_status_t *status) {
 assert(motor<2);
 memset(status,0,sizeof(*status));
 status->state=FOC_RUNNING; status->mode=mock_mode;
 status->calibrated=true; status->aligned=true; status->command_count=accepted;
 status->last_command_ok=true; status->telemetry.q_current_a=1.5f;
 status->telemetry.mechanical_speed_rad_s=12.0f; status->telemetry.bus_voltage_v=24.0f;
 status->telemetry.mechanical_angle_rad=2.5f; status->telemetry.position_target_rad=3.25f;
 return true;
}
bool motor_board_get_parameter(uint8_t motor,uint16_t id,float *value) {
 (void)id;
 if(param_fail||motor>=2) return false;
 get_calls++; *value=mock_param_value; return true;
}
bool motor_board_set_parameter(uint8_t motor,uint16_t id,float value) {
 if(param_fail||motor>=2) return false;
 set_calls++; last_pid=id; last_pval=value; return true;
}
static uint8_t mock_ident_state;
static float mock_ident_pp=7.0f;
bool motor_board_identify_start(void) { if(board_busy || mock_ident_state==1U) return false; mock_ident_state=1U; return true; }
uint8_t motor_board_identify_state(float *pole_pairs) {
 if(pole_pairs) *pole_pairs=mock_ident_pp;
 return mock_ident_state;
}
uint8_t motor_board_identify_reason(void) { return 0U; }
float motor_board_identify_offset(void) { return 0.0f; }
bool motor_board_set_electrical_offset(uint8_t motor,float v) { (void)motor; (void)v; return true; }
void motor_board_get_current_debug(uint8_t motor,uint16_t *b,uint16_t *c,float *ob,float *oc) {
 (void)motor;
 if (b) { *b=0U; }
 if (c) { *c=0U; }
 if (ob) { *ob=0.0f; }
 if (oc) { *oc=0.0f; }
}
static uint32_t diag_calls;
bool motor_board_get_diag(uint8_t motor,motor_diag_t *diag) {
 if(motor>=2) return false;
 diag_calls++;
 memset(diag,0,sizeof(*diag));
 diag->board_fault=0x12U; diag->isr_max_cycles=3560U; diag->isr_max_steady=3540U;
 diag->sample_count=400000U; diag->driver_status1=0x0111U; diag->driver_status2=0x0082U;
 diag->ident_state=2U; diag->ident_reason=0U; diag->ident_pole_pairs=7.0f;
 diag->ident_offset_rad=0.5f; diag->electrical_offset_rad=1.25f;
 diag->offset_b=2047.0f; diag->offset_c=2048.0f; diag->raw_b=2050U; diag->raw_c=2044U;
 return true;
}
static void send(const char *text) { motor_app_receive((const uint8_t *)text,(uint32_t)strlen(text)); }
static void complete(void) {
 if(cdc.TxState) {
  assert(memcmp(owned,owned_copy,owned_len)==0);
  assert(transcript_len+owned_len<sizeof(transcript));
  memcpy(transcript+transcript_len,owned,owned_len);
  transcript_len+=owned_len; transcript[transcript_len]=0;
  cdc.TxState=0; motor_transport_complete(owned_token);
 }
}
static void drain(void) { unsigned i; for(i=0;i<64;i++) { ++mock_tick; motor_app_poll(); complete(); } }
/* Binary replies contain NUL bytes, so plain strstr cannot be used. */
static bool has_text(const char *needle) {
 size_t n=strlen(needle),i;
 if(n==0) return true;
 for(i=0;i+n<=transcript_len;i++)
  if(transcript[i]==needle[0] && memcmp(transcript+i,needle,n)==0) return true;
 return false;
}
/* Frames append in transcript order; the cursor consumes returned frames so
 * sequential lookups never re-match an already-asserted reply. */
static size_t frame_scan;
static const unsigned char *find_frame(unsigned char cmd,size_t *out_len) {
 size_t i;
 for(i=frame_scan;i+7<=transcript_len;i++) {
  const unsigned char *p=(const unsigned char *)transcript+i;
  if(p[0]==0xAA && p[1]==0x55 && p[3]==cmd) {
   size_t flen=(size_t)p[4]+7;
   if(i+flen<=transcript_len &&
      motor_protocol_crc(p+3,(uint32_t)p[4]+2)==
      (unsigned)(p[5+p[4]]|((unsigned)p[6+p[4]]<<8))) {
    *out_len=flen; frame_scan=i+flen; return p;
   }
  }
 }
 return 0;
}
static unsigned char tx_seq;
static void bin_frame(unsigned char cmd,const unsigned char *payload,size_t len) {
 unsigned char frame[71];
 uint16_t crc;
 assert(len<=64);
 frame[0]=0xAA; frame[1]=0x55; frame[2]=++tx_seq;
 frame[3]=cmd; frame[4]=(unsigned char)len;
 if(len) memcpy(frame+5,payload,len);
 crc=motor_protocol_crc(frame+3,(uint32_t)len+2);
 frame[5+len]=(unsigned char)(crc&0xFF); frame[6+len]=(unsigned char)(crc>>8);
 motor_app_receive(frame,(uint32_t)len+7);
}
static float ref_f32(const unsigned char *p) { float v; memcpy(&v,p,4); return v; }
static void expect_payload(unsigned char response,const unsigned char *expected,size_t length) {
 size_t flen;
 const unsigned char *frame=find_frame(response,&flen);
 assert(frame && frame[2]==tx_seq && flen==length+7);
 assert(memcmp(frame+5,expected,length)==0);
}
/* Literal fixtures catch padding, byte order and request routing in the real
 * protocol. Only the board hardware boundary is replaced. */
static void test_job_protocol(void) {
 static const unsigned char caps[]={0x78,0x56,0x34,0x12,1,31,0,0,0,1,(1U<<BOARD_MOTOR_COUNT)-1U,13,1,0,0,0,3,0,0,0};
 static const unsigned char job[]={0x78,0x56,0x34,0x12,0xef,0xcd,0xab,0x89,1,0,3,8,0,12,13,100,4,3,2,1,0x44,0x33,0x22,0x11,9,0,0,0};
 static const unsigned char config[]={0x78,0x56,0x34,0x12,3,0,7,2,0x44,0x33,0x22,0x11,0x88,0x77,0x66,0x55,4,3,2,1,3,1,0,0};
 static const unsigned char summary[]={0x78,0x56,0x34,0x12,0xef,0xcd,0xab,0x89,0,13,7,255,1,8,1,1,0,0,0,0x3f,0,0,0x80,0x3f,0,0,0,0x41,0,0,0x80,0x3e,0,0,0,0x40,0,0,0x80,0x40,0,0,0x80,0x41,4,3,2,1};
 static const unsigned char candidate[]={0x78,0x56,0x34,0x12,0xef,0xcd,0xab,0x89,13,13,12,1,4,0,0,0,0,0x3f,0,0,0x80,0x3e,0,0,0,0x40,0,0,0x80,0x40,0,0,0x80,0x41,0,0,0x80,0x3f,4,3,2,1,0x44,0x33,0x22,0x11};
 unsigned char request[16]={0x78,0x56,0x34,0x12,0,0xef,0xcd,0xab,0x89,0,1,0x44,0x33,0x22,0x11};
 unsigned char expected[28];
 static const unsigned char commands[]={9,10,11,12,13,14,15,16,17,18};
 static const unsigned char lengths[]={0,15,8,8,9,0,12,12,12,12};
 size_t i,flen;
 const unsigned char *frame;
 bin_frame(9,0,0); drain(); expect_payload(0x88,caps,sizeof(caps));
 mock_caps=0; mock_boot=0;
 bin_frame(9,0,0); drain();
 frame=find_frame(0x88,&flen); assert(frame && flen==27 && frame[5]==0 && frame[10]==0 && frame[14]==0 && frame[15]==0 && frame[23]==20);
 mock_caps=31; mock_boot=0x12345678U;
 mock_caps=MOTOR_CAP_AUTOTUNE;
 bin_frame(9,0,0); drain(); frame=find_frame(0x88,&flen); assert(frame && frame[14]==1 && frame[15]==0);
 mock_caps=MOTOR_CAP_PROFILES;
 bin_frame(9,0,0); drain(); frame=find_frame(0x88,&flen); assert(frame && frame[14]==0 && frame[15]==(1U<<BOARD_MOTOR_COUNT)-1U);
 mock_caps=31;
 bin_frame(10,request,15); drain(); expect_payload(0x89,job,sizeof(job));
 memmove(request+4,request+5,4);
 bin_frame(11,request,8); drain(); expect_payload(0x89,job,sizeof(job));
 bin_frame(12,request,8); drain(); expect_payload(0x89,job,sizeof(job));
 memset(request+4,0,4);
 bin_frame(11,request,8); drain(); expect_payload(0x89,job,sizeof(job));
 request[4]=0xef; request[5]=0xcd; request[6]=0xab; request[7]=0x89; request[8]=0;
 bin_frame(13,request,9); drain(); expect_payload(0x8a,summary,sizeof(summary));
 request[8]=13;
 bin_frame(13,request,9); drain(); expect_payload(0x8a,candidate,sizeof(candidate));
 request[8]=1;
 bin_frame(13,request,9); drain(); frame=find_frame(0x8a,&flen);
 assert(frame && flen==53 && frame[13]==1 && frame[15]==0);
 candidate_error=10;
 bin_frame(13,request,9); drain(); frame=find_frame(0x84,&flen); assert(frame && frame[6]==10);
 candidate_error=0;
 request[8]=14;
 bin_frame(13,request,9); drain(); frame=find_frame(0x84,&flen); assert(frame && frame[6]==4);
 bin_frame(14,0,0); drain(); expect_payload(0x8b,config,sizeof(config));
 request[8]=0x44; request[9]=0x33; request[10]=0x22; request[11]=0x11;
 for(i=15;i<=17;i++) {
  memcpy(expected,job,sizeof(job)); expected[8]=(unsigned char)(i-13);
  bin_frame((unsigned char)i,request,12); drain(); expect_payload(0x89,expected,sizeof(job));
 }
 request[4]=0; request[5]=2; request[6]=1; request[7]=0;
 bin_frame(18,request,12); drain(); expect_payload(0x8b,config,sizeof(config));
 for(i=0;i<sizeof(commands);i++) {
  bin_frame(commands[i],request,lengths[i]?lengths[i]-1U:1U); drain();
  frame=find_frame(0x84,&flen); assert(frame && frame[2]==tx_seq && frame[6]==6);
  bin_frame(commands[i],request,lengths[i]+1U); drain();
  frame=find_frame(0x84,&flen); assert(frame && frame[2]==tx_seq && frame[6]==6);
 }
 for(i=8;i<=11;i++) {
  job_error=(uint8_t)i;
  bin_frame(10,request,15); drain(); frame=find_frame(0x84,&flen); assert(frame && frame[6]==i);
  bin_frame(11,request,8); drain(); frame=find_frame(0x84,&flen); assert(frame && frame[6]==i);
  bin_frame(12,request,8); drain(); frame=find_frame(0x84,&flen); assert(frame && frame[6]==i);
  request[8]=0; bin_frame(13,request,9); drain(); frame=find_frame(0x84,&flen); assert(frame && frame[6]==i);
  request[8]=13; bin_frame(13,request,9); drain(); frame=find_frame(0x84,&flen); assert(frame && frame[6]==i);
  bin_frame(15,request,12); drain(); frame=find_frame(0x84,&flen); assert(frame && frame[6]==i);
  bin_frame(18,request,12); drain(); frame=find_frame(0x84,&flen); assert(frame && frame[6]==i);
 }
 job_error=0;
}
/* Breaks caught: wrong byte order/offset, partial command decoding, stale
 * response data, malformed request dispatch, and accepting mode4 via SET_TARGET.
 * Real app RX, dispatch, encoding and USB TX run; only board hardware is stubbed. */
static void test_runtime_gain_protocol(void) {
 static const unsigned char request[]={
  0x78,0x56,0x34,0x12,0xef,0xcd,0xab,0x89,0x44,0x33,0x22,0x11,0,1,2,0,
  0,0,0,0x3f,0,0,0x80,0x3f,0,0,0x80,0x3e};
 static const unsigned char response[]={
  0x78,0x56,0x34,0x12,0xef,0xcd,0xab,0x89,0x44,0x33,0x22,0x11,
  0x45,0x33,0x22,0x11,0x46,0x33,0x22,0x11,4,3,2,1,
  0,1,2,2,0,5,2,0,
  0,0,0,0x3f,0,0,0x80,0x3f,0,0,0x80,0x3e,
  0,0,0x40,0x3f,0,0,0,0x40,0,0,0,0x3e};
 unsigned char req[29],get[11]={0x78,0x56,0x34,0x12,0xef,0xcd,0xab,0x89,0,1,0};
 const unsigned char *fr;size_t n;unsigned i;
 memcpy(req,request,sizeof(request));req[28]=0;
 bin_frame(0x1e,get,10);drain();expect_payload(0x91,response,sizeof(response));
 assert(gain_gets==1 && gain_args[0]==0x12345678U && gain_args[1]==0x89abcdefU && gain_args[4]==1);
 bin_frame(0x1d,req,28);drain();expect_payload(0x91,response,sizeof(response));
 assert(gain_sets==1 && gain_args[2]==0x11223344U && gain_args[5]==2);
 assert(gain_values[0]==0.5f && gain_values[1]==1.0f && gain_values[2]==0.25f);
 for(i=27;i<=29;i+=2) {bin_frame(0x1d,req,i);drain();fr=find_frame(0x84,&n);assert(fr && fr[6]==6);}
 for(i=9;i<=11;i+=2) {bin_frame(0x1e,get,i);drain();fr=find_frame(0x84,&n);assert(fr && fr[6]==6);}
 req[15]=1;bin_frame(0x1d,req,28);drain();fr=find_frame(0x84,&n);assert(fr && fr[6]==4);req[15]=0;
 req[18]=0xc0;req[19]=0x7f;bin_frame(0x1d,req,28);drain();fr=find_frame(0x84,&n);assert(fr && fr[6]==4);
 memcpy(req,request,sizeof(request));
 for(i=1;i<=11;i++) {
  gain_error=(uint8_t)i;bin_frame(0x1d,req,28);drain();fr=find_frame(0x84,&n);assert(fr && fr[6]==i);
  bin_frame(0x1e,get,10);drain();fr=find_frame(0x84,&n);assert(fr && fr[6]==i);
 }
 gain_error=0;
}

static void test_impedance_protocol(void) {
 static const unsigned char command[]={
  0x78,0x56,0x34,0x12,0xef,0xcd,0xab,0x89,0x44,0x33,0x22,0x11,0,
  0,0,0,0x3f,0,0,0x80,0xbf,0,0,0x80,0x3e,0,0,0,0x40,
  0,0,0,0x3e,0,0,0,0x41,0,0,0,0x3f};
 static const unsigned char response[]={
  0x78,0x56,0x34,0x12,0x44,0x33,0x22,0x11,0xef,0xcd,0xab,0x89,0,4,3,15,
  0,0,0x80,0x3f,0,0,0,0xc0,0,0,0,0x3f,0,0,0x80,0x40,
  0,0,0x80,0x3e,0,0,0x80,0x41,0,0,0x80,0x3f,
  0,0,0,0xbf,0,0,0x40,0x3f,0,0,0xc0,0x3e,0,0,0,0xc1};
 static const unsigned char errors[]={1,2,3,4,8,9,10};
 static const unsigned char nonfinite[][4]={{0,0,0xc0,0x7f},{0,0,0x80,0x7f},{0,0,0x80,0xff}};
 unsigned char req[64]={0},get[6]={0x78,0x56,0x34,0x12,0,0},expected[60];
 const unsigned char *fr; size_t flen,i,j; unsigned sets,gets,legacy;
 memcpy(req,command,sizeof(command));
 /* GET is small enough to prove the new dispatch is missing before enlarging RX. */
 bin_frame(0x1b,get,5); drain(); expect_payload(0x8f,response,sizeof(response));
 assert(impedance_gets==1 && impedance_boot==0x12345678U && impedance_motor==0);
 bin_frame(0x1a,req,41); drain(); expect_payload(0x8f,response,sizeof(response));
 assert(impedance_sets==1 && impedance_boot==0x12345678U && impedance_request==0x89ABCDEFU);
 assert(impedance_revision==0x11223344U && impedance_motor==0);
 assert(impedance_target.position_rad==0.5f && impedance_target.velocity_rad_s==-1.0f);
 assert(impedance_target.torque_ff_nm==0.25f && impedance_target.stiffness_nm_rad==2.0f);
 assert(impedance_target.damping_nm_s_rad==0.125f && impedance_target.velocity_limit_rad_s==8.0f);
 assert(impedance_target.torque_limit_nm==0.5f);
 /* The last configured axis is preserved through the response. */
 req[12]=(unsigned char)(BOARD_MOTOR_COUNT-1U);
 memcpy(expected,response,sizeof(expected)); expected[12]=req[12];
 bin_frame(0x1a,req,41); drain(); expect_payload(0x8f,expected,sizeof(expected));
 assert(impedance_motor==req[12]); req[12]=0;
 /* Inactive snapshots keep target values but clear all runtime samples. */
 impedance_flags=13; memcpy(expected,response,sizeof(expected)); expected[15]=13;
 memset(expected+44,0,16);
 bin_frame(0x1b,get,5); drain(); expect_payload(0x8f,expected,sizeof(expected));
 impedance_flags=12; expected[15]=12; memset(expected+16,0,28);
 bin_frame(0x1b,get,5); drain(); expect_payload(0x8f,expected,sizeof(expected));
 impedance_flags=15;
 /* Length mismatch is rejected before the board, including max-size RX. */
 sets=impedance_sets; gets=impedance_gets;
 for(i=40;i<=42;i+=2) {
  bin_frame(0x1a,req,i); drain(); fr=find_frame(0x84,&flen);
  assert(fr && fr[2]==tx_seq && fr[5]==tx_seq && fr[6]==6);
 }
 for(i=4;i<=6;i+=2) {
  bin_frame(0x1b,get,i); drain(); fr=find_frame(0x84,&flen);
  assert(fr && fr[2]==tx_seq && fr[6]==6);
 }
 bin_frame(0x1a,req,64); drain(); fr=find_frame(0x84,&flen);
 assert(fr && fr[6]==6 && impedance_sets==sets && impedance_gets==gets);
 for(i=0;i<sizeof(errors);i++) {
  impedance_error=errors[i];
  bin_frame(0x1a,req,41); drain(); fr=find_frame(0x84,&flen);
  assert(fr && fr[2]==tx_seq && fr[5]==tx_seq && fr[6]==errors[i]);
  bin_frame(0x1b,get,5); drain(); fr=find_frame(0x84,&flen);
  assert(fr && fr[2]==tx_seq && fr[6]==errors[i]);
 }
 impedance_error=0;
 /* Nonfinite bit patterns in any field must never produce a success reply. */
 for(i=0;i<7;i++) for(j=0;j<3;j++) {
  memcpy(req,command,sizeof(command)); memcpy(req+13+4*i,nonfinite[j],4);
  bin_frame(0x1a,req,41); drain(); fr=find_frame(0x84,&flen);
  assert(fr && fr[6]==4);
 }
 memcpy(req,command,sizeof(command)); req[0]^=1;
 bin_frame(0x1a,req,41); drain(); fr=find_frame(0x84,&flen); assert(fr && fr[6]==9);
 get[0]^=1; bin_frame(0x1b,get,5); drain(); fr=find_frame(0x84,&flen); assert(fr && fr[6]==9);
 get[0]^=1; req[0]^=1;
 req[12]=BOARD_MOTOR_COUNT; get[4]=BOARD_MOTOR_COUNT;
 bin_frame(0x1a,req,41); drain(); fr=find_frame(0x84,&flen); assert(fr && fr[6]==2);
 bin_frame(0x1b,get,5); drain(); fr=find_frame(0x84,&flen); assert(fr && fr[6]==2);
 /* Mode4 requires the complete dedicated command; one-float legacy never arms it. */
 sets=impedance_sets; legacy=accepted; req[0]=0; req[1]=4;
 memcpy(req+2,&(float){1.0f},4);
 bin_frame(4,req,6); drain(); fr=find_frame(0x84,&flen);
 assert(fr && fr[6]==3 && impedance_sets==sets && accepted==legacy);
 /* Text fallback must name the same live mode instead of reporting UNKNOWN. */
 mock_mode=FOC_MODE_IMPEDANCE; send("m0 status\n"); drain();
 assert(has_text("mode=IMPEDANCE")); mock_mode=FOC_MODE_SPEED;
}
static void test_current_impedance_protocol(void) {
 static const unsigned char command[]={
  0x78,0x56,0x34,0x12,0xef,0xcd,0xab,0x89,0x44,0x33,0x22,0x11,0,
  0,0,0,0x3f,0,0,0x80,0xbf,0,0,0x80,0x3e,0,0,0,0x40,
  0,0,0,0x3e,0,0,0,0x41,0,0,0,0x3f};
 static const unsigned char response[]={
  0x78,0x56,0x34,0x12,0x44,0x33,0x22,0x11,0xef,0xcd,0xab,0x89,0,5,3,15,
  0,0,0x80,0x3f,0,0,0,0xc0,0,0,0,0x3f,0,0,0x80,0x40,
  0,0,0x80,0x3e,0,0,0x80,0x41,0,0,0x80,0x3f,
  0,0,0,0xbf,0,0,0x40,0x3f,0,0,0x40,0x3f,0,0,0,0xc1};
 static const unsigned char errors[]={1,2,3,4,8,9,10};
 static const unsigned char nonfinite[][4]={{0,0,0xc0,0x7f},{0,0,0x80,0x7f},{0,0,0x80,0xff}};
 unsigned char req[64]={0},get[6]={0x78,0x56,0x34,0x12,0,0},expected[60];
 const unsigned char *fr; size_t flen,i,j; unsigned sets,gets,legacy;
 memcpy(req,command,sizeof(command));
 /* GET is small enough to prove the new dispatch is missing before enlarging RX. */
 bin_frame(0x20,get,5); drain(); expect_payload(0x92,response,sizeof(response));
 assert(current_impedance_gets==1 && current_impedance_boot==0x12345678U && current_impedance_motor==0);
 bin_frame(0x1f,req,41); drain(); expect_payload(0x92,response,sizeof(response));
 assert(current_impedance_sets==1 && current_impedance_boot==0x12345678U && current_impedance_request==0x89ABCDEFU);
 assert(current_impedance_revision==0x11223344U && current_impedance_motor==0);
 assert(current_impedance_target.position_rad==0.5f && current_impedance_target.velocity_rad_s==-1.0f);
 assert(current_impedance_target.current_ff_a==0.25f && current_impedance_target.stiffness_a_rad==2.0f);
 assert(current_impedance_target.damping_a_s_rad==0.125f && current_impedance_target.velocity_limit_rad_s==8.0f);
 assert(current_impedance_target.current_limit_a==0.5f);
 /* The last configured axis is preserved through the response. */
 req[12]=(unsigned char)(BOARD_MOTOR_COUNT-1U);
 memcpy(expected,response,sizeof(expected)); expected[12]=req[12];
 bin_frame(0x1f,req,41); drain(); expect_payload(0x92,expected,sizeof(expected));
 assert(current_impedance_motor==req[12]); req[12]=0;
 /* Inactive snapshots keep target values but clear all runtime samples. */
 current_impedance_flags=13; memcpy(expected,response,sizeof(expected)); expected[15]=13;
 memset(expected+44,0,16);
 bin_frame(0x20,get,5); drain(); expect_payload(0x92,expected,sizeof(expected));
 current_impedance_flags=12; expected[15]=12; memset(expected+16,0,28);
 bin_frame(0x20,get,5); drain(); expect_payload(0x92,expected,sizeof(expected));
 current_impedance_flags=15;
 /* Length mismatch is rejected before the board, including max-size RX. */
 sets=current_impedance_sets; gets=current_impedance_gets;
 for(i=40;i<=42;i+=2) {
  bin_frame(0x1f,req,i); drain(); fr=find_frame(0x84,&flen);
  assert(fr && fr[2]==tx_seq && fr[5]==tx_seq && fr[6]==6);
 }
 for(i=4;i<=6;i+=2) {
  bin_frame(0x20,get,i); drain(); fr=find_frame(0x84,&flen);
  assert(fr && fr[2]==tx_seq && fr[6]==6);
 }
 bin_frame(0x1f,req,64); drain(); fr=find_frame(0x84,&flen);
 assert(fr && fr[6]==6 && current_impedance_sets==sets && current_impedance_gets==gets);
 for(i=0;i<sizeof(errors);i++) {
  current_impedance_error=errors[i];
  bin_frame(0x1f,req,41); drain(); fr=find_frame(0x84,&flen);
  assert(fr && fr[2]==tx_seq && fr[5]==tx_seq && fr[6]==errors[i]);
  bin_frame(0x20,get,5); drain(); fr=find_frame(0x84,&flen);
  assert(fr && fr[2]==tx_seq && fr[6]==errors[i]);
 }
 current_impedance_error=0;
 /* Nonfinite bit patterns in any field must never produce a success reply. */
 for(i=0;i<7;i++) for(j=0;j<3;j++) {
  memcpy(req,command,sizeof(command)); memcpy(req+13+4*i,nonfinite[j],4);
  bin_frame(0x1f,req,41); drain(); fr=find_frame(0x84,&flen);
  assert(fr && fr[6]==4);
 }
 memcpy(req,command,sizeof(command)); req[0]^=1;
 bin_frame(0x1f,req,41); drain(); fr=find_frame(0x84,&flen); assert(fr && fr[6]==9);
 get[0]^=1; bin_frame(0x20,get,5); drain(); fr=find_frame(0x84,&flen); assert(fr && fr[6]==9);
 get[0]^=1; req[0]^=1;
 req[12]=BOARD_MOTOR_COUNT; get[4]=BOARD_MOTOR_COUNT;
 bin_frame(0x1f,req,41); drain(); fr=find_frame(0x84,&flen); assert(fr && fr[6]==2);
 bin_frame(0x20,get,5); drain(); fr=find_frame(0x84,&flen); assert(fr && fr[6]==2);
 /* Mode5 requires the complete dedicated command; one-float legacy never arms it. */
 sets=current_impedance_sets; legacy=accepted; req[0]=0; req[1]=5;
 memcpy(req+2,&(float){1.0f},4);
 bin_frame(4,req,6); drain(); fr=find_frame(0x84,&flen);
 assert(fr && fr[6]==3 && current_impedance_sets==sets && accepted==legacy);
 /* Text fallback must name the same live mode instead of reporting UNKNOWN. */
 mock_mode=FOC_MODE_CURRENT_IMPEDANCE; send("m0 status\n"); drain();
 assert(has_text("mode=CURRENT_IMPEDANCE")); mock_mode=FOC_MODE_SPEED;
}
static void test_feedback_protocol(void) {
 static const unsigned char receipt[]={0x78,0x56,0x34,0x12,0xef,0xcd,0xab,0x89,
  0x44,0x33,0x22,0x11,0x88,0x77,0x66,0x55,4,3,2,1,8,7,6,5,4,3,2,1,1,7,0,1};
 static const unsigned char status[]={0x78,0x56,0x34,0x12,0x44,0x33,0x22,0x11,0xef,0xcd,0xab,0x89,
  0,2,1,6,255,5,2,7,3,0,0,0,4,3,2,1,8,7,6,5,
  0,0,128,63,0,0,0,64,0,0,64,64,0,0,128,64,0,0,160,64,0,0,192,64,
  0,0,224,64,0,0,0,65,0,0,16,65,0,0,32,65,0,0,48,65,0,0,64,65,0,0,80,65};
 static const unsigned char lengths[]={5,14,14,13,8,10,15};
 static const unsigned char errors[]={1,2,3,4,8,9,10};
 unsigned char req[16]={0x78,0x56,0x34,0x12,0xef,0xcd,0xab,0x89,0x44,0x33,0x22,0x11,0,1};
 unsigned char expected_page[110]={0x78,0x56,0x34,0x12,0x44,0x33,0x22,0x11,0,1,0,2,96,0};
 const unsigned char *fr; size_t flen; unsigned i,j,before;
 assert(MOTOR_PROTO_MAX_RX_PAYLOAD==64 && MOTOR_PROTO_MAX_TX_PAYLOAD==128);
 req[4]=0; bin_frame(0x13,req,5); drain(); expect_payload(0x8c,status,sizeof(status));
 assert(feedback_args[0]==0);
 req[4]=0xef;
 bin_frame(0x14,req,14); drain(); expect_payload(0x8d,receipt,sizeof(receipt));
 assert(feedback_args[0]==0x89ABCDEFU && feedback_args[1]==0x11223344U && feedback_args[2]==0 && feedback_args[3]==1);
 req[8]=3; req[9]=0; req[10]=0; req[11]=0; req[12]=0x80; req[13]=0x3f;
 bin_frame(0x15,req,14); drain(); expect_payload(0x8d,receipt,sizeof(receipt));
 assert(feedback_args[1]==3 && feedback_args[2]==0x3F800000U);
 req[8]=1; req[9]=4; req[10]=3; req[11]=2; req[12]=1;
 bin_frame(0x16,req,13); drain(); expect_payload(0x8d,receipt,sizeof(receipt));
 assert(feedback_args[1]==1 && feedback_args[2]==0x01020304U);
 bin_frame(0x17,req,8); drain(); expect_payload(0x8d,receipt,sizeof(receipt));
 assert(feedback_args[0]==0x89ABCDEFU);
 req[4]=0x44; req[5]=0x33; req[6]=0x22; req[7]=0x11; req[8]=0; req[9]=0;
 for(i=0;i<96;i++) expected_page[14+i]=(unsigned char)i;
 bin_frame(0x18,req,10); drain(); expect_payload(0x8e,expected_page,110);
 assert(feedback_args[0]==0x11223344U && feedback_args[1]==0 && feedback_args[2]==0);
 req[9]=1; expected_page[10]=1; expected_page[12]=32;
 for(i=0;i<32;i++) expected_page[14+i]=(unsigned char)(96+i);
 bin_frame(0x18,req,10); drain(); expect_payload(0x8e,expected_page,46);
 req[9]=2; req[10]=0; req[11]=0; req[12]=0xa0; req[13]=0xc1; req[14]=3;
 bin_frame(0x19,req,15); drain(); expect_payload(0x8c,status,sizeof(status));
 assert(feedback_starts==1 && feedback_args[2]==2 && feedback_args[3]==0xC1A00000U && feedback_args[4]==3);
 for(i=0;i<7;i++) {
  before=feedback_calls;
  bin_frame((unsigned char)(0x13+i),req,lengths[i]-1U); drain();
  fr=find_frame(0x84,&flen); assert(fr && fr[6]==6);
  bin_frame((unsigned char)(0x13+i),req,lengths[i]+1U); drain();
  fr=find_frame(0x84,&flen); assert(fr && fr[6]==6 && feedback_calls==before);
 }
 for(j=0;j<7;j++) for(i=0;i<sizeof(errors);i++) {
  feedback_error=errors[i];
  bin_frame((unsigned char)(0x13+j),req,lengths[j]); drain();
  fr=find_frame(0x84,&flen); assert(fr && fr[6]==errors[i]);
 }
 feedback_error=0;
 assert(feedback_starts==1); /* errors and reads never replay actuation */
 req[0]^=1;
 bin_frame(0x19,req,15); drain(); fr=find_frame(0x84,&flen);
 assert(fr && fr[6]==9 && feedback_starts==1);
 req[0]^=1;
 /* Oversized wire header is discarded before dispatch; next frame recovers. */
 {
  static const unsigned char oversized[]={0xaa,0x55,1,0x19,65};
  before=feedback_calls;
  motor_app_receive(oversized,sizeof(oversized)); drain();
  assert(feedback_calls==before);
  req[4]=0; bin_frame(0x13,req,5); drain(); expect_payload(0x8c,status,sizeof(status));
 }
 /* Full 28-channel mask keeps the 18 legacy fields and adds 10 sensorless
  * values, including the bit26/27 startup diagnostics. */
 req[0]=0; req[1]=255; req[2]=255; req[3]=255; req[4]=15; req[5]=1;
 bin_frame(5,req,6); drain(); fr=find_frame(0x83,&flen); assert(fr);
 fr=find_frame(0x85,&flen); assert(fr && flen==130 && fr[4]==123);
 assert(ref_f32(fr+16)==1.5f && ref_f32(fr+16+18*4)==1.0f);
 assert(isnan(ref_f32(fr+16+21*4)) && ref_f32(fr+16+25*4)==8.0f);
 assert(ref_f32(fr+16+26*4)==14.0f && ref_f32(fr+16+27*4)==15.0f);
 frame_scan=transcript_len; feedback_available=false; drain();
 fr=find_frame(0x85,&flen); assert(fr && flen==130 && isnan(ref_f32(fr+16+18*4)));
 assert(isnan(ref_f32(fr+16+26*4)) && isnan(ref_f32(fr+16+27*4)));
 feedback_available=true;
 memset(req+1,0,4); req[5]=1; bin_frame(5,req,6); drain();
}
static void test_overflow_binary_recovery(void)
{
 unsigned char noise[1024],bad[262],ping[7]={0xaa,0x55,200,MOTOR_CMD_PING,0,0,0};
 size_t flen;unsigned i,before=accepted;uint16_t crc;
 memset(noise,0xaa,sizeof(noise));motor_app_receive(noise,sizeof(noise));drain();
 frame_scan=transcript_len;
 /* The first complete frame, even byte-split, recovers without a text newline. */
 crc=motor_protocol_crc(ping+3,2);ping[5]=(uint8_t)crc;ping[6]=(uint8_t)(crc>>8);
 for(i=0;i<sizeof(ping);i++) { motor_app_receive(ping+i,1);motor_app_poll();complete(); }
 drain();assert(find_frame(MOTOR_RSP_INFO,&flen)&&flen==12);
 /* A corrupt bounded candidate isolates all payload bytes, including a valid
  * embedded action frame and CR/LF text that would otherwise start the motor. */
 motor_app_receive(noise,sizeof(noise));drain();
 memset(bad,0,sizeof(bad));bad[0]=0xaa;bad[1]=0x55;bad[2]=3;bad[3]=MOTOR_CMD_SET_TARGET;bad[4]=32;
 memcpy(bad+5,"\nm0 start\n",10);
 bad[18]=0xaa;bad[19]=0x55;bad[20]=4;bad[21]=MOTOR_CMD_MOTOR_ACTION;bad[22]=2;bad[23]=0;bad[24]=MOTOR_ACTION_START;
 crc=motor_protocol_crc(bad+21,4);bad[25]=(uint8_t)crc;bad[26]=(uint8_t)(crc>>8);
 crc=(uint16_t)(motor_protocol_crc(bad+3,34)^1U);bad[37]=(uint8_t)crc;bad[38]=(uint8_t)(crc>>8);
 for(i=0;i<39;i++) { motor_app_receive(bad+i,1);motor_app_poll();complete(); }
 assert(accepted==before);frame_scan=transcript_len;
 motor_app_receive(ping,sizeof(ping));drain();assert(find_frame(MOTOR_RSP_INFO,&flen));assert(accepted==before);
 /* An oversized candidate's declared body is quarantined, bounded by u8 len. */
 motor_app_receive(noise,sizeof(noise));drain();
 bad[4]=255;motor_app_receive(bad,sizeof(bad));drain();assert(accepted==before);
 frame_scan=transcript_len;motor_app_receive(ping,sizeof(ping));drain();assert(find_frame(MOTOR_RSP_INFO,&flen));
 assert(accepted==before);
}
int main(void) {
 unsigned before,i;
 char longline[640];
 char cmd[64];
 size_t flen,mark;
 const unsigned char *fr;
 unsigned char payload[8];
 uint32_t iq_speed_mask=(uint32_t)MOTOR_TELEM_IQ_A|(uint32_t)MOTOR_TELEM_SPEED_RAD_S;
 /* Single-axis boards expose only M0; keep the tests independent of the count. */
 const unsigned other = BOARD_MOTOR_COUNT - 1U;

 /* Two queued complete messages must share one USB submission. */
 assert(motor_app_send_raw((const uint8_t *)"batch-one",9));
 assert(motor_app_send_raw((const uint8_t *)"batch-two",9));
 motor_app_poll(); assert(owned_len==18U);
 complete(); drain();
 memcpy(payload,&mock_boot,4); bin_frame(0x1CU,payload,4); drain();
 fr=find_frame(0x90U,&flen); assert(fr && flen==47U);
 assert(memcmp(fr+5,&mock_boot,4)==0 && fr[9]==0U && fr[10]==1U);
 assert(fr[11]==0U && fr[12]==0U);
 { /* Independent little-endian fixture: RX11, completed TX18, high-water2, one batch. */
  static const unsigned char expected[]={
   0x78,0x56,0x34,0x12,0,1,0,0,11,0,0,0,18,0,0,0,
   0,0,0,0,0,0,0,0,0,0,0,0,2,0,0,0,1,0,0,0,0,0,0,0};
  assert(memcmp(fr+5,expected,sizeof(expected))==0);
 }
 bin_frame(MOTOR_CMD_GET_TRANSPORT_STATS,payload,3); drain();
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[6]==MOTOR_CODE_LENGTH);
 payload[0]^=1U; bin_frame(MOTOR_CMD_GET_TRANSPORT_STATS,payload,4); drain();
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[6]==MOTOR_CODE_SESSION);


 /* Reset drops an old partial command and cannot splice its new suffix. */
 send("m0 speed "); motor_app_poll(); assert(accepted==0);
 motor_transport_reset(); send("3\n"); drain(); assert(accepted==0);
 /* Full telemetry queue cannot prevent a command response being reserved. */
 {
  const uint8_t telem[]={0xaa,0x55,0,MOTOR_RSP_TELEMETRY,0,0,0};
  hUsbDeviceFS.dev_state=0;
  for(i=0;i<8;i++) assert(motor_app_send_raw(telem,sizeof(telem)));
  assert(!motor_app_send_raw(telem,sizeof(telem)));
  send("help\n");motor_app_poll();
  { motor_transport_stats_t st;motor_transport_snapshot(&st);assert(st.queue_depth==9); }
  hUsbDeviceFS.dev_state=USBD_STATE_CONFIGURED;drain();
 }
 send("m0 spe"); motor_app_poll(); assert(accepted==0);
 send("ed 12.5\r\n"); drain();
 assert(accepted==1 && last_command==MOTOR_COMMAND_SPEED && last_value==12.5f && last_motor==0);
 assert(has_text("QUEUED m0 speed\r\n"));
 snprintf(cmd,sizeof(cmd),"m%u current -0.5\nm%u torque 0.025\n",other,other);
 send(cmd); drain();
 assert(accepted==3 && last_motor==other && last_command==MOTOR_COMMAND_TORQUE);
 before=accepted;
 send("m0 position 6.25\n"); drain();
 assert(accepted==before+1 && last_command==MOTOR_COMMAND_POSITION && last_value==6.25f);
 assert(has_text("QUEUED m0 position\r\n"));
 before=accepted;
 send("m0 speed nan\nm0 current inf\nm0 current 1e999\nm0 current 12x\nm0 position nan\nm0 start extra\nm0 current 1 extra\nm2 stop\nm0 status extra\n"); drain();
 assert(accepted==before);
 assert(has_text("ERR VALUE") && has_text("ERR SYNTAX") && has_text("ERR MOTOR"));
 send("m0 status\nhelp\n"); drain();
 assert(has_text("state=RUNNING") && has_text("Iq_A=1.5") && has_text("mode=SPEED"));
 assert(has_text("angle_rad=2.5") && has_text("pos_target_rad=3.25"));
 /* Text diagnostics must use the same board snapshot API as binary DIAG. */
 assert(has_text("board_fault=0x12 drv=0111/0082 ident=2/0 pp=7.00 off=0.50"));
 assert(has_text("position rad") && has_text("offset rad|adc"));
 before=diag_calls;
 send("m0 adc\n"); drain();
 assert(diag_calls==before+1);
 assert(has_text("adc raw_b=2050 raw_c=2044 off_b=2047 off_c=2048 diff=3/-4"));
 before=accepted;
 board_busy=true; send("m0 stop\n"); drain(); board_busy=false;
 assert(accepted==before && has_text("ERR BUSY m0"));
 memset(longline,'x',110);
 snprintf(cmd,sizeof(cmd),"m0 start\nm%u stop\n",other);
 memcpy(longline+110,cmd,strlen(cmd)); longline[110+strlen(cmd)]=0;
 send(longline); drain();
 assert(accepted==before+1 && last_command==MOTOR_COMMAND_STOP && last_motor==other);
 assert(has_text("ERR LINE_TOO_LONG"));
 before=accepted;
 send("m0 sta\001rt\n"); drain(); assert(accepted==before && has_text("ERR CHARACTER"));
 memset(longline,'x',600); longline[600]=0; send(longline); motor_app_poll();
 snprintf(cmd,sizeof(cmd),"m0 start\nm%u stop\n",other);
 send(cmd); drain();
 assert(accepted==before+1 && last_motor==other && last_command==MOTOR_COMMAND_STOP);
 assert(has_text("ERR RX_OVERFLOW"));
 before=accepted;
 memset(longline,'x',600); longline[600]='\n'; longline[601]=0; send(longline); motor_app_poll();
 send("m0 start\n"); drain(); assert(accepted==before+1);
 cdc.TxState=1; send("m0 status\n"); motor_app_poll();
 assert(busy_returns==0); /* Busy is checked before submission; no redundant call. */
 cdc.TxState=0; drain();
 hUsbDeviceFS.pClassData=NULL; send("help\n"); motor_app_poll();
 hUsbDeviceFS.pClassData=&cdc; drain();
 send("m0 status\n"); motor_app_poll(); assert(cdc.TxState);
 snprintf(cmd,sizeof(cmd),"m%u status\n",other);
 for(i=0;i<12;i++) send(cmd);
 for(i=0;i<10;i++) motor_app_poll();
 assert(memcmp(owned,owned_copy,owned_len)==0);
 drain();
 snprintf(cmd,sizeof(cmd),"m%u stop\n",other);
 test_ipsr=20; send(cmd); before=accepted; motor_app_poll(); assert(accepted==before);
 test_ipsr=0; drain(); assert(accepted==before+1);

 /* ---- Binary protocol ---- */
 before=accepted;
 bin_frame(MOTOR_CMD_PING,0,0); drain();
 fr=find_frame(MOTOR_RSP_INFO,&flen); assert(fr && fr[2]==tx_seq);
 assert(flen==12 && fr[5]==MOTOR_PROTO_VERSION &&
        fr[6]==(unsigned char)BOARD_MOTOR_COUNT && fr[7]==1 && fr[8]==10 && fr[9]==13);
 {
  static const unsigned char request[]={0x78,0x56,0x34,0x12,1,0,0,0,7,0,0,0,0,1};
  static const unsigned char expected[114]={0x78,0x56,0x34,0x12,7,0,0,0,0,1,0,1,40,0};
  bin_frame(MOTOR_CMD_ELECTRICAL_START,request,sizeof(request)); drain();
  expect_payload(MOTOR_RSP_ELECTRICAL,expected,sizeof(expected));
  bin_frame(MOTOR_CMD_ELECTRICAL_START,request,sizeof(request)-1U); drain();
  fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[6]==MOTOR_CODE_LENGTH);
 }

 payload[0]=0; bin_frame(MOTOR_CMD_GET_STATUS,payload,1); drain();
 fr=find_frame(MOTOR_RSP_STATUS,&flen); assert(fr && fr[2]==tx_seq);
 assert(flen==7+88 && fr[5]==0 && fr[6]==(unsigned char)FOC_RUNNING &&
        fr[7]==(unsigned char)FOC_MODE_SPEED && fr[8]==0 && fr[9]==0 && fr[10]==0 &&
        fr[11]==0 && fr[12]==7 && fr[13]==(unsigned char)accepted);
 /* Floats start at frame offset 17 and follow foc_telemetry_t field order:
  * index 4 = q_current, 9 = mech angle, 10 = mech speed, 11 = pos target. */
 assert(ref_f32(fr+17+4*4)==1.5f);
 assert(ref_f32(fr+17+4*9)==2.5f);
 assert(ref_f32(fr+17+4*10)==12.0f);
 assert(ref_f32(fr+17+4*11)==3.25f);

 payload[0]=0; payload[1]=MOTOR_TARGET_POSITION; memcpy(payload+2,&(float){5.5f},4);
 bin_frame(MOTOR_CMD_SET_TARGET,payload,6); drain();
 assert(accepted==before+1 && last_command==MOTOR_COMMAND_POSITION && last_value==5.5f);
 fr=find_frame(MOTOR_RSP_ACK,&flen); assert(fr && flen==9 && fr[5]==tx_seq && fr[6]==MOTOR_CODE_QUEUED);

 payload[0]=(unsigned char)other; payload[1]=MOTOR_ACTION_START;
 bin_frame(MOTOR_CMD_MOTOR_ACTION,payload,2); drain();
 assert(accepted==before+2 && last_motor==other && last_command==MOTOR_COMMAND_START);
 fr=find_frame(MOTOR_RSP_ACK,&flen); assert(fr);

 payload[0]=9; bin_frame(0x77,payload,1); drain();
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[6]==MOTOR_CODE_CMD);
 payload[0]=5; bin_frame(MOTOR_CMD_GET_STATUS,payload,1); drain();
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[6]==MOTOR_CODE_MOTOR);
 payload[0]=0; bin_frame(MOTOR_CMD_GET_STATUS,payload,2); drain();
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[6]==MOTOR_CODE_LENGTH);

 /* Corrupted CRC must be dropped silently and resynchronize. */
 {
  unsigned char broken[7]={0xAA,0x55,7,MOTOR_CMD_PING,0,0x99,0x99};
  motor_app_receive(broken,7); drain();
 }
 payload[0]=(unsigned char)other; bin_frame(MOTOR_CMD_GET_STATUS,payload,1); drain();
 assert(find_frame(MOTOR_RSP_STATUS,&flen));

 /* Telemetry: divider is elapsed milliseconds, independent of task wakeups. */
 payload[0]=(unsigned char)other; memcpy(payload+1,&iq_speed_mask,4); payload[5]=1;
 bin_frame(MOTOR_CMD_TELEM_CONFIG,payload,6); drain();
 fr=find_frame(MOTOR_RSP_ACK,&flen); assert(fr);
 motor_app_poll(); complete();
 fr=find_frame(MOTOR_RSP_TELEMETRY,&flen); assert(fr && fr[2]==0U);
 /* Header: motor@5, tseq@6, state@8, mode@9, faults@10, mask@12, floats@16. */
 assert(flen==7+11+8 && fr[5]==(unsigned char)other &&
        fr[8]==(unsigned char)FOC_RUNNING &&
        fr[9]==(unsigned char)FOC_MODE_SPEED);
 assert(ref_f32(fr+16)==1.5f && ref_f32(fr+20)==12.0f);
 /* Drain pending completion, then repeated wakeups within this tick emit none. */
 motor_app_poll(); complete(); mark=transcript_len;
 { unsigned wake; for(wake=0;wake<20;wake++) { motor_app_poll(); complete(); } }
 assert(transcript_len==mark);
 ++mock_tick; motor_app_poll(); complete(); assert(transcript_len==mark+26U);

 assert(((unsigned)fr[12]|((unsigned)fr[13]<<8)|((unsigned)fr[14]<<16)|((unsigned)fr[15]<<24))
        ==iq_speed_mask);
 drain();
 /* Disable and verify the stream stops. */
 payload[0]=(unsigned char)other; memset(payload+1,0,4); payload[5]=1;
 bin_frame(MOTOR_CMD_TELEM_CONFIG,payload,6); drain();
 mark=transcript_len; motor_app_poll(); complete(); motor_app_poll(); complete();
 assert(transcript_len==mark);

 /* Parameter access. */
 before=get_calls;
 payload[0]=0; payload[1]=0x01; payload[2]=0x01;
 bin_frame(MOTOR_CMD_PARAM_GET,payload,3); drain();
 assert(get_calls==before+1);
 fr=find_frame(MOTOR_RSP_PARAM_VALUE,&flen); assert(fr && fr[2]==tx_seq && flen==14);
 assert(fr[5]==0 && fr[6]==0x01 && fr[7]==0x01 && ref_f32(fr+8)==7.5f);
 payload[0]=0; payload[1]=0x11; payload[2]=0x01; memcpy(payload+3,&(float){2.5f},4);
 bin_frame(MOTOR_CMD_PARAM_SET,payload,7); drain();
 assert(set_calls==1 && last_pid==0x0111 && last_pval==2.5f);
 fr=find_frame(MOTOR_RSP_ACK,&flen); assert(fr);
 param_fail=true;
 payload[0]=0; payload[1]=0x11; payload[2]=0x02; memcpy(payload+3,&(float){1.0f},4);
 bin_frame(MOTOR_CMD_PARAM_SET,payload,7); drain();
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr);
 /* Mocked status is RUNNING, so the refined reason must be BUSY. */
 assert(fr[6]==MOTOR_CODE_BUSY);
 param_fail=false;

 /* Diagnostics frame: motor@5, board_fault@6, isr_max@10, samples@18,
  * drv1@22, drv2@24, ident_state@26, ident_pp@28, elec_offset@36,
  * offset_b@40, raw_b@48, raw_c@50; total 54 bytes. */
 before=diag_calls;
 payload[0]=0; bin_frame(MOTOR_CMD_GET_DIAG,payload,1); drain();
 assert(diag_calls==before+1);
 fr=find_frame(MOTOR_RSP_DIAG,&flen); assert(fr && fr[2]==tx_seq && flen==7+47);
 assert(fr[5]==0);
 assert(((unsigned)fr[10]|((unsigned)fr[11]<<8)|((unsigned)fr[12]<<16)|((unsigned)fr[13]<<24))==3560U);
 assert(((unsigned)fr[6]|((unsigned)fr[7]<<8)|((unsigned)fr[8]<<16)|((unsigned)fr[9]<<24))==0x12U);
 assert(fr[18]==0x80 && fr[19]==0x1A && fr[20]==0x06 && fr[21]==0x00);
 assert(fr[22]==0x11 && fr[23]==0x01 && fr[24]==0x82 && fr[25]==0x00);
 assert(fr[26]==2U && fr[27]==0U);
 assert(ref_f32(fr+28)==7.0f && ref_f32(fr+36)==1.25f);
 assert(ref_f32(fr+40)==2047.0f && ref_f32(fr+44)==2048.0f);
 assert(fr[48]==0x02 && fr[49]==0x08 && fr[50]==0xfc && fr[51]==0x07);
 payload[0]=5; bin_frame(MOTOR_CMD_GET_DIAG,payload,1); drain();
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[6]==MOTOR_CODE_MOTOR);
 payload[0]=0; bin_frame(MOTOR_CMD_GET_DIAG,payload,2); drain();
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[6]==MOTOR_CODE_LENGTH);

 /* Read-only parameters reject PARAM_SET before reaching the board. */
 before=set_calls;
 payload[0]=0; payload[1]=0x2B; payload[2]=0x01; memcpy(payload+3,&(float){100.0f},4);
 bin_frame(MOTOR_CMD_PARAM_SET,payload,7); drain();
 assert(set_calls==before);
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[6]==MOTOR_CODE_READONLY);

 /* Identify uses the existing guarded board entry point; duplicate is BUSY. */
 mock_ident_state=0U;
 payload[0]=0; payload[1]=MOTOR_ACTION_IDENTIFY;
 bin_frame(MOTOR_CMD_MOTOR_ACTION,payload,2); drain();
 fr=find_frame(MOTOR_RSP_ACK,&flen); assert(fr && fr[2]==tx_seq && fr[5]==tx_seq);
 assert(mock_ident_state==1U);
 bin_frame(MOTOR_CMD_MOTOR_ACTION,payload,2); drain();
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[2]==tx_seq && fr[6]==MOTOR_CODE_BUSY);
 payload[0]=1;
 bin_frame(MOTOR_CMD_MOTOR_ACTION,payload,2); drain();
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[6]==MOTOR_CODE_MOTOR);
 payload[0]=0;
 bin_frame(MOTOR_CMD_MOTOR_ACTION,payload,1); drain();
 fr=find_frame(MOTOR_RSP_NAK,&flen); assert(fr && fr[6]==MOTOR_CODE_LENGTH);

 /* Text still works after binary traffic; 0xAA mid-line is not a frame. */
 before=accepted;
 send("m1 status\n"); drain(); assert(accepted==before);
 send("m0 st\xaa" "art\n"); drain(); assert(accepted==before && has_text("ERR CHARACTER"));
 payload[0]=0; payload[1]=MOTOR_TARGET_SPEED; memcpy(payload+2,&(float){-3.0f},4);
 bin_frame(MOTOR_CMD_SET_TARGET,payload,6); drain();
 assert(accepted==before+1 && last_command==MOTOR_COMMAND_SPEED && last_value==-3.0f);

 test_job_protocol();
    test_runtime_gain_protocol();
 test_impedance_protocol();
 test_current_impedance_protocol();
 test_feedback_protocol();
 test_overflow_binary_recovery();
 puts("PASS: legacy text/USB/INFO5/STATUS88/DIAG47/CAPS20/JOB28/CONFIG24/RESULT48or46; sensorless13..19 and all28 telemetry channels incl. bit26/27 startup diagnostics; impedance SET41/GET5/STATUS60, fieldwise decode/encode, runtime validity, finite/error/session/motor/length guards, RX64/oversize65 and ring-overflow binary recovery with bad-frame isolation, legacy mode4 rejection.");
 return 0;
}
