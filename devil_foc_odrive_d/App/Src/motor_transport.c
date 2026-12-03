#include "motor_transport.h"
#include "motor_app.h"
#include "stm32f4xx_hal.h"
#include <string.h>
#define DEPTH 8U
typedef struct { uint8_t data[MOTOR_TRANSPORT_MESSAGE_SIZE]; uint16_t length; } message_t;
static message_t control[DEPTH], telemetry[DEPTH];
static uint8_t ch,ct,cn,th,tt,tn,control_run;
static uint8_t batch[MOTOR_TRANSPORT_BATCH_SIZE];
static uint16_t batch_length,flight_messages,flight_telemetry;
static bool inflight;
static uint32_t next_token,flight_token;
static volatile uint32_t active_token,completed_token;
static volatile uint32_t reset_epoch;
static uint32_t serviced_epoch;
static motor_transport_stats_t stats;

static uint32_t enter(void) { uint32_t m=__get_PRIMASK(); __disable_irq(); return m; }
static void leave(uint32_t m) { __set_PRIMASK(m); }
void motor_transport_note_rx(uint32_t bytes) { stats.rx_bytes+=bytes; }
void motor_transport_note_overflow(uint32_t bytes)
{
    uint32_t mask=enter(); stats.rx_overflow_bytes+=bytes; leave(mask);
}
void motor_transport_reset(void)
{
    active_token=0U;
    ++reset_epoch; ++stats.usb_reset_count;
    motor_app_reset_receive();
    motor_transport_wake();
}
void motor_transport_complete(uint32_t token)
{
    if(token!=0U && token==active_token) {
        completed_token=token;
        motor_transport_wake();
    }
}
bool motor_transport_control_space(void) { return cn<DEPTH; }
bool motor_transport_enqueue(const uint8_t *data,uint16_t length,bool is_telemetry)
{
    message_t *m;
    uint16_t depth;
    if(data==NULL || length==0U || length>MOTOR_TRANSPORT_MESSAGE_SIZE ||
       (is_telemetry?tn:cn)>=DEPTH) {
        if(is_telemetry) ++stats.telemetry_dropped; else ++stats.control_rejected;
        return false;
    }
    m=is_telemetry?&telemetry[th]:&control[ch];
    memcpy(m->data,data,length); m->length=length;
    if(is_telemetry) { th=(uint8_t)((th+1U)%DEPTH); ++tn; }
    else { ch=(uint8_t)((ch+1U)%DEPTH); ++cn; }
    depth=(uint16_t)(cn+tn+flight_messages);
    if(depth>stats.queue_high_water) stats.queue_high_water=depth;
    return true;
}
void motor_transport_service(void)
{
    uint8_t nc=0U,nt=0U,run=control_run;
    uint16_t used=0U;
    uint32_t epoch,mask,token;
    mask=enter();
    /* Completion event precedes cancellation: the backend may already have
     * deconfigured by the time the lower-priority command task runs. */
    if(inflight && completed_token==flight_token) {
        stats.tx_completed_bytes+=batch_length; ++stats.completed_batches;
        inflight=false; flight_messages=flight_telemetry=0U;
    }
    if(serviced_epoch!=reset_epoch) {
        stats.telemetry_dropped+=(uint32_t)tn+flight_telemetry;
        stats.control_rejected+=(uint32_t)cn+flight_messages-flight_telemetry;
        ch=ct=cn=th=tt=tn=control_run=0U;
        inflight=false; flight_messages=flight_telemetry=0U;
        serviced_epoch=reset_epoch;
    }
    epoch=reset_epoch;
    if(inflight || !motor_usb_configured() || motor_usb_busy()) { leave(mask); return; }
    leave(mask);
    /* Copy outside PRIMASK. At most three control frames precede a waiting
     * telemetry frame, including across batches; no low-load batching delay. */
    while(nc<cn || nt<tn) {
        bool take_t=nt<tn && (nc==cn || run>=3U);
        const message_t *m=take_t?&telemetry[(tt+nt)%DEPTH]:&control[(ct+nc)%DEPTH];
        if(used+m->length>MOTOR_TRANSPORT_BATCH_SIZE) break;
        memcpy(batch+used,m->data,m->length); used=(uint16_t)(used+m->length);
        if(take_t) { ++nt; run=0U; } else { ++nc; if(run<3U) ++run; }
    }
    if(used==0U) return;
    mask=enter();
    if(epoch==reset_epoch && motor_usb_configured() && !motor_usb_busy()) {
        token=++next_token;
        if(token==0U) token=++next_token;
        completed_token=0U; active_token=token;
        if(!motor_usb_submit(batch,used,token)) { active_token=0U; leave(mask); return; }
        flight_token=token;
        ct=(uint8_t)((ct+nc)%DEPTH); cn=(uint8_t)(cn-nc);
        tt=(uint8_t)((tt+nt)%DEPTH); tn=(uint8_t)(tn-nt);
        control_run=run; batch_length=used;
        flight_messages=(uint16_t)(nc+nt); flight_telemetry=nt; inflight=true;
    }
    leave(mask);
}
void motor_transport_snapshot(motor_transport_stats_t *out)
{
    uint32_t mask;
    if(out==NULL) return;
    mask=enter(); *out=stats;
    out->backend=MOTOR_USB_WINUSB?1U:0U;
    out->flags=motor_usb_configured()?1U:0U;
    out->queue_depth=(uint16_t)(cn+tn+flight_messages);
    leave(mask);
}
