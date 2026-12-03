#include "motor_transport.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if(!(x)) { fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1); } } while(0)
static bool configured=true,busy,fail_submit;
static uint8_t *owned,copy[512];
static uint16_t length;
static uint32_t owned_token;
static unsigned submits,wakes,resets;
void motor_transport_wake(void) { ++wakes; }
void motor_app_reset_receive(void) { ++resets; }
bool motor_usb_configured(void) { return configured; }
bool motor_usb_busy(void) { return busy; }
bool motor_usb_submit(uint8_t *p,uint16_t n,uint32_t token) {
 CHECK(!busy && configured && n<=512); if(fail_submit) return false;
 owned_token=token; owned=p; length=n; memcpy(copy,p,n); busy=true; ++submits; return true;
}
static void done(void) { CHECK(busy && !memcmp(owned,copy,length)); busy=false; motor_transport_complete(owned_token); }
static void reset(void) { busy=false; motor_transport_reset(); motor_transport_service(); }
int main(void) {
 uint8_t c[384],t[384]; unsigned i,start; motor_transport_stats_t a,b;
 memset(c,'C',sizeof(c));memset(t,'T',sizeof(t));
 CHECK(motor_transport_enqueue(c,256,false));CHECK(motor_transport_enqueue(t,256,true));
 motor_transport_service();CHECK(length==512 && !memcmp(owned,c,256) && !memcmp(owned+256,t,256));
 motor_transport_snapshot(&a);CHECK(a.queue_depth==2&&a.tx_completed_bytes==0);
 for(i=0;i<20;i++) { motor_transport_service(); }
 CHECK(submits==1&&!memcmp(owned,copy,512));
 done();motor_transport_service();motor_transport_snapshot(&a);CHECK(a.completed_batches==1&&a.tx_completed_bytes==512&&a.queue_depth==0);
 /* Telemetry saturation cannot consume any of the eight reply reservations. */
 configured=false;
 for(i=0;i<8;i++) CHECK(motor_transport_enqueue(t,300,true));
 CHECK(!motor_transport_enqueue(t,300,true)&&motor_transport_control_space());
 for(i=0;i<8;i++) CHECK(motor_transport_enqueue(c,300,false));
 CHECK(!motor_transport_control_space()&&!motor_transport_enqueue(c,300,false));
 motor_transport_service();CHECK(submits==1);
 motor_transport_snapshot(&a);CHECK(a.queue_depth==16&&a.queue_high_water>=16&&a.telemetry_dropped==1&&a.control_rejected==1);
 configured=true;
 /* Three controls at most before a waiting telemetry, across batch boundaries. */
 for(i=0;i<4;i++) { motor_transport_service();CHECK(length==300&&owned[0]==(i==3?'T':'C'));done(); }
 for(i=0;i<12;i++) {motor_transport_service();CHECK(length==300);done();}
 motor_transport_service();motor_transport_snapshot(&a);CHECK(a.queue_depth==0&&a.completed_batches==17);
 /* Busy/failing submit does not remove queued messages. */
 fail_submit=true;CHECK(motor_transport_enqueue(c,64,false));motor_transport_service();
 motor_transport_snapshot(&a);CHECK(a.queue_depth==1);fail_submit=false;motor_transport_service();CHECK(length==64);
 motor_transport_snapshot(&a);CHECK(a.queue_depth==1);
 CHECK(motor_transport_enqueue(t,128,true));
 /* Reset cancels both inflight and queued traffic; late wake is not completion. */
 start=submits;reset();motor_transport_wake();motor_transport_service();motor_transport_snapshot(&b);
 CHECK(b.queue_depth==0&&b.completed_batches==a.completed_batches&&submits==start);
 CHECK(b.control_rejected==a.control_rejected+1&&b.telemetry_dropped==a.telemetry_dropped+1&&b.usb_reset_count==1&&resets==1);
 CHECK(motor_transport_enqueue(c,128,false));motor_transport_service();CHECK(length==128);done();motor_transport_service();
 motor_transport_snapshot(&a);CHECK(a.tx_completed_bytes==512+16*300+128);
 motor_transport_note_rx(0xffffffffU);motor_transport_note_rx(9);motor_transport_note_overflow(11);
 motor_transport_snapshot(&a);CHECK(a.rx_bytes==8&&a.rx_overflow_bytes==11&&a.flags==1&&a.backend==0);
 CHECK(!motor_transport_enqueue(NULL,1,false)&&!motor_transport_enqueue(c,0,false)&&!motor_transport_enqueue(c,385,false));
 /* Completion IRQ is durable even if a reset arrives before task service. */
 CHECK(motor_transport_enqueue(c,64,false));motor_transport_service();motor_transport_snapshot(&a);
 done();motor_transport_reset();motor_transport_service();motor_transport_snapshot(&b);
 CHECK(b.tx_completed_bytes==a.tx_completed_bytes+64&&b.completed_batches==a.completed_batches+1);
 CHECK(b.control_rejected==a.control_rejected);
 /* An old callback token cannot complete a canceled or new transfer. */
 CHECK(motor_transport_enqueue(c,64,false));motor_transport_service();
 { uint32_t stale=owned_token;reset();motor_transport_complete(stale);motor_transport_service();
   CHECK(motor_transport_enqueue(c,128,false));motor_transport_service();motor_transport_snapshot(&a);
   motor_transport_complete(stale);motor_transport_service();motor_transport_snapshot(&b);
   CHECK(b.tx_completed_bytes==a.tx_completed_bytes&&b.queue_depth==1);
   done();motor_transport_service();motor_transport_complete(owned_token);motor_transport_service();
   motor_transport_snapshot(&b);CHECK(b.tx_completed_bytes==a.tx_completed_bytes+128&&b.completed_batches==a.completed_batches+1);
 }
 puts("PASS: transport 512-byte batch, immutable ownership, separate reservation, fairness, busy, failed-submit retry, reset/stale tokens, completion-before-reset exactly once, bounds and counters.");return 0;
}
