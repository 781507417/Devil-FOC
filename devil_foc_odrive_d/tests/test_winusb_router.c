#include "usbd_motor_winusb.h"
#include "usbd_core.h"
#include "usbd_ioreq.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if(!(x)) { fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1); } } while(0)
static unsigned opens,closes,stalls,wakes,resets,received,tx_count;
static uint8_t *last_tx,*rx_buf,*control_buf;
static uint32_t tx_len,control_len;
static uint8_t receive_data[64];
static bool fail_transmit;
void motor_usb_complete(void) { ++wakes; }
void motor_transport_reset(void) { ++resets; }
void motor_app_receive(const uint8_t *p,uint32_t n) { CHECK(n<=64); memcpy(receive_data,p,n);received=n; }
USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *d,uint8_t ep,uint8_t type,uint16_t size)
{ (void)d;CHECK(ep==1||ep==0x81);CHECK(type==2&&size==64);++opens;return USBD_OK; }
USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *d,uint8_t ep)
{ (void)d;(void)ep;++closes;return USBD_OK; }
USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *d,uint8_t ep)
{ (void)d;(void)ep;return USBD_OK; }
USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *d,uint8_t ep,uint8_t *p,uint32_t n)
{ (void)d;CHECK(ep==1&&n==64);rx_buf=p;return USBD_OK; }
USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *d,uint8_t ep,uint8_t *p,uint32_t n)
{ (void)d;CHECK(ep==0x81);last_tx=p;tx_len=n;++tx_count;return fail_transmit?USBD_FAIL:USBD_OK; }
uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *d,uint8_t ep) { (void)d;(void)ep;return 6; }
USBD_StatusTypeDef USBD_CtlSendData(USBD_HandleTypeDef *d,uint8_t *p,uint32_t n)
{(void)d;control_buf=p;control_len=n;return USBD_OK;}
USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *d,uint8_t ep) {(void)d;(void)ep;++stalls; return USBD_OK;}
uint8_t USBD_CoreFindIF(USBD_HandleTypeDef *d,uint8_t i) { (void)d;return i==0?0:255; }
USBD_StatusTypeDef USBD_CtlSendStatus(USBD_HandleTypeDef *d) { (void)d;return USBD_OK; }
int main(void)
{
 USBD_HandleTypeDef d;USBD_SetupReqTypedef r;unsigned bad;
 memset(&d,0,sizeof(d));d.dev_state=USBD_STATE_CONFIGURED;d.pClass[0]=&USBD_MotorWinUSB;
 memset(&r,0,sizeof(r));r.bmRequest=0xc1;r.bRequest=0x20;r.wIndex=5;r.wLength=146;
#if !MOTOR_USB_WINUSB
 (void)bad; (void)USBD_StdItfReq(&d,&r);CHECK(control_len==0&&stalls==2);
 puts("PASS: CDC build does not expose vendor MS OS1 interface routing.");return 0;
#endif
 CHECK(USBD_StdItfReq(&d,&r)==USBD_OK&&control_len==146&&stalls==0);
 r.wLength=8;control_len=0;CHECK(USBD_StdItfReq(&d,&r)==USBD_OK&&control_len==8);
 /* No broad interface-count relaxation: each invalid form remains rejected. */
 for(bad=0;bad<6;bad++) {
  unsigned before=stalls;
  r=(USBD_SetupReqTypedef){0xc1,0x20,0,5,146};control_len=0;
  if(bad==0) r.bmRequest=0x41;
  if(bad==1) r.bRequest=0x21;
  if(bad==2) r.wValue=1;
  if(bad==3) r.wIndex=6;
  if(bad==4) r.wLength=0;
  if(bad==5) r.wIndex=0x0105;
  (void)USBD_StdItfReq(&d,&r);CHECK(control_len==0&&stalls>before);
 }
 d.dev_state=USBD_STATE_SUSPENDED;r=(USBD_SetupReqTypedef){0xc1,0x20,0,5,146};control_len=0;
 (void)USBD_StdItfReq(&d,&r);CHECK(control_len==0);
 puts("PASS: real ST interface dispatcher routes only valid MS OS1 C1 properties requests.");return 0;
}
