/* Full-speed vendor bulk backend. Buffers are static; application TX remains
 * owned by the transport task until DataIn completes (including a ZLP). */
#include "usbd_motor_winusb.h"
#include "usbd_core.h"
#include "usbd_ioreq.h"
#include "motor_app.h"
#include "motor_transport.h"
#include <string.h>
#define MPS 64U
typedef struct { volatile uint8_t busy; uint16_t length; uint8_t alternate; uint8_t rx[MPS]; } state_t;
static state_t state;
__ALIGN_BEGIN static uint8_t config[] __ALIGN_END = {
 9,2,32,0,1,1,0,0xc0,50, 9,4,0,0,2,0xff,0,0,0,
 7,5,0x01,2,64,0,0, 7,5,0x81,2,64,0,0 };
__ALIGN_BEGIN static uint8_t os_string[] __ALIGN_END = {
 18,3,'M',0,'S',0,'F',0,'T',0,'1',0,'0',0,'0',0,0x20,0 };
__ALIGN_BEGIN static uint8_t compatible[] __ALIGN_END = {
 40,0,0,0,0,1,4,0,1,0,0,0,0,0,0,0,
 0,1,'W','I','N','U','S','B',0,0, 0,0,0,0,0,0,0,0, 0,0,0,0,0,0 };
/* MS OS 1.0 extended properties: 146 bytes, one REG_MULTI_SZ entry.
 * UTF-16LE DeviceInterfaceGUIDs (42 bytes), GUID + double NUL (80 bytes). */
__ALIGN_BEGIN static uint8_t properties[] __ALIGN_END = {
 0x92, 0x00, 0x00, 0x00, 0x00, 0x01, 0x05, 0x00, 0x01, 0x00, 0x88, 0x00, 0x00, 0x00, 0x07, 0x00,
 0x00, 0x00, 0x2a, 0x00, 0x44, 0x00, 0x65, 0x00, 0x76, 0x00, 0x69, 0x00, 0x63, 0x00, 0x65, 0x00,
 0x49, 0x00, 0x6e, 0x00, 0x74, 0x00, 0x65, 0x00, 0x72, 0x00, 0x66, 0x00, 0x61, 0x00, 0x63, 0x00,
 0x65, 0x00, 0x47, 0x00, 0x55, 0x00, 0x49, 0x00, 0x44, 0x00, 0x73, 0x00, 0x00, 0x00, 0x50, 0x00,
 0x00, 0x00, 0x7b, 0x00, 0x42, 0x00, 0x36, 0x00, 0x31, 0x00, 0x36, 0x00, 0x42, 0x00, 0x36, 0x00,
 0x44, 0x00, 0x35, 0x00, 0x2d, 0x00, 0x31, 0x00, 0x33, 0x00, 0x42, 0x00, 0x36, 0x00, 0x2d, 0x00,
 0x34, 0x00, 0x42, 0x00, 0x43, 0x00, 0x35, 0x00, 0x2d, 0x00, 0x42, 0x00, 0x46, 0x00, 0x32, 0x00,
 0x36, 0x00, 0x2d, 0x00, 0x37, 0x00, 0x32, 0x00, 0x41, 0x00, 0x46, 0x00, 0x36, 0x00, 0x34, 0x00,
 0x37, 0x00, 0x43, 0x00, 0x33, 0x00, 0x41, 0x00, 0x31, 0x00, 0x37, 0x00, 0x7d, 0x00, 0x00, 0x00,
 0x00, 0x00
};
static uint8_t init(USBD_HandleTypeDef *d,uint8_t cfg)
{
 (void)cfg; memset(&state,0,sizeof(state));
 if(USBD_LL_OpenEP(d,MOTOR_WINUSB_IN_EP,USBD_EP_TYPE_BULK,MPS)!=USBD_OK) return USBD_FAIL;
 if(USBD_LL_OpenEP(d,MOTOR_WINUSB_OUT_EP,USBD_EP_TYPE_BULK,MPS)!=USBD_OK) {
  (void)USBD_LL_CloseEP(d,MOTOR_WINUSB_IN_EP); return USBD_FAIL;
 }
 d->ep_in[1].is_used=1; d->ep_out[1].is_used=1;
 d->pClassData=&state; d->pClassDataCmsit[d->classId]=&state;
 if(USBD_LL_PrepareReceive(d,MOTOR_WINUSB_OUT_EP,state.rx,MPS)!=USBD_OK) {
  (void)USBD_LL_CloseEP(d,MOTOR_WINUSB_IN_EP); (void)USBD_LL_CloseEP(d,MOTOR_WINUSB_OUT_EP);
  d->ep_in[1].is_used=0; d->ep_out[1].is_used=0;
  d->pClassData=NULL; d->pClassDataCmsit[d->classId]=NULL; return USBD_FAIL;
 }
 return USBD_OK;
}
static uint8_t deinit(USBD_HandleTypeDef *d,uint8_t cfg)
{
 bool active=d->pClassData==&state;
 (void)cfg;
 /* Abort hardware before invalidating the batch lifetime. */
 (void)USBD_LL_FlushEP(d,MOTOR_WINUSB_IN_EP); (void)USBD_LL_FlushEP(d,MOTOR_WINUSB_OUT_EP);
 (void)USBD_LL_CloseEP(d,MOTOR_WINUSB_IN_EP); (void)USBD_LL_CloseEP(d,MOTOR_WINUSB_OUT_EP);
 d->ep_in[1].is_used=0; d->ep_out[1].is_used=0;
 state.busy=0; d->pClassData=NULL; d->pClassDataCmsit[d->classId]=NULL;
 if(active) motor_transport_reset();
 return USBD_OK;
}
static uint8_t setup(USBD_HandleTypeDef *d,USBD_SetupReqTypedef *r)
{
 uint8_t *p=NULL; uint16_t n=0;
 /* The ST core already clears HALT/toggle and sends status. Clearing one
  * endpoint must not release an unrelated live TX buffer or reset its toggle. */
 if(r->bmRequest==0x02 && r->bRequest==USB_REQ_CLEAR_FEATURE &&
    r->wValue==USB_FEATURE_EP_HALT && r->wLength==0 &&
    (r->wIndex==MOTOR_WINUSB_IN_EP || r->wIndex==MOTOR_WINUSB_OUT_EP) &&
    d->dev_state==USBD_STATE_CONFIGURED) return USBD_OK;

 if(r->bRequest==MOTOR_WINUSB_VENDOR_CODE && r->wValue==0 && r->wLength!=0) {
  if(r->bmRequest==0xc0 && r->wIndex==4) { p=compatible; n=sizeof(compatible); }
  else if((r->bmRequest==0xc1 || r->bmRequest==0xc0) && r->wIndex==5) { p=properties; n=sizeof(properties); }
 }
 if(p!=NULL) return (uint8_t)USBD_CtlSendData(d,p,r->wLength<n?r->wLength:n);
 if((r->bmRequest & USB_REQ_TYPE_MASK)==USB_REQ_TYPE_STANDARD && r->wIndex==0 && d->dev_state==USBD_STATE_CONFIGURED) {
  if(r->bRequest==USB_REQ_GET_INTERFACE && r->bmRequest==0x81 && r->wValue==0 && r->wLength==1)
   return (uint8_t)USBD_CtlSendData(d,&state.alternate,1);
  if(r->bRequest==USB_REQ_SET_INTERFACE && r->bmRequest==0x01 && r->wValue==0 && r->wLength==0) return USBD_OK;
  if(r->bRequest==USB_REQ_GET_STATUS && r->bmRequest==0x81 && r->wValue==0 && r->wLength==2) {
   static uint8_t status[2]={0,0}; return (uint8_t)USBD_CtlSendData(d,status,2);
  }
 }
 USBD_CtlError(d,r); return USBD_FAIL;
}
static uint8_t data_in(USBD_HandleTypeDef *d,uint8_t ep)
{
 if(ep!=1 || d->pClassData!=&state || !state.busy) return USBD_FAIL;
 if(state.length!=0 && (state.length%MPS)==0) {
  state.length=0;
  if(USBD_LL_Transmit(d,MOTOR_WINUSB_IN_EP,NULL,0)!=USBD_OK) {
   /* Do not report completion when the terminating packet was rejected. */
   (void)deinit(d,0); return USBD_FAIL;
  }
 } else { state.busy=0; motor_usb_complete(); }
 return USBD_OK;
}
static uint8_t data_out(USBD_HandleTypeDef *d,uint8_t ep)
{
 uint32_t n;
 if(ep!=1 || d->pClassData!=&state) return USBD_FAIL;
 n=USBD_LL_GetRxDataSize(d,ep);
 if(n>MPS) return USBD_FAIL;
 motor_app_receive(state.rx,n);
 return (uint8_t)USBD_LL_PrepareReceive(d,MOTOR_WINUSB_OUT_EP,state.rx,MPS);
}
static uint8_t *fs_config(uint16_t *n) { *n=sizeof(config); return config; }
/* This controller is full-speed only; a device qualifier is unsupported. */
static uint8_t *unsupported(uint16_t *n) { *n=0; return NULL; }
USBD_ClassTypeDef USBD_MotorWinUSB = {
 init,deinit,setup,NULL,NULL,data_in,data_out,NULL,NULL,NULL,
 unsupported,fs_config,unsupported,unsupported
};
uint8_t *USBD_MotorWinUSB_UserString(USBD_SpeedTypeDef speed,uint8_t index,uint16_t *length)
{
 (void)speed; *length=index==0xee?sizeof(os_string):0;
 return index==0xee?os_string:NULL;
}
bool USBD_MotorWinUSB_Busy(USBD_HandleTypeDef *d)
{ return d->pClassData!=&state || state.busy!=0; }
uint8_t USBD_MotorWinUSB_Transmit(USBD_HandleTypeDef *d,uint8_t *p,uint16_t n)
{
 if(d->dev_state!=USBD_STATE_CONFIGURED || d->pClassData!=&state || p==NULL || n==0) return USBD_FAIL;
 if(state.busy) return USBD_BUSY;
 state.busy=1; state.length=n;
 if(USBD_LL_Transmit(d,MOTOR_WINUSB_IN_EP,p,n)!=USBD_OK) { state.busy=0; return USBD_FAIL; }
 return USBD_OK;
}
