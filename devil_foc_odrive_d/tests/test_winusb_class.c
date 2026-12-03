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
void USBD_CtlError(USBD_HandleTypeDef *d,USBD_SetupReqTypedef *r) {(void)d;(void)r;++stalls;}
int main(void)
{
 USBD_HandleTypeDef d; USBD_SetupReqTypedef r; uint16_t n; uint8_t *p,bytes[512]; unsigned i;
 memset(&d,0,sizeof(d)); d.dev_state=USBD_STATE_CONFIGURED;
 p=USBD_MotorWinUSB.GetFSConfigDescriptor(&n);CHECK(n==32&&p[4]==1&&p[14]==0xff&&p[20]==0x01&&p[22]==64&&p[27]==0x81&&p[29]==64);
 p=USBD_MotorWinUSB_UserString(USBD_SPEED_FULL,0xEE,&n);CHECK(n==18&&p[2]=='M'&&p[16]==0x20);
 CHECK(USBD_MotorWinUSB_UserString(USBD_SPEED_FULL,0xEF,&n)==NULL&&n==0);
 memset(&r,0,sizeof(r));r.bmRequest=0xC0;r.bRequest=0x20;r.wIndex=4;r.wLength=65535;
 CHECK(USBD_MotorWinUSB.Setup(&d,&r)==USBD_OK&&control_len==40);
 CHECK(!memcmp(control_buf+18,"WINUSB",6));
 r.wLength=8;CHECK(USBD_MotorWinUSB.Setup(&d,&r)==USBD_OK&&control_len==8);
 r.wIndex=5;r.bmRequest=0xC1;r.wLength=65535;
 CHECK(USBD_MotorWinUSB.Setup(&d,&r)==USBD_OK&&control_len==146);
 CHECK(control_buf[0]==146&&control_buf[4]==0&&control_buf[5]==1&&control_buf[6]==5&&control_buf[8]==1);
 CHECK(control_buf[10]==136&&control_buf[14]==7&&control_buf[18]==42&&control_buf[62]==80);
 for(i=0;i<20;i++) CHECK(control_buf[20+2*i]==(uint8_t)"DeviceInterfaceGUIDs"[i]&&control_buf[21+2*i]==0);
 for(i=0;i<38;i++) CHECK(control_buf[66+2*i]==(uint8_t)MOTOR_WINUSB_GUID[i]&&control_buf[67+2*i]==0);
 CHECK(control_buf[142]==0&&control_buf[143]==0&&control_buf[144]==0&&control_buf[145]==0);
 r.wLength=0;CHECK(USBD_MotorWinUSB.Setup(&d,&r)==USBD_FAIL);r.wLength=64;
 r.wIndex=6;CHECK(USBD_MotorWinUSB.Setup(&d,&r)==USBD_FAIL);r.wIndex=5;
 r.wValue=1;CHECK(USBD_MotorWinUSB.Setup(&d,&r)==USBD_FAIL);r.wValue=0;
 r.bmRequest=0x41;CHECK(USBD_MotorWinUSB.Setup(&d,&r)==USBD_FAIL);
 CHECK(stalls==4);
 CHECK(USBD_MotorWinUSB.Init(&d,0)==USBD_OK&&opens==2);
 memcpy(rx_buf,"PING!!",6);CHECK(USBD_MotorWinUSB.DataOut(&d,1)==USBD_OK&&received==6&&!memcmp(receive_data,"PING!!",6));
 for(i=0;i<3;i++) {
   n=(uint16_t)(i==0?64:i==1?128:512);memset(bytes,(int)i,n);
   CHECK(USBD_MotorWinUSB_Transmit(&d,bytes,n)==USBD_OK&&tx_len==n&&last_tx==bytes);
   CHECK(USBD_MotorWinUSB_Transmit(&d,bytes,n)==USBD_BUSY);
   CHECK(USBD_MotorWinUSB.DataIn(&d,1)==USBD_OK&&tx_len==0&&USBD_MotorWinUSB_Busy(&d));
   CHECK(USBD_MotorWinUSB.DataIn(&d,1)==USBD_OK&&!USBD_MotorWinUSB_Busy(&d));
 }
 CHECK(wakes==3);
 CHECK(USBD_MotorWinUSB_Transmit(&d,bytes,7)==USBD_OK);
 CHECK(USBD_MotorWinUSB.DataIn(&d,1)==USBD_OK&&!USBD_MotorWinUSB_Busy(&d));
 CHECK(USBD_MotorWinUSB_Transmit(&d,bytes,7)==USBD_OK);
 CHECK(USBD_MotorWinUSB.DeInit(&d,0)==USBD_OK&&closes==2&&resets==1);
 CHECK(USBD_MotorWinUSB.DataIn(&d,1)==USBD_FAIL&&wakes==4);
 CHECK(USBD_MotorWinUSB.Init(&d,0)==USBD_OK);
 memset(&r,0,sizeof(r));r.bmRequest=0x02;r.bRequest=USB_REQ_CLEAR_FEATURE;r.wIndex=0x81;
 CHECK(USBD_MotorWinUSB_Transmit(&d,bytes,128)==USBD_OK);
 CHECK(USBD_MotorWinUSB.Setup(&d,&r)==USBD_OK&&USBD_MotorWinUSB_Busy(&d)&&resets==1);
 CHECK(USBD_MotorWinUSB.DataIn(&d,1)==USBD_OK&&USBD_MotorWinUSB_Busy(&d));
 CHECK(USBD_MotorWinUSB.DataIn(&d,1)==USBD_OK&&!USBD_MotorWinUSB_Busy(&d));
 fail_transmit=true;CHECK(USBD_MotorWinUSB_Transmit(&d,bytes,64)==USBD_FAIL&&!USBD_MotorWinUSB_Busy(&d));
 fail_transmit=false;CHECK(USBD_MotorWinUSB_Transmit(&d,bytes,64)==USBD_OK);
 fail_transmit=true;CHECK(USBD_MotorWinUSB.DataIn(&d,1)==USBD_FAIL&&d.pClassData==NULL&&resets==2&&wakes==5);
 puts("PASS: WinUSB production class descriptors, vendor bounds, RX, exact-MPS ZLP, busy, reset and stale completion.");
 return 0;
}
