#include "usbd_cdc_if.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc;
static uint8_t *tx_buffer, *rx_buffer;
static uint32_t tx_length, received_length, rearmed, sent;
static uint8_t received[64];
static unsigned wakes,resets;
void motor_usb_complete(void) { ++wakes; }
void motor_transport_reset(void) { ++resets; }
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *d, uint8_t *b, uint32_t n)
{ (void)d; tx_buffer=b; tx_length=n; return USBD_OK; }
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *d, uint8_t *b)
{ (void)d; rx_buffer=b; return USBD_OK; }
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *d)
{ (void)d; ++rearmed; return USBD_OK; }
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *d)
{ (void)d; ++sent; cdc.TxState=1; return USBD_OK; }
void motor_app_receive(const uint8_t *data, uint32_t length)
{ assert(length <= sizeof(received)); memcpy(received,data,length); received_length=length; }

int main(void)
{
    const uint8_t defaults[7]={0x00,0xC2,0x01,0x00,0,0,8}; /* 115200 8N1 */
    uint8_t requested[7]={0x80,0x25,0x00,0x00,2,2,7}; /* 9600 7E2 */
    uint8_t response[9], message[]="help\r\n";
    uint32_t length=sizeof(message)-1;
    hUsbDeviceFS.pClassData=&cdc;
    hUsbDeviceFS.dev_state=USBD_STATE_CONFIGURED;
    assert(USBD_Interface_fops_FS.Init()==USBD_OK);
    memset(response,0xA5,sizeof(response));
    assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING,response,7)==USBD_OK);
    assert(memcmp(response,defaults,7)==0);
    assert(response[7]==0xA5 && response[8]==0xA5);
    assert(USBD_Interface_fops_FS.Control(CDC_SET_LINE_CODING,requested,7)==USBD_OK);
    assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING,response,7)==USBD_OK);
    assert(memcmp(response,requested,7)==0);
    memset(response,0xA5,sizeof(response));
    assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING,response,6)==USBD_FAIL);
    assert(response[0]==0xA5);
    assert(USBD_Interface_fops_FS.Control(CDC_SET_LINE_CODING,response,6)==USBD_FAIL);
    assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING,NULL,7)==USBD_FAIL);
    assert(USBD_Interface_fops_FS.Control(CDC_SET_LINE_CODING,NULL,7)==USBD_FAIL);
    assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING,response,7)==USBD_OK);
    assert(memcmp(response,requested,7)==0); /* invalid SET preserves state */
    assert(USBD_Interface_fops_FS.Control(CDC_SET_CONTROL_LINE_STATE,NULL,0)==USBD_OK);
    assert(USBD_Interface_fops_FS.Receive(message,&length)==USBD_OK);
    assert(received_length==length && memcmp(received,message,length)==0);
    assert(rearmed==1 && rx_buffer==message);
    assert(CDC_Transmit_FS(message,(uint16_t)length)==USBD_OK);
    assert(sent==1 && tx_buffer==message && tx_length==length);
    assert(CDC_Transmit_FS(message,(uint16_t)length)==USBD_BUSY);
    assert(USBD_Interface_fops_FS.TransmitCplt(message,&length,1)==USBD_OK && wakes==1);
    hUsbDeviceFS.dev_state=0;
    assert(CDC_Transmit_FS(message,(uint16_t)length)==USBD_FAIL);
    hUsbDeviceFS.pClassData=NULL;
    assert(CDC_Transmit_FS(message,(uint16_t)length)==USBD_FAIL);
    hUsbDeviceFS.pClassData=&cdc;
    assert(USBD_Interface_fops_FS.DeInit()==USBD_OK && resets==1);
    assert(USBD_Interface_fops_FS.Init()==USBD_OK);
    assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING,response,7)==USBD_OK);
    assert(memcmp(response,defaults,7)==0);
    puts("CDC interface tests passed (line coding, RX rearm, TX gating, reinit).");
    return 0;
}
