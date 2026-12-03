#include "motor_transport.h"
#include "usbd_cdc_if.h"
#if MOTOR_USB_WINUSB
#include "usbd_motor_winusb.h"
#endif
extern USBD_HandleTypeDef hUsbDeviceFS;
static volatile uint32_t submitted_token;
void motor_usb_complete(void) { motor_transport_complete(submitted_token); }
bool motor_usb_configured(void)
{
    return hUsbDeviceFS.dev_state==USBD_STATE_CONFIGURED && hUsbDeviceFS.pClassData!=NULL;
}
bool motor_usb_busy(void)
{
#if MOTOR_USB_WINUSB
    return USBD_MotorWinUSB_Busy(&hUsbDeviceFS);
#else
    USBD_CDC_HandleTypeDef *cdc=(USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    return cdc==NULL || cdc->TxState!=0U;
#endif
}
bool motor_usb_submit(uint8_t *data,uint16_t length,uint32_t token)
{
    /* Captured while interrupts are masked by transport service. USB callbacks
     * are synchronous IRQ work; deinit closes the class before reconfiguration. */
    submitted_token=token;
#if MOTOR_USB_WINUSB
    return USBD_MotorWinUSB_Transmit(&hUsbDeviceFS,data,length)==USBD_OK;
#else
    return CDC_Transmit_FS(data,length)==USBD_OK;
#endif
}
