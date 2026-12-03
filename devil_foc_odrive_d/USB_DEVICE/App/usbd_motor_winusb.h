#ifndef USBD_MOTOR_WINUSB_H
#define USBD_MOTOR_WINUSB_H
#include "usbd_def.h"
#include <stdbool.h>
#define MOTOR_WINUSB_IN_EP 0x81U
#define MOTOR_WINUSB_OUT_EP 0x01U
#define MOTOR_WINUSB_VENDOR_CODE 0x20U
#define MOTOR_WINUSB_GUID "{B616B6D5-13B6-4BC5-BF26-72AF647C3A17}"
extern USBD_ClassTypeDef USBD_MotorWinUSB;
uint8_t *USBD_MotorWinUSB_UserString(USBD_SpeedTypeDef speed,uint8_t index,uint16_t *length);
bool USBD_MotorWinUSB_Busy(USBD_HandleTypeDef *device);
uint8_t USBD_MotorWinUSB_Transmit(USBD_HandleTypeDef *device,uint8_t *data,uint16_t length);
#endif
