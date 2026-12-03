#ifndef __COMMUNCIATION_H
#define __COMMUNCIATION_H

#include <stdio.h>
#include "common.h"
#include "ring_buf.h"

#define BYTE3(_temp)    (uint8_t)(_temp>>24)
#define BYTE2(_temp)    (uint8_t)(_temp>>16)
#define BYTE1(_temp)    (uint8_t)(_temp>>8)
#define BYTE0(_temp)    (uint8_t)_temp

#ifdef DEBUG
#define LOG_INFO(format, ...) printf("[%s]: \033[32m"format"\033[32;0m\r\n", __func__, ##__VA_ARGS__)
#define WARING_INFO(format, ...) printf("["__FILE__"][Line: %d][%s]: \033[33m"format"\033[32;0m\r\n", __LINE__, __func__, ##__VA_ARGS__)
#define ERROR_INFO(format, ...) printf("["__FILE__"][Line: %d][%s]: \033[31m"format"\033[32;0m\r\n", __LINE__, __func__, ##__VA_ARGS__)
#else
#define LOG_INFO(format, ...)
#define WARING_INFO(format, ...)
#define ERROR_INFO(format, ...)
#endif

typedef union
{
	float data;
	uint8_t buf[4];
}FLOAT_TO_BUF;

extern RING_BUF g_uart1_ring_buf;
extern RING_BUF g_uart6_ring_buf;

extern uint8_t g_uart1_rx_data;
extern uint8_t g_uart6_rx_data;

void set_send_data(uint8_t ch,float data);
void send_data(void);

#endif
