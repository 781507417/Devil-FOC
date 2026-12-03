#include "communication.h"

#if USE_COMMUNICATION_LIB

#define DEBUG_DATA_UART 
#define LOG_UART huart1


RING_BUF g_debug_ring_buf;
RING_BUF g_log_ring_buf;

uint8_t g_debug_rx_data;
uint8_t g_log_rx_data;

#define MAX_SEND_CH_NUM 4
static float send_buf[MAX_SEND_CH_NUM];
extern UART_HandleTypeDef LOG_UART;


int fputc(int ch, FILE *f)
{
	uint8_t temp[1] = {ch};
	HAL_UART_Transmit(&LOG_UART, temp, 1, 2);
	return ch;
//	return ITM_SendChar(ch);
}


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART1)
	{
		write_ring_buf(&g_debug_ring_buf,g_debug_rx_data);
		HAL_UART_Receive_IT(&LOG_UART,&g_debug_rx_data,1);
	}
}


void set_send_data(uint8_t ch,float data)
{                                                                          
	if(ch>MAX_SEND_CH_NUM)
	{
		ERROR_INFO("ch %d set error",ch);
		return ;
	}
	send_buf[ch]=data;
}

void send_data()
{
	HAL_UART_Transmit_IT(&DEBUG_UART,(uint8_t *)send_buf,sizeof(send_buf));
}

#endif
