#ifndef USER_CODE_COMMUNICATION_H
#define USER_CODE_COMMUNICATION_H

#include "common.h"
#include "ring_buf.h"

#define COMMUNICATION_MAX_CHANNELS (4U)

#if USE_COMMUNICATION && defined(HAL_UART_MODULE_ENABLED)

typedef struct
{
    UART_HandleTypeDef *uart;
    RING_BUF receive_buffer;
    uint8_t receive_byte;
    float send_data[COMMUNICATION_MAX_CHANNELS];
    uint32_t receive_error_count;
    uint32_t transmit_error_count;
} COMMUNICATION_HandleTypeDef;

bool communication_init(COMMUNICATION_HandleTypeDef *communication,
                        UART_HandleTypeDef *uart);
bool communication_set_channel(COMMUNICATION_HandleTypeDef *communication,
                               uint8_t channel, float data);
HAL_StatusTypeDef communication_send(COMMUNICATION_HandleTypeDef *communication);
void communication_rx_complete_callback(COMMUNICATION_HandleTypeDef *communication,
                                        UART_HandleTypeDef *uart);

#endif /* USE_COMMUNICATION && HAL_UART_MODULE_ENABLED */

#endif /* USER_CODE_COMMUNICATION_H */
