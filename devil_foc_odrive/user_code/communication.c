#include "communication.h"

#if USE_COMMUNICATION && defined(HAL_UART_MODULE_ENABLED)

#include <string.h>

bool communication_init(COMMUNICATION_HandleTypeDef *communication,
                        UART_HandleTypeDef *uart)
{
    if ((communication == NULL) || (uart == NULL))
    {
        return false;
    }

    memset(communication, 0, sizeof(*communication));
    communication->uart = uart;
    ring_buf_init(&communication->receive_buffer);
    return HAL_UART_Receive_IT(uart, &communication->receive_byte, 1U) == HAL_OK;
}

bool communication_set_channel(COMMUNICATION_HandleTypeDef *communication,
                               uint8_t channel, float data)
{
    if ((communication == NULL) ||
        (channel >= COMMUNICATION_MAX_CHANNELS))
    {
        return false;
    }
    communication->send_data[channel] = data;
    return true;
}

HAL_StatusTypeDef communication_send(COMMUNICATION_HandleTypeDef *communication)
{
    HAL_StatusTypeDef status;

    if ((communication == NULL) || (communication->uart == NULL))
    {
        return HAL_ERROR;
    }

    status = HAL_UART_Transmit_IT(communication->uart,
                                 (uint8_t *)communication->send_data,
                                 sizeof(communication->send_data));
    if (status != HAL_OK)
    {
        communication->transmit_error_count++;
    }
    return status;
}

void communication_rx_complete_callback(COMMUNICATION_HandleTypeDef *communication,
                                        UART_HandleTypeDef *uart)
{
    if ((communication == NULL) || (uart != communication->uart))
    {
        return;
    }

    if (write_ring_buf(&communication->receive_buffer,
                       communication->receive_byte) != RING_BUF_OK)
    {
        communication->receive_error_count++;
    }
    if (HAL_UART_Receive_IT(communication->uart,
                           &communication->receive_byte, 1U) != HAL_OK)
    {
        communication->receive_error_count++;
    }
}

#endif /* USE_COMMUNICATION && HAL_UART_MODULE_ENABLED */
