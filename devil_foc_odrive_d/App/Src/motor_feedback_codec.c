#include "motor_feedback.h"
#include <string.h>

/* Canonical binary block shared by configuration CRC, read pages and store.
 * Byte order is explicit, independent of host padding and byte order. */
void motor_feedback_encode_config(const motor_feedback_config_t *config, uint8_t out[128])
{
    unsigned i;
    memset(out, 0, MOTOR_FEEDBACK_BLOCK_SIZE);
    out[0] = MOTOR_FEEDBACK_SCHEMA;
    out[1] = config->source;
    out[2] = config->observer;
    out[4] = MOTOR_FEEDBACK_BLOCK_SIZE;
    for (i = 0U; i < MOTOR_FEEDBACK_FLOAT_COUNT; ++i)
    {
        uint32_t bits;
        unsigned offset = 8U + 4U * i;
        memcpy(&bits, &config->values[i], sizeof(bits));
        out[offset] = (uint8_t)bits;
        out[offset + 1U] = (uint8_t)(bits >> 8);
        out[offset + 2U] = (uint8_t)(bits >> 16);
        out[offset + 3U] = (uint8_t)(bits >> 24);
    }
}

uint32_t motor_feedback_config_crc(const motor_feedback_config_t *config)
{
    uint8_t bytes[MOTOR_FEEDBACK_BLOCK_SIZE];
    uint32_t crc = 0xFFFFFFFFUL;
    unsigned i, bit;
    motor_feedback_encode_config(config, bytes);
    for (i = 0U; i < MOTOR_FEEDBACK_BLOCK_SIZE; ++i)
    {
        crc ^= bytes[i];
        for (bit = 0U; bit < 8U; ++bit)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0U);
    }
    return crc ^ 0xFFFFFFFFUL;
}
