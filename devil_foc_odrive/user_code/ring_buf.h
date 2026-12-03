#ifndef USER_CODE_RING_BUF_H
#define USER_CODE_RING_BUF_H

#include "common.h"

#define RING_BUF_CAPACITY (128U)

typedef enum
{
    RING_BUF_OK = 0,
    RING_BUF_EMPTY,
    RING_BUF_FULL,
    RING_BUF_ARGUMENT
} RING_BUF_STATUS;

/* Lock-free for one interrupt producer and one task consumer. */
typedef struct
{
    volatile uint16_t write_index;
    volatile uint16_t read_index;
    uint8_t data[RING_BUF_CAPACITY];
} RING_BUF;

void ring_buf_init(RING_BUF *ring_buf);
RING_BUF_STATUS write_ring_buf(RING_BUF *ring_buf, uint8_t data);
RING_BUF_STATUS read_ring_buf(RING_BUF *ring_buf, uint8_t *data);
uint16_t ring_buf_count(const RING_BUF *ring_buf);

#endif /* USER_CODE_RING_BUF_H */
