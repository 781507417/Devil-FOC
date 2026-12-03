#include "ring_buf.h"

void ring_buf_init(RING_BUF *ring_buf)
{
    if (ring_buf != NULL)
    {
        ring_buf->read_index = 0U;
        ring_buf->write_index = 0U;
    }
}

RING_BUF_STATUS write_ring_buf(RING_BUF *ring_buf, uint8_t data)
{
    uint16_t next_write;

    if (ring_buf == NULL)
    {
        return RING_BUF_ARGUMENT;
    }

    next_write = (uint16_t)((ring_buf->write_index + 1U) %
                            RING_BUF_CAPACITY);
    if (next_write == ring_buf->read_index)
    {
        return RING_BUF_FULL;
    }

    ring_buf->data[ring_buf->write_index] = data;
    __DMB();
    ring_buf->write_index = next_write;
    return RING_BUF_OK;
}

RING_BUF_STATUS read_ring_buf(RING_BUF *ring_buf, uint8_t *data)
{
    if ((ring_buf == NULL) || (data == NULL))
    {
        return RING_BUF_ARGUMENT;
    }
    if (ring_buf->read_index == ring_buf->write_index)
    {
        return RING_BUF_EMPTY;
    }

    *data = ring_buf->data[ring_buf->read_index];
    __DMB();
    ring_buf->read_index = (uint16_t)((ring_buf->read_index + 1U) %
                                      RING_BUF_CAPACITY);
    return RING_BUF_OK;
}

uint16_t ring_buf_count(const RING_BUF *ring_buf)
{
    uint16_t write_index;
    uint16_t read_index;

    if (ring_buf == NULL)
    {
        return 0U;
    }

    write_index = ring_buf->write_index;
    read_index = ring_buf->read_index;
    if (write_index >= read_index)
    {
        return write_index - read_index;
    }
    return (uint16_t)(RING_BUF_CAPACITY - read_index + write_index);
}
