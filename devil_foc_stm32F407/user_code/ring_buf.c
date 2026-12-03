#include "ring_buf.h"

void ring_buf_init(RING_BUF *ring_buf,uint8_t *buf)
{
	ring_buf->read_index = 0;
	ring_buf->write_index = 0;
	ring_buf->size = 0;
	return ;
}

uint8_t write_ring_buf(RING_BUF *ring_buf,uint8_t data)
{
	if(ring_buf->size >= BUF_LENGTH)
	{
		return ERROR;
	}

	ring_buf->buf[ring_buf->write_index]=data;
	ring_buf->write_index = (ring_buf->write_index + 1)%BUF_LENGTH;
	ring_buf->size++;
	
	return SUCCESS;
}

uint8_t read_ring_buf(RING_BUF *ring_buf, uint8_t *data)
{
	if(ring_buf->size == 0)
	{
		return ERROR;
	}

	*data = ring_buf->buf[ring_buf->read_index];
	ring_buf->read_index = (ring_buf->read_index + 1)%BUF_LENGTH;
	ring_buf->size--;
	
	return SUCCESS;
}


