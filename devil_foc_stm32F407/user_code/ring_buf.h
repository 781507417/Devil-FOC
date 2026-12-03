#ifndef __RING_BUF_H
#define __RING_BUF_H

#include "common.h"

#define BUF_LENGTH 128

typedef struct
{
	uint8_t write_index;
	uint8_t read_index;
	uint8_t size;
	uint8_t buf[BUF_LENGTH];
}RING_BUF;

void ring_buf_init(RING_BUF *ring_buf,uint8_t *data_buf);
uint8_t write_ring_buf(RING_BUF *ring_buf,uint8_t data);
uint8_t read_ring_buf(RING_BUF *ring_buf, uint8_t *data);


#endif
