#ifndef __AS5047_H
#define __AS5047_H

#include "common.h"
#include "main.h"
#include "foc.h"
#include "foc_ext.h"

// AS5047p µÿ÷∑
#define NOP 0x0000
#define ERRFL 0x0001
#define PROG 0x0003
#define DIAAGC 0x3FFC
#define MAG 0x3FFD
#define ANGLEUNC 0x3FFE
#define ANGLECOM 0x3FFF

#define ZPOSM 0x0016
#define ZPOSL 0x0017
#define SETTINGS1 0x0018
#define SETTINGS2 0x0019

extern ENCODE_DATA g_as5047_data;

uint16_t as5047_read(uint16_t addr);
void as5047_deal(ENCODE_DATA * encode_data,uint16_t input);
void as5047_init(void);

#endif

