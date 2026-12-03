#ifndef __AS5600_H
#define __AS5600_H

#include "common.h"
#include "foc_ext.h"
#include "foc.h"
#include "algorithm_lib.h"
#include "arm_math.h"
#include "math.h"
#include "stdlib.h"

typedef struct
{
	float speed;
	float position;
	float position_total;
	float turns;
}AS5600_DATA;

extern AS5600_DATA g_as5600_data;
extern TD_FLITER g_as5600_td_fliter;

void as5600_init(uint16_t adc_value);
void as5600_forcast(uint16_t adc_value);

#endif
