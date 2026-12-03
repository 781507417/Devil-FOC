#ifndef __FOC_EXT_H
#define __FOC_EXT_H

#include "common.h"
#include "foc.h"
#include "tim.h"
#include "algorithm_lib.h"
#include "adc_sample.h"

typedef struct
{
	//adc¡„µ„
	float i_a_adc_zero;
	float i_b_adc_zero;
	float i_a_adc_lowpass;
	float i_b_adc_lowpass;

	float i_a_zero;
	float i_b_zero;
	float i_a_lowpass;
	float i_b_lowpass;
	float fliter_k;
	uint16_t index;
	uint16_t auto_calibration_flag;
}SIMPLE_CALIBRATION_DATA;

typedef struct
{
	float speed;
	float position;
	float position_total;
	float turns;
}ENCODE_DATA;


extern SIMPLE_CALIBRATION_DATA g_simple_data_calibration;

void foc_ext_init(void);
void foc_ext_motor_statu_forcast(void);
void auto_current_calibration(BLDC_MOTOR *motor,SIMPLE_CALIBRATION_DATA *simple_data_calibration);
void simple_resistor_zero_calibration(SIMPLE_CALIBRATION_DATA *simple_data_calibration,uint16_t *current_adc_buf);
void current_calibration(BLDC_MOTOR *motor,SIMPLE_CALIBRATION_DATA *simple_data_calibration);

#endif
