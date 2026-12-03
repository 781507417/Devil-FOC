#include "foc_ext.h"
#include "foc.h"
#include "tim.h"
#include "algorithm_lib.h"
#include "arm_math.h"
#include "math.h"

//采样电阻阻值
#define SIMPLE_RESISTOR 0.01f
//运放增益
#define OPA_GAIN 20
#define SIMPLE_LENGTH 10000
#define AUTO_CALIBRATION_THRESHOLD 100

extern uint16_t adc_buf[];
TD_FLITER as5600_td_fliter;
static float current_adc_zero_calibration[4];
static float current_zero_calibration[4];


//as5600采样值转换为角度
static float as5600_adc_val_to_angle(uint16_t adc_value)
{
	return adc_value*2*PI/4095;
}

//采样电阻采样值转换为相电流
static float simple_resistor_adc_to_current(float adc_value)
{
	return (adc_value*3.3f/4095)/SIMPLE_RESISTOR/OPA_GAIN;
}

//基于as5600的电机状态固件
static void as5600_forcast()
{
	float org_position = as5600_adc_val_to_angle(adc_buf[0]);
	float temp_speed = g_bldc_motor.position - org_position;
	float org_position_total = 0;
	if(fabs(temp_speed)>PI)
	{
		if(temp_speed > 0)
		{
			g_bldc_motor.turns += 1;
		}
		else
		{
			g_bldc_motor.turns -= 1;
		}
	}
	
	org_position_total = g_bldc_motor.turns*2*PI + org_position;
	
	td_fliter(org_position_total,&as5600_td_fliter);

	g_bldc_motor.position = as5600_td_fliter.x1 - g_bldc_motor.turns*2*PI;
	g_bldc_motor.position_total = as5600_td_fliter.x1;
}


//采样电阻0点校准
static void simple_resistor_zero_calibration()
{
	static float simple_resistor_low_pass_adc[4]={2048,2048,2048,2048};
		
	//等待滤波器稳定
	for(uint16_t i = 0; i < SIMPLE_LENGTH; i++)
	{
		simple_resistor_low_pass_adc[0] = simple_resistor_low_pass_adc[0]*0.995f + adc_buf[1]*0.005f;
		simple_resistor_low_pass_adc[1] = simple_resistor_low_pass_adc[1]*0.995f + adc_buf[2]*0.005f;
	}
	
	for(uint16_t i = 0; i < SIMPLE_LENGTH; i++)
	{
		simple_resistor_low_pass_adc[0] = simple_resistor_low_pass_adc[0]*0.995f + adc_buf[1]*0.005f;
		simple_resistor_low_pass_adc[1] = simple_resistor_low_pass_adc[1]*0.995f + adc_buf[2]*0.005f;
		current_adc_zero_calibration[0] += (simple_resistor_low_pass_adc[0]);
		current_adc_zero_calibration[1] += (simple_resistor_low_pass_adc[1]);
	}
	current_adc_zero_calibration[0] = current_adc_zero_calibration[0]/SIMPLE_LENGTH;
	current_adc_zero_calibration[1] = current_adc_zero_calibration[1]/SIMPLE_LENGTH;
}

//自动零点校准 只在电流较长时间接近
void auto_current_calibration()
{
		static float current_calibration_buf[3][100] = {0};
		static uint16_t index = 0;
		static uint16_t begin_calibration_flag = 0;
		if((fabs(g_bldc_motor.i_a) < 0.1f) &&
			 (fabs(g_bldc_motor.i_b) < 0.1f))
		{
			begin_calibration_flag ++ ;
		}
		else
		{
			begin_calibration_flag = 0;
		}
		if(begin_calibration_flag > AUTO_CALIBRATION_THRESHOLD)
		{
			current_calibration_buf[0][index%100] = simple_resistor_adc_to_current(adc_buf[1] - current_adc_zero_calibration[0]);
			current_calibration_buf[1][index%100] = simple_resistor_adc_to_current(adc_buf[2] - current_adc_zero_calibration[1]);
			index += 1;
			if(index == 100)
			{
				arm_mean_f32(current_calibration_buf[0],100,&current_zero_calibration[0]);
				arm_mean_f32(current_calibration_buf[1],100,&current_zero_calibration[1]);
			}
		}
}

void foc_td_fliter_init()
{
	as5600_td_fliter.h = 0.5;
	as5600_td_fliter.r = 0.00001;
}

//foc 扩展库相关内容初始化
void foc_ext_init()
{
	g_bldc_motor.position = as5600_adc_val_to_angle(adc_buf[0]);
	simple_resistor_zero_calibration();
}

//电机状态估计
void foc_ext_motor_statu_forcast()
{
	as5600_forcast();
	g_bldc_motor.speed = g_bldc_motor.speed*0.995f + as5600_td_fliter.x2*0.005f;
	g_bldc_motor.i_a = g_bldc_motor.i_a*0.99f + (simple_resistor_adc_to_current(adc_buf[1] - current_adc_zero_calibration[0]) - current_zero_calibration[0])*0.01f;
	g_bldc_motor.i_b = g_bldc_motor.i_b*0.99f + (simple_resistor_adc_to_current(adc_buf[2] - current_adc_zero_calibration[1]) - current_zero_calibration[1])*0.01f ;
	g_bldc_motor.i_c = -(g_bldc_motor.i_a + g_bldc_motor.i_b);
}

