#include "foc_ext.h"
#include "as5047.h"

//采样电阻阻值
#define SIMPLE_RESISTOR 0.01f
//运放增益
#define OPA_GAIN 20
#define CALIBRATION_LENGTH 20000
#define AUTO_CALIBRATION_THRESHOLD 100

extern uint16_t adc_regular_buf[2];
extern uint16_t adc_injected_buf[4];

SIMPLE_CALIBRATION_DATA g_simple_data_calibration;

//采样电阻采样值转换为相电流
static float simple_resistor_adc_to_current(float adc_value)
{
	return (adc_value*3.3f/4095)/SIMPLE_RESISTOR/OPA_GAIN;
}

//采样电阻0点校准
void simple_resistor_zero_calibration(SIMPLE_CALIBRATION_DATA *simple_data_calibration,uint16_t *current_adc_buf)
{	
	simple_data_calibration->i_a_adc_lowpass = lpf_fliter(current_adc_buf[0],simple_data_calibration->i_a_adc_lowpass,simple_data_calibration->fliter_k);
	simple_data_calibration->i_b_adc_lowpass = lpf_fliter(current_adc_buf[1],simple_data_calibration->i_b_adc_lowpass,simple_data_calibration->fliter_k);

	if(simple_data_calibration->index < CALIBRATION_LENGTH)
	{
		simple_data_calibration->index++;
	}
	simple_data_calibration->i_a_adc_zero = recursion_mean(simple_data_calibration->i_a_adc_lowpass,simple_data_calibration->i_a_adc_zero,simple_data_calibration->index,CALIBRATION_LENGTH);
	simple_data_calibration->i_b_adc_zero = recursion_mean(simple_data_calibration->i_b_adc_lowpass,simple_data_calibration->i_b_adc_zero,simple_data_calibration->index,CALIBRATION_LENGTH);
}


void current_calibration(BLDC_MOTOR *motor,SIMPLE_CALIBRATION_DATA *simple_data_calibration)
{
	simple_data_calibration->index += 1;
	simple_data_calibration->i_a_zero = recursion_mean(motor->i_a,simple_data_calibration->i_a_zero,simple_data_calibration->index,simple_data_calibration->index+100);
	simple_data_calibration->i_b_zero = recursion_mean(motor->i_b,simple_data_calibration->i_b_zero,simple_data_calibration->index,simple_data_calibration->index+100);

}


//自动零点校准 只在电流较长时间接近0时启动
void auto_current_calibration(BLDC_MOTOR *motor,SIMPLE_CALIBRATION_DATA *simple_data_calibration)
{
	if((fabs(motor->i_a) < 0.1f) &&
		 (fabs(motor->i_b) < 0.1f))
	{
		if(simple_data_calibration->auto_calibration_flag < AUTO_CALIBRATION_THRESHOLD)
		{
			simple_data_calibration->auto_calibration_flag ++ ;
			if(simple_data_calibration->auto_calibration_flag == AUTO_CALIBRATION_THRESHOLD)
			{
				simple_data_calibration->index = 0;
				simple_data_calibration->auto_calibration_flag ++ ;
			}
		}
	}
	else
	{
		simple_data_calibration->auto_calibration_flag = 0;
	}
	
	if(simple_data_calibration->auto_calibration_flag > AUTO_CALIBRATION_THRESHOLD)
	{
		current_calibration(motor,simple_data_calibration);
	}
}


//foc 扩展库相关内容初始化
void foc_ext_init()
{
	g_simple_data_calibration.fliter_k = 0.001;
	g_foc.state = FOC_CAL;
	g_simple_data_calibration.i_a_adc_lowpass = 2048;
	g_simple_data_calibration.i_b_adc_lowpass = 2048;

	HAL_Delay(500);	
}

void motor_state_update()
{
	
}



//电机状态估计
void foc_ext_motor_statu_forcast()
{
//	as5600_forcast(adc_regular_buf[1]);
//	g_bldc_motor.position = g_as5600_td_fliter.x1 - g_as5600_data.turns*2*PI;
//	g_bldc_motor.position_total = g_as5600_data.position_total;
//	//增大滤波系数处理过零点
//	if(g_bldc_motor.position > 6.0f || g_bldc_motor.position < 0.14f)
//	{	
//		g_bldc_motor.speed = g_bldc_motor.speed*0.999f + g_as5600_td_fliter.x2*0.001f;
//	}
//	else
//	{
//		g_bldc_motor.speed = g_bldc_motor.speed*0.995f + g_as5600_td_fliter.x2*0.005f;		
//	}
	g_bldc_motor.i_a = lpf_fliter((simple_resistor_adc_to_current(adc_injected_buf[0] - g_simple_data_calibration.i_a_adc_zero) - g_simple_data_calibration.i_a_zero),g_bldc_motor.i_a,0.001);
	g_bldc_motor.i_b = lpf_fliter((simple_resistor_adc_to_current(adc_injected_buf[1] - g_simple_data_calibration.i_b_adc_zero) - g_simple_data_calibration.i_b_zero),g_bldc_motor.i_b,0.001);
	g_bldc_motor.i_c = -(g_bldc_motor.i_a + g_bldc_motor.i_b);
}

