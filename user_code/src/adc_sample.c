#include "adc_sample.h"

uint16_t adc_injected_buf[4];


void adc_sample_init(void)
{
	__HAL_ADC_ENABLE_IT(&hadc1, ADC_IT_JEOC);
	HAL_ADCEx_InjectedStart(&hadc1);

	__HAL_ADC_ENABLE_IT(&hadc3, ADC_IT_JEOC);
	HAL_ADCEx_InjectedStart(&hadc3);
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	adc_injected_buf[0] = HAL_ADCEx_InjectedGetValue(&hadc1,ADC_INJECTED_RANK_1);
	adc_injected_buf[1] = HAL_ADCEx_InjectedGetValue(&hadc3,ADC_INJECTED_RANK_1);
	
//	g_foc.theta = theta_to_electric_theta(g_bldc_motor.position,g_bldc_motor.rope_pairs,g_foc.dir);
//	foc_ext_motor_statu_forcast();
//	
//	foc_speed_ctrl_run(&g_speed_pid,&g_foc_ctrl_param,&g_foc,&g_bldc_motor);
//	repark_transform(&g_foc,&g_foc_ctrl_param);
//	svpwm_run(&g_foc);

//	switch(g_foc.state)
//	{
//		case FOC_INIT:
//		{
//			foc_pwm_output(&g_foc);
//		}break;
//		case FOC_RUN:
//		{
//			foc_pwm_output(&g_foc);
//		}break;
//		case(FOC_CAL):
//		{
//			foc_pwm_set_zero(&g_foc);
//			simple_resistor_zero_calibration(&g_simple_data_calibration,&adc_injected_buf[0]);
//		}
//		default :
//		{
////			foc_pwm_output(&g_foc);
//			foc_pwm_set_zero(&g_foc);
//		}
//	}
//	clack_transform(&g_foc,g_bldc_motor.i_a,g_bldc_motor.i_b,g_bldc_motor.i_c);
//	park_transform(&g_foc);
	
}
