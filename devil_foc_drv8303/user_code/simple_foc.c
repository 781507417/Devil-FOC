#include "simple_foc.h"


void simple_foc_set_torque(FOC *foc,BLDC_MOTOR *motor)
{
	float cos_theta = arm_cos_f32(foc->theta);
	float sin_theta = arm_sin_f32(foc->theta);
	float half_u_dc = foc->u_dc/2;
	
	foc->u_alpha = -foc->u_q*sin_theta;
	foc->u_beta = foc->u_q*cos_theta;
	
	motor->u_a = foc->u_alpha + half_u_dc;
	motor->u_b = (SQRT3*foc->u_beta - foc->u_alpha)/2 + half_u_dc;
	motor->u_c = (-foc->u_alpha - SQRT3*foc->u_beta)/2 + half_u_dc;
	
	foc->t_cm_a = (motor->u_a/foc->u_dc)*foc->pwm_max_cnt;
	foc->t_cm_b = (motor->u_b/foc->u_dc)*foc->pwm_max_cnt;
	foc->t_cm_c = (motor->u_c/foc->u_dc)*foc->pwm_max_cnt;
	foc_pwm_output(foc);
}

void update_foc_theta(FOC *foc,BLDC_MOTOR *motor)
{
	foc->theta = (motor->position*motor->rope_pairs * foc->dir) - foc->theta_zero;
//	foc->theta = foc->theta + 0.01;
}
#define _3PI_2 4.71238898038f
void simple_foc_init(FOC *foc,BLDC_MOTOR *motor,TIM_HandleTypeDef *tim)
{
	foc->state = FOC_INIT;
	foc->tim = tim;
	motor->rope_pairs = 6;
	foc->u_dc = 12;
	foc->pwm_max_cnt = 1000;
	foc->dir = -1;
	foc->u_q = 3;
	foc->theta = _3PI_2;
	simple_foc_set_torque(foc,motor);
	HAL_Delay(3000);
	foc->theta_zero = (motor->position* motor->rope_pairs * foc->dir);
	foc->u_q = 0;
}

