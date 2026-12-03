#include "foc.h"

FOC g_foc;
BLDC_MOTOR g_bldc_motor;
PID g_current_i_q_pid;
PID g_current_i_d_pid;
PID g_speed_pid;
PID g_position_pid;
FOC_CTRL_PARAM g_foc_ctrl_param;

//clack变换 三相电流转换到旋转坐标系
void clack_transform(FOC *foc,float i_a,float i_b,float i_c)
{
	foc->i_beta = (i_a - (i_b + i_c)/2)*2/3;
	foc->i_alpha = ((i_b - i_c)*SQRT3/2)*2/3;
	return;
}

//park变换 旋转坐标系转换为定转子坐标系
void park_transform(FOC *foc)
{
	float cos_theta = arm_cos_f32(foc->theta);
	float sin_theta = arm_sin_f32(foc->theta);
			
	foc->i_d = foc->i_alpha*cos_theta + foc->i_beta*sin_theta;
	foc->i_q = -foc->i_alpha*sin_theta + foc->i_beta*cos_theta;

	return;
}

//反park变换 根据期望角度计算alpha beta轴电压 输入到svpwm
void repark_transform(FOC *foc,FOC_CTRL_PARAM *ctrl_param)
{
//	float	cos_theta = arm_cos_f32(foc->expect_theta - foc->theta_zero);
//	float	sin_theta = arm_sin_f32(foc->expect_theta - foc->theta_zero);
	float	cos_theta = arm_cos_f32(foc->expect_theta);
	float	sin_theta = arm_sin_f32(foc->expect_theta);
			
	foc->u_alpha = foc->u_d*cos_theta - foc->u_q*sin_theta;
	foc->u_beta = foc->u_d*sin_theta + foc->u_q*cos_theta;
	
	return;
}

void motor_param_init(BLDC_MOTOR *motor,uint8_t rope_pairs,float m_rs)
{
	motor->rope_pairs = rope_pairs;
	motor->m_rs = m_rs;
}

void svpwm_run(FOC *foc)
{
	
	//临时变量 用于计算扇区
	uint8_t temp_n = 0;
	float i = foc->u_beta;
	float j = SQRT3*foc->u_alpha - foc->u_beta;
	float k = -SQRT3*foc->u_alpha - foc->u_beta;
	
	if(i>0)
	{
		temp_n+=1;
	}
	if(j>0)
	{
		temp_n+=2;
	}
	if(k>0)
	{
		temp_n+=4;
	}
	foc->n = temp_n;
	
	//临时变量 用于计算PWM切换时间
	float x = ((3*foc->t_pwm*foc->u_alpha) - (SQRT3*foc->t_pwm*foc->u_beta))/(foc->u_dc*2);
	float y = (SQRT3*foc->t_pwm*foc->u_beta)/foc->u_dc;
	float z = ((3*foc->t_pwm*foc->u_alpha) + (SQRT3*foc->t_pwm*foc->u_beta))/(foc->u_dc*2);

	switch(foc->n)
	{
		case 3:
		{
			foc->t_cm_a = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm-x-y)/(2*foc->t_pwm));
			foc->t_cm_b = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm+x-y)/(2*foc->t_pwm));
			foc->t_cm_c = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm+x+y)/(2*foc->t_pwm));
		}break;
		
		case 1:
		{
			foc->t_cm_a = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm-x-z)/(2*foc->t_pwm));
			foc->t_cm_b = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm+x-z)/(2*foc->t_pwm));
			foc->t_cm_c = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm-x+z)/(2*foc->t_pwm));
		}break;
		
		case 5:
		{
			foc->t_cm_a = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm+y-z)/(2*foc->t_pwm));
			foc->t_cm_b = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm-y+z)/(2*foc->t_pwm));
			foc->t_cm_c = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm+y+z)/(2*foc->t_pwm));
		}break;
		
		case 4:
		{
			foc->t_cm_a = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm-y-x)/(2*foc->t_pwm));
			foc->t_cm_b = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm-y+x)/(2*foc->t_pwm));
			foc->t_cm_c = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm+y+x)/(2*foc->t_pwm));
		}break;
		
		case 6:
		{
			foc->t_cm_a = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm-z-x)/(2*foc->t_pwm));
			foc->t_cm_b = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm-z+x)/(2*foc->t_pwm));
			foc->t_cm_c = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm+z-x)/(2*foc->t_pwm));
		}break;
		
		case 2:
		{
			foc->t_cm_a = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm-z+y)/(2*foc->t_pwm));
			foc->t_cm_b = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm+z-y)/(2*foc->t_pwm));
			foc->t_cm_c = (uint16_t)(foc->pwm_max_cnt*(foc->t_pwm+z+y)/(2*foc->t_pwm));
		}break;
		
		default:
		{
		}break;
	}	
}

void foc_pwm_output(FOC *foc)
{
	if(foc->dir == DIR_CCW)
	{
		foc->pwm_1_out(g_foc.t_cm_b);
		foc->pwm_2_out(g_foc.t_cm_a);
		foc->pwm_3_out(g_foc.t_cm_c);		
	}
	else
	{
		foc->pwm_1_out(g_foc.t_cm_a);
		foc->pwm_2_out(g_foc.t_cm_b);
		foc->pwm_3_out(g_foc.t_cm_c);		
	}
}


void foc_pwm_set_zero(FOC *foc)
{
		foc->pwm_1_out(0);
		foc->pwm_2_out(0);
		foc->pwm_3_out(0);	
}

float theta_to_electric_theta(float theta,uint8_t rope_pairs,int16_t dir)
{
	float electric_theta = fmod(dir*theta * rope_pairs,2*PI);
	if(electric_theta>0)
	{
		return electric_theta;
	}
	else
	{
		return electric_theta + 2*PI;
	}
}


bool speed_ctrl_run(FOC_CTRL_PARAM *foc_ctrl_param)
{
	if(fabs(foc_ctrl_param->expect_speed) > 1e-5)
	{
		return true;
	}
	else
	{
		return false;
	}
}

void foc_init(FOC *foc)
{
	memset(foc,0,sizeof(FOC));

	//基础参数写入
	foc->state = FOC_INIT;
	foc->dir = DIR_CW;

	foc->u_dc = DEFAULT_UDC;
	foc->t_pwm = DEFAULT_T_PWM;
	foc->pwm_max_cnt = DEFAULT_PWM_MAX;

//	foc->u_d = DEFAULT_UD;
//	foc->u_q = DEFAULT_UQ;
//	
//	foc->expect_theta = PI*3/2;
//	foc->theta_zero = foc->theta;
//	HAL_Delay(100);	
//	foc->u_d = 0;
//	foc->u_q = 0;
}


void foc_ctrl_init(PID *current_i_q_pid,PID *current_i_d_pid,PID * speed_pid,FOC_CTRL_PARAM *foc_ctrl_param)
{
	//电流环参数相同
	current_i_q_pid->p = current_i_d_pid->p = 0.002;
	current_i_q_pid->i = current_i_d_pid->i = 0.04;
	current_i_q_pid->i_limited = current_i_d_pid->i_limited = 2;

	//速度环PID
	speed_pid->p = 1.0;
	speed_pid->i = 0.8;
	speed_pid->d = 0.0005;
	speed_pid->i_limited = 10000;
	foc_ctrl_param->expect_i_d = 0;
}



void foc_speed_ctrl_run(PID *pid,FOC_CTRL_PARAM *foc_ctrl_param,FOC *foc,BLDC_MOTOR *motor)
{
	pid_calculate(pid,foc_ctrl_param->expect_speed,motor->speed,0.00005);
	//有期望值时运行在速度环 否则直接锁住角度
	if(speed_ctrl_run(foc_ctrl_param))
	{
		g_foc.expect_theta = g_foc.theta + PI*1/2;
	}
	else
	{
		g_foc.expect_theta = -g_foc.theta;
	}
}

void foc_position_ctrl_run(PID *pid,FOC_CTRL_PARAM *foc_ctrl_param,FOC *foc,BLDC_MOTOR *motor)
{
	pid_calculate(pid,foc_ctrl_param->expect_speed,motor->speed,0.00005);
	//有期望值时运行在速度环 否则直接锁住角度
	if(speed_ctrl_run(foc_ctrl_param))
	{
//		if(foc_ctrl_param->cnt<5000)
//		{
//			foc_ctrl_param->cnt ++;
//			foc_ctrl_param->expect_position = foc_ctrl_param->expect_position + pid->pid_out * 0.0005f;
//			foc->expect_theta =  position_to_electric_theta(foc_ctrl_param->expect_position,motor->rope_pairs);
//		}
//		else
//		{
//			g_foc.expect_theta = g_foc.theta;
//		}
//			foc_ctrl_param->expect_position = foc_ctrl_param->expect_position + pid->pid_out * 0.0005f;
//			foc->expect_theta =  position_to_electric_theta(foc_ctrl_param->expect_position,motor->rope_pairs);
//			foc_ctrl_param->expect_position = motor->position + pid->pid_out*0.0005f;
			g_foc.expect_theta = g_foc.theta + PI*1/2;
	}
	else
	{
		foc_ctrl_param->cnt = 0;
//		g_foc.theta_zero = g_foc.theta;
//		g_foc.expect_theta = g_foc.theta;
//		g_foc.theta_zero = g_foc.theta;
	}
//	g_foc.expect_theta = g_foc.theta;

//	foc_ctrl_param->expect_i_q = pid->pid_out;
//	//电流环 
//	pid_calculate(&g_current_i_d_pid,g_foc_ctrl_param.expect_i_d,g_foc.i_d,0.00005);
//	pid_calculate(&g_current_i_q_pid,g_foc_ctrl_param.expect_i_q,g_foc.i_q,0.00005);
}
