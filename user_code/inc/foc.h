#ifndef __FOC_H
#define __FOC_H
#include <stdbool.h>
#include "common.h"
#include "algorithm_lib.h"

#define SQRT3 1.732050807569f

#define DEFAULT_UD 0
#define DEFAULT_UQ 1
#define DEFAULT_UDC 12
#define DEFAULT_T_PWM (0.00005)
#define DEFAULT_PWM_MAX (4000)

typedef struct
{
	//相电压
	float u_a;
	float u_b;
	float u_c;

	//相电流
	float i_a;
	float i_b;
	float i_c;
	
	//端电压 对地
	float u_ag;
	float u_bg;
	float u_cg;
	
	//位置
	float position;
	float position_total;
	
	//速度
	float speed;

	//圈数
	int32_t turns;
	
	//内阻
	float m_rs;

	//转矩
	float torque;

	//反电动势
	float voltage_constant;
	
	//极对数
	uint8_t rope_pairs;
	uint8_t res[3];
}BLDC_MOTOR;

enum
{
	UNKNOW,
	FOC_INIT,
	FOC_RUN,
	FOC_CAL,
	FOC_STOP,
};

typedef struct
{
	//正交基向量
	float i_alpha;
	float i_beta;
	float u_alpha;
	float u_beta;	
	
	//励磁
	float u_d;
	float i_d;

	//转矩
	float u_q;
	float i_q;
	
	//转子角度
	float theta;
	//转子0点
	float theta_zero;
	//转子期望角度
	float expect_theta;

	//电压
	float u_dc;

	//PMW周期
	float t_pwm;
	
	//SVPWM切换点
	uint16_t t_cm_a;
	uint16_t t_cm_b;
	uint16_t t_cm_c;

	//pwm最大计数值
	uint16_t pwm_max_cnt;
		
	//扇区代号
	uint8_t n;

	//当前运行状态
	uint8_t state;

	//方向
	int8_t dir;
	
	//三个互补通道pwm输出
	void (*pwm_1_out)(uint16_t pwm);
	void (*pwm_2_out)(uint16_t pwm);
	void (*pwm_3_out)(uint16_t pwm);
}FOC;

typedef enum
{
	IDLE,
	START,
	RUNING,
	BREAK,
	STOP,
}FOC_CTRL_STATE;

typedef enum
{
	DIR_UNKNOW,
	DIR_CW = -1,
	DIR_CCW = 1,
}FOC_DIR;


typedef struct
{
	float expect_i_q;
	float expect_i_d;
	float expect_speed;
	float expect_position;
	uint16_t cnt;
	uint16_t state;
}FOC_CTRL_PARAM;


extern FOC  g_foc;
extern BLDC_MOTOR g_bldc_motor;
extern PID g_current_i_q_pid;
extern PID g_current_i_d_pid;
extern PID g_speed_pid;
extern PID g_position_pid;
extern FOC_CTRL_PARAM g_foc_ctrl_param;

void motor_param_init(BLDC_MOTOR *motor,uint8_t rope_pairs,float m_rs);
void svpwm_run(FOC *foc);
void foc_pwm_output(FOC *foc);
void foc_pwm_set_zero(FOC *foc);
void clack_transform(FOC *foc,float i_a,float i_b,float i_c);
void park_transform(FOC *foc);
void repark_transform(FOC *foc,FOC_CTRL_PARAM *ctrl_param);
void foc_speed_ctrl_run(PID *pid,FOC_CTRL_PARAM *foc_ctrl_param,FOC *foc,BLDC_MOTOR *motor);
void foc_ctrl_init(PID *current_i_q_pid,PID *current_i_d_pid,PID * speed_pid,FOC_CTRL_PARAM *foc_ctrl_param);
float theta_to_electric_theta(float theta,uint8_t rope_pairs,int16_t dir);
bool speed_ctrl_run(FOC_CTRL_PARAM *foc_ctrl_param);
void foc_init(FOC *foc);

#endif
