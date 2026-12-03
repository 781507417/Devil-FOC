#ifndef __ARGORITHM_LIB_H
#define __ARGORITHM_LIB_H

#include "common.h"

/*************************************************************************/
#define LPF
#define RECURSION_MEAN
//#define USE_BUTTERWORTH 
#define USE_MY_SQRT
//#define USE_MAHONY_AHRS
//#define USE_KALMAN
//#define USE_IIR_FLITER
#define USE_TD_FLITER
#define USE_PID
#define USE_CAL_AVG
/*************************************************************************/

#ifdef LPF
float lpf_fliter(float data,float last_data,float k);
#endif

#ifdef RECURSION_MEAN
float recursion_mean(float data,float last_mean,uint32_t index,int len);
#endif

/*巴特沃斯低通*/
#ifdef USE_BUTTERWORTH
typedef struct
{
 float Input_Butter[3];
 float Output_Butter[3];
}Butter_BufferData;


typedef struct
{
  float a[3];
  float b[3];
}Butter_Parameter;

void Set_Cutoff_Frequency(float sample_frequent, float cutoff_frequent,Butter_Parameter *LPF);
float LPButterworth(float curr_input,Butter_BufferData *Buffer,Butter_Parameter *Parameter);
#endif

/*快速平方根*/
#ifdef USE_MY_SQRT
float my_sqrt(float number);
#endif

/*MAHONY 姿态解算*/
#ifdef USE_MAHONY_AHRS
void mahony_param_set(float half_t,float kp,float ki);
void mahony_ahrs(float gx, float gy, float gz, float ax, float ay, float az,float *atttitude);
#endif

/*卡尔曼滤波*/
#ifdef USE_KALMAN
typedef struct 
{
	//测量值
	float measure;
	
	//先验估计
	float apriori;
	
	//系统噪声
	float q_measure;
	float q_forcast;
	float q_bias;
	
	//测量噪声
	float r_measure;
	
	//卡尔曼增益
	float k_0;
	float k_1;
	
	//时间常数
	float dt;
	
	//协方差矩阵
	float p[2][2];
	
	float forcast;
}KALMAN_FORCAST;

float kalman_forcast(float new_measure,float new_value_for_forecast,KALMAN_FORCAST *kalman);
#endif

/*TD 滤波*/
#ifdef USE_TD_FLITER
typedef struct 
{
	float h;	     //最小积分步长 参数偏小时平滑但滞后增大
	float r;       //控制极值 参数小时平滑但滞后增大
		
	float x1;//原始信号
	float x2;//微分信号
	
	float st;
	float st1;	
}TD_FLITER;

float td_fliter(float data,TD_FLITER *td);
#endif

/*PID*/
#ifdef USE_PID
typedef struct 
{
	float p;
	float i;
	float i_limited;
	float d;
	float d_feedback;

	float error;
	float last_error;

	float last_feedback;

	float differential_error;
	float differential_feedback;

	float p_out;
	float i_out;
	float d_error_out;
	float d_feedback_out;

	float pid_out;
}PID;

void pid_init(PID *pid,float p,float i,float d,float i_limited);
float pid_calculate(PID *pid, float expect, float feedback, float dt);

#ifdef USE_TD_FLITER
float pid_calculate_td(TD_FLITER *td,PID *pid, float expect, float feedback, float dt);
#endif

#endif

/*计算平均值*/
#ifdef USE_CAL_AVG

float cal_avg(float *data,const int n);
#endif

#endif

