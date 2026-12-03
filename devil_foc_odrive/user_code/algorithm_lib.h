#ifndef USER_CODE_ALGORITHM_LIB_H
#define USER_CODE_ALGORITHM_LIB_H

#include "common.h"

#include "arm_math.h"
#include <math.h>

#define NUM_STAGES 2
#define BLOCK_SIZE 1
#define SCALE_FS1E3_FC1E2 0.077956340516462552248100337237701751292f*0.061885195299764481080551092873065499589f

extern const float iir_coefficient_fs1e3_fc1e2[5*NUM_STAGES];
float dsp_iir_run(arm_biquad_casd_df1_inst_f32 *fliter,float *input,float scale);

float lpf_fliter(float data,float last_data,float k);

float recursion_mean(float data,float last_mean,uint32_t index,int len);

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

float my_sqrt(float number);

void mahony_param_set(float half_t,float kp,float ki);
void mahony_ahrs(float gx, float gy, float gz, float ax, float ay, float az,float *atttitude);

typedef struct 
{
	float measure;
	float apriori;
	float q_measure;
	float q_forcast;
	float q_bias;
	float r_measure;
	float k_0;
	float k_1;
	float dt;
	float p[2][2];
	float forcast;
}KALMAN_FORCAST;

float kalman_forcast(float new_measure,float new_value_for_forecast,KALMAN_FORCAST *kalman);

typedef struct 
{
	float h;
	float r;
	float x1;
	float x2;
	float st;
	float st1;	
}TD_FLITER;

float td_fliter(float data,TD_FLITER *td);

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
void pid_reset(PID *pid);
float pid_calculate(PID *pid, float expect, float feedback, float dt);
float pid_calculate_td(TD_FLITER *td,PID *pid, float expect, float feedback, float dt);
float limited(float data, float max, float min);

float cal_avg(float *data,const int n);

#endif /* USER_CODE_ALGORITHM_LIB_H */
