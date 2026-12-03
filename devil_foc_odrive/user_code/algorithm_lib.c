#include "algorithm_lib.h"
#include <string.h>

const float iir_coefficient_fs1e3_fc1e2[5*NUM_STAGES] = {
1,  2,  1,  1.320913430819426359619228605879470705986f,  -0.632738792885276568611629954830277711153f,
1,  2,  1,  1.048599576362611696112026038463227450848f,  -0.29614035756166950941192794743983540684f, 
};

float dsp_iir_run(arm_biquad_casd_df1_inst_f32 *fliter,float *input,float scale)
{
	float output;
	if ((fliter == NULL) || (input == NULL))
	{
		return 0.0f;
	}
	arm_biquad_cascade_df1_f32(fliter,input,&output,BLOCK_SIZE);
	return output*scale;
}

float lpf_fliter(float data,float last_data,float k)
{
	k = limited(k, 1.0f, 0.0f);
	return last_data * (1.0f - k) + data * k;
}

float recursion_mean(float data,float last_mean,uint32_t index,int len)
{
  uint32_t divisor;

  if (len <= 0)
  {
    return last_mean;
  }

  divisor = index;
  if (divisor == 0U)
  {
    divisor = 1U;
  }
  if (divisor > (uint32_t)len)
  {
    divisor = (uint32_t)len;
  }

  return last_mean + (data - last_mean) / (float)divisor;
}

void Set_Cutoff_Frequency(float sample_frequent, float cutoff_frequent,Butter_Parameter *LpF)
{
  float fr;
  float ohm;
  float c;

  if ((LpF == NULL) || (sample_frequent <= 0.0f) ||
      (cutoff_frequent <= 0.0f) || (cutoff_frequent >= sample_frequent * 0.5f)) {
    return;
  }
  fr = sample_frequent / cutoff_frequent;
  ohm = tanf(USER_CODE_PI / fr);
  c = 1.0f + 2.0f * arm_cos_f32(USER_CODE_PI / 4.0f) * ohm + ohm * ohm;
  LpF->b[0] = ohm * ohm / c;
  LpF->b[1] = 2.0f * LpF->b[0];
  LpF->b[2] = LpF->b[0];
  LpF->a[0]=1.0f;
  LpF->a[1] = 2.0f * (ohm * ohm - 1.0f) / c;
  LpF->a[2] = (1.0f - 2.0f * arm_cos_f32(3.141592653589793f / 4.0f) * ohm + ohm * ohm) / c;
}

float LPButterworth(float curr_input,Butter_BufferData *Buffer,Butter_Parameter *parameter)
{
	if ((Buffer == NULL) || (parameter == NULL))
	{
		return curr_input;
	}
  Buffer->Input_Butter[2]=curr_input;
  Buffer->Output_Butter[2]=
    parameter->b[0] * Buffer->Input_Butter[2]
      +parameter->b[1] * Buffer->Input_Butter[1]
        +parameter->b[2] * Buffer->Input_Butter[0]
          -parameter->a[1] * Buffer->Output_Butter[1]
            -parameter->a[2] * Buffer->Output_Butter[0];
  Buffer->Input_Butter[0]=Buffer->Input_Butter[1];
  Buffer->Input_Butter[1]=Buffer->Input_Butter[2];
  Buffer->Output_Butter[0]=Buffer->Output_Butter[1];
  Buffer->Output_Butter[1]=Buffer->Output_Butter[2];
  return Buffer->Output_Butter[2];
}

float my_sqrt(float number)
{
	if (number <= 0.0f)
	{
		return 0.0f;
	}
	return sqrtf(number);
}

static float mahony_half_t = 0.0005f;
static float mahony_kp=10.0f; 
static float mahony_ki=0.01f;  
void mahony_param_set(float half_t,float kp,float ki)
{
	mahony_half_t = half_t;
	mahony_kp = kp;
	mahony_ki = ki;
	return ;
}

void mahony_ahrs(float gx, float gy, float gz, float ax, float ay, float az,float *atttitude)
{
    static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
    static float ex_integral = 0.0f, ey_integral = 0.0f, ez_integral = 0.0f;
    float norm;
    float vx, vy, vz;
    float ex, ey, ez;
    float next_q0, next_q1, next_q2, next_q3;
    float pitch_argument;
    float dt = 2.0f * mahony_half_t;

    if ((atttitude == NULL) || (mahony_half_t <= 0.0f))
    {
        return;
    }

    norm = my_sqrt(ax * ax + ay * ay + az * az);
    if (norm <= 1.0e-12f)
    {
        return;
    }
    ax /= norm;
    ay /= norm;
    az /= norm;

    norm = my_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (norm <= 1.0e-12f)
    {
        q0 = 1.0f;
        q1 = q2 = q3 = 0.0f;
    }
    else
    {
        q0 /= norm;
        q1 /= norm;
        q2 /= norm;
        q3 /= norm;
    }

    vx = 2.0f * (q1 * q3 - q0 * q2);
    vy = 2.0f * (q0 * q1 + q2 * q3);
    vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    ex = ay * vz - az * vy;
    ey = az * vx - ax * vz;
    ez = ax * vy - ay * vx;

    ex_integral += mahony_ki * ex * dt;
    ey_integral += mahony_ki * ey * dt;
    ez_integral += mahony_ki * ez * dt;
    gx += mahony_kp * ex + ex_integral;
    gy += mahony_kp * ey + ey_integral;
    gz += mahony_kp * ez + ez_integral;

    next_q0 = q0 + (-q1 * gx - q2 * gy - q3 * gz) * mahony_half_t;
    next_q1 = q1 + ( q0 * gx + q2 * gz - q3 * gy) * mahony_half_t;
    next_q2 = q2 + ( q0 * gy - q1 * gz + q3 * gx) * mahony_half_t;
    next_q3 = q3 + ( q0 * gz + q1 * gy - q2 * gx) * mahony_half_t;
    norm = my_sqrt(next_q0 * next_q0 + next_q1 * next_q1 +
                   next_q2 * next_q2 + next_q3 * next_q3);
    if (norm > 1.0e-12f)
    {
        q0 = next_q0 / norm;
        q1 = next_q1 / norm;
        q2 = next_q2 / norm;
        q3 = next_q3 / norm;
    }

    pitch_argument = limited(2.0f * (q0 * q2 - q1 * q3), 1.0f, -1.0f);
    atttitude[0] = asinf(pitch_argument) * 57.2957795f;
    atttitude[1] = atan2f(2.0f * (q0 * q1 + q2 * q3),
                          1.0f - 2.0f * (q1 * q1 + q2 * q2)) * 57.2957795f;
    atttitude[2] = atan2f(2.0f * (q1 * q2 + q0 * q3),
                          1.0f - 2.0f * (q2 * q2 + q3 * q3)) * 57.2957795f;
}

float kalman_forcast(float new_measure,float new_value_for_forecast,KALMAN_FORCAST *kalman)
{
	float innovation_covariance;
	float p00;
	float p01;

	if ((kalman == NULL) || (kalman->dt <= 0.0f))
	{
		return new_measure;
	}
	kalman->measure = new_measure;
	kalman->apriori = kalman->forcast +
		(new_value_for_forecast - kalman->q_bias) * kalman->dt;
	
	kalman->p[0][0] += kalman->dt *
		(kalman->dt * kalman->p[1][1] - kalman->p[0][1] -
		 kalman->p[1][0] + kalman->q_measure);
	kalman->p[0][1] -= kalman->p[1][1]*kalman->dt;
	kalman->p[1][0] -= kalman->p[1][1]*kalman->dt;
	kalman->p[1][1] += kalman->q_forcast * kalman->dt;
	
	innovation_covariance = kalman->p[0][0] + kalman->r_measure;
	if (fabsf(innovation_covariance) <= 1.0e-12f)
	{
		return kalman->forcast;
	}
	kalman->k_0 = kalman->p[0][0] / innovation_covariance;
	kalman->k_1 = kalman->p[1][0] / innovation_covariance;
	
	kalman->forcast = kalman->apriori + kalman->k_0*(kalman->measure - kalman->apriori);
	kalman->q_bias = kalman->q_bias + kalman->k_1*(kalman->measure - kalman->apriori);
	
	p00 = kalman->p[0][0];
	p01 = kalman->p[0][1];
	kalman->p[0][0] -= kalman->k_0 * p00;
	kalman->p[0][1] -= kalman->k_0 * p01;
	kalman->p[1][0] -= kalman->k_1 * p00;
	kalman->p[1][1] -= kalman->k_1 * p01;
	
	return kalman->forcast;
}

int sign(float data)
{
	if(data>1e-7f)
	{
		return 1;
	}
	else if(data<-1e-7f)
	{
		return -1;
	}
	else
	{
		return 0;		
	}
}

float sta(float x,float st)
{
	if (st <= 0.0f)
	{
		return (float)sign(x);
	}
	if(fabsf(x)>st)
	{
		return sign(x);
	}
	else
	{
		return x/st;
	}
}

float td_fliter(float data,TD_FLITER *td)
{
	float z,g;
	if ((td == NULL) || (td->h <= 0.0f) || (td->r <= 0.0f))
	{
		return 0.0f;
	}
	td->x1 = td->x1 + td->h * td->x2;
	td->st = td->h * td->r;
	td->st1 = td->h * td->st;
	z = (td->x1 - data)  + td->h * td->x2;
	if(fabsf(z)>td->st1)
	{
		g = td->x2 + (my_sqrt(td->st*td->st + 8.0f*fabsf(z)*td->r) - td->st)*(float)sign(z)/2.0f;
	}
	else
	{
		g = td->x2 + z/td->h;
	}
	td->x2 = td->x2 - td->h * td->r * sta(g,td->st);
	return td->x2; 
}

float limited(float data, float max, float min)
{
	if (max < min)
	{
		float temporary = max;
		max = min;
		min = temporary;
	}
	if(data>max)
	{
		return max;
	}
	else if(data<=min)
	{
		return min;		
	}
	else 
	{
		return data;				
	}
}

float pid_calculate(PID *pid, float expect, float feedback, float dt)
{
	if ((pid == NULL) || (dt <= 0.0f))
	{
		return 0.0f;
	}
	pid->error = expect - feedback;
	pid->differential_error = (pid->error - pid->last_error)/dt;
	pid->differential_feedback = -(feedback - pid->last_feedback)/dt;
	
	pid->last_error = pid->error;
	pid->last_feedback = feedback;

	pid->p_out  = pid->p * pid->error;
	pid->i_out += pid->i * pid->error*dt;
	pid->d_error_out = pid->d * pid->differential_error;
	pid->d_feedback_out = pid->d_feedback * pid->differential_feedback;
	
	pid->i_out = limited(pid->i_out,pid->i_limited,-pid->i_limited);
	
	pid->pid_out = pid->p_out + pid->i_out + pid->d_error_out + pid->d_feedback_out;
		
	return pid->pid_out;
}

float pid_calculate_td(TD_FLITER *td,PID *pid, float expect, float feedback, float dt)
{
	if ((pid == NULL) || (td == NULL) || (dt <= 0.0f))
	{
		return 0.0f;
	}
	pid->error = expect - feedback;
	
	td_fliter(pid->error,td);
	
	pid->p_out  = pid->p * pid->error;
	pid->i_out += pid->i * pid->error * dt;
	pid->d_error_out = pid->d * td->x2;
	
	pid->i_out = limited(pid->i_out,pid->i_limited,-pid->i_limited);
	
	pid->pid_out = pid->p_out + pid->i_out + pid->d_error_out;
		
	return pid->pid_out;
}

void pid_init(PID *pid,float p,float i,float d,float i_limited)
{
	if (pid == NULL)
	{
		return;
	}
	memset(pid, 0, sizeof(*pid));
    pid->p = p;
    pid->i = i;
    pid->d = d;
    pid->i_limited = i_limited;
    return;
}

void pid_reset(PID *pid)
{
	float p;
	float i;
	float d;
	float d_feedback;
	float i_limited;

	if (pid == NULL)
	{
		return;
	}

	p = pid->p;
	i = pid->i;
	d = pid->d;
	d_feedback = pid->d_feedback;
	i_limited = pid->i_limited;
	memset(pid, 0, sizeof(*pid));
	pid->p = p;
	pid->i = i;
	pid->d = d;
	pid->d_feedback = d_feedback;
	pid->i_limited = i_limited;
}

float cal_avg(float *data,const int n)
{
	float temp_sum = 0;
	if ((data == NULL) || (n <= 0))
	{
		return 0.0f;
	}
	for(int i=0;i<n;i++)
	{
		temp_sum+=data[i];
	}
	return temp_sum/n;
}
