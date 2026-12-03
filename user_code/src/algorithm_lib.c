#include "algorithm_lib.h"

#ifdef DSP_FLITER

const float iir_coefficient_fs1e3_fc1e2[5*NUM_STAGES] = {
1,  2,  1,  1.320913430819426359619228605879470705986f,  -0.632738792885276568611629954830277711153f,
1,  2,  1,  1.048599576362611696112026038463227450848f,  -0.29614035756166950941192794743983540684f, 
};//fs 1000 fc 100


float dsp_iir_run(arm_biquad_casd_df1_inst_f32 *fliter,float *input,float scale)
{
	float output;
	arm_biquad_cascade_df1_f32(fliter,input,&output,BLOCK_SIZE);
	return output*scale;
}

#endif


#ifdef LPF
float lpf_fliter(float data,float last_data,float k)
{
	return last_data*(1-k) + data*k;
}
#endif

#ifdef RECURSION_MEAN
//递推求平均
float recursion_mean(float data,float last_mean,uint32_t index,int len)
{
  float mean = 0.0f;

  if(index<len-1)
  {
    mean = last_mean+(data-last_mean)/index;
  }
  else
  {
    mean = last_mean+(data-last_mean)/len;
    last_mean = 0.0f;
  }

  last_mean = mean;
  return mean;
}
#endif

#ifdef USE_BUTTERWORTH
//巴特沃斯低通
void Set_Cutoff_Frequency(float sample_frequent, float cutoff_frequent,Butter_parameter *LpF)
{
  float fr = sample_frequent / cutoff_frequent;
  float ohm = tanf(3.141592653589793f / fr);
  float c = 1.0f + 2.0f * arm_cos_f32(3.141592653589793f / 4.0f) * ohm + ohm * ohm;
  if (cutoff_frequent <= 0.0f) {
    // no filtering
    return;
  }
  LpF->b[0] = ohm * ohm / c;
  LpF->b[1] = 2.0f * LpF->b[0];
  LpF->b[2] = LpF->b[0];
  LpF->a[0]=1.0f;
  LpF->a[1] = 2.0f * (ohm * ohm - 1.0f) / c;
  LpF->a[2] = (1.0f - 2.0f * arm_cos_f32(3.141592653589793f / 4.0f) * ohm + ohm * ohm) / c;
}

float LpButterworth(float curr_input,Butter_BufferData *Buffer,Butter_parameter *parameter)
{
  /* 加速度计Butterworth滤波 */
  /* 获取最新x(n) */
  Buffer->Input_Butter[2]=curr_input;
  /* Butterworth滤波 */
  Buffer->Output_Butter[2]=
    parameter->b[0] * Buffer->Input_Butter[2]
      +parameter->b[1] * Buffer->Input_Butter[1]
        +parameter->b[2] * Buffer->Input_Butter[0]
          -parameter->a[1] * Buffer->Output_Butter[1]
            -parameter->a[2] * Buffer->Output_Butter[0];
  /* x(n) 序列保存 */
  Buffer->Input_Butter[0]=Buffer->Input_Butter[1];
  Buffer->Input_Butter[1]=Buffer->Input_Butter[2];
  /* y(n) 序列保存 */
  Buffer->Output_Butter[0]=Buffer->Output_Butter[1];
  Buffer->Output_Butter[1]=Buffer->Output_Butter[2];
  return Buffer->Output_Butter[2];
}
#endif


#ifdef USE_MY_SQRT
//快速平方根算法
float my_sqrt(float number)
{
	long i;
	float x, y;
	const float f = 1.5F;
	x = number * 0.5F;
	y = number;
	i = * ( long * ) &y;
	i = 0x5f3759df - ( i >> 1 );

	y = * ( float * ) &i;
	y = y * ( f - ( x * y * y ) );
	y = y * ( f - ( x * y * y ) );
	return number * y;
}
#endif 

#ifdef USE_MAHONY_AHRS
//Mahony姿态解算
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
    static float  q0=1,q1=0,q2=0,q3=0;   
    static float  exInt=0,eyInt=0,ezInt=0;
    
    float norm;
    float vx, vy, vz;
    float ex, ey, ez;
    
    float q0q0 = q0*q0;
    float q0q1 = q0*q1;
    float q0q2 = q0*q2;
    float q0q3 = q0*q3;
    float q1q1 = q1*q1;
    float q1q2 = q1*q2;
    float q1q3 = q1*q3;
    float q2q2 = q2*q2;
    float q2q3 = q2*q3;
    float q3q3 = q3*q3;
    
    norm = my_sqrt(ax*ax + ay*ay + az*az);      
    ax = ax /norm;
    ay = ay / norm;
    az = az / norm;
       
		norm = my_sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    q0 = q0 / norm;
    q1 = q1 / norm;
    q2 = q2 / norm;
    q3 = q3 / norm;
		
    vx = 2*(q1q3 - q0q2);												
    vy = 2*(q0q1 + q2q3);
    vz = q0q0 - q1q1 - q2q2 + q3q3 ;
    
    ex = (ay*vz - az*vy) ;                           					
    ey = (az*vx - ax*vz) ;
    ez = (ax*vy - ay*vx) ;
    
    exInt = exInt + ex * mahony_ki;								 
    eyInt = eyInt + ey * mahony_ki;
    ezInt = ezInt + ez * mahony_ki;
    
    gx = gx + mahony_kp*ex + exInt;					   							
    gy = gy + mahony_kp*ey + eyInt;
    gz = gz + mahony_kp*ez + ezInt;				   							
    			   
    q0 = q0 + (-q1*gx - q2*gy - q3*gz)*mahony_half_t;
    q1 = q1 + (q0*gx + q2*gz - q3*gy)*mahony_half_t;
    q2 = q2 + (q0*gy - q1*gz + q3*gx)*mahony_half_t;
    q3 = q3 + (q0*gz + q1*gy - q2*gx)*mahony_half_t;
    
    
    atttitude[0] =asinf(2*(q0*q2-q1*q3 ))* 57.2957795f; // 俯仰
    atttitude[1]=atan2(2*q0*q1+2*q2*q3 , 1 - 2*q1*q1 - 2*q2*q2)*57.2957795f; // 横滚
    atttitude[2]=atan2(2*q1*q2 + 2*q0*q3, 1 - 2*q2*q2 - 2*q3*q3 )* 57.2957795f; // 航向
}

#endif

#ifdef USE_KALMAN
/*
典型二阶卡尔曼预测
以位置P和速度V举例 即 P(t) = P(t-1) + V(t-1)*T
*/
float kalman_forcast(float new_measure,float new_value_for_forecast,KALMAN_FORCAST *kalman)
{
	kalman->measure = new_measure;
	kalman->apriori = kalman->forcast + new_value_for_forecast*kalman->dt;
	
	kalman->p[0][0] +=  (kalman->p[1][0]-kalman->p[0][1])*kalman->dt + kalman->p[1][1]*kalman->dt*kalman->dt + kalman->q_measure;
	kalman->p[0][1] -= kalman->p[1][1]*kalman->dt;
	kalman->p[1][0] -= kalman->p[1][1]*kalman->dt;
	kalman->p[1][1] =  kalman->q_forcast;
	
	kalman->k_0 = kalman->p[0][0]/(kalman->p[0][0]+kalman->r_measure);
	kalman->k_1 = kalman->p[1][0]/(kalman->p[0][0]+kalman->r_measure);
	
	kalman->forcast = kalman->apriori + kalman->k_0*(kalman->measure - kalman->apriori);
	kalman->q_bias = kalman->q_bias + kalman->k_1*(kalman->measure - kalman->apriori);
	
	kalman->p[0][0] = kalman->p[0][0] - kalman->k_0*kalman->p[0][0];
	kalman->p[0][1] = kalman->p[0][1] - kalman->k_0*kalman->p[0][1];
	kalman->p[1][0] = kalman->p[1][0] - kalman->k_1*kalman->p[0][0];
	kalman->p[1][1] = kalman->p[1][1] - kalman->k_1*kalman->p[0][1];
	
	return kalman->forcast;
}

#endif

#ifdef USE_TD_FLITER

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
	if(fabs(x)>st)
	{
		return sign(x);
	}
	else
	{
		return x/st;
	}
}

//二阶td微分
float td_fliter(float data,TD_FLITER *td)
{
	float z,g;
	td->x1 = td->x1 + td->h * td->x2;
	td->st = td->h * td->r;
	td->st1 = td->h * td->st;
	z = (td->x1 - data)  + td->h * td->x2;
	if(fabs(z)>td->st1)
	{
		g = td->x2 + (my_sqrt(td->st*td->st + 8*fabs(z)*td->r) - td->st)*sign(z)/2;
	}
	else
	{
		g = td->x2 + z/td->h;
	}
	td->x2 = td->x2 - td->h * td->r * sta(g,td->st);
	return td->x2; 
}

#endif

#ifdef USE_PID

float limited(float data, float max, float min)
{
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
	pid->error = expect - feedback;
	pid->differential_error = (pid->error - pid->last_error)/dt;
	pid->differential_feedback = -(feedback - pid->last_feedback)/dt;
	
	pid->last_error = pid->error;
	pid->last_feedback = feedback;


	pid->p_out  = pid->p * pid->error;
	pid->i_out += pid->i * pid->error;
	pid->d_error_out = pid->d * pid->differential_error;
	pid->d_feedback_out = pid->d_feedback * pid->differential_feedback;
	
	pid->i_out = limited(pid->i_out,pid->i_limited,-pid->i_limited);
	
	pid->pid_out = pid->p_out + pid->i_out + pid->d_error_out + pid->d_feedback_out;
		
	return pid->pid_out;
}

#ifdef USE_TD_FLITER
float pid_calculate_td(TD_FLITER *td,PID *pid, float expect, float feedback, float dt)
{
	pid->error = expect - feedback;
	
	//使用TD替代微分计算
	td_fliter(pid->error,td);
	
	pid->p_out  = pid->p * pid->error;
	pid->i_out += pid->i * pid->error;
	pid->d_error_out = pid->d * td->x2;
	
	pid->i_out = limited(pid->i_out,pid->i_limited,-pid->i_limited);
	
	pid->pid_out = pid->p_out + pid->i_out + pid->d_error_out;
		
	return pid->pid_out;
}

void pid_init(PID *pid,float p,float i,float d,float i_limited)
{
    pid->p = p;
    pid->i = i;
    pid->d = d;
    pid->i_limited = i_limited;
    return;
}
#endif

#ifdef USE_CAL_AVG

float cal_avg(float *data,const int n)
{
	float temp_sum = 0;
	for(int i=0;i<n;i++)
	{
		temp_sum+=data[i];
	}
	return temp_sum/n;
}
#endif

#endif

