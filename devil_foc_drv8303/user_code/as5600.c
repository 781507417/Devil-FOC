#include "as5600.h"

TD_FLITER g_as5600_td_fliter;
AS5600_DATA g_as5600_data;

//as5600采样值转换为角度
static float as5600_adc_val_to_angle(uint16_t adc_value)
{
	return adc_value*2*PI/4095;
}

void as5600_init(uint16_t adc_value)
{
	g_as5600_td_fliter.h = 0.5;
	g_as5600_td_fliter.r = 0.0001;
}

//基于as5600的电机状态固件
void as5600_forcast(uint16_t adc_value)
{
	float temp_position = 0;
	static uint16_t last_adc_value = 0;
	int diff = 0;
	
	temp_position = as5600_adc_val_to_angle(adc_value);		
	
	diff = last_adc_value - temp_position;
	last_adc_value = adc_value;
	
	if(abs(diff)>4000)
	{
		if(diff > 0)
		{
			g_as5600_data.turns += 1;
		}
		else
		{
			g_as5600_data.turns -= 1;
		}
	}
	
	td_fliter(g_as5600_data.position_total,&g_as5600_td_fliter);

	g_as5600_data.position = temp_position;
	g_as5600_data.position_total = g_as5600_data.turns*2*PI + temp_position;
}



