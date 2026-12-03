#include "as5047.h"

extern SPI_HandleTypeDef hspi3;
ENCODE_DATA g_as5047_data;
static TD_FLITER g_as5047_td_fliter;

static arm_biquad_casd_df1_inst_f32 fliter_speed;
static float fliter_speed_state_buf[4*2];


void as5047_spi_readwrite(uint16_t *tx_buf,uint16_t *rx_buf,uint16_t len)
{
	HAL_GPIO_WritePin(ENCODER_CS_GPIO_Port,ENCODER_CS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive(&hspi3,(uint8_t *)tx_buf,(uint8_t *)rx_buf,len,1);
	HAL_GPIO_WritePin(ENCODER_CS_GPIO_Port,ENCODER_CS_Pin,GPIO_PIN_SET);
}

uint16_t parity_bit_calculate(uint16_t data_2_cal)
{
	uint16_t parity_bit_value=0;
	while(data_2_cal != 0)
	{
		parity_bit_value ^= data_2_cal; 
		data_2_cal >>=1;
	}
	return (parity_bit_value & 0x1); 
}

uint16_t as5047_read(uint16_t addr)
{
	uint16_t tx_data[2]={0};
	uint16_t rx_data[2]={0};
	addr=addr|0x4000;
	if(parity_bit_calculate(addr) == 1)
	{
		addr=addr|0x8000;
	}
	tx_data[0] = addr;
	tx_data[1] = NOP|0x4000;

	as5047_spi_readwrite(&tx_data[0],&rx_data[0],1);
	as5047_spi_readwrite(&tx_data[1],&rx_data[1],1);
	return rx_data[1] & 0x3fff;;
}

static float as4047_val_to_angle(uint16_t value)
{
	return value*2*PI/16383;
}

void as5047_init()
{
	g_as5047_td_fliter.h = 0.4;
	g_as5047_td_fliter.r = 0.05;
	g_as5047_data.position = as5047_read(ANGLECOM);

	arm_biquad_cascade_df1_init_f32(&fliter_speed,NUM_STAGES,iir_coefficient_fs1e3_fc1e2,fliter_speed_state_buf);
}

void as5047_deal(ENCODE_DATA * encode_data,uint16_t input)
{
	float temp_pos = as4047_val_to_angle(input);
	float temp_speed = encode_data->position - temp_pos;
	
	if(fabs(temp_speed) > 1.8f*PI)
	{
		if(temp_speed > 0)
		{
			encode_data->turns ++;
		}
		else if(temp_speed < 0)
		{
			encode_data->turns --;			
		}
	}
	encode_data->position = temp_pos;
	encode_data->position_total = encode_data->turns*2*PI + encode_data->position;
	
	td_fliter(encode_data->position_total,&g_as5047_td_fliter);
	encode_data->speed = dsp_iir_run(&fliter_speed,&g_as5047_td_fliter.x2,SCALE_FS1E3_FC1E2);
}

