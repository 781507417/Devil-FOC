#include "drv8301.h"

#if defined DRV8301

#define AS5047_STATUS1_RGE	0x00
#define AS5047_STATUS2_RGE	0x01
#define AS5047_CTRL1_RGE	0x02
#define AS5047_CTRL2_RGE	0x03

extern SPI_HandleTypeDef hspi3;
void drv8301_spi_readwrite(uint16_t *tx_buf,uint16_t *rx_buf,uint16_t len)
{
	HAL_GPIO_WritePin(DRV8301_CS_GPIO_Port,DRV8301_CS_Pin,GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive_IT(&hspi3,(uint8_t *)&tx_buf[0],(uint8_t *)&rx_buf[0],len);
	HAL_GPIO_WritePin(DRV8301_CS_GPIO_Port,DRV8301_CS_Pin,GPIO_PIN_SET);
}

uint16_t drv8301_tx_data[3]={0};
uint16_t drv8301_rx_data[3]={0};
void drv8301_init()
{
	drv8301_tx_data[0] = (AS5047_STATUS1_RGE<<11)|0x8000;
	drv8301_tx_data[1] = 0;
	HAL_GPIO_WritePin(DRV8301_EN_GATE_GPIO_Port,DRV8301_EN_GATE_Pin,GPIO_PIN_SET);
	
	drv8301_spi_readwrite(&drv8301_tx_data[0],&drv8301_rx_data[0],1);
	drv8301_spi_readwrite(&drv8301_tx_data[1],&drv8301_rx_data[1],1);

	drv8301_tx_data[0] = (AS5047_STATUS2_RGE<<11)|0x8000;
	drv8301_tx_data[1] = 0;
	drv8301_spi_readwrite(&drv8301_tx_data[0],&drv8301_rx_data[0],1);
	drv8301_spi_readwrite(&drv8301_tx_data[1],&drv8301_rx_data[1],1);

	drv8301_tx_data[0] = (AS5047_CTRL1_RGE<<11)|0x8000;
	drv8301_tx_data[1] = 0;
	drv8301_spi_readwrite(&drv8301_tx_data[0],&drv8301_rx_data[0],1);
	drv8301_spi_readwrite(&drv8301_tx_data[1],&drv8301_rx_data[1],1);

	drv8301_tx_data[0] = (AS5047_CTRL2_RGE<<11)|0x8000;
	drv8301_tx_data[1] = 0;
	drv8301_spi_readwrite(&drv8301_tx_data[0],&drv8301_rx_data[0],1);
	drv8301_spi_readwrite(&drv8301_tx_data[1],&drv8301_rx_data[1],1);

	drv8301_tx_data[1] = 0;
}


#endif
