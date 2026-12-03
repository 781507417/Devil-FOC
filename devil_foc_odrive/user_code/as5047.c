#include "as5047.h"

#include <string.h>

/* AS5047 16 位帧：bit15 为偶校验位，bit14 在命令中表示读、在响应中表示错误。 */
#define AS5047_READ_BIT        (0x4000U)
#define AS5047_ERROR_BIT       (0x4000U)
#define AS5047_PARITY_BIT      (0x8000U)
#define AS5047_DATA_MASK       (0x3FFFU)
#define AS5047_DEFAULT_TIMEOUT (2U)

static uint16_t parity_bit(uint16_t value)
{
    value ^= (uint16_t)(value >> 8);
    value ^= (uint16_t)(value >> 4);
    value ^= (uint16_t)(value >> 2);
    value ^= (uint16_t)(value >> 1);
    return value & 1U;
}

static uint16_t make_read_command(uint16_t address)
{
    uint16_t command = (address & AS5047_DATA_MASK) | AS5047_READ_BIT;
    /* 设置 bit15，使包含校验位在内的整帧保持偶数个 1。 */
    if (parity_bit(command) != 0U)
    {
        command |= AS5047_PARITY_BIT;
    }
    return command;
}

static void chip_select(AS5047_HandleTypeDef *sensor, GPIO_PinState state)
{
    HAL_GPIO_WritePin(sensor->cs_port, sensor->cs_pin, state);
}

static HAL_StatusTypeDef transfer_frame(AS5047_HandleTypeDef *sensor,
                                        uint16_t transmit, uint16_t *receive)
{
    HAL_StatusTypeDef status;
    volatile uint32_t delay_count;

    chip_select(sensor, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(sensor->spi, (uint8_t *)&transmit,
                                    (uint8_t *)receive, 1U,
                                    sensor->timeout_ms);
    chip_select(sensor, GPIO_PIN_SET);

    /* AS5047 的流水线帧之间需要一段很短的 CS 高电平间隔。 */
    for (delay_count = 0U; delay_count < 32U; ++delay_count)
    {
        __NOP();
    }
    return status;
}

static void clear_sensor_error(AS5047_HandleTypeDef *sensor)
{
    uint16_t response = 0U;
    uint16_t command = make_read_command(AS5047_REG_ERRFL);
    uint16_t nop_command = make_read_command(AS5047_REG_NOP);

    (void)transfer_frame(sensor, command, &response);
    (void)transfer_frame(sensor, nop_command, &response);
}

bool as5047_init(AS5047_HandleTypeDef *sensor, SPI_HandleTypeDef *spi,
                 GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    if ((sensor == NULL) || (spi == NULL) || (cs_port == NULL) ||
        (cs_pin == 0U) || (spi->Init.DataSize != SPI_DATASIZE_16BIT) ||
        (spi->Init.CLKPolarity != SPI_POLARITY_LOW) ||
        (spi->Init.CLKPhase != SPI_PHASE_2EDGE))
    {
        return false;
    }

    memset(sensor, 0, sizeof(*sensor));
    sensor->spi = spi;
    sensor->cs_port = cs_port;
    sensor->cs_pin = cs_pin;
    sensor->timeout_ms = AS5047_DEFAULT_TIMEOUT;
    sensor->last_status = AS5047_STATUS_OK;
    chip_select(sensor, GPIO_PIN_SET);
    return true;
}

AS5047_STATUS as5047_read_register(AS5047_HandleTypeDef *sensor,
                                   uint16_t address, uint16_t *value)
{
    uint16_t response = 0U;
    uint16_t command;
    uint16_t nop_command;

    if ((sensor == NULL) || (sensor->spi == NULL) || (value == NULL))
    {
        return AS5047_STATUS_ARGUMENT;
    }

    command = make_read_command(address);
    nop_command = make_read_command(AS5047_REG_NOP);

    /* 读取采用两帧流水线：第一帧提交地址，第二帧发送 NOP 并取回上一帧结果。 */
    if ((transfer_frame(sensor, command, &response) != HAL_OK) ||
        (transfer_frame(sensor, nop_command, &response) != HAL_OK))
    {
        sensor->last_status = AS5047_STATUS_SPI;
        sensor->error_count++;
        return sensor->last_status;
    }

    sensor->transfer_count++;
    sensor->last_raw_response = response;
    if (parity_bit(response) != 0U)
    {
        sensor->last_status = AS5047_STATUS_PARITY;
        sensor->error_count++;
        return sensor->last_status;
    }
    if ((response & AS5047_ERROR_BIT) != 0U)
    {
        sensor->last_status = AS5047_STATUS_SENSOR_ERROR;
        sensor->error_count++;
        clear_sensor_error(sensor);
        return sensor->last_status;
    }

    *value = response & AS5047_DATA_MASK;
    sensor->last_status = AS5047_STATUS_OK;
    return sensor->last_status;
}

AS5047_STATUS as5047_read_angle(AS5047_HandleTypeDef *sensor,
                                float *angle_rad)
{
    uint16_t raw_angle;
    AS5047_STATUS status;

    if (angle_rad == NULL)
    {
        return AS5047_STATUS_ARGUMENT;
    }

    status = as5047_read_register(sensor, AS5047_REG_ANGLECOM, &raw_angle);
    if (status == AS5047_STATUS_OK)
    {
        /* 14 位原始计数 0..16383 映射为机械角 [0, 2*pi)。 */
        *angle_rad = ((float)raw_angle * USER_CODE_TWO_PI) / 16384.0f;
    }
    return status;
}
