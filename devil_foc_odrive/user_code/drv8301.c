#include "drv8301.h"

#include <string.h>

#define DRV8301_READ_BIT             (0x8000U)
#define DRV8301_ADDRESS_SHIFT        (11U)
#define DRV8301_DATA_MASK            (0x07FFU)
#define DRV8301_DEFAULT_TIMEOUT_MS   (2U)

/* CTRL2 GAIN[1:0] = 01 选择 20 V/V，与 FOC 电流换算参数中的放大倍数一致。 */
#define DRV8301_CTRL2_GAIN_20        (1U << 2)

static HAL_StatusTypeDef transfer(DRV8301_HandleTypeDef *driver,
                                  uint16_t transmit, uint16_t *receive)
{
    HAL_StatusTypeDef status;

    HAL_GPIO_WritePin(driver->cs_port, driver->cs_pin, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(driver->spi, (uint8_t *)&transmit,
                                    (uint8_t *)receive, 1U,
                                    driver->timeout_ms);
    HAL_GPIO_WritePin(driver->cs_port, driver->cs_pin, GPIO_PIN_SET);

    if (status == HAL_OK)
    {
        driver->transfer_count++;
    }
    else
    {
        driver->error_count++;
    }
    return status;
}

bool drv8301_handle_init(DRV8301_HandleTypeDef *driver,
                         SPI_HandleTypeDef *spi,
                         GPIO_TypeDef *cs_port, uint16_t cs_pin,
                         GPIO_TypeDef *enable_port, uint16_t enable_pin)
{
    if ((driver == NULL) || (spi == NULL) || (cs_port == NULL) ||
        (enable_port == NULL) || (cs_pin == 0U) || (enable_pin == 0U) ||
        (spi->Init.DataSize != SPI_DATASIZE_16BIT) ||
        (spi->Init.CLKPolarity != SPI_POLARITY_LOW) ||
        (spi->Init.CLKPhase != SPI_PHASE_2EDGE))
    {
        return false;
    }

    memset(driver, 0, sizeof(*driver));
    driver->spi = spi;
    driver->cs_port = cs_port;
    driver->cs_pin = cs_pin;
    driver->enable_port = enable_port;
    driver->enable_pin = enable_pin;
    driver->timeout_ms = DRV8301_DEFAULT_TIMEOUT_MS;
    HAL_GPIO_WritePin(driver->cs_port, driver->cs_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(driver->enable_port, driver->enable_pin, GPIO_PIN_RESET);
    return true;
}

HAL_StatusTypeDef drv8301_set_enabled(DRV8301_HandleTypeDef *driver,
                                      bool enabled)
{
    if (driver == NULL)
    {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(driver->enable_port, driver->enable_pin,
                      enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
    driver->enabled = enabled;
    return HAL_OK;
}

HAL_StatusTypeDef drv8301_write_register(DRV8301_HandleTypeDef *driver,
                                         DRV8301_REGISTER address,
                                         uint16_t data)
{
    uint16_t transmit;
    uint16_t receive = 0U;

    if ((driver == NULL) || (driver->spi == NULL) ||
        ((uint32_t)address > (uint32_t)DRV8301_REG_CONTROL2))
    {
        return HAL_ERROR;
    }

    transmit = (((uint16_t)address & 0x0FU) << DRV8301_ADDRESS_SHIFT) |
               (data & DRV8301_DATA_MASK);
    return transfer(driver, transmit, &receive);
}

HAL_StatusTypeDef drv8301_read_register(DRV8301_HandleTypeDef *driver,
                                        DRV8301_REGISTER address,
                                        uint16_t *data)
{
    uint16_t transmit;
    uint16_t receive = 0U;
    HAL_StatusTypeDef status;

    if ((driver == NULL) || (driver->spi == NULL) || (data == NULL) ||
        ((uint32_t)address > (uint32_t)DRV8301_REG_CONTROL2))
    {
        return HAL_ERROR;
    }

    transmit = DRV8301_READ_BIT |
               (((uint16_t)address & 0x0FU) << DRV8301_ADDRESS_SHIFT);
    status = transfer(driver, transmit, &receive);
    if (status == HAL_OK)
    {
        *data = receive & DRV8301_DATA_MASK;
    }
    return status;
}

HAL_StatusTypeDef drv8301_refresh_status(DRV8301_HandleTypeDef *driver)
{
    if (drv8301_read_register(driver, DRV8301_REG_STATUS1,
                              &driver->status1) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return drv8301_read_register(driver, DRV8301_REG_STATUS2,
                                 &driver->status2);
}

HAL_StatusTypeDef drv8301_configure(DRV8301_HandleTypeDef *driver)
{
    uint16_t readback;

    if (drv8301_set_enabled(driver, true) != HAL_OK)
    {
        return HAL_ERROR;
    }
    /* EN_GATE 拉高后等待芯片完成上电，再访问 SPI 寄存器。 */
    HAL_Delay(2U);

    driver->control1 = 0U;
    driver->control2 = DRV8301_CTRL2_GAIN_20;
    if ((drv8301_write_register(driver, DRV8301_REG_CONTROL1,
                                driver->control1) != HAL_OK) ||
        (drv8301_write_register(driver, DRV8301_REG_CONTROL2,
                                driver->control2) != HAL_OK))
    {
        return HAL_ERROR;
    }

    /* 写入后逐寄存器读回校验，防止 SPI 异常时带着错误增益进入电流环。 */
    if ((drv8301_read_register(driver, DRV8301_REG_CONTROL1,
                               &readback) != HAL_OK) ||
        ((readback & DRV8301_DATA_MASK) != driver->control1))
    {
        driver->error_count++;
        return HAL_ERROR;
    }
    if ((drv8301_read_register(driver, DRV8301_REG_CONTROL2,
                               &readback) != HAL_OK) ||
        ((readback & DRV8301_DATA_MASK) != driver->control2))
    {
        driver->error_count++;
        return HAL_ERROR;
    }

    driver->configured = true;
    return drv8301_refresh_status(driver);
}
