#ifndef USER_CODE_DRV8301_H
#define USER_CODE_DRV8301_H

#include "common.h"

typedef enum
{
    DRV8301_REG_STATUS1 = 0U,
    DRV8301_REG_STATUS2 = 1U,
    DRV8301_REG_CONTROL1 = 2U,
    DRV8301_REG_CONTROL2 = 3U
} DRV8301_REGISTER;

typedef struct
{
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    GPIO_TypeDef *enable_port;
    uint16_t enable_pin;
    uint32_t timeout_ms;

    uint16_t control1;
    uint16_t control2;
    uint16_t status1;
    uint16_t status2;
    uint32_t transfer_count;
    uint32_t error_count;
    bool enabled;
    bool configured;
} DRV8301_HandleTypeDef;

bool drv8301_handle_init(DRV8301_HandleTypeDef *driver,
                         SPI_HandleTypeDef *spi,
                         GPIO_TypeDef *cs_port, uint16_t cs_pin,
                         GPIO_TypeDef *enable_port, uint16_t enable_pin);
HAL_StatusTypeDef drv8301_configure(DRV8301_HandleTypeDef *driver);
HAL_StatusTypeDef drv8301_set_enabled(DRV8301_HandleTypeDef *driver,
                                      bool enabled);
HAL_StatusTypeDef drv8301_write_register(DRV8301_HandleTypeDef *driver,
                                         DRV8301_REGISTER address,
                                         uint16_t data);
HAL_StatusTypeDef drv8301_read_register(DRV8301_HandleTypeDef *driver,
                                        DRV8301_REGISTER address,
                                        uint16_t *data);
HAL_StatusTypeDef drv8301_refresh_status(DRV8301_HandleTypeDef *driver);

#endif /* USER_CODE_DRV8301_H */
