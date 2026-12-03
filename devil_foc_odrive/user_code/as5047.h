#ifndef USER_CODE_AS5047_H
#define USER_CODE_AS5047_H

#include "common.h"

#define AS5047_REG_NOP       (0x0000U)
#define AS5047_REG_ERRFL     (0x0001U)
#define AS5047_REG_PROG      (0x0003U)
#define AS5047_REG_DIAAGC    (0x3FFCU)
#define AS5047_REG_MAG       (0x3FFDU)
#define AS5047_REG_ANGLEUNC  (0x3FFEU)
#define AS5047_REG_ANGLECOM  (0x3FFFU)

#define AS5047_REG_ZPOSM     (0x0016U)
#define AS5047_REG_ZPOSL     (0x0017U)
#define AS5047_REG_SETTINGS1 (0x0018U)
#define AS5047_REG_SETTINGS2 (0x0019U)

typedef enum
{
    AS5047_STATUS_OK = 0,
    AS5047_STATUS_ARGUMENT,
    AS5047_STATUS_SPI,
    AS5047_STATUS_PARITY,
    AS5047_STATUS_SENSOR_ERROR
} AS5047_STATUS;

typedef struct
{
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint32_t timeout_ms;
    uint32_t transfer_count;
    uint32_t error_count;
    uint16_t last_raw_response;
    AS5047_STATUS last_status;
} AS5047_HandleTypeDef;

bool as5047_init(AS5047_HandleTypeDef *sensor, SPI_HandleTypeDef *spi,
                 GPIO_TypeDef *cs_port, uint16_t cs_pin);
AS5047_STATUS as5047_read_register(AS5047_HandleTypeDef *sensor,
                                   uint16_t address, uint16_t *value);
AS5047_STATUS as5047_read_angle(AS5047_HandleTypeDef *sensor,
                                float *angle_rad);

#endif /* USER_CODE_AS5047_H */
