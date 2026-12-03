#include "motor_devices.h"
#include "board_config.h"

#include <string.h>

#define DEVICE_TIMEOUT_MS              (2U)
#define AS5047_READ_BIT                 (0x4000U)
#define AS5047_ERROR_BIT                (0x4000U)
#define AS5047_PARITY_BIT               (0x8000U)
#define AS5047_DATA_MASK                (0x3FFFU)
#define AS5047_REG_NOP                  (0x0000U)
#define AS5047_REG_ERROR                (0x0001U)
#define AS5047_REG_ANGLE                (0x3FFFU)
#define AS5047_REG_DIAGNOSTIC           (0x3FFCU)
#define AS5047_DIAGNOSTIC_READY         (1U << 8)
#define AS5047_DIAGNOSTIC_FAULTS        (7U << 9)
#define AS5047_RADIANS_PER_COUNT        (6.2831853071795864769f / 16384.0f)

#define DRV8301_READ_BIT                (0x8000U)
#define DRV8301_FRAME_ERROR_BIT         (0x8000U)
#define DRV8301_ADDRESS_MASK            (0x7800U)
#define DRV8301_ADDRESS_SHIFT           (11U)
#define DRV8301_DATA_MASK               (0x07FFU)
#define DRV8301_REG_STATUS1             (0U)
#define DRV8301_REG_STATUS2             (1U)
#define DRV8301_REG_CONTROL1            (2U)
#define DRV8301_REG_CONTROL2            (3U)
#define DRV8301_STATUS2_GVDD_OV         (1U << 7)
#define DRV8301_CTRL1_LATCHED_OCP       (1U << 4)
#define DRV8301_CTRL2_GAIN_20           (1U << 2)
#define DRV8301_CTRL2_GAIN_80           (3U << 2)
#if BOARD_CURRENT_GAIN == 80U
#define DRV8301_CTRL2_GAIN_ACTIVE       DRV8301_CTRL2_GAIN_80
#elif BOARD_CURRENT_GAIN == 20U
#define DRV8301_CTRL2_GAIN_ACTIVE       DRV8301_CTRL2_GAIN_20
#else
#error "BOARD_CURRENT_GAIN must be 20 or 80"
#endif

static bool valid_bus(SPI_HandleTypeDef *spi, GPIO_TypeDef *port,
                      uint16_t pin)
{
    return (spi != NULL) && (port != NULL) && (pin != 0U) &&
           ((pin & (uint16_t)(pin - 1U)) == 0U) &&
           (spi->Init.Mode == SPI_MODE_MASTER) &&
           (spi->Init.Direction == SPI_DIRECTION_2LINES) &&
           (spi->Init.DataSize == SPI_DATASIZE_16BIT) &&
           (spi->Init.CLKPolarity == SPI_POLARITY_LOW) &&
           (spi->Init.CLKPhase == SPI_PHASE_2EDGE) &&
           (spi->Init.FirstBit == SPI_FIRSTBIT_MSB);
}

static void chip_select_delay(void)
{
    volatile uint32_t count;

    /* At the STM32F4 maximum 180 MHz clock, 80 NOPs exceed 350 ns. */
    for (count = 0U; count < 80U; ++count)
    {
        __NOP();
    }
}

static bool transfer_frame(SPI_HandleTypeDef *spi, GPIO_TypeDef *port,
                           uint16_t pin, uint32_t timeout_ms,
                           uint16_t transmit, uint16_t *receive)
{
    HAL_StatusTypeDef status;

    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    chip_select_delay();
    status = HAL_SPI_TransmitReceive(spi, (uint8_t *)&transmit,
                                    (uint8_t *)receive, 1U, timeout_ms);
    chip_select_delay();
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    chip_select_delay();
    return status == HAL_OK;
}

static uint16_t odd_parity(uint16_t value)
{
    value ^= (uint16_t)(value >> 8);
    value ^= (uint16_t)(value >> 4);
    value ^= (uint16_t)(value >> 2);
    value ^= (uint16_t)(value >> 1);
    return value & 1U;
}

static uint16_t encoder_command(uint16_t address)
{
    uint16_t command = (address & AS5047_DATA_MASK) | AS5047_READ_BIT;

    if (odd_parity(command) != 0U)
    {
        command |= AS5047_PARITY_BIT;
    }
    return command;
}

static bool encoder_error(motor_encoder_t *encoder,
                          motor_device_status_t status)
{
    if (encoder != NULL)
    {
        encoder->last_status = status;
        ++encoder->error_count;
    }
    return false;
}

static bool encoder_frame(motor_encoder_t *encoder, uint16_t transmit,
                          uint16_t *receive)
{
    if (!transfer_frame(encoder->spi, encoder->cs_port, encoder->cs_pin,
                        encoder->timeout_ms, transmit, receive))
    {
        return encoder_error(encoder, MOTOR_DEVICE_SPI_ERROR);
    }
    ++encoder->transfer_count;
    return true;
}

static bool encoder_register(motor_encoder_t *encoder, uint16_t address,
                             uint16_t *response)
{
    uint16_t discarded;

    /* AS5047 data is returned one frame after the read command. */
    return encoder_frame(encoder, encoder_command(address), &discarded) &&
           encoder_frame(encoder, encoder_command(AS5047_REG_NOP), response);
}

bool motor_encoder_init(motor_encoder_t *encoder, SPI_HandleTypeDef *spi,
                        GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    if (encoder == NULL)
    {
        return false;
    }
    memset(encoder, 0, sizeof(*encoder));
    if (!valid_bus(spi, cs_port, cs_pin))
    {
        return encoder_error(encoder, MOTOR_DEVICE_ARGUMENT);
    }
    encoder->spi = spi;
    encoder->cs_port = cs_port;
    encoder->cs_pin = cs_pin;
    encoder->timeout_ms = DEVICE_TIMEOUT_MS;
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    return true;
}

static bool encoder_response(motor_encoder_t *encoder, uint16_t response)
{
    uint16_t error_response;
    if (odd_parity(response) != 0U)
    {
        return encoder_error(encoder, MOTOR_DEVICE_PARITY_ERROR);
    }
    if ((response & AS5047_ERROR_BIT) != 0U)
    {
        /* Reading ERRFL clears a latched sensor protocol error; do not retry. */
        if (encoder_register(encoder, AS5047_REG_ERROR, &error_response) &&
            (odd_parity(error_response) == 0U))
        {
            encoder->sensor_error_flags = error_response & AS5047_DATA_MASK;
        }
        return encoder_error(encoder, MOTOR_DEVICE_SENSOR_ERROR);
    }
    return true;
}

bool motor_encoder_read(motor_encoder_t *encoder, float *angle_rad)
{
    uint16_t discarded, diagnostic, response;

    if ((encoder == NULL) || (angle_rad == NULL) ||
        (encoder->spi == NULL) || (encoder->cs_port == NULL) ||
        (encoder->cs_pin == 0U) || (__get_IPSR() != 0U))
    {
        return encoder_error(encoder, MOTOR_DEVICE_ARGUMENT);
    }
    /* Each chip has its own one-frame pipeline. Complete the transaction
     * before selecting another encoder/driver; discard the previous reply. */
    if (!encoder_frame(encoder, encoder_command(AS5047_REG_DIAGNOSTIC), &discarded) ||
        !encoder_frame(encoder, encoder_command(AS5047_REG_ANGLE), &diagnostic) ||
        !encoder_frame(encoder, encoder_command(AS5047_REG_NOP), &response))
    {
        return false;
    }
    encoder->last_raw_response = response;
    if (!encoder_response(encoder, diagnostic) || !encoder_response(encoder, response))
    {
        return false;
    }
    encoder->diagnostic_flags = diagnostic & AS5047_DATA_MASK;
    /* All-low MISO has valid parity, but cannot assert LF. Do not publish
     * it as a fresh zero angle and hide the core's encoder timeout. */
    if ((diagnostic & AS5047_DIAGNOSTIC_READY) == 0U ||
        (diagnostic & AS5047_DIAGNOSTIC_FAULTS) != 0U)
    {
        return encoder_error(encoder, MOTOR_DEVICE_DIAGNOSTIC_ERROR);
    }
    encoder->last_raw_angle = response & AS5047_DATA_MASK;
    *angle_rad = (float)encoder->last_raw_angle * AS5047_RADIANS_PER_COUNT;
    encoder->last_status = MOTOR_DEVICE_OK;
    return true;
}

static bool driver_error(motor_driver_t *driver, motor_device_status_t status)
{
    if (driver != NULL)
    {
        driver->last_status = status;
        driver->fault_present = true;
        ++driver->error_count;
    }
    return false;
}

static bool driver_frame(motor_driver_t *driver, uint16_t transmit,
                         uint16_t *receive)
{
    if (!transfer_frame(driver->spi, driver->cs_port, driver->cs_pin,
                        driver->timeout_ms, transmit, receive))
    {
        return driver_error(driver, MOTOR_DEVICE_SPI_ERROR);
    }
    ++driver->transfer_count;
    return true;
}

static bool driver_response(motor_driver_t *driver, uint16_t response,
                            uint16_t expected_address)
{
    driver->last_raw_response = response;
    if (((response & DRV8301_FRAME_ERROR_BIT) != 0U) ||
        ((response & DRV8301_ADDRESS_MASK) !=
         ((uint32_t)expected_address << DRV8301_ADDRESS_SHIFT)))
    {
        return driver_error(driver, MOTOR_DEVICE_FRAME_ERROR);
    }
    return true;
}

static bool driver_register(motor_driver_t *driver, uint16_t address,
                            uint16_t *value)
{
    uint16_t response;
    uint16_t command = DRV8301_READ_BIT |
                       (address << DRV8301_ADDRESS_SHIFT);
    uint16_t filler = DRV8301_READ_BIT |
                      (DRV8301_REG_CONTROL2 << DRV8301_ADDRESS_SHIFT);

    /* DRV8301 also returns data on the NEXT frame, not the command frame. */
    if (!driver_frame(driver, command, &response) ||
        !driver_frame(driver, filler, &response) ||
        !driver_response(driver, response, address))
    {
        return false;
    }
    *value = response & DRV8301_DATA_MASK;
    return true;
}

static bool driver_write(motor_driver_t *driver, uint16_t address,
                         uint16_t value)
{
    uint16_t response;
    uint16_t command = (address << DRV8301_ADDRESS_SHIFT) |
                       (value & DRV8301_DATA_MASK);
    uint16_t filler = DRV8301_READ_BIT |
                      (DRV8301_REG_CONTROL2 << DRV8301_ADDRESS_SHIFT);

    if (!driver_frame(driver, command, &response) ||
        !driver_frame(driver, filler, &response) ||
        !driver_response(driver, response, DRV8301_REG_STATUS1))
    {
        return false;
    }
    /* A write returns status1 on the following frame. Preserve its faults. */
    driver->status1 = response & DRV8301_DATA_MASK;
    if (driver->status1 != 0U)
    {
        return driver_error(driver, MOTOR_DEVICE_DRIVER_FAULT);
    }
    return true;
}

bool motor_driver_init(motor_driver_t *driver, SPI_HandleTypeDef *spi,
                       GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    if (driver == NULL)
    {
        return false;
    }
    memset(driver, 0, sizeof(*driver));
    if (!valid_bus(spi, cs_port, cs_pin))
    {
        return driver_error(driver, MOTOR_DEVICE_ARGUMENT);
    }
    driver->spi = spi;
    driver->cs_port = cs_port;
    driver->cs_pin = cs_pin;
    driver->timeout_ms = DEVICE_TIMEOUT_MS;
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    return true;
}

bool motor_driver_status(motor_driver_t *driver)
{
    uint16_t status1;
    uint16_t status2;

    if ((driver == NULL) || (driver->spi == NULL) ||
        (driver->cs_port == NULL) || (driver->cs_pin == 0U) ||
        (__get_IPSR() != 0U))
    {
        return driver_error(driver, MOTOR_DEVICE_ARGUMENT);
    }
    if (!driver_register(driver, DRV8301_REG_STATUS1, &status1))
    {
        return false;
    }
    driver->status1 = status1;
    if (!driver_register(driver, DRV8301_REG_STATUS2, &status2))
    {
        return false;
    }
    driver->status2 = status2;
    if ((status1 != 0U) || ((status2 & DRV8301_STATUS2_GVDD_OV) != 0U))
    {
        return driver_error(driver, MOTOR_DEVICE_DRIVER_FAULT);
    }
    driver->fault_present = false;
    driver->last_status = MOTOR_DEVICE_OK;
    return true;
}

bool motor_driver_configure(motor_driver_t *driver)
{
    uint16_t readback;

    if (driver == NULL)
    {
        return false;
    }
    driver->configured = false;
    if ((driver->spi == NULL) || (driver->cs_port == NULL) ||
        (driver->cs_pin == 0U) || (__get_IPSR() != 0U))
    {
        return driver_error(driver, MOTOR_DEVICE_ARGUMENT);
    }

    /* Zero PWM_MODE selects six inputs; OC_ADJ_SET=8 selects 220 mV VDS.
     * Retain the existing hardware setting. Its current equivalent depends
     * on MOSFET Rds(on)/temperature; it is not the calibrated software trip,
     * and does not guarantee which protection will act first. */
    driver->control1 = DRV8301_CTRL1_LATCHED_OCP | (8U << 5);
    driver->control2 = DRV8301_CTRL2_GAIN_ACTIVE;
    if (!driver_write(driver, DRV8301_REG_CONTROL1, driver->control1) ||
        !driver_write(driver, DRV8301_REG_CONTROL2, driver->control2))
    {
        return false;
    }
    if (!driver_register(driver, DRV8301_REG_CONTROL1, &readback))
    {
        return false;
    }
    if (readback != driver->control1)
    {
        return driver_error(driver, MOTOR_DEVICE_VERIFY_ERROR);
    }
    if (!driver_register(driver, DRV8301_REG_CONTROL2, &readback))
    {
        return false;
    }
    if (readback != driver->control2)
    {
        return driver_error(driver, MOTOR_DEVICE_VERIFY_ERROR);
    }
    if (!motor_driver_status(driver))
    {
        return false;
    }
    driver->configured = true;
    return true;
}
