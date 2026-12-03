#ifndef MOTOR_DEVICES_H
#define MOTOR_DEVICES_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    MOTOR_DEVICE_OK = 0,
    MOTOR_DEVICE_ARGUMENT,
    MOTOR_DEVICE_SPI_ERROR,
    MOTOR_DEVICE_PARITY_ERROR,
    MOTOR_DEVICE_SENSOR_ERROR,
    MOTOR_DEVICE_FRAME_ERROR,
    MOTOR_DEVICE_VERIFY_ERROR,
    MOTOR_DEVICE_DRIVER_FAULT,
    MOTOR_DEVICE_DIAGNOSTIC_ERROR
} motor_device_status_t;

typedef struct
{
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint32_t timeout_ms;        /* 单个 16 位帧的 HAL 超时，init 默认 2 ms */
    uint32_t transfer_count;    /* 成功传输帧数；一次寄存器读取需要两个帧 */
    uint32_t error_count;
    uint16_t last_raw_response;
    uint16_t last_raw_angle;    /* 最近有效 14 位机械角码，0..16383 */
    uint16_t sensor_error_flags;/* 最近一次成功读取的 ERRFL，不保证是当前故障 */
    uint16_t diagnostic_flags;  /* 最近有效 DIAAGC；失败时不可视为当前健康状态 */
    motor_device_status_t last_status;
} motor_encoder_t;

typedef struct
{
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint32_t timeout_ms;        /* 单帧超时，非整个 configure/status 的总时限 */
    uint32_t transfer_count;
    uint32_t error_count;
    uint16_t status1;           /* 逐寄存器更新；后续 SPI 失败时可能混有旧数据 */
    uint16_t status2;
    uint16_t control1;
    uint16_t control2;
    uint16_t last_raw_response;
    motor_device_status_t last_status;
    bool configured;           /* 最近 configure 全部验证成功，不代表实时无故障 */
    bool fault_present;        /* 通信/校验失败也置位，详细原因看 last_status */
} motor_driver_t;

/*
 * 初始化阶段由 motor_board_init 串行调用；运行时由唯一 SPI 服务任务调用。
 * Blocking transfers must not run in an ISR or concurrently on the shared bus.
 * Configure SPI for 16-bit, MSB-first, mode 1 and a clock no faster than 10 MHz.
 * The board must drive every shared-bus chip select high before any transfer.
 * transfer_count counts successful wire frames; error_count counts detected
 * communication, validation or device faults (not just failed API calls).
 * Failed encoder reads preserve angle_rad; device diagnostic fields may update.
 */
/* 清零设备对象、绑定总线并拉高 CS，不读取传感器。对象和 HAL 句柄须长期有效。
 * 拒绝空指针、非单 bit CS、非主机/全双工/16位/MSB/mode1 配置；不校验实际 SCK。 */
bool motor_encoder_init(motor_encoder_t *encoder, SPI_HandleTypeDef *spi,
                        GPIO_TypeDef *cs_port, uint16_t cs_pin);

/* Read DIAAGC + compensated angle in three pipelined frames on the SAME CS.
 * LF must be set; COF/MAGH/MAGL must be clear. A real zero angle is valid. */
bool motor_encoder_read(motor_encoder_t *encoder, float *angle_rad);

/* 与 encoder_init 一样只绑定并清零，不配置驱动芯片、不控制 EN_GATE。 */
bool motor_driver_init(motor_driver_t *driver, SPI_HandleTypeDef *spi,
                       GPIO_TypeDef *cs_port, uint16_t cs_pin);

/*
 * EN_GATE is owned by the board and must be high for at least 10 ms before
 * this call, with PWM outputs disabled. Configure six-PWM inputs,
 * BOARD_CURRENT_GAIN, latched OCP and a 220 mV MOSFET VDS trip threshold.
 * The VDS limit is board dependent and is not a calibrated phase-current limit.
 * Every control register is read back before configured becomes true.
 */
bool motor_driver_configure(motor_driver_t *driver);

/* Return true only when both status registers were read and show no fault. */
bool motor_driver_status(motor_driver_t *driver);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_DEVICES_H */
