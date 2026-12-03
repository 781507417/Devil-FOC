#ifndef MOTOR_CURRENT_IMPEDANCE_H
#define MOTOR_CURRENT_IMPEDANCE_H

#include <stdint.h>
#include "foc.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_CAP_CURRENT_IMPEDANCE (1UL << 12)
#define MOTOR_CURRENT_IMPEDANCE_TARGET_VALID (1U << 0)
#define MOTOR_CURRENT_IMPEDANCE_ACTIVE       (1U << 1)
#define MOTOR_CURRENT_IMPEDANCE_CALIBRATED   (1U << 2)
#define MOTOR_CURRENT_IMPEDANCE_ALIGNED      (1U << 3)

/* Explicit current units, independent of Kt. Never serialize this padded
 * structure directly. Invalid targets/runtime fields are returned as zero. */
typedef struct {
    uint32_t boot_id;
    uint32_t revision;
    uint32_t last_request_id;
    uint8_t motor;
    uint8_t mode;
    uint8_t state;
    uint8_t flags;
    foc_current_impedance_target_t target;
    float position_error_rad;
    float q_target_a;
    float current_command_a; /* clamped/enveloped command, same as q_target_a */
    float speed_rad_s;
} motor_current_impedance_status_t;

/* Command task only. Atomically applies a complete runtime target in STOPPED
 * or RUNNING; never starts outputs or persists configuration. A retained
 * duplicate with identical revision and field bits returns current validity
 * without reapplying, including after STOP or a configuration change. */
uint8_t motor_board_current_impedance_set(uint32_t boot, uint32_t request,
    uint32_t revision, uint8_t motor, const foc_current_impedance_target_t *target,
    motor_current_impedance_status_t *status);
uint8_t motor_board_current_impedance_get(uint32_t boot, uint8_t motor,
    motor_current_impedance_status_t *status);

#ifdef __cplusplus
}
#endif
#endif /* MOTOR_CURRENT_IMPEDANCE_H */
