#ifndef MOTOR_IMPEDANCE_H
#define MOTOR_IMPEDANCE_H

#include <stdint.h>
#include "foc.h"

#ifdef __cplusplus
extern "C" {
#endif

/* RAM-only mixed position/velocity/torque command snapshot. The protocol
 * encodes each field explicitly; this C structure is never sent directly. */
#define MOTOR_IMPEDANCE_TARGET_VALID (1U << 0)
#define MOTOR_IMPEDANCE_ACTIVE       (1U << 1)
#define MOTOR_IMPEDANCE_CALIBRATED   (1U << 2)
#define MOTOR_IMPEDANCE_ALIGNED      (1U << 3)

typedef struct {
    uint32_t boot_id;
    uint32_t revision;
    uint32_t last_request_id;
    uint8_t motor;
    uint8_t mode;
    uint8_t state;
    uint8_t flags;
    /* All seven fields are zero unless TARGET_VALID is set. */
    foc_impedance_target_t target;
    /* These four runtime values are zero unless ACTIVE is set. */
    float position_error_rad;
    float q_target_a;
    float torque_command_nm;
    float speed_rad_s;
} motor_impedance_status_t;

/* Command-task only; board owns the lock and all state/config validation.
 * SET applies all seven values atomically in STOPPED or RUNNING, never starts
 * outputs, and returns the resulting snapshot. STOP invalidates the target.
 * An identical retained request (including base revision) is idempotent;
 * reusing that ID with a different body is rejected. A lost reply must be
 * reconciled by GET rather than an automatic SET retry.
 * Return values are the MOTOR_JOB / MOTOR_CODE error codes (zero = success). */
uint8_t motor_board_impedance_set(uint32_t boot, uint32_t request,
                                  uint32_t revision, uint8_t motor,
                                  const foc_impedance_target_t *target,
                                  motor_impedance_status_t *status);
uint8_t motor_board_impedance_get(uint32_t boot, uint8_t motor,
                                  motor_impedance_status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_IMPEDANCE_H */
