#ifndef MOTOR_RUNTIME_GAINS_H
#define MOTOR_RUNTIME_GAINS_H

#include <stdint.h>
#include "motor_jobs.h"

/* FW 1.8, capability bit 11. Values are PID kp/ki/kd, LADRC b0/wc/wo,
 * or SMC kp/k_switch/phi. Algorithm is an expectation, never a selector. */
#define MOTOR_CAP_RUNTIME_GAINS (1UL << 11)
enum { MOTOR_GAIN_NONE, MOTOR_GAIN_QUEUED, MOTOR_GAIN_APPLIED,
       MOTOR_GAIN_REJECTED, MOTOR_GAIN_CANCELLED };
enum { MOTOR_GAIN_ACTIVE=1U, MOTOR_GAIN_UNCHANGED=2U,
       MOTOR_GAIN_CURRENT_MATCHES=4U };

/* Value-only snapshot. Serialize fields explicitly, never structure padding.
 * Wire STATUS56: six u32, eight u8, requested[3], current[3]. */
typedef struct {
    uint32_t boot_id, request_id, expected_revision, applied_revision;
    uint32_t current_revision, applied_sample_count;
    uint8_t motor, loop, current_algo, request_state;
    uint8_t reason, flags, requested_algo, reserved;
    float requested_values[3], current_values[3];
} motor_runtime_gains_status_t;

/* SET28: boot,request,revision u32; motor,loop,algo,reserved=0 u8; 3*f32.
 * Accepted != applied: poll GET10 (boot,request u32; motor,loop u8).
 * Request 0 reads latest; exact nonzero queries one retained receipt.
 * Latest accepted receipt per axis/loop survives STOP; no replay on duplicate.
 * GET remains available during faults. Values are RAM only until explicit SAVE. */
uint8_t motor_board_runtime_gains_set(uint32_t boot, uint32_t request,
    uint32_t revision, uint8_t motor, uint8_t loop, uint8_t algorithm,
    const float values[3], motor_runtime_gains_status_t *status);
uint8_t motor_board_runtime_gains_get(uint32_t boot, uint32_t request,
    uint8_t motor, uint8_t loop, motor_runtime_gains_status_t *status);

#endif
