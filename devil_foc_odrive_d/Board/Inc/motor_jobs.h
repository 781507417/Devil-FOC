#ifndef MOTOR_JOBS_H
#define MOTOR_JOBS_H

#include <stdbool.h>
#include <stdint.h>

/* Value-only snapshots; never send these padded structures on the wire.
 * Board owns one exclusive job. All public calls run in the command task;
 * service/ISR advancement is internal to motor_board.c. */
#define MOTOR_CONFIG_SCHEMA 3U
#define MOTOR_CONFIG_JOURNAL_SCHEMA 1U /* unchanged record envelope; payloads v1/v2 coexist */
#define MOTOR_JOB_CANDIDATES 13U
#define MOTOR_CAP_AUTOTUNE  (1UL << 0)
#define MOTOR_CAP_FLASH     (1UL << 1)
#define MOTOR_CAP_PROFILES  (1UL << 2)
#define MOTOR_CAP_CANCEL    (1UL << 3)
#define MOTOR_CAP_DEDUP     (1UL << 4)
#define MOTOR_CAP_IMPEDANCE (1UL << 9)
#define MOTOR_CAP_TRANSPORT_STATS (1UL << 10)

enum { MOTOR_JOB_NONE, MOTOR_JOB_TUNE, MOTOR_JOB_SAVE,
       MOTOR_JOB_LOAD, MOTOR_JOB_DEFAULTS };
enum { MOTOR_JOB_IDLE, MOTOR_JOB_RUNNING, MOTOR_JOB_CANCELLING,
       MOTOR_JOB_SUCCEEDED, MOTOR_JOB_FAILED, MOTOR_JOB_CANCELLED };
enum { MOTOR_STAGE_IDLE, MOTOR_STAGE_PRECHECK, MOTOR_STAGE_CALIBRATE,
       MOTOR_STAGE_IDENTIFY, MOTOR_STAGE_HOLD, MOTOR_STAGE_SCAN,
       MOTOR_STAGE_VERIFY, MOTOR_STAGE_COMMIT, MOTOR_STAGE_SAVE,
       MOTOR_STAGE_RESTORE };
enum { MOTOR_REASON_NONE, MOTOR_REASON_BUSY, MOTOR_REASON_VALUE,
       MOTOR_REASON_FEEDBACK, MOTOR_REASON_OVERCURRENT, MOTOR_REASON_SPEED,
       MOTOR_REASON_TRAVEL, MOTOR_REASON_TIMEOUT, MOTOR_REASON_NO_FOLLOW,
       MOTOR_REASON_ESTIMATE, MOTOR_REASON_SETTLE, MOTOR_REASON_CONVERGENCE,
       MOTOR_REASON_EDGE, MOTOR_REASON_VERIFY, MOTOR_REASON_CANCEL,
       MOTOR_REASON_HOST_TIMEOUT, MOTOR_REASON_REVISION, MOTOR_REASON_FLASH,
       MOTOR_REASON_RECOVERY, MOTOR_REASON_TOO_LATE, MOTOR_REASON_SESSION,
       MOTOR_REASON_EMPTY, MOTOR_REASON_CONFIG, MOTOR_REASON_DRIVER,
       MOTOR_REASON_BUS, MOTOR_REASON_ADC, MOTOR_REASON_NUMERIC,
       MOTOR_REASON_SAMPLES, MOTOR_REASON_RETURN };
enum { MOTOR_RESULT_RAM = 1U, MOTOR_RESULT_FLASH = 2U,
       MOTOR_RESULT_RESTORED = 4U, MOTOR_RESULT_VALID = 8U,
       MOTOR_RESULT_UNCHANGED = 16U };
/* Return codes extend the legacy protocol's NAK code space. */
enum { MOTOR_JOB_OK = 0, MOTOR_JOB_BUSY = 1, MOTOR_JOB_BAD_MOTOR = 2,
       MOTOR_JOB_BAD_COMMAND = 3, MOTOR_JOB_BAD_VALUE = 4,
       MOTOR_JOB_REVISION = 8, MOTOR_JOB_SESSION = 9,
       MOTOR_JOB_NOT_FOUND = 10, MOTOR_JOB_TOO_LATE = 11 };

typedef struct {
    uint32_t boot_id, request_id;
    uint8_t kind, motor, state, stage, reason;
    uint8_t candidate_index, candidate_total, progress;
    uint32_t elapsed_ms, ram_revision, result_flags;
} motor_job_status_t;

typedef struct {
    uint32_t boot_id, ram_revision, saved_revision, generation;
    uint16_t schema;
    uint8_t flags; /* bit0 dirty, bit1 saved_revision valid, bit2 saved record exists */
    uint8_t boot_load_result, last_save_result, busy;
} motor_config_status_t;

typedef struct {
    uint8_t old_pole_pairs, old_valid, pole_pairs, valid, candidate_count;
    int8_t old_direction, direction;
    float old_offset, offset, estimated_pole_pairs;
    float error_rms, speed_rms, current_rms, peak_current;
    uint32_t samples;
} motor_job_result_t;

typedef struct {
    uint8_t index, valid, reason;
    float offset, error_rms, speed_rms, current_rms, peak_current, saturation_ratio;
    uint32_t samples, elapsed_ms;
} motor_job_candidate_t;

uint32_t motor_board_boot_id(void);
uint32_t motor_board_capabilities(void);
uint8_t motor_board_job_start(uint32_t boot_id, uint32_t request_id,
    uint32_t expected_revision, uint8_t kind, uint8_t motor,
    uint8_t preset, uint8_t flags);
/* id=0 reads latest without renewing the tuning lease; exact id renews it. */
uint8_t motor_board_job_get(uint32_t boot_id, uint32_t request_id,
                            motor_job_status_t *status);
uint8_t motor_board_job_cancel(uint32_t boot_id, uint32_t request_id);
void motor_board_config_status(motor_config_status_t *status);
uint8_t motor_board_apply_algorithms(uint32_t boot_id, uint32_t expected_revision,
    uint8_t motor, uint8_t current, uint8_t speed, uint8_t position);
uint8_t motor_board_job_result(uint32_t boot_id, uint32_t request_id,
                              motor_job_result_t *result);
uint8_t motor_board_job_candidate(uint32_t boot_id, uint32_t request_id,
    uint8_t index, motor_job_candidate_t *candidate);
#endif
