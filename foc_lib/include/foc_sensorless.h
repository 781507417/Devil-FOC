#ifndef DEVIL_FOC_SENSORLESS_H
#define DEVIL_FOC_SENSORLESS_H
#include "foc_observer.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef enum { FOC_SENSORLESS_IDLE=0, FOC_SENSORLESS_CALIBRATE=1, FOC_SENSORLESS_ALIGN=2,
    FOC_SENSORLESS_IF=3, FOC_SENSORLESS_QUALIFY=4, FOC_SENSORLESS_BLEND=5,
    FOC_SENSORLESS_CLOSED=6, FOC_SENSORLESS_FAILED=7 } foc_sensorless_phase_t;
typedef enum { FOC_SENSORLESS_REASON_NONE=0, FOC_SENSORLESS_REASON_STOP=1,
    FOC_SENSORLESS_REASON_CONFIG=2, FOC_SENSORLESS_REASON_VOLTAGE=3,
    FOC_SENSORLESS_REASON_NUMERIC=4, FOC_SENSORLESS_REASON_TIMEOUT=5,
    FOC_SENSORLESS_REASON_BLEND=6, FOC_SENSORLESS_REASON_LOSS=7,
    FOC_SENSORLESS_REASON_ALIGNMENT=8, FOC_SENSORLESS_REASON_PROTECTION=9,
    /* 2026-11-26: timeout classification. A startup timeout aborts with
     * DIRECTION when the captured rotation sense opposed the request for
     * most of the run, SPEED when it matched but stayed below the minimum
     * observable speed, otherwise TIMEOUT. */
    FOC_SENSORLESS_REASON_DIRECTION=10, FOC_SENSORLESS_REASON_SPEED=11 } foc_sensorless_reason_t;
typedef struct {
    foc_sensorless_phase_t phase;
    foc_sensorless_reason_t reason;
    int8_t direction;
    /* elapsed_s excludes the CALIBRATE phase: calibration has its own bounded
     * sample budget, and the documented startup_timeout_s budget does not
     * include calibration time. */
    float elapsed_s, phase_time_s, qualified_s, loss_s, forced_angle_rad, forced_speed_rad_s;
    float control_angle_rad, d_target_a, q_target_a, relative_angle_rad;
    float align_current_sum_a;
    uint32_t align_current_samples;
    /* Dominant-cause accounting used to classify timeout failures. */
    float direction_fail_s, speed_fail_s;
    bool locked;
} foc_sensorless_t;
void foc_sensorless_begin(foc_sensorless_t *state, int8_t direction, bool calibrate);
void foc_sensorless_abort(foc_sensorless_t *state, foc_sensorless_reason_t reason);
void foc_sensorless_step(foc_sensorless_t *state, const foc_feedback_config_t *config,
                         const foc_observer_output_t *observer, float dt,
                         bool calibrated, bool voltage_valid, float saturation_ratio,
                         float bus_relative_step, float requested_current_a);
typedef struct {
    foc_feedback_source_t source;
    foc_observer_algorithm_t observer;
    foc_sensorless_phase_t phase;
    foc_sensorless_reason_t reason;
    uint32_t run_sequence;
    bool valid, locked, reference_valid, relative_position;
    int8_t direction;
    float angle_rad, speed_rad_s, bemf_v, flux_wb, phase_error_rad, residual_a;
    float applied_alpha_v, applied_beta_v, qualified_s, loss_s;
    float reference_angle_error_rad, reference_speed_error_rad_s;
} foc_feedback_status_t;
#ifdef __cplusplus
}
#endif
#endif
