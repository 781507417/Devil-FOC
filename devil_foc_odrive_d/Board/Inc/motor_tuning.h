#ifndef MOTOR_TUNING_H
#define MOTOR_TUNING_H

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_TUNING_CANDIDATES 13U

typedef enum {
    MOTOR_TUNING_IDLE, MOTOR_TUNING_RUNNING, MOTOR_TUNING_COMMIT_READY,
    MOTOR_TUNING_FAILED, MOTOR_TUNING_CANCELLED
} motor_tuning_state_t;
typedef enum {
    MOTOR_TUNING_PRECHECK, MOTOR_TUNING_IDENTIFY, MOTOR_TUNING_OFFSET_HOLD,
    MOTOR_TUNING_FINE_SCAN, MOTOR_TUNING_VERIFY, MOTOR_TUNING_DONE
} motor_tuning_phase_t;
typedef enum {
    MOTOR_TUNING_OK, MOTOR_TUNING_PRECONDITION, MOTOR_TUNING_STALE,
    MOTOR_TUNING_HARDWARE_FAULT, MOTOR_TUNING_OVERCURRENT,
    MOTOR_TUNING_OVERSPEED, MOTOR_TUNING_TRAVEL, MOTOR_TUNING_TIMEOUT,
    MOTOR_TUNING_NO_FOLLOW, MOTOR_TUNING_UNCERTAIN_PP,
    MOTOR_TUNING_OFFSET_UNSTABLE, MOTOR_TUNING_SAMPLES,
    MOTOR_TUNING_NO_CANDIDATE, MOTOR_TUNING_RETURN_FAILED,
    MOTOR_TUNING_RANGE, MOTOR_TUNING_VERIFY_FAILED,
    MOTOR_TUNING_USER_CANCEL, MOTOR_TUNING_HOST_TIMEOUT
} motor_tuning_reason_t;
typedef enum {
    MOTOR_TUNING_DISABLED, MOTOR_TUNING_OPEN_D, MOTOR_TUNING_CLOSED_POSITION
} motor_tuning_mode_t;

typedef struct {
    uint8_t motor; /* Version 1 supports M0 only. */
    bool identify_only; /* Legacy identify stops after integer-PP offset hold. */
    uint8_t original_pole_pairs;
    int8_t original_direction;
    float original_offset_rad;
    bool original_offset_valid;
    float align_current_a, align_voltage_v;
    float current_limit_a, current_trip_a, speed_limit_rad_s;
    float bus_min_v, bus_max_v, modulation_voltage_v;
    uint32_t encoder_timeout_us; /* Effective maximum is min(this, 10000). */
} motor_tuning_config_t;

typedef struct {
    uint32_t now_us; /* Monotonic device time; unsigned wrap is supported. */
    float dt_s;
    uint32_t encoder_sample_us;
    bool encoder_fresh; /* true only for a newly acquired sample, timestamp also deduplicated */
    float raw_angle_rad, raw_speed_rad_s; /* BEFORE encoder_direction correction */
    float phase_current_a[3], bus_voltage_v;
    bool adc_valid; /* Board has already checked ADC/bus sample age. */
    bool fault, host_lease_ok;
    bool tracking_valid, saturated; /* Closed loop validity and modulation saturation. */
} motor_tuning_input_t;

typedef struct {
    motor_tuning_mode_t mode;
    float d_angle_rad, d_voltage_v;
    /* FOC position coordinates: wrap(direction * raw encoder angle). */
    float position_target_rad;
    uint8_t pole_pairs;
    int8_t direction;
    float offset_rad, current_limit_a, speed_limit_rad_s;
    /* One-step pulse. Board disables output, installs temporary parameters and
       resets its existing controller before honoring a new closed-loop command. */
    bool reset_controller;
} motor_tuning_output_t;

typedef struct {
    float error_rms_rad, speed_rms_rad_s, current_rms_a, peak_current_a;
    float saturation_ratio, elapsed_s;
    uint32_t steady_samples, current_samples;
} motor_tuning_metrics_t;
typedef struct {
    float offset_rad, delta_rad;
    bool valid;
    motor_tuning_metrics_t positive, negative;
    motor_tuning_metrics_t positive_return, negative_return;
} motor_tuning_candidate_t;
typedef struct {
    uint8_t pole_pairs, best_index;
    int8_t direction;
    float identified_offset_rad, best_offset_rad, anchor_rad;
    float estimated_pole_pairs;
    motor_tuning_candidate_t candidates[MOTOR_TUNING_CANDIDATES];
    motor_tuning_candidate_t verification;
} motor_tuning_result_t;
typedef struct {
    motor_tuning_state_t state;
    motor_tuning_phase_t phase, failed_phase;
    motor_tuning_reason_t reason;
    uint8_t candidate, segment;
    uint32_t elapsed_ms;
    /* Completed work, 0..95. Only the board's committed job may publish100.
       Fail/cancel retains the last progress; it never implies completion. */
    uint8_t progress_pct;
} motor_tuning_status_t;

/* Explicit storage, no allocator or HAL. Members after result are implementation
   state; callers must use start/step/cancel, never advance stages themselves. */
typedef struct {
    motor_tuning_config_t config;
    motor_tuning_output_t output;
    motor_tuning_result_t result;
    motor_tuning_status_t status;
    uint32_t start_us, phase_us, segment_us, last_us, encoder_us;
    uint32_t measure_first_us, measure_last_us, measure_samples;
    uint32_t hold_us, hold_samples, stable_us, stable_samples;
    uint32_t segment_samples, saturation_samples;
    float previous_raw, signed_travel, absolute_travel, total_travel, scan_travel;
    /* Downsample travel by elapsed time, not encoder event count. At slow
       feedback rates a fresh sample is already sufficiently separated.
       Identification has its own reference so distance/time endpoints match. */
    float travel_ref_raw, measure_ref_raw;
    uint32_t travel_ref_us;
    float hold_reference, hold_min, hold_max, hold_sin, hold_cos;
    float stable_error_sq, stable_speed_sq, segment_current_sq, segment_peak;
    bool have_encoder, have_measurement, hold_active, stable_active;
    bool candidate_failed, switch_pending;
} motor_tuning_t;

bool motor_tuning_start(motor_tuning_t *engine, const motor_tuning_config_t *config,
                        const motor_tuning_input_t *initial);
void motor_tuning_step(motor_tuning_t *engine, const motor_tuning_input_t *input);
void motor_tuning_cancel(motor_tuning_t *engine, motor_tuning_reason_t reason);
const motor_tuning_output_t *motor_tuning_get_output(const motor_tuning_t *engine);
const motor_tuning_status_t *motor_tuning_get_status(const motor_tuning_t *engine);
const motor_tuning_result_t *motor_tuning_get_result(const motor_tuning_t *engine);

#endif
