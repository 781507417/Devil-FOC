#ifndef DEVIL_FOC_OBSERVER_H
#define DEVIL_FOC_OBSERVER_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef enum { FOC_FEEDBACK_ENCODER=0, FOC_FEEDBACK_ENCODER_WITH_OBSERVER=1, FOC_FEEDBACK_SENSORLESS=2 } foc_feedback_source_t;
typedef enum { FOC_OBSERVER_SMO_PLL=0, FOC_OBSERVER_FLUX_PLL=1 } foc_observer_algorithm_t;
/* Wire format is explicit: 8-byte header followed by these 30 floats in order.
 * Never memcpy this C object onto the wire. Rs/Ls are per-phase quantities. */
typedef struct {
    foc_feedback_source_t source;
    foc_observer_algorithm_t observer;
    float resistance_ohm, inductance_h, flux_linkage_wb;
    float smo_gain_v, smo_boundary_a, smo_filter_hz;
    float flux_gain_per_s, pll_bandwidth_rad_s, pll_damping;
    float align_current_a, align_time_s, align_voltage_v;
    float if_current_a, acceleration_rad_s2, takeover_speed_rad_s, minimum_speed_rad_s;
    float qualify_time_s, blend_time_s, startup_timeout_s, loss_time_s;
    float minimum_bemf_v, maximum_phase_error_rad, maximum_relative_speed_error, maximum_residual_a;
    float maximum_if_angle_error_rad, maximum_flux_relative_error, maximum_saturation_ratio;
    float current_slew_a_s, angle_correction_rad_s, maximum_bus_relative_step;
} foc_feedback_config_t;
typedef enum { FOC_VOLTAGE_INVALID=0, FOC_VOLTAGE_WARMUP=1, FOC_VOLTAGE_VALID=2 } foc_voltage_state_t;
typedef struct {
    float alpha_v, beta_v;
    uint32_t epoch;
    foc_voltage_state_t state;
    bool saturated; /* Final hardware clipping in either half of this interval. */
} foc_applied_voltage_t;
typedef struct {
    float angle_rad, speed_rad_s, bemf_v, flux_wb, phase_error_rad, phase_dot, residual_a;
    bool valid, direction_valid, numeric_fault;
    int8_t direction;
} foc_observer_output_t;
typedef struct {
    foc_feedback_config_t config;
    foc_observer_output_t output;
    float dt, rl_decay, rl_input, filter_alpha, pll_kp, pll_ki;
    float current_alpha, current_beta, emf_alpha, emf_beta, flux_alpha, flux_beta;
    float injection_alpha, injection_beta;
    float previous_i_alpha, previous_i_beta, previous_emf_alpha, previous_emf_beta;
    float previous_vector_alpha, previous_vector_beta, direction_time, direction_motion;
    float direction_absolute_motion;
    float valid_time, residual_filtered;
    bool initialized, have_previous, have_vector, seeded;
    int8_t expected_direction;
    void (*sincos)(float angle_rad, float *sine, float *cosine);
} foc_observer_t;
void foc_feedback_default_config(foc_feedback_config_t *config);
bool foc_feedback_config_valid(const foc_feedback_config_t *config, float dt, uint8_t pole_pairs,
                              float current_limit, float voltage_limit, float mechanical_speed_limit);
bool foc_observer_init(foc_observer_t *observer, const foc_feedback_config_t *config, float dt,
                       int8_t expected_direction, float initial_angle_rad);
/* Voltage is the average over the interval ending at this current sample. */
void foc_observer_step(foc_observer_t *observer, float alpha_a, float beta_a,
                       const foc_applied_voltage_t *voltage);
#ifdef __cplusplus
}
#endif
#endif
