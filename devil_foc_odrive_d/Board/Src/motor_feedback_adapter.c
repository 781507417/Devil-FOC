#include "motor_feedback_adapter.h"
#include <float.h>
#include <stddef.h>
#include <string.h>

/* Wire order is stable even if portable struct members are reordered. */
static const size_t FEEDBACK_OFFSETS[] = {
    offsetof(foc_feedback_config_t, resistance_ohm),
    offsetof(foc_feedback_config_t, inductance_h),
    offsetof(foc_feedback_config_t, flux_linkage_wb),
    offsetof(foc_feedback_config_t, smo_gain_v),
    offsetof(foc_feedback_config_t, smo_boundary_a),
    offsetof(foc_feedback_config_t, smo_filter_hz),
    offsetof(foc_feedback_config_t, flux_gain_per_s),
    offsetof(foc_feedback_config_t, pll_bandwidth_rad_s),
    offsetof(foc_feedback_config_t, pll_damping),
    offsetof(foc_feedback_config_t, align_current_a),
    offsetof(foc_feedback_config_t, align_time_s),
    offsetof(foc_feedback_config_t, align_voltage_v),
    offsetof(foc_feedback_config_t, if_current_a),
    offsetof(foc_feedback_config_t, acceleration_rad_s2),
    offsetof(foc_feedback_config_t, takeover_speed_rad_s),
    offsetof(foc_feedback_config_t, minimum_speed_rad_s),
    offsetof(foc_feedback_config_t, qualify_time_s),
    offsetof(foc_feedback_config_t, blend_time_s),
    offsetof(foc_feedback_config_t, startup_timeout_s),
    offsetof(foc_feedback_config_t, loss_time_s),
    offsetof(foc_feedback_config_t, minimum_bemf_v),
    offsetof(foc_feedback_config_t, maximum_phase_error_rad),
    offsetof(foc_feedback_config_t, maximum_relative_speed_error),
    offsetof(foc_feedback_config_t, maximum_residual_a),
    offsetof(foc_feedback_config_t, maximum_if_angle_error_rad),
    offsetof(foc_feedback_config_t, maximum_flux_relative_error),
    offsetof(foc_feedback_config_t, maximum_saturation_ratio),
    offsetof(foc_feedback_config_t, current_slew_a_s),
    offsetof(foc_feedback_config_t, angle_correction_rad_s),
    offsetof(foc_feedback_config_t, maximum_bus_relative_step)
};
typedef char feedback_field_count_matches[
    sizeof(FEEDBACK_OFFSETS)/sizeof(FEEDBACK_OFFSETS[0]) == MOTOR_FEEDBACK_FLOAT_COUNT ? 1 : -1];

static bool valid_values(const motor_feedback_config_t *config)
{
    unsigned i;
    if (config == NULL || config->source > MOTOR_FEEDBACK_SENSORLESS ||
        config->observer > MOTOR_FEEDBACK_FLUX_PLL) return false;
    for (i = 0U; i < MOTOR_FEEDBACK_FLOAT_COUNT; ++i)
        if (!(config->values[i] >= -FLT_MAX && config->values[i] <= FLT_MAX))
            return false;
    return true;
}

void motor_feedback_from_foc(const foc_feedback_config_t *config,
                             motor_feedback_config_t *out)
{
    unsigned i;
    out->source = (uint8_t)config->source;
    out->observer = (uint8_t)config->observer;
    for (i = 0U; i < MOTOR_FEEDBACK_FLOAT_COUNT; ++i)
        memcpy(&out->values[i], (const uint8_t *)config + FEEDBACK_OFFSETS[i], sizeof(float));
}

bool motor_feedback_to_foc(const motor_feedback_config_t *config,
                           foc_feedback_config_t *out)
{
    foc_feedback_config_t candidate;
    unsigned i;
    if (out == NULL || !valid_values(config)) return false;
    memset(&candidate, 0, sizeof(candidate));
    candidate.source = (foc_feedback_source_t)config->source;
    candidate.observer = (foc_observer_algorithm_t)config->observer;
    for (i = 0U; i < MOTOR_FEEDBACK_FLOAT_COUNT; ++i)
        memcpy((uint8_t *)&candidate + FEEDBACK_OFFSETS[i], &config->values[i], sizeof(float));
    *out = candidate;
    return true;
}

bool motor_feedback_decode_config(const uint8_t bytes[128],
                                  motor_feedback_config_t *out)
{
    motor_feedback_config_t candidate;
    unsigned i;
    if (bytes == NULL || out == NULL || bytes[0] != MOTOR_FEEDBACK_SCHEMA ||
        bytes[3] != 0U || bytes[4] != MOTOR_FEEDBACK_BLOCK_SIZE || bytes[5] != 0U ||
        bytes[6] != 0U || bytes[7] != 0U) return false;
    memset(&candidate, 0, sizeof(candidate));
    candidate.source = bytes[1];
    candidate.observer = bytes[2];
    for (i = 0U; i < MOTOR_FEEDBACK_FLOAT_COUNT; ++i)
    {
        const uint8_t *p = bytes + 8U + 4U * i;
        uint32_t bits = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                        ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        memcpy(&candidate.values[i], &bits, sizeof(float));
    }
    if (!valid_values(&candidate)) return false;
    *out = candidate;
    return true;
}
