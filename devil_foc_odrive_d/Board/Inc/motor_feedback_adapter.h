#ifndef MOTOR_FEEDBACK_ADAPTER_H
#define MOTOR_FEEDBACK_ADAPTER_H
#include "motor_feedback.h"
#include "foc_observer.h"
#ifdef __cplusplus
extern "C" {
#endif

/* Explicit field mapping between wire values and portable named config.
 * Conversion validates enums and finite float scalars only; the caller must
 * validate the entire candidate against dt/limits before enabling/applying it.
 * Zero model values are allowed here to support encoder-only migration/staging.
 * Boolean failures leave the destination unchanged. */
void motor_feedback_from_foc(const foc_feedback_config_t *config,
                             motor_feedback_config_t *out);
bool motor_feedback_to_foc(const motor_feedback_config_t *config,
                           foc_feedback_config_t *out);
/* Caller guarantees a complete128-byte input. Verifies canonical header,
 * length/reserved, enums and finite scalars before publishing output. */
bool motor_feedback_decode_config(const uint8_t bytes[128],
                                  motor_feedback_config_t *out);
#ifdef __cplusplus
}
#endif
#endif
