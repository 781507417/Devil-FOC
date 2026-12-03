#ifndef USER_CODE_ENCODER_H
#define USER_CODE_ENCODER_H

#include "common.h"

typedef struct
{
    volatile uint32_t sequence;
    volatile float position;
    volatile float position_total;
    volatile float speed;
    volatile int32_t turns;

    float sample_period_s;
    float speed_filter_alpha;
    uint32_t valid_samples;
    uint32_t error_count;
    bool initialized;
} ENCODER_DATA;

typedef struct
{
    uint32_t sequence;
    float position;
    float position_total;
    float speed;
    int32_t turns;
} ENCODER_SNAPSHOT;

void encoder_init(ENCODER_DATA *encoder, float sample_period_s,
                  float speed_cutoff_hz);
bool encoder_update_angle(ENCODER_DATA *encoder, float angle_rad);
bool encoder_try_snapshot(const ENCODER_DATA *encoder,
                          ENCODER_SNAPSHOT *snapshot);
void encoder_note_error(ENCODER_DATA *encoder);

#endif /* USER_CODE_ENCODER_H */
