#include "encoder.h"

#include <math.h>
#include <string.h>

static float wrap_0_to_2pi(float angle)
{
    angle = fmodf(angle, USER_CODE_TWO_PI);
    if (angle < 0.0f)
    {
        angle += USER_CODE_TWO_PI;
    }
    return angle;
}

void encoder_init(ENCODER_DATA *encoder, float sample_period_s,
                  float speed_cutoff_hz)
{
    float rc;

    if (encoder == NULL)
    {
        return;
    }

    memset(encoder, 0, sizeof(*encoder));
    encoder->sample_period_s = sample_period_s;

    if ((sample_period_s > 0.0f) && (speed_cutoff_hz > 0.0f))
    {
        rc = 1.0f / (USER_CODE_TWO_PI * speed_cutoff_hz);
        encoder->speed_filter_alpha = sample_period_s / (rc + sample_period_s);
    }
    else
    {
        encoder->speed_filter_alpha = 1.0f;
    }
}

bool encoder_update_angle(ENCODER_DATA *encoder, float angle_rad)
{
    float delta;
    float total;
    float filtered_speed;
    int32_t turns;

    if ((encoder == NULL) || !isfinite(angle_rad) ||
        (encoder->sample_period_s <= 0.0f))
    {
        encoder_note_error(encoder);
        return false;
    }

    angle_rad = wrap_0_to_2pi(angle_rad);
    if (!encoder->initialized)
    {
        encoder->sequence++;
        __DMB();
        encoder->position = angle_rad;
        encoder->position_total = angle_rad;
        encoder->speed = 0.0f;
        encoder->turns = 0;
        encoder->initialized = true;
        encoder->valid_samples = 1U;
        __DMB();
        encoder->sequence++;
        return true;
    }

    delta = angle_rad - encoder->position;
    turns = encoder->turns;
    /* 单次跳变超过 pi 视为跨过 0/2*pi 边界，修正增量并累计机械圈数。 */
    if (delta > USER_CODE_PI)
    {
        delta -= USER_CODE_TWO_PI;
        turns--;
    }
    else if (delta < -USER_CODE_PI)
    {
        delta += USER_CODE_TWO_PI;
        turns++;
    }

    total = encoder->position_total + delta;
    filtered_speed = encoder->speed + encoder->speed_filter_alpha *
                     ((delta / encoder->sample_period_s) - encoder->speed);

    /* 顺序锁：写入前后序列号各加 1，写入期间为奇数、稳定数据为偶数；
     * 20 kHz ISR 比较读前/读后序列号，避免使用到只更新了一半的位置和速度。 */
    encoder->sequence++;
    __DMB();
    encoder->position = angle_rad;
    encoder->position_total = total;
    encoder->speed = filtered_speed;
    encoder->turns = turns;
    encoder->valid_samples++;
    __DMB();
    encoder->sequence++;
    return true;
}

bool encoder_try_snapshot(const ENCODER_DATA *encoder,
                          ENCODER_SNAPSHOT *snapshot)
{
    uint32_t sequence_before;
    uint32_t sequence_after;

    if ((encoder == NULL) || (snapshot == NULL) || !encoder->initialized)
    {
        return false;
    }

    sequence_before = encoder->sequence;
    if ((sequence_before & 1U) != 0U)
    {
        return false;
    }

    __DMB();
    snapshot->position = encoder->position;
    snapshot->position_total = encoder->position_total;
    snapshot->speed = encoder->speed;
    snapshot->turns = encoder->turns;
    __DMB();

    sequence_after = encoder->sequence;
    if ((sequence_before != sequence_after) || ((sequence_after & 1U) != 0U))
    {
        return false;
    }

    snapshot->sequence = sequence_after;
    return true;
}

void encoder_note_error(ENCODER_DATA *encoder)
{
    if (encoder != NULL)
    {
        encoder->error_count++;
    }
}
