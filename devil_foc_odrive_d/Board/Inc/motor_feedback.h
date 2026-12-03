#ifndef MOTOR_FEEDBACK_H
#define MOTOR_FEEDBACK_H

#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Value-only board contract. Explicit codecs serialize these, never memcpy
 * the structures. All calls are command-task calls; board owns locking. */
#define MOTOR_FEEDBACK_SCHEMA 1U
#define MOTOR_FEEDBACK_BLOCK_SIZE 128U
#define MOTOR_FEEDBACK_FLOAT_COUNT 30U
#define MOTOR_FEEDBACK_PAGE_SIZE 96U
#define MOTOR_FEEDBACK_PAGE_COUNT 2U
#define MOTOR_FEEDBACK_TELEM_COUNT 10U
#define MOTOR_CAP_FEEDBACK_CONFIG (1UL << 5)
#define MOTOR_CAP_OBSERVER_SMO    (1UL << 6)
#define MOTOR_CAP_OBSERVER_FLUX   (1UL << 7)
#define MOTOR_CAP_SENSORLESS      (1UL << 8)

enum { MOTOR_FEEDBACK_ENCODER, MOTOR_FEEDBACK_SHADOW, MOTOR_FEEDBACK_SENSORLESS };
enum { MOTOR_FEEDBACK_SMO_PLL, MOTOR_FEEDBACK_FLUX_PLL };
/* FIELD value_bits is a raw u32 for SOURCE/OBSERVER; float bits otherwise.
 * Bitmap bit(field-1) records receipt, including unchanged FIELD writes. */
enum {
    MOTOR_FB_FIELD_SOURCE=1, MOTOR_FB_FIELD_OBSERVER,
    MOTOR_FB_FIELD_RS, MOTOR_FB_FIELD_LS, MOTOR_FB_FIELD_FLUX,
    MOTOR_FB_FIELD_SMO_GAIN, MOTOR_FB_FIELD_SMO_BOUNDARY, MOTOR_FB_FIELD_EMF_CUTOFF,
    MOTOR_FB_FIELD_FLUX_GAIN, MOTOR_FB_FIELD_PLL_BANDWIDTH, MOTOR_FB_FIELD_PLL_DAMPING,
    MOTOR_FB_FIELD_ALIGN_CURRENT, MOTOR_FB_FIELD_ALIGN_TIME, MOTOR_FB_FIELD_ALIGN_VOLTAGE,
    MOTOR_FB_FIELD_IF_CURRENT, MOTOR_FB_FIELD_IF_ACCEL, MOTOR_FB_FIELD_TAKEOVER_SPEED,
    MOTOR_FB_FIELD_MIN_SPEED, MOTOR_FB_FIELD_QUALIFY_TIME, MOTOR_FB_FIELD_BLEND_TIME,
    MOTOR_FB_FIELD_START_TIMEOUT, MOTOR_FB_FIELD_UNLOCK_TIME, MOTOR_FB_FIELD_MIN_EMF,
    MOTOR_FB_FIELD_PLL_PHASE_MAX, MOTOR_FB_FIELD_FREQ_ERROR_MAX, MOTOR_FB_FIELD_RESIDUAL_MAX,
    MOTOR_FB_FIELD_IF_ANGLE_MAX, MOTOR_FB_FIELD_FLUX_ERROR_MAX, MOTOR_FB_FIELD_SATURATION_MAX,
    MOTOR_FB_FIELD_Q_SLEW, MOTOR_FB_FIELD_ANGLE_SLEW, MOTOR_FB_FIELD_BUS_CHANGE_MAX
};
enum { MOTOR_FB_TXN_IDLE, MOTOR_FB_TXN_STAGING, MOTOR_FB_TXN_APPLIED,
       MOTOR_FB_TXN_UNCHANGED, MOTOR_FB_TXN_ABORTED, MOTOR_FB_TXN_EXPIRED,
       MOTOR_FB_TXN_REJECTED };
enum { MOTOR_FB_REASON_NONE, MOTOR_FB_REASON_BUSY, MOTOR_FB_REASON_VALUE,
       MOTOR_FB_REASON_SESSION, MOTOR_FB_REASON_REVISION, MOTOR_FB_REASON_TXN,
       MOTOR_FB_REASON_CRC, MOTOR_FB_REASON_CONFIG, MOTOR_FB_REASON_STOP,
       MOTOR_FB_REASON_EXPIRED, MOTOR_FB_REASON_MOTOR, MOTOR_FB_REASON_SCHEMA,
       MOTOR_FB_REASON_FIELD, MOTOR_FB_REASON_OP };
enum { MOTOR_FB_FINISH_ABORT, MOTOR_FB_FINISH_COMMIT };
enum { MOTOR_FB_PHASE_IDLE, MOTOR_FB_PHASE_CALIBRATE, MOTOR_FB_PHASE_ALIGN,
       MOTOR_FB_PHASE_IF_RAMP, MOTOR_FB_PHASE_QUALIFY, MOTOR_FB_PHASE_BLEND,
       MOTOR_FB_PHASE_CLOSED_LOOP, MOTOR_FB_PHASE_FAILED };
enum { MOTOR_FB_FAILURE_NONE, MOTOR_FB_FAILURE_STOP, MOTOR_FB_FAILURE_MODEL,
       MOTOR_FB_FAILURE_TIMEOUT, MOTOR_FB_FAILURE_HANDOVER, MOTOR_FB_FAILURE_UNLOCK,
       MOTOR_FB_FAILURE_TIMING, MOTOR_FB_FAILURE_INPUT, MOTOR_FB_FAILURE_NUMERIC,
       MOTOR_FB_FAILURE_DIRECTION, MOTOR_FB_FAILURE_SPEED, MOTOR_FB_FAILURE_PROTECTION };
#define MOTOR_FB_VALID_ESTIMATE  (1U << 0)
#define MOTOR_FB_VALID_LOCKED    (1U << 1)
#define MOTOR_FB_VALID_REFERENCE (1U << 2)
#define MOTOR_FB_VALID_COMPARE   (1U << 3)
#define MOTOR_FB_VALID_RELATIVE  (1U << 4)
#define MOTOR_FB_VALID_VOLTAGE   (1U << 5)
#define MOTOR_FB_ACTIVE          (1U << 6)
#define MOTOR_FB_CALIBRATED      (1U << 7)
#define MOTOR_FB_START_REVERSE   1U
#define MOTOR_FB_START_CALIBRATE 2U

typedef struct {
    uint8_t source, observer;
    /* index = FIELD id - MOTOR_FB_FIELD_RS; canonical block offset 8+4*index */
    float values[MOTOR_FEEDBACK_FLOAT_COUNT];
} motor_feedback_config_t;

typedef struct {
    uint32_t boot_id, txn_id, base_revision, current_revision, candidate_crc;
    uint64_t received_bitmap;
    uint8_t state, reason, motor, schema;
} motor_feedback_receipt_t;

typedef struct {
    uint32_t boot_id, revision;
    uint8_t motor, schema, page, pages, length;
    uint8_t data[MOTOR_FEEDBACK_PAGE_SIZE];
} motor_feedback_page_t;

typedef struct {
    /* estimate angle/speed, EMF, flux, PLL phase, residual, applied v-alpha/beta.
     * Each unavailable sample channel is quiet NaN, set by board at snapshot.
     * values[8]/[9] are the sensorless drive-frame control angle and the
     * shortest signed estimate-minus-control angle; NaN unless a sensorless
     * run is active. Unavailable voltage channels require output enabled. */
    float values[MOTOR_FEEDBACK_TELEM_COUNT];
} motor_feedback_telemetry_t;

typedef struct {
    uint32_t boot_id, revision, run_id;
    uint8_t motor, source, observer, phase, flags, reason, mode;
    uint8_t source_mask, observer_mask;
    uint32_t elapsed_ms, locked_ms;
    /* Same first eight channels as telemetry, followed by encoder reference
     * angle/speed, estimate-minus-reference angle/speed, relative mech angle.
     * All finite; flags determine validity. No absolute sensorless position.
     * values[13]/[14] are board-internal startup diagnostics (sensorless
     * control angle and estimate-minus-control angle); the 0x8C response
     * still serializes exactly the first thirteen floats. */
    float values[15];
} motor_feedback_status_t;

/* Return legacy protocol code (0 success); failed calls do not serialize output.
 * BEGIN copies current config, with nonzero txn id and boot/revision guards.
 * One staged transaction expires after 5 s without valid requests; STOP aborts.
 * Rejected COMMIT retains candidate/receipt for QUERY or correction. COMMIT is
 * never retried by host; QUERY resolves lost replies. No-op does not bump rev.
 * QUERY txn=0 reads latest without renewing transaction lease. */
uint8_t motor_board_feedback_status(uint32_t boot, uint8_t motor, motor_feedback_status_t *out);
bool motor_board_feedback_telemetry(uint8_t motor, motor_feedback_telemetry_t *out);
uint8_t motor_board_feedback_begin(uint32_t boot, uint32_t txn, uint32_t revision,
    uint8_t motor, uint8_t schema, motor_feedback_receipt_t *out);
uint8_t motor_board_feedback_field(uint32_t boot, uint32_t txn, uint16_t field,
    uint32_t value_bits, motor_feedback_receipt_t *out);
uint8_t motor_board_feedback_finish(uint32_t boot, uint32_t txn, uint8_t op,
    uint32_t crc, motor_feedback_receipt_t *out);
uint8_t motor_board_feedback_query(uint32_t boot, uint32_t txn, motor_feedback_receipt_t *out);
uint8_t motor_board_feedback_read(uint32_t boot, uint32_t revision, uint8_t motor,
    uint8_t page, motor_feedback_page_t *out);
/* Explicit one-shot actuation, mode 0 current or 2 speed; flags bits0..1 only.
 * Acceptance returns the same status response as a read, including run_id. */
uint8_t motor_board_sensorless_start(uint32_t boot, uint32_t revision, uint8_t motor,
    uint8_t mode, float target, uint8_t flags, motor_feedback_status_t *out);

/* Canonical128 block: [schema,source,observer,0,128,0,0,0] then30 LE f32.
 * CRC32/ISO-HDLC: reflected polynomial EDB88320, init/final xor FFFFFFFF. */
void motor_feedback_encode_config(const motor_feedback_config_t *config, uint8_t out[128]);
uint32_t motor_feedback_config_crc(const motor_feedback_config_t *config);

#ifdef __cplusplus
}
#endif
#endif
