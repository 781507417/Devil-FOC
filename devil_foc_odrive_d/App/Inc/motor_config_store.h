#ifndef MOTOR_CONFIG_STORE_H
#define MOTOR_CONFIG_STORE_H

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_CONFIG_STORE_SECTOR_SIZE 131072u
#define MOTOR_CONFIG_STORE_REGION_SIZE 262144u
#define MOTOR_CONFIG_STORE_SLOT_SIZE 1024u
#define MOTOR_CONFIG_STORE_MAX_PAYLOAD 960u

typedef struct {
    void *context;
    bool (*read)(void *context, uint32_t offset, void *data, uint32_t length);
    bool (*program_word)(void *context, uint32_t offset, uint32_t value);
    bool (*erase_sector)(void *context, uint32_t sector_index);
} motor_config_store_backend_t;

typedef struct {
    motor_config_store_backend_t backend;
    uint32_t schema;
    uint32_t board_signature;
    uint16_t axis_count;
} motor_config_store_t;

typedef bool (*motor_config_store_validator_t)(void *context,
    const uint8_t *payload, uint16_t length);

typedef enum {
    MOTOR_CONFIG_STORE_OK = 0,
    MOTOR_CONFIG_STORE_UNCHANGED,
    MOTOR_CONFIG_STORE_EMPTY,
    MOTOR_CONFIG_STORE_CORRUPT,
    MOTOR_CONFIG_STORE_INCOMPATIBLE,
    MOTOR_CONFIG_STORE_INVALID_PAYLOAD,
    MOTOR_CONFIG_STORE_IO_ERROR,
    MOTOR_CONFIG_STORE_INVALID_ARGUMENT,
    MOTOR_CONFIG_STORE_BUFFER_TOO_SMALL
} motor_config_store_result_t;

typedef struct {
    uint32_t generation;
    uint32_t record_offset;
    uint16_t payload_length;
    uint16_t valid_records;
    uint16_t corrupt_records;
    uint16_t incompatible_records;
    uint16_t rejected_records;
    uint16_t dirty_slots;
    bool has_record;
    bool fallback;
} motor_config_store_info_t;

/* Callbacks use offsets within the reserved 256 KiB, never MCU addresses.
 * erase_sector receives 0 or 1; program_word receives aligned LE word values.
 * A validator is required. All APIs are synchronous and require exclusive
 * backend access; the board must provide stopped-output Flash maintenance.
 * info is optional; length is required for load. Output payload/length remain
 * unchanged on failure, except BUFFER_TOO_SMALL reports the required length.
 * generation ordering assumes committed records span fewer than 2^31 saves.
 */
motor_config_store_result_t motor_config_store_load(
    const motor_config_store_t *store, uint8_t *payload, uint16_t capacity,
    uint16_t *length, motor_config_store_validator_t validator,
    void *validator_context, motor_config_store_info_t *info);

motor_config_store_result_t motor_config_store_save(
    const motor_config_store_t *store, const uint8_t *payload, uint16_t length,
    motor_config_store_validator_t validator, void *validator_context,
    motor_config_store_info_t *info);

#endif
