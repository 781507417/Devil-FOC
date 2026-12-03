/*
 * motor_protocol.c —— 二进制协议：命令分发、响应构造与遥测打包。
 *
 * 数据与逻辑分离：
 *   - 帧格式/命令码/参数 ID 等数据定义在 motor_protocol.h；
 *   - 本文件顶部集中三张数据表（遥测通道映射、STATUS 字段序、命令分发），
 *     新增命令/通道只需加表行，下方通用逻辑自动生效；
 *   - 载荷用游标构建器（b_u8/b_u16/b_u32/b_f32）顺序写入，无魔法偏移。
 *
 * 帧格式 (见 motor_protocol.h):
 *   AA 55 | seq | cmd | len | payload | CRC16-LE
 *   CRC-XMODEM 只覆盖 cmd+len+payload，不覆盖 seq。
 *
 * 响应规则:
 *   - 请求型响应 (INFO/STATUS/PARAM/DIAG) 的帧头回显请求 seq；
 *   - ACK/NAK 载荷为 [请求seq, 错误码]，NAK 错误码见 motor_protocol.h；
 *   - 异步遥测帧头 seq 恒为 0（与请求区分，不做请求关联）。
 *
 * 线程模型：本文件只在约 1kHz 命令任务执行，通过板级接口访问共享状态。
 * 旧动作/目标经邮箱交给 ISR；参数、完整阻抗命令和快照由板级同步加锁。
 */
#include "motor_protocol.h"

#include "motor_app.h"
#include "motor_board.h"
#include "motor_jobs.h"
#include "motor_feedback.h"
#include "motor_impedance.h"
#include "motor_current_impedance.h"
#include "motor_runtime_gains.h"
#include "motor_transport.h"
#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/* 每轴一路遥测: 通道掩码 + 分频 + 发送计数 + 滚动序号。 */
typedef struct {
    uint32_t mask;
    uint8_t divider;
    uint32_t last_tick;
    uint16_t sequence;
} telemetry_channel_t;

static telemetry_channel_t telemetry[BOARD_MOTOR_COUNT];
/* 单线程构建草稿区；只有应用任务访问。 */
static uint8_t tx_frame[7U + MOTOR_PROTO_MAX_TX_PAYLOAD];

/* =====================================================================
 * 数据表
 * ===================================================================== */

/* 遥测通道 -> foc_telemetry_t 成员。掩码位序（bit0 向上）决定载荷中
 * float 的出现顺序；poll() 按本表顺序序列化。新增通道 = 加一行。 */
typedef struct {
    uint32_t bit;
    size_t   offset;
} telemetry_map_t;

static const telemetry_map_t TELEMETRY_MAP[] = {
    {MOTOR_TELEM_IQ_A,           offsetof(foc_telemetry_t, q_current_a)},
    {MOTOR_TELEM_ID_A,           offsetof(foc_telemetry_t, d_current_a)},
    {MOTOR_TELEM_IQ_TARGET_A,    offsetof(foc_telemetry_t, q_target_a)},
    {MOTOR_TELEM_SPEED_RAD_S,    offsetof(foc_telemetry_t, mechanical_speed_rad_s)},
    {MOTOR_TELEM_ANGLE_MECH_RAD, offsetof(foc_telemetry_t, mechanical_angle_rad)},
    {MOTOR_TELEM_ANGLE_ELEC_RAD, offsetof(foc_telemetry_t, electrical_angle_rad)},
    {MOTOR_TELEM_VBUS_V,         offsetof(foc_telemetry_t, bus_voltage_v)},
    {MOTOR_TELEM_TORQUE_NM,      offsetof(foc_telemetry_t, torque_nm)},
    {MOTOR_TELEM_IA_A,           offsetof(foc_telemetry_t, phase_a_a)},
    {MOTOR_TELEM_IB_A,           offsetof(foc_telemetry_t, phase_b_a)},
    {MOTOR_TELEM_IC_A,           offsetof(foc_telemetry_t, phase_c_a)},
    {MOTOR_TELEM_VD_V,           offsetof(foc_telemetry_t, d_voltage_v)},
    {MOTOR_TELEM_VQ_V,           offsetof(foc_telemetry_t, q_voltage_v)},
    {MOTOR_TELEM_DUTY_A,         offsetof(foc_telemetry_t, duty_a)},
    {MOTOR_TELEM_DUTY_B,         offsetof(foc_telemetry_t, duty_b)},
    {MOTOR_TELEM_DUTY_C,         offsetof(foc_telemetry_t, duty_c)},
    {MOTOR_TELEM_POS_TARGET_RAD, offsetof(foc_telemetry_t, position_target_rad)},
    {MOTOR_TELEM_POS_ERROR_RAD,  offsetof(foc_telemetry_t, position_error_rad)},
};

#define TELEMETRY_MAP_LEN (sizeof(TELEMETRY_MAP) / sizeof(TELEMETRY_MAP[0]))

/* STATUS 的 18 个 float 线协议顺序（与上位机 STATUS_FLOAT_KEYS 一致）。
 * 表中 offsetof 跟随 C 字段位置，但行序属于协议，调整结构体时不要重排行序。 */
static const size_t STATUS_FLOAT_OFFSETS[] = {
    offsetof(foc_telemetry_t, phase_a_a),
    offsetof(foc_telemetry_t, phase_b_a),
    offsetof(foc_telemetry_t, phase_c_a),
    offsetof(foc_telemetry_t, d_current_a),
    offsetof(foc_telemetry_t, q_current_a),
    offsetof(foc_telemetry_t, q_target_a),
    offsetof(foc_telemetry_t, d_voltage_v),
    offsetof(foc_telemetry_t, q_voltage_v),
    offsetof(foc_telemetry_t, bus_voltage_v),
    offsetof(foc_telemetry_t, mechanical_angle_rad),
    offsetof(foc_telemetry_t, mechanical_speed_rad_s),
    offsetof(foc_telemetry_t, position_target_rad),
    offsetof(foc_telemetry_t, position_error_rad),
    offsetof(foc_telemetry_t, electrical_angle_rad),
    offsetof(foc_telemetry_t, torque_nm),
    offsetof(foc_telemetry_t, duty_a),
    offsetof(foc_telemetry_t, duty_b),
    offsetof(foc_telemetry_t, duty_c),
};

#define STATUS_FLOAT_COUNT \
    (sizeof(STATUS_FLOAT_OFFSETS) / sizeof(STATUS_FLOAT_OFFSETS[0]))

/* 命令分发表：码值 + 期望载荷长度 + 处理器。新增命令 = 加一行 +
 * 写一个处理器；长度校验由 process() 统一完成。 */
typedef void (*command_handler_t)(uint8_t seq, const uint8_t *payload);

typedef struct {
    uint8_t           command;
    uint8_t           length;
    command_handler_t handler;
} command_entry_t;

static void handle_ping(uint8_t seq, const uint8_t *payload);
static void handle_get_status(uint8_t seq, const uint8_t *payload);
static void handle_motor_action(uint8_t seq, const uint8_t *payload);
static void handle_set_target(uint8_t seq, const uint8_t *payload);
static void handle_telem_config(uint8_t seq, const uint8_t *payload);
static void handle_param_get(uint8_t seq, const uint8_t *payload);
static void handle_param_set(uint8_t seq, const uint8_t *payload);
static void handle_get_diag(uint8_t seq, const uint8_t *payload);
static void handle_get_caps(uint8_t seq, const uint8_t *payload);
static void handle_autotune_start(uint8_t seq, const uint8_t *payload);
static void handle_get_job(uint8_t seq, const uint8_t *payload);
static void handle_cancel_job(uint8_t seq, const uint8_t *payload);
static void handle_get_job_result(uint8_t seq, const uint8_t *payload);
static void handle_get_config_status(uint8_t seq, const uint8_t *payload);
static void handle_config_save(uint8_t seq, const uint8_t *payload);
static void handle_config_load(uint8_t seq, const uint8_t *payload);
static void handle_config_defaults(uint8_t seq, const uint8_t *payload);
static void handle_apply_algorithms(uint8_t seq, const uint8_t *payload);
static void handle_feedback_status(uint8_t seq, const uint8_t *payload);
static void handle_feedback_begin(uint8_t seq, const uint8_t *payload);
static void handle_feedback_field(uint8_t seq, const uint8_t *payload);
static void handle_feedback_finish(uint8_t seq, const uint8_t *payload);
static void handle_feedback_query(uint8_t seq, const uint8_t *payload);
static void handle_feedback_read(uint8_t seq, const uint8_t *payload);
static void handle_sensorless_start(uint8_t seq, const uint8_t *payload);
static void handle_electrical_start(uint8_t seq, const uint8_t *payload);
static void handle_electrical_status(uint8_t seq, const uint8_t *payload);
static void handle_impedance_set(uint8_t seq, const uint8_t *payload);
static void handle_impedance_get(uint8_t seq, const uint8_t *payload);
static void handle_current_impedance_set(uint8_t seq, const uint8_t *payload);
static void handle_current_impedance_get(uint8_t seq, const uint8_t *payload);
static void handle_runtime_gains_set(uint8_t seq, const uint8_t *payload);
static void handle_runtime_gains_get(uint8_t seq, const uint8_t *payload);
static void handle_transport_stats(uint8_t seq, const uint8_t *payload);

static const command_entry_t COMMAND_TABLE[] = {
    {MOTOR_CMD_PING,         0U, handle_ping},
    {MOTOR_CMD_GET_STATUS,   1U, handle_get_status},
    {MOTOR_CMD_MOTOR_ACTION, 2U, handle_motor_action},
    {MOTOR_CMD_SET_TARGET,   6U, handle_set_target},
    {MOTOR_CMD_TELEM_CONFIG, 6U, handle_telem_config},
    {MOTOR_CMD_PARAM_GET,    3U, handle_param_get},
    {MOTOR_CMD_PARAM_SET,    7U, handle_param_set},
    {MOTOR_CMD_GET_DIAG,     1U, handle_get_diag},
    {MOTOR_CMD_GET_CAPS,          0U, handle_get_caps},
    {MOTOR_CMD_AUTOTUNE_START,   15U, handle_autotune_start},
    {MOTOR_CMD_GET_JOB,           8U, handle_get_job},
    {MOTOR_CMD_CANCEL_JOB,        8U, handle_cancel_job},
    {MOTOR_CMD_GET_JOB_RESULT,    9U, handle_get_job_result},
    {MOTOR_CMD_GET_CONFIG_STATUS, 0U, handle_get_config_status},
    {MOTOR_CMD_CONFIG_SAVE,      12U, handle_config_save},
    {MOTOR_CMD_CONFIG_LOAD,      12U, handle_config_load},
    {MOTOR_CMD_CONFIG_DEFAULTS,  12U, handle_config_defaults},
    {MOTOR_CMD_APPLY_ALGORITHMS, 12U, handle_apply_algorithms},
    {MOTOR_CMD_FEEDBACK_STATUS, 5U, handle_feedback_status},
    {MOTOR_CMD_FEEDBACK_CFG_BEGIN, 14U, handle_feedback_begin},
    {MOTOR_CMD_FEEDBACK_CFG_FIELD, 14U, handle_feedback_field},
    {MOTOR_CMD_FEEDBACK_CFG_FINISH, 13U, handle_feedback_finish},
    {MOTOR_CMD_FEEDBACK_CFG_QUERY, 8U, handle_feedback_query},
    {MOTOR_CMD_FEEDBACK_CFG_READ, 10U, handle_feedback_read},
    {MOTOR_CMD_SENSORLESS_START, 15U, handle_sensorless_start},
    {MOTOR_CMD_ELECTRICAL_START, 14U, handle_electrical_start},
    {MOTOR_CMD_ELECTRICAL_STATUS, 4U, handle_electrical_status},
    {MOTOR_CMD_IMPEDANCE_SET, 41U, handle_impedance_set},
    {MOTOR_CMD_IMPEDANCE_GET, 5U, handle_impedance_get},
    {MOTOR_CMD_CURRENT_IMPEDANCE_SET, 41U, handle_current_impedance_set},
    {MOTOR_CMD_CURRENT_IMPEDANCE_GET, 5U, handle_current_impedance_get},
    {MOTOR_CMD_GET_TRANSPORT_STATS, 4U, handle_transport_stats},
    {MOTOR_CMD_RUNTIME_GAINS_SET, 28U, handle_runtime_gains_set},
    {MOTOR_CMD_RUNTIME_GAINS_GET, 10U, handle_runtime_gains_get},
};

#define COMMAND_TABLE_LEN (sizeof(COMMAND_TABLE) / sizeof(COMMAND_TABLE[0]))

/* =====================================================================
 * 帧与载荷编码原语（逻辑）
 * ===================================================================== */

uint16_t motor_protocol_crc(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0U;
    uint32_t i;
    uint8_t bit;

    for (i = 0U; i < length; ++i)
    {
        crc = (uint16_t)(crc ^ ((uint16_t)data[i] << 8));
        for (bit = 0U; bit < 8U; ++bit)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static uint16_t get_u16(const uint8_t *src)
{
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

static uint32_t get_u32(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
}

static float get_f32(const uint8_t *src)
{
    uint32_t bits = get_u32(src);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/* 游标构建器：按字段声明顺序追加，免除手工偏移。 */
typedef struct {
    uint8_t *buf;
    uint8_t  len;
} builder_t;

static void b_u8(builder_t *b, uint8_t value)
{
    b->buf[b->len++] = value;
}

static void b_u16(builder_t *b, uint16_t value)
{
    b->buf[b->len++] = (uint8_t)(value & 0xFFU);
    b->buf[b->len++] = (uint8_t)(value >> 8);
}

static void b_u32(builder_t *b, uint32_t value)
{
    b->buf[b->len++] = (uint8_t)(value & 0xFFU);
    b->buf[b->len++] = (uint8_t)((value >> 8) & 0xFFU);
    b->buf[b->len++] = (uint8_t)((value >> 16) & 0xFFU);
    b->buf[b->len++] = (uint8_t)((value >> 24) & 0xFFU);
}

static void b_f32(builder_t *b, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    b_u32(b, bits);
}

static bool send_frame(uint8_t seq, uint8_t cmd, const uint8_t *payload, uint8_t length)
{
    uint16_t crc;

    if (length > MOTOR_PROTO_MAX_TX_PAYLOAD)
    {
        return false;
    }
    tx_frame[0] = MOTOR_PROTO_SOF0;
    tx_frame[1] = MOTOR_PROTO_SOF1;
    tx_frame[2] = seq;
    tx_frame[3] = cmd;
    tx_frame[4] = length;
    if (length != 0U)
    {
        memcpy(&tx_frame[5], payload, length);
    }
    crc = motor_protocol_crc(&tx_frame[3], (uint32_t)length + 2U);
    tx_frame[5U + length] = (uint8_t)(crc & 0xFFU);
    tx_frame[6U + length] = (uint8_t)(crc >> 8);
    return motor_app_send_raw(tx_frame, (uint16_t)(length + 7U));
}

static void reply_code(uint8_t seq, uint8_t rsp, uint8_t code)
{
    uint8_t payload[2];

    payload[0] = seq;
    payload[1] = code;
    (void)send_frame(seq, rsp, payload, sizeof(payload));
}

/* =====================================================================
 * 响应构造（逻辑）
 * ===================================================================== */

static void handle_ping(uint8_t seq, const uint8_t *payload)
{
    uint8_t payload_out[5];
    builder_t b = {payload_out, 0U};

    (void)payload;
    b_u8(&b, MOTOR_PROTO_VERSION);
    b_u8(&b, BOARD_MOTOR_COUNT);
    b_u8(&b, MOTOR_PROTO_FW_MAJOR);
    b_u8(&b, MOTOR_PROTO_FW_MINOR);
    b_u8(&b, MOTOR_PROTO_FW_PATCH);
    (void)send_frame(seq, MOTOR_RSP_INFO, payload_out, b.len);
}

/* 固定 88 字节载荷；公开布局见 motor_protocol.h，浮点顺序由上表决定。 */
static void handle_get_status(uint8_t seq, const uint8_t *payload)
{
    uint8_t motor = payload[0];
    motor_status_t status;
    const foc_telemetry_t *t;
    uint8_t payload_out[12U + 72U + 4U];
    builder_t b = {payload_out, 0U};
    uint8_t flags;
    size_t i;

    if (motor >= BOARD_MOTOR_COUNT)
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_MOTOR);
        return;
    }
    if (!motor_board_status(motor, &status))
    {
        return;
    }
    t = &status.telemetry;
    flags = 0U;
    if (status.calibrated) flags |= 1U;
    if (status.aligned) flags |= 2U;
    if (status.last_command_ok) flags |= 4U;
    b_u8(&b, motor);
    b_u8(&b, (uint8_t)status.state);
    b_u8(&b, (uint8_t)status.mode);
    b_u32(&b, status.faults);
    b_u8(&b, flags);
    b_u32(&b, status.command_count);
    for (i = 0U; i < STATUS_FLOAT_COUNT; ++i)
    {
        b_f32(&b, *(const float *)((const uint8_t *)t + STATUS_FLOAT_OFFSETS[i]));
    }
    b_u32(&b, t->saturation_count);
    (void)send_frame(seq, MOTOR_RSP_STATUS, payload_out, b.len);
}

/* =====================================================================
 * 命令处理器（逻辑）
 * ===================================================================== */

static void handle_motor_action(uint8_t seq, const uint8_t *payload)
{
    static const motor_command_t map[5] = {
        MOTOR_COMMAND_STOP, MOTOR_COMMAND_CALIBRATE, MOTOR_COMMAND_ALIGN,
        MOTOR_COMMAND_START, MOTOR_COMMAND_CLEAR
    };
    uint8_t motor = payload[0];
    uint8_t action = payload[1];

    if (motor >= BOARD_MOTOR_COUNT)
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_MOTOR);
        return;
    }
    if (action == MOTOR_ACTION_IDENTIFY)
    {
        if (motor != 0U) reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_MOTOR);
        else if (motor_board_identify_start())
            reply_code(seq, MOTOR_RSP_ACK, MOTOR_CODE_QUEUED);
        else reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_BUSY);
        return;
    }
    if (action > MOTOR_ACTION_CLEAR)
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_CMD);
        return;
    }
    if (motor_board_command(motor, map[action], 0.0f))
    {
        reply_code(seq, MOTOR_RSP_ACK, MOTOR_CODE_QUEUED);
    }
    else
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_BUSY);
    }
}

static void handle_set_target(uint8_t seq, const uint8_t *payload)
{
    uint8_t motor = payload[0];
    uint8_t mode = payload[1];
    float value = get_f32(&payload[2]);
    motor_command_t command;

    if (motor >= BOARD_MOTOR_COUNT)
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_MOTOR);
        return;
    }
    switch (mode)
    {
        case MOTOR_TARGET_CURRENT: command = MOTOR_COMMAND_CURRENT; break;
        case MOTOR_TARGET_TORQUE: command = MOTOR_COMMAND_TORQUE; break;
        case MOTOR_TARGET_SPEED: command = MOTOR_COMMAND_SPEED; break;
        case MOTOR_TARGET_POSITION: command = MOTOR_COMMAND_POSITION; break;
        default:
            reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_CMD);
            return;
    }
    if (!(value == value) || !(value >= -1.0e6f) || !(value <= 1.0e6f))
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_VALUE);
        return;
    }
    if (motor_board_command(motor, command, value))
    {
        reply_code(seq, MOTOR_RSP_ACK, MOTOR_CODE_QUEUED);
    }
    else
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_BUSY);
    }
}

static void handle_telem_config(uint8_t seq, const uint8_t *payload)
{
    uint8_t motor = payload[0];
    uint32_t mask = get_u32(&payload[1]);
    uint8_t divider = payload[5];

    if (motor >= BOARD_MOTOR_COUNT)
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_MOTOR);
        return;
    }
    if (divider == 0U)
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_VALUE);
        return;
    }
    telemetry[motor].mask = mask & MOTOR_TELEM_ALL;
    telemetry[motor].divider = divider;
    telemetry[motor].last_tick = HAL_GetTick();
    if (telemetry[motor].mask == 0U) telemetry[motor].sequence = 0U;
    reply_code(seq, MOTOR_RSP_ACK, MOTOR_CODE_QUEUED);
}

static void handle_param_get(uint8_t seq, const uint8_t *payload)
{
    uint8_t motor = payload[0];
    uint16_t param = get_u16(&payload[1]);
    float value;
    uint8_t payload_out[7];
    builder_t b = {payload_out, 0U};

    if (motor >= BOARD_MOTOR_COUNT)
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_MOTOR);
        return;
    }
    if (!motor_board_get_parameter(motor, param, &value))
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_PARAM);
        return;
    }
    b_u8(&b, motor);
    b_u16(&b, param);
    b_f32(&b, value);
    (void)send_frame(seq, MOTOR_RSP_PARAM_VALUE, payload_out, b.len);
}

static void handle_param_set(uint8_t seq, const uint8_t *payload)
{
    uint8_t motor = payload[0];
    uint16_t param = get_u16(&payload[1]);
    float value = get_f32(&payload[3]);
    motor_status_t status;
    uint8_t reason;

    if (motor >= BOARD_MOTOR_COUNT)
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_MOTOR);
        return;
    }
    if (MOTOR_PARAM_IS_READONLY(param))
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_READONLY);
        return;
    }
    if (motor_board_set_parameter(motor, param, value))
    {
        reply_code(seq, MOTOR_RSP_ACK, MOTOR_CODE_QUEUED);
        return;
    }
    /* Refine the rejection reason for the host tool. */
    if (motor_board_status(motor, &status) &&
        (status.state == FOC_CALIBRATING || status.state == FOC_ALIGNING ||
         status.state == FOC_RUNNING))
    {
        reason = MOTOR_CODE_BUSY;
    }
    else
    {
        reason = MOTOR_CODE_PARAM;
    }
    reply_code(seq, MOTOR_RSP_NAK, reason);
}

/* Layout: motor u8, board_fault u32, isr_max u32, isr_steady u32,
 * sample_count u32, driver_status1 u16, driver_status2 u16, ident_state u8,
 * ident_reason u8, ident_pp f32, ident_offset f32, elec_offset f32,
 * offset_b f32, offset_c f32, raw_b u16, raw_c u16. 47 bytes total. */
static void handle_get_diag(uint8_t seq, const uint8_t *payload)
{
    uint8_t motor = payload[0];
    motor_diag_t diag;
    uint8_t payload_out[47];
    builder_t b = {payload_out, 0U};

    if (!motor_board_get_diag(motor, &diag))
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_MOTOR);
        return;
    }
    b_u8(&b, motor);
    b_u32(&b, diag.board_fault);
    b_u32(&b, diag.isr_max_cycles);
    b_u32(&b, diag.isr_max_steady);
    b_u32(&b, diag.sample_count);
    b_u16(&b, diag.driver_status1);
    b_u16(&b, diag.driver_status2);
    b_u8(&b, diag.ident_state);
    b_u8(&b, diag.ident_reason);
    b_f32(&b, diag.ident_pole_pairs);
    b_f32(&b, diag.ident_offset_rad);
    b_f32(&b, diag.electrical_offset_rad);
    b_f32(&b, diag.offset_b);
    b_f32(&b, diag.offset_c);
    b_u16(&b, diag.raw_b);
    b_u16(&b, diag.raw_c);
    (void)send_frame(seq, MOTOR_RSP_DIAG, payload_out, b.len);
}

/* Job snapshots are serialized field by field: the structures are not wire
 * layouts, and their padding must never enter a response. */
static void handle_get_caps(uint8_t seq, const uint8_t *payload)
{
    uint8_t out[20];
    builder_t b = {out, 0U};
    uint32_t boot = motor_board_boot_id();
    uint32_t caps = motor_board_capabilities();
    (void)payload;
    b_u32(&b, boot);
    b_u8(&b, 1U);
    b_u32(&b, caps);
    b_u8(&b, (caps & MOTOR_CAP_AUTOTUNE) != 0U ? 1U : 0U);
    b_u8(&b, (caps & (MOTOR_CAP_FLASH | MOTOR_CAP_PROFILES)) != 0U ?
             (uint8_t)((1UL << BOARD_MOTOR_COUNT) - 1U) : 0U);
    b_u8(&b, MOTOR_JOB_CANDIDATES);
    b_u32(&b, 1U);
    b_u16(&b, MOTOR_CONFIG_SCHEMA);
    b_u8(&b, boot != 0U ? MOTOR_REASON_NONE : MOTOR_REASON_SESSION);
    b_u8(&b, 0U);
    (void)send_frame(seq, MOTOR_RSP_CAPS, out, b.len);
}

static void reply_job(uint8_t seq, uint32_t boot, uint32_t id)
{
    uint8_t out[28];
    builder_t b = {out, 0U};
    motor_job_status_t job;
    uint8_t code = motor_board_job_get(boot, id, &job);
    if (code != MOTOR_JOB_OK)
    {
        reply_code(seq, MOTOR_RSP_NAK, code);
        return;
    }
    b_u32(&b, job.boot_id);
    b_u32(&b, job.request_id);
    b_u8(&b, job.kind);
    b_u8(&b, job.motor);
    b_u8(&b, job.state);
    b_u8(&b, job.stage);
    b_u8(&b, job.reason);
    b_u8(&b, job.candidate_index);
    b_u8(&b, job.candidate_total);
    b_u8(&b, job.progress);
    b_u32(&b, job.elapsed_ms);
    b_u32(&b, job.ram_revision);
    b_u32(&b, job.result_flags);
    (void)send_frame(seq, MOTOR_RSP_JOB, out, b.len);
}

static void handle_autotune_start(uint8_t seq, const uint8_t *payload)
{
    uint32_t boot = get_u32(payload);
    uint32_t id = get_u32(payload + 5U);
    uint8_t code = motor_board_job_start(boot, id, get_u32(payload + 11U),
        MOTOR_JOB_TUNE, payload[4], payload[9], payload[10]);
    if (code != MOTOR_JOB_OK) reply_code(seq, MOTOR_RSP_NAK, code);
    else reply_job(seq, boot, id);
}

static void handle_get_job(uint8_t seq, const uint8_t *payload)
{
    reply_job(seq, get_u32(payload), get_u32(payload + 4U));
}

static void handle_cancel_job(uint8_t seq, const uint8_t *payload)
{
    uint32_t boot = get_u32(payload);
    uint32_t id = get_u32(payload + 4U);
    uint8_t code = motor_board_job_cancel(boot, id);
    if (code != MOTOR_JOB_OK) reply_code(seq, MOTOR_RSP_NAK, code);
    else reply_job(seq, boot, id);
}

static void handle_get_config_status(uint8_t seq, const uint8_t *payload)
{
    uint8_t out[24];
    builder_t b = {out, 0U};
    motor_config_status_t config;
    (void)payload;
    motor_board_config_status(&config);
    b_u32(&b, config.boot_id);
    b_u16(&b, config.schema);
    b_u8(&b, config.flags);
    b_u8(&b, config.boot_load_result);
    b_u32(&b, config.ram_revision);
    b_u32(&b, config.saved_revision);
    b_u32(&b, config.generation);
    b_u8(&b, config.last_save_result);
    b_u8(&b, config.busy);
    b_u16(&b, 0U);
    (void)send_frame(seq, MOTOR_RSP_CONFIG_STATUS, out, b.len);
}

static void start_config_job(uint8_t seq, const uint8_t *payload, uint8_t kind)
{
    uint32_t boot = get_u32(payload);
    uint32_t id = get_u32(payload + 4U);
    uint8_t code = motor_board_job_start(boot, id, get_u32(payload + 8U),
                                        kind, 0U, 0U, 0U);
    if (code != MOTOR_JOB_OK) reply_code(seq, MOTOR_RSP_NAK, code);
    else reply_job(seq, boot, id);
}

static void handle_config_save(uint8_t seq, const uint8_t *payload)
{
    start_config_job(seq, payload, MOTOR_JOB_SAVE);
}

static void handle_config_load(uint8_t seq, const uint8_t *payload)
{
    start_config_job(seq, payload, MOTOR_JOB_LOAD);
}

static void handle_config_defaults(uint8_t seq, const uint8_t *payload)
{
    start_config_job(seq, payload, MOTOR_JOB_DEFAULTS);
}

static void handle_apply_algorithms(uint8_t seq, const uint8_t *payload)
{
    uint8_t code = motor_board_apply_algorithms(get_u32(payload),
        get_u32(payload + 8U), payload[4], payload[5], payload[6], payload[7]);
    if (code != MOTOR_JOB_OK) reply_code(seq, MOTOR_RSP_NAK, code);
    else handle_get_config_status(seq, payload);
}

static void handle_get_job_result(uint8_t seq, const uint8_t *payload)
{
    uint8_t out[48];
    builder_t b = {out, 0U};
    uint32_t boot = get_u32(payload);
    uint32_t id = get_u32(payload + 4U);
    uint8_t page = payload[8];
    uint8_t code;
    motor_job_result_t result;
    motor_job_candidate_t candidate;

    if (page > MOTOR_JOB_CANDIDATES)
    {
        reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_VALUE);
        return;
    }
    code = motor_board_job_result(boot, id, &result);
    if (code == MOTOR_JOB_OK && page != 0U)
        code = motor_board_job_candidate(boot, id, (uint8_t)(page - 1U), &candidate);
    if (code != MOTOR_JOB_OK)
    {
        reply_code(seq, MOTOR_RSP_NAK, code);
        return;
    }
    b_u32(&b, boot);
    b_u32(&b, id);
    b_u8(&b, page);
    b_u8(&b, result.candidate_count);
    if (page == 0U)
    {
        b_u8(&b, result.old_pole_pairs);
        b_u8(&b, (uint8_t)result.old_direction);
        b_u8(&b, result.old_valid);
        b_u8(&b, result.pole_pairs);
        b_u8(&b, (uint8_t)result.direction);
        b_u8(&b, result.valid);
        b_f32(&b, result.old_offset);
        b_f32(&b, result.offset);
        b_f32(&b, result.estimated_pole_pairs);
        b_f32(&b, result.error_rms);
        b_f32(&b, result.speed_rms);
        b_f32(&b, result.current_rms);
        b_f32(&b, result.peak_current);
        b_u32(&b, result.samples);
    }
    else
    {
        b_u8(&b, candidate.index);
        b_u8(&b, candidate.valid);
        b_u8(&b, candidate.reason);
        b_u8(&b, 0U);
        b_f32(&b, candidate.offset);
        b_f32(&b, candidate.error_rms);
        b_f32(&b, candidate.speed_rms);
        b_f32(&b, candidate.current_rms);
        b_f32(&b, candidate.peak_current);
        b_f32(&b, candidate.saturation_ratio);
        b_u32(&b, candidate.samples);
        b_u32(&b, candidate.elapsed_ms);
    }
    (void)send_frame(seq, MOTOR_RSP_JOB_RESULT, out, b.len);
}

/* New feedback responses are encoded field by field, independently of jobs. */
static void reply_feedback_status(uint8_t seq, uint8_t code,
                                   const motor_feedback_status_t *s)
{
    uint8_t out[84];
    builder_t b = {out, 0U};
    unsigned i;
    if (code != 0U) { reply_code(seq, MOTOR_RSP_NAK, code); return; }
    b_u32(&b, s->boot_id); b_u32(&b, s->revision); b_u32(&b, s->run_id);
    b_u8(&b, s->motor); b_u8(&b, s->source); b_u8(&b, s->observer);
    b_u8(&b, s->phase); b_u8(&b, s->flags); b_u8(&b, s->reason);
    b_u8(&b, s->mode); b_u8(&b, s->source_mask); b_u8(&b, s->observer_mask);
    b_u8(&b, 0U); b_u16(&b, 0U);
    b_u32(&b, s->elapsed_ms); b_u32(&b, s->locked_ms);
    for (i = 0U; i < 13U; ++i) b_f32(&b, s->values[i]);
    (void)send_frame(seq, MOTOR_RSP_FEEDBACK_STATUS, out, b.len);
}

static void reply_feedback_receipt(uint8_t seq, uint8_t code,
                                    const motor_feedback_receipt_t *s)
{
    uint8_t out[32];
    builder_t b = {out, 0U};
    if (code != 0U) { reply_code(seq, MOTOR_RSP_NAK, code); return; }
    b_u32(&b, s->boot_id); b_u32(&b, s->txn_id);
    b_u32(&b, s->base_revision); b_u32(&b, s->current_revision);
    b_u32(&b, s->candidate_crc);
    b_u32(&b, (uint32_t)s->received_bitmap);
    b_u32(&b, (uint32_t)(s->received_bitmap >> 32));
    b_u8(&b, s->state); b_u8(&b, s->reason);
    b_u8(&b, s->motor); b_u8(&b, s->schema);
    (void)send_frame(seq, MOTOR_RSP_FEEDBACK_RECEIPT, out, b.len);
}

static void handle_feedback_status(uint8_t seq, const uint8_t *p)
{
    motor_feedback_status_t s;
    uint8_t code = motor_board_feedback_status(get_u32(p), p[4], &s);
    reply_feedback_status(seq, code, &s);
}

static void handle_feedback_begin(uint8_t seq, const uint8_t *p)
{
    motor_feedback_receipt_t s;
    uint8_t code = motor_board_feedback_begin(get_u32(p), get_u32(p + 4U),
        get_u32(p + 8U), p[12], p[13], &s);
    reply_feedback_receipt(seq, code, &s);
}

static void handle_feedback_field(uint8_t seq, const uint8_t *p)
{
    motor_feedback_receipt_t s;
    uint8_t code = motor_board_feedback_field(get_u32(p), get_u32(p + 4U),
        get_u16(p + 8U), get_u32(p + 10U), &s);
    reply_feedback_receipt(seq, code, &s);
}

static void handle_feedback_finish(uint8_t seq, const uint8_t *p)
{
    motor_feedback_receipt_t s;
    uint8_t code = motor_board_feedback_finish(get_u32(p), get_u32(p + 4U),
        p[8], get_u32(p + 9U), &s);
    reply_feedback_receipt(seq, code, &s);
}

static void handle_feedback_query(uint8_t seq, const uint8_t *p)
{
    motor_feedback_receipt_t s;
    uint8_t code = motor_board_feedback_query(get_u32(p), get_u32(p + 4U), &s);
    reply_feedback_receipt(seq, code, &s);
}

static void handle_feedback_read(uint8_t seq, const uint8_t *p)
{
    uint8_t out[14U + MOTOR_FEEDBACK_PAGE_SIZE];
    builder_t b = {out, 0U};
    motor_feedback_page_t s;
    uint8_t code = motor_board_feedback_read(get_u32(p), get_u32(p + 4U),
                                             p[8], p[9], &s);
    if (code != 0U) { reply_code(seq, MOTOR_RSP_NAK, code); return; }
    /* Defend the frame builder against a broken board snapshot contract. */
    if (s.length > MOTOR_FEEDBACK_PAGE_SIZE)
    { reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_VALUE); return; }
    b_u32(&b, s.boot_id); b_u32(&b, s.revision);
    b_u8(&b, s.motor); b_u8(&b, s.schema); b_u8(&b, s.page);
    b_u8(&b, s.pages); b_u8(&b, s.length); b_u8(&b, 0U);
    memcpy(out + b.len, s.data, s.length);
    b.len = (uint8_t)(b.len + s.length);
    (void)send_frame(seq, MOTOR_RSP_FEEDBACK_CONFIG, out, b.len);
}

static void handle_sensorless_start(uint8_t seq, const uint8_t *p)
{
    motor_feedback_status_t s;
    uint8_t code = motor_board_sensorless_start(get_u32(p), get_u32(p + 4U),
        p[8], p[9], get_f32(p + 10U), p[14], &s);
    reply_feedback_status(seq, code, &s);
}

static void reply_electrical(uint8_t seq, uint8_t code, const motor_electrical_status_t *status)
{
    uint8_t out[114];
    builder_t b = {out, 0U};
    unsigned i;
    if (code != 0U) { reply_code(seq, MOTOR_RSP_NAK, code); return; }
    b_u32(&b, status->boot); b_u32(&b, status->request);
    b_u8(&b, status->motor); b_u8(&b, status->state);
    b_u8(&b, status->reason); b_u8(&b, status->level);
    for (i=0U; i<MOTOR_ELECTRICAL_POINTS; ++i) {
        const motor_electrical_point_t *point = &status->points[i];
        b_u16(&b, point->hz); b_u16(&b, point->samples); b_u16(&b, point->peak_tick);
        b_f32(&b, point->voltage_cos); b_f32(&b, point->voltage_sin);
        b_f32(&b, point->current_cos); b_f32(&b, point->current_sin);
        b_f32(&b, point->phase_peak_a);
        b_f32(&b, point->peak_b_a); b_f32(&b, point->peak_c_a);
    }
    (void)send_frame(seq, MOTOR_RSP_ELECTRICAL, out, b.len);
}

static void handle_electrical_start(uint8_t seq, const uint8_t *p)
{
    motor_electrical_status_t status;
    uint8_t code = motor_board_electrical_start(get_u32(p), get_u32(p+4U), get_u32(p+8U),
        p[12], p[13], &status);
    reply_electrical(seq, code, &status);
}

static void handle_electrical_status(uint8_t seq, const uint8_t *p)
{
    motor_electrical_status_t status;
    uint8_t code = motor_board_electrical_status(get_u32(p), &status);
    reply_electrical(seq, code, &status);
}

/* Fixed60-byte wire snapshot. The board already masks invalid target/runtime
 * values to zero under its lock; serialization never copies struct padding. */
static void reply_impedance_status(uint8_t seq, uint8_t code,
                                   const motor_impedance_status_t *s)
{
    uint8_t out[60];
    builder_t b = {out, 0U};
    if (code != 0U) { reply_code(seq, MOTOR_RSP_NAK, code); return; }
    b_u32(&b, s->boot_id); b_u32(&b, s->revision);
    b_u32(&b, s->last_request_id);
    b_u8(&b, s->motor); b_u8(&b, s->mode);
    b_u8(&b, s->state); b_u8(&b, s->flags);
    b_f32(&b, s->target.position_rad);
    b_f32(&b, s->target.velocity_rad_s);
    b_f32(&b, s->target.torque_ff_nm);
    b_f32(&b, s->target.stiffness_nm_rad);
    b_f32(&b, s->target.damping_nm_s_rad);
    b_f32(&b, s->target.velocity_limit_rad_s);
    b_f32(&b, s->target.torque_limit_nm);
    b_f32(&b, s->position_error_rad); b_f32(&b, s->q_target_a);
    b_f32(&b, s->torque_command_nm); b_f32(&b, s->speed_rad_s);
    (void)send_frame(seq, MOTOR_RSP_IMPEDANCE_STATUS, out, b.len);
}

static void handle_impedance_set(uint8_t seq, const uint8_t *p)
{
    motor_impedance_status_t s;
    foc_impedance_target_t target;
    uint8_t code;
    /* Decode the full request before entering the board's atomic apply path. */
    target.position_rad = get_f32(p + 13U);
    target.velocity_rad_s = get_f32(p + 17U);
    target.torque_ff_nm = get_f32(p + 21U);
    target.stiffness_nm_rad = get_f32(p + 25U);
    target.damping_nm_s_rad = get_f32(p + 29U);
    target.velocity_limit_rad_s = get_f32(p + 33U);
    target.torque_limit_nm = get_f32(p + 37U);
    code = motor_board_impedance_set(get_u32(p), get_u32(p + 4U),
        get_u32(p + 8U), p[12], &target, &s);
    reply_impedance_status(seq, code, &s);
}

static void reply_current_impedance_status(uint8_t seq, uint8_t code,
                                   const motor_current_impedance_status_t *s)
{
    uint8_t out[60];
    builder_t b = {out, 0U};
    if (code != 0U) { reply_code(seq, MOTOR_RSP_NAK, code); return; }
    b_u32(&b, s->boot_id); b_u32(&b, s->revision);
    b_u32(&b, s->last_request_id);
    b_u8(&b, s->motor); b_u8(&b, s->mode);
    b_u8(&b, s->state); b_u8(&b, s->flags);
    b_f32(&b, s->target.position_rad);
    b_f32(&b, s->target.velocity_rad_s);
    b_f32(&b, s->target.current_ff_a);
    b_f32(&b, s->target.stiffness_a_rad);
    b_f32(&b, s->target.damping_a_s_rad);
    b_f32(&b, s->target.velocity_limit_rad_s);
    b_f32(&b, s->target.current_limit_a);
    b_f32(&b, s->position_error_rad); b_f32(&b, s->q_target_a);
    b_f32(&b, s->current_command_a); b_f32(&b, s->speed_rad_s);
    (void)send_frame(seq, MOTOR_RSP_CURRENT_IMPEDANCE_STATUS, out, b.len);
}

static void handle_current_impedance_set(uint8_t seq, const uint8_t *p)
{
    motor_current_impedance_status_t s;
    foc_current_impedance_target_t target;
    uint8_t code;
    /* Decode the full request before entering the board's atomic apply path. */
    target.position_rad = get_f32(p + 13U);
    target.velocity_rad_s = get_f32(p + 17U);
    target.current_ff_a = get_f32(p + 21U);
    target.stiffness_a_rad = get_f32(p + 25U);
    target.damping_a_s_rad = get_f32(p + 29U);
    target.velocity_limit_rad_s = get_f32(p + 33U);
    target.current_limit_a = get_f32(p + 37U);
    code = motor_board_current_impedance_set(get_u32(p), get_u32(p + 4U),
        get_u32(p + 8U), p[12], &target, &s);
    reply_current_impedance_status(seq, code, &s);
}

static void handle_transport_stats(uint8_t seq,const uint8_t *p)
{
    uint8_t payload[40];
    builder_t b={payload,0U};
    motor_transport_stats_t s;
    uint32_t boot=motor_board_boot_id();
    if(boot==0U || get_u32(p)!=boot) { reply_code(seq,MOTOR_RSP_NAK,MOTOR_CODE_SESSION); return; }
    motor_transport_snapshot(&s);
    b_u32(&b,boot); b_u8(&b,s.backend); b_u8(&b,s.flags); b_u16(&b,0U);
    b_u32(&b,s.rx_bytes); b_u32(&b,s.tx_completed_bytes); b_u32(&b,s.rx_overflow_bytes);
    b_u32(&b,s.control_rejected); b_u32(&b,s.telemetry_dropped);
    b_u16(&b,s.queue_high_water); b_u16(&b,s.queue_depth);
    b_u32(&b,s.completed_batches); b_u32(&b,s.usb_reset_count);
    (void)send_frame(seq,MOTOR_RSP_TRANSPORT_STATS,payload,b.len);
}

static void reply_runtime_gains(uint8_t seq,uint8_t code,const motor_runtime_gains_status_t *s)
{
    uint8_t out[56],i;builder_t b={out,0U};
    if(code!=MOTOR_JOB_OK) { reply_code(seq,MOTOR_RSP_NAK,code);return; }
    b_u32(&b,s->boot_id);b_u32(&b,s->request_id);b_u32(&b,s->expected_revision);
    b_u32(&b,s->applied_revision);b_u32(&b,s->current_revision);b_u32(&b,s->applied_sample_count);
    b_u8(&b,s->motor);b_u8(&b,s->loop);b_u8(&b,s->current_algo);b_u8(&b,s->request_state);
    b_u8(&b,s->reason);b_u8(&b,s->flags);b_u8(&b,s->requested_algo);b_u8(&b,0U);
    for(i=0U;i<3U;i++) b_f32(&b,s->requested_values[i]);
    for(i=0U;i<3U;i++) b_f32(&b,s->current_values[i]);
    (void)send_frame(seq,MOTOR_RSP_RUNTIME_GAINS,out,b.len);
}

static void handle_runtime_gains_set(uint8_t seq,const uint8_t *p)
{
    motor_runtime_gains_status_t s;
    float values[3];uint8_t i,code;
    if(p[15]!=0U) { reply_code(seq,MOTOR_RSP_NAK,MOTOR_CODE_VALUE);return; }
    for(i=0U;i<3U;i++) {
        values[i]=get_f32(p+16U+4U*i);
        if(values[i]!=values[i] || values[i]>1.0e6f || values[i]<-1.0e6f) {
            reply_code(seq,MOTOR_RSP_NAK,MOTOR_CODE_VALUE);return;
        }
    }
    code=motor_board_runtime_gains_set(get_u32(p),get_u32(p+4U),get_u32(p+8U),
        p[12],p[13],p[14],values,&s);
    reply_runtime_gains(seq,code,&s);
}

static void handle_runtime_gains_get(uint8_t seq,const uint8_t *p)
{
    motor_runtime_gains_status_t s;
    uint8_t code=motor_board_runtime_gains_get(get_u32(p),get_u32(p+4U),p[8],p[9],&s);
    reply_runtime_gains(seq,code,&s);
}

static void handle_impedance_get(uint8_t seq, const uint8_t *p)
{
    motor_impedance_status_t s;
    uint8_t code = motor_board_impedance_get(get_u32(p), p[4], &s);
    reply_impedance_status(seq, code, &s);
}


static void handle_current_impedance_get(uint8_t seq, const uint8_t *p)
{
    motor_current_impedance_status_t s;
    uint8_t code = motor_board_current_impedance_get(get_u32(p), p[4], &s);
    reply_current_impedance_status(seq, code, &s);
}

/* =====================================================================
 * 分发与遥测（逻辑，由上方数据表驱动）
 * ===================================================================== */

void motor_protocol_process(uint8_t seq, uint8_t cmd,
                            const uint8_t *payload, uint8_t length)
{
    size_t i;

    for (i = 0U; i < COMMAND_TABLE_LEN; ++i)
    {
        if (COMMAND_TABLE[i].command == cmd)
        {
            if (length != COMMAND_TABLE[i].length)
            {
                reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_LENGTH);
            }
            else
            {
                COMMAND_TABLE[i].handler(seq, payload);
            }
            return;
        }
    }
    reply_code(seq, MOTOR_RSP_NAK, MOTOR_CODE_CMD);
}

/* Layout: motor u8, tseq u16, state u8, mode u8, faults u16, mask u32,
 * then one f32 per set mask bit, from bit 0 upward. */
void motor_protocol_reset_streams(void) { memset(telemetry,0,sizeof(telemetry)); }

void motor_protocol_poll(void)
{
    uint8_t motor;

    for (motor = 0U; motor < BOARD_MOTOR_COUNT; ++motor)
    {
        telemetry_channel_t *channel = &telemetry[motor];
        motor_status_t status;
        const foc_telemetry_t *t;
        uint8_t payload[11U + 4U * (TELEMETRY_MAP_LEN + MOTOR_FEEDBACK_TELEM_COUNT)];
        motor_feedback_telemetry_t feedback;
        builder_t b = {payload, 0U};
        uint32_t mask;
        size_t i;

        if ((channel->mask == 0U) ||
            (HAL_GetTick()-channel->last_tick < channel->divider))
        {
            continue;
        }
        channel->last_tick = HAL_GetTick();
        if (!motor_board_status(motor, &status))
        {
            continue;
        }
        t = &status.telemetry;
        mask = channel->mask;
        b_u8(&b, motor);
        b_u16(&b, channel->sequence);
        b_u8(&b, (uint8_t)status.state);
        b_u8(&b, (uint8_t)status.mode);
        b_u16(&b, (uint16_t)(status.faults & 0xFFFFU));
        b_u32(&b, mask);
        /* 浮点按 TELEMETRY_MAP 的位序展开（bit0 向上）。 */
        for (i = 0U; i < TELEMETRY_MAP_LEN; ++i)
        {
            if ((mask & TELEMETRY_MAP[i].bit) != 0U)
            {
                b_f32(&b, *(const float *)((const uint8_t *)t +
                                           TELEMETRY_MAP[i].offset));
            }
        }
        if ((mask & 0x0FFC0000UL) != 0U)
        {
            bool available = motor_board_feedback_telemetry(motor, &feedback);
            for (i = 0U; i < MOTOR_FEEDBACK_TELEM_COUNT; ++i)
            {
                if ((mask & (1UL << (18U + i))) != 0U)
                {
                    if (available) b_f32(&b, feedback.values[i]);
                    else b_u32(&b, 0x7FC00000UL); /* per-sample quiet NaN */
                }
            }
        }
        if (!send_frame(0U, MOTOR_RSP_TELEMETRY, payload, b.len))
        {
            /* Queue full: drop this sample and keep the sequence fixed. */
            continue;
        }
        ++channel->sequence;
    }
}
