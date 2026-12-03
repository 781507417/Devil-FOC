/*
 * motor_app.c —— 应用层：USB CDC 收发调度 + 文本命令 + 二进制帧分发。
 *
 * 数据流（自下而上）:
 *   USB 中断 → motor_app_receive() 环形缓冲
 *            → motor_app_poll() (事件唤醒 + 1 ms 超时任务) 逐字节解析:
 *                 ├─ 文本行 → 文本命令处理（人机调试口）
 *                 └─ 二进制帧 → motor_protocol 命令分发（上位机协议口）
 *   电机动作 ← motor_board_command() 邮箱 → 20kHz 电流环 ISR；
 *   参数/零位同步写入，诊断读取快照，辨识由独立状态机执行。
 *
 * 设计约束:
 *   - poll 只在低速任务里跑，绝不放进 ISR（见下方 ISR 拒绝测试）。
 *   - TX 满时暂停命令解析；遥测可丢样，send_raw 以 false 报告入队失败。
 */
#include "motor_app.h"

#include "motor_board.h"
#include "motor_protocol.h"
#include "stm32f4xx_hal.h"
#include "motor_transport.h"

#include <errno.h>
#include <float.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RX_CAPACITY       (512U)   /* USB→协议 解析环形缓冲 */
#define LINE_CAPACITY     (96U)    /* 单行文本命令上限 */
#define TX_CAPACITY       (8U)     /* 同时在途的 TX 消息数 */
#define TX_MESSAGE_SIZE   (384U)   /* 单条 TX 消息上限 */
#define POLL_BYTE_BUDGET  (256U)   /* 每次 poll 最多处理的字节数 */

static volatile uint32_t rx_reset_epoch;
static uint32_t parser_epoch;

static uint8_t rx_data[RX_CAPACITY];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile bool rx_overflow;
/* Overflow recovery belongs to the command task, never the USB ISR. */
static bool rx_recovering;
static uint8_t recovery_frame[7U + MOTOR_PROTO_MAX_RX_PAYLOAD];
static uint16_t recovery_length,recovery_expected,recovery_skip;
static volatile bool rx_overflow_at_boundary;

static char line[LINE_CAPACITY];
static uint16_t line_length;
static bool line_too_long;
static bool line_invalid;

/* Binary protocol frame collector; see motor_protocol.h for the layout. */
typedef enum {
    BIN_IDLE = 0,
    BIN_SOF2,
    BIN_SEQ,
    BIN_CMD,
    BIN_LEN,
    BIN_PAYLOAD,
    BIN_CRC1,
    BIN_CRC2
} bin_state_t;
static bin_state_t bin_state;
static uint8_t bin_seq;
static uint8_t bin_cmd;
static uint8_t bin_len;
static uint8_t bin_pos;
static uint8_t bin_crc_lo;
static uint8_t bin_payload[MOTOR_PROTO_MAX_RX_PAYLOAD];
static uint8_t bin_frame[2U + MOTOR_PROTO_MAX_RX_PAYLOAD];

static bool line_boundary(uint8_t value)
{
    return (value == '\r') || (value == '\n');
}

void motor_app_receive(const uint8_t *data, uint32_t length)
{
    uint32_t i;
    uint16_t next;
    uint8_t value;

    if (data == NULL)
    {
        return;
    }
    motor_transport_note_rx(length);
    for (i = 0U; i < length; ++i)
    {
        value = data[i];
        if (rx_overflow)
        {
            motor_transport_note_overflow(1U);
            rx_overflow_at_boundary = line_boundary(value);
            continue;
        }
        next = (uint16_t)((rx_head + 1U) % RX_CAPACITY);
        if (next == rx_tail)
        {
            motor_transport_note_overflow(1U);
            rx_overflow_at_boundary = line_boundary(value);
            rx_overflow = true;
            continue;
        }
        rx_data[rx_head] = value;
        __DMB();
        rx_head = next;
    }
    motor_transport_wake();
}

static void reset_line(void)
{
    line_length = 0U;
    line_too_long = false;
    line_invalid = false;
}

static bool receive_overflow(void)
{
    uint32_t interrupt_state = __get_PRIMASK();
    bool overflow;

    __disable_irq();
    overflow = rx_overflow;
    if (overflow)
    {
        /* Discard all buffered prefixes and any incomplete incoming suffix. */
        motor_transport_note_overflow((rx_head + RX_CAPACITY - rx_tail) % RX_CAPACITY);
        rx_tail = rx_head;
        rx_recovering = !rx_overflow_at_boundary;
        recovery_length=recovery_expected=recovery_skip=0U;
        rx_overflow = false;
    }
    __set_PRIMASK(interrupt_state);
    return overflow;
}

static bool receive_byte(uint8_t *value)
{
    uint32_t interrupt_state = __get_PRIMASK();
    bool available;

    __disable_irq();
    available = !rx_overflow && (rx_tail != rx_head);
    if (available)
    {
        *value = rx_data[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % RX_CAPACITY);
    }
    __set_PRIMASK(interrupt_state);
    return available;
}

void motor_app_reset_receive(void)
{
    rx_head=rx_tail=0U; rx_overflow=false;
    rx_overflow_at_boundary=false;
    ++rx_reset_epoch;
}
static void reply(const char *format, ...)
{
    char message[TX_MESSAGE_SIZE];
    va_list arguments;
    int length;
    va_start(arguments,format);
    length=vsnprintf(message,sizeof(message),format,arguments);
    va_end(arguments);
    if(length<0 || (uint32_t)length>=sizeof(message)) {
        strcpy(message,"ERR RESPONSE_TOO_LONG\r\n"); length=(int)strlen(message);
    }
    (void)motor_transport_enqueue((const uint8_t *)message,(uint16_t)length,false);
}
bool motor_app_send_raw(const uint8_t *data,uint16_t length)
{
    bool telemetry=data!=NULL && length>=7U && data[0]==MOTOR_PROTO_SOF0 &&
        data[1]==MOTOR_PROTO_SOF1 && data[3]==MOTOR_RSP_TELEMETRY;
    return motor_transport_enqueue(data,length,telemetry);
}

static const char *state_name(foc_state_t state)
{
    switch (state)
    {
        case FOC_STOPPED: return "STOPPED";
        case FOC_CALIBRATING: return "CALIBRATING";
        case FOC_ALIGNING: return "ALIGNING";
        case FOC_RUNNING: return "RUNNING";
        case FOC_FAULTED: return "FAULTED";
        default: return "UNKNOWN";
    }
}

static const char *mode_name(foc_mode_t mode)
{
    switch (mode)
    {
        case FOC_MODE_CURRENT: return "CURRENT";
        case FOC_MODE_TORQUE: return "TORQUE";
        case FOC_MODE_SPEED: return "SPEED";
        case FOC_MODE_POSITION: return "POSITION";
        case FOC_MODE_IMPEDANCE: return "IMPEDANCE";
        case FOC_MODE_CURRENT_IMPEDANCE: return "CURRENT_IMPEDANCE";
        default: return "UNKNOWN";
    }
}

static void reply_status(uint8_t motor)
{
    motor_status_t status;
    motor_diag_t diag;

    if (!motor_board_status(motor, &status) || !motor_board_get_diag(motor, &diag))
    {
        reply("ERR STATUS m%u\r\n", (unsigned int)motor);
        return;
    }
    /* Each snapshot is coherent; the ISR may run between these two reads. */
    reply("m%u state=%s fault=0x%08lX calibrated=%u aligned=%u mode=%s "
          "Iq_A=%.6g speed_rad_s=%.6g angle_rad=%.6g pos_target_rad=%.6g "
          "Vbus_V=%.6g last_command_ok=%u command_count=%lu "
          "board_fault=0x%02lX drv=%04X/%04X ident=%u/%u pp=%.2f off=%.2f\r\n",
          (unsigned int)motor, state_name(status.state),
          (unsigned long)status.faults, (unsigned int)status.calibrated,
          (unsigned int)status.aligned, mode_name(status.mode),
          (double)status.telemetry.q_current_a,
          (double)status.telemetry.mechanical_speed_rad_s,
          (double)status.telemetry.mechanical_angle_rad,
          (double)status.telemetry.position_target_rad,
          (double)status.telemetry.bus_voltage_v,
          (unsigned int)status.last_command_ok,
          (unsigned long)status.command_count,
          (unsigned long)diag.board_fault,
          (unsigned int)diag.driver_status1,
          (unsigned int)diag.driver_status2,
          (unsigned int)diag.ident_state,
          (unsigned int)diag.ident_reason,
          (double)diag.ident_pole_pairs,
          (double)diag.ident_offset_rad);
}

/* Feed one byte into the binary frame collector. Only reachable when
 * bin_state != BIN_IDLE; any protocol violation resynchronizes to text. */
static void process_binary_byte(uint8_t value)
{
    switch (bin_state)
    {
        case BIN_SOF2:
            bin_state = (value == MOTOR_PROTO_SOF1) ? BIN_SEQ : BIN_IDLE;
            break;
        case BIN_SEQ:
            bin_seq = value;
            bin_state = BIN_CMD;
            break;
        case BIN_CMD:
            bin_cmd = value;
            bin_state = BIN_LEN;
            break;
        case BIN_LEN:
            if (value > MOTOR_PROTO_MAX_RX_PAYLOAD)
            {
                bin_state = BIN_IDLE;
                break;
            }
            bin_len = value;
            bin_pos = 0U;
            bin_state = (value == 0U) ? BIN_CRC1 : BIN_PAYLOAD;
            break;
        case BIN_PAYLOAD:
            bin_payload[bin_pos++] = value;
            if (bin_pos >= bin_len) bin_state = BIN_CRC1;
            break;
        case BIN_CRC1:
            bin_crc_lo = value;
            bin_state = BIN_CRC2;
            break;
        case BIN_CRC2:
        {
            uint16_t crc;
            bin_frame[0] = bin_cmd;
            bin_frame[1] = bin_len;
            if (bin_len != 0U) memcpy(&bin_frame[2], bin_payload, bin_len);
            crc = motor_protocol_crc(bin_frame, (uint32_t)bin_len + 2U);
            if (((uint8_t)(crc & 0xFFU) == bin_crc_lo) &&
                ((uint8_t)(crc >> 8) == value))
            {
                motor_protocol_process(bin_seq, bin_cmd, bin_payload, bin_len);
            }
            bin_state = BIN_IDLE;
            break;
        }
        default:
            bin_state = BIN_IDLE;
            break;
    }
}

/* Scan complete candidates while quarantining a lost stream prefix. SOF can
 * overlap (AA AA 55); an accepted candidate needs its whole length and CRC.
 * Never reinterpret candidate payload as text or nested commands after CRC
 * failure. Invalid u8 lengths quarantine at most 257 further bytes. */
static bool recover_byte(uint8_t value)
{
    uint16_t crc;
    if (recovery_skip != 0U) {
        --recovery_skip; motor_transport_note_overflow(1U); return false;
    }
    if (recovery_length == 0U) {
        if (value == MOTOR_PROTO_SOF0) {
            recovery_frame[0]=value; recovery_length=1U;
        } else {
            motor_transport_note_overflow(1U);
            return line_boundary(value);
        }
        return false;
    }
    if (recovery_length == 1U && value != MOTOR_PROTO_SOF1) {
        motor_transport_note_overflow(value == MOTOR_PROTO_SOF0 ? 1U : 2U);
        recovery_length=value == MOTOR_PROTO_SOF0 ? 1U : 0U;
        return line_boundary(value);
    }
    recovery_frame[recovery_length++]=value;
    if (recovery_length == 5U) {
        if (value > MOTOR_PROTO_MAX_RX_PAYLOAD) {
            recovery_skip=(uint16_t)value+2U;
            motor_transport_note_overflow(recovery_length);
            recovery_length=0U;
            return false;
        }
        recovery_expected=(uint16_t)value+7U;
    }
    if (recovery_length >= 7U && recovery_length == recovery_expected) {
        uint8_t payload_length=recovery_frame[4];
        crc=motor_protocol_crc(recovery_frame+3,(uint32_t)payload_length+2U);
        if ((uint8_t)crc == recovery_frame[5U+payload_length] &&
            (uint8_t)(crc>>8) == recovery_frame[6U+payload_length]) {
            recovery_length=0U;
            motor_protocol_process(recovery_frame[2],recovery_frame[3],
                                   recovery_frame+5,payload_length);
            return true;
        }
        motor_transport_note_overflow(recovery_length);
        recovery_length=0U;
    }
    return false;
}

static bool parse_value(const char *text, float *value)
{
    char *end;
    float result;

    errno = 0;
    result = strtof(text, &end);
    if ((end == text) || (*end != '\0') || (errno == ERANGE) ||
        !(result <= FLT_MAX) || !(result >= -FLT_MAX))
    {
        return false;
    }
    *value = result;
    return true;
}

static void parse_line(void)
{
    char *tokens[4];
    char *cursor = line;
    uint8_t count = 0U;
    uint8_t motor;
    motor_command_t command;
    bool needs_value = false;
    float value = 0.0f;

    while (*cursor != '\0')
    {
        while ((*cursor == ' ') || (*cursor == '\t'))
        {
            ++cursor;
        }
        if (*cursor == '\0')
        {
            break;
        }
        if (count >= 4U)
        {
            reply("ERR SYNTAX\r\n");
            return;
        }
        tokens[count++] = cursor;
        while ((*cursor != '\0') && (*cursor != ' ') && (*cursor != '\t'))
        {
            ++cursor;
        }
        if (*cursor != '\0')
        {
            *cursor++ = '\0';
        }
    }
    if (count == 0U)
    {
        return;
    }
    if ((count == 1U) && (strcmp(tokens[0], "help") == 0))
    {
        reply("help | m0/m1 stop|calibrate|align|start|clear|status|"
              "current A|torque Nm|speed rad/s|position rad|ident|offset rad|adc; "
              "CR/LF, max 95 chars. Binary 0xAA55 protocol v1 also active. "
              "QUEUED acknowledges receipt; status reports execution.\r\n");
        return;
    }
    if ((count < 2U) || (tokens[0][0] != 'm') ||
        (strlen(tokens[0]) != 2U) || (tokens[0][1] < '0') ||
        (tokens[0][1] > '9'))
    {
        reply("ERR SYNTAX\r\n");
        return;
    }
    motor = (uint8_t)(tokens[0][1] - '0');
    if (motor >= BOARD_MOTOR_COUNT)
    {
        reply("ERR MOTOR\r\n");
        return;
    }
    if (strcmp(tokens[1], "ident") == 0)
    {
        if (count != 2U)
        {
            reply("ERR SYNTAX\r\n");
        }
        else if (motor != 0U)
        {
            reply("ERR SUPPORT m0\r\n");
        }
        else if (!motor_board_identify_start())
        {
            reply("ERR BUSY m0 (all axes stopped, m0 calibrated, bus ready, no fault/pending command)\r\n");
        }
        else
        {
            reply("IDENT_STARTED m0: open-loop 1 Hz, 4 electrical revs; "
                  "rotor turns. Poll status for ident=2 and pp=\r\n");
        }
        return;
    }
    if (strcmp(tokens[1], "offset") == 0)
    {
        float value;
        if ((count != 3U) || !parse_value(tokens[2], &value))
        {
            reply("ERR SYNTAX\r\n");
        }
        else if (!motor_board_set_electrical_offset(motor, value))
        {
            reply("ERR BUSY m%u\r\n", (unsigned int)motor);
        }
        else
        {
            reply("OK m%u offset=%.4f\r\n", (unsigned int)motor, (double)value);
        }
        return;
    }
    if (strcmp(tokens[1], "adc") == 0)
    {
        motor_diag_t diag;
        if (count != 2U)
        {
            reply("ERR SYNTAX\r\n");
        }
        else if (!motor_board_get_diag(motor, &diag))
        {
            reply("ERR STATUS m%u\r\n", (unsigned int)motor);
        }
        else
        {
            reply("m%u adc raw_b=%u raw_c=%u off_b=%.0f off_c=%.0f diff=%.0f/%.0f\r\n",
                  (unsigned int)motor, (unsigned int)diag.raw_b, (unsigned int)diag.raw_c,
                  (double)diag.offset_b, (double)diag.offset_c,
                  (double)((float)diag.raw_b - diag.offset_b),
                  (double)((float)diag.raw_c - diag.offset_c));
        }
        return;
    }
    if (strcmp(tokens[1], "status") == 0)
    {
        if (count != 2U)
        {
            reply("ERR SYNTAX\r\n");
        }
        else
        {
            reply_status(motor);
        }
        return;
    }
    if (strcmp(tokens[1], "stop") == 0) command = MOTOR_COMMAND_STOP;
    else if (strcmp(tokens[1], "calibrate") == 0) command = MOTOR_COMMAND_CALIBRATE;
    else if (strcmp(tokens[1], "align") == 0) command = MOTOR_COMMAND_ALIGN;
    else if (strcmp(tokens[1], "start") == 0) command = MOTOR_COMMAND_START;
    else if (strcmp(tokens[1], "clear") == 0) command = MOTOR_COMMAND_CLEAR;
    else if (strcmp(tokens[1], "current") == 0)
    {
        command = MOTOR_COMMAND_CURRENT;
        needs_value = true;
    }
    else if (strcmp(tokens[1], "torque") == 0)
    {
        command = MOTOR_COMMAND_TORQUE;
        needs_value = true;
    }
    else if (strcmp(tokens[1], "speed") == 0)
    {
        command = MOTOR_COMMAND_SPEED;
        needs_value = true;
    }
    else if (strcmp(tokens[1], "position") == 0)
    {
        command = MOTOR_COMMAND_POSITION;
        needs_value = true;
    }
    else
    {
        reply("ERR COMMAND\r\n");
        return;
    }
    if (count != (needs_value ? 3U : 2U))
    {
        reply("ERR SYNTAX\r\n");
        return;
    }
    if (needs_value && !parse_value(tokens[2], &value))
    {
        reply("ERR VALUE\r\n");
        return;
    }
    if (!motor_board_command(motor, command, value))
    {
        reply("ERR BUSY m%u\r\n", (unsigned int)motor);
        return;
    }
    reply("QUEUED m%u %s\r\n", (unsigned int)motor, tokens[1]);
}

void motor_app_poll(void)
{
    uint32_t processed;
    uint8_t value;

    if (__get_IPSR() != 0U)
    {
        return;
    }
    motor_transport_service();
    if(parser_epoch!=rx_reset_epoch) {
        parser_epoch=rx_reset_epoch; reset_line(); bin_state=BIN_IDLE;
        rx_recovering=false; recovery_length=recovery_expected=recovery_skip=0U;
        motor_protocol_reset_streams();
    }
    motor_protocol_poll();
    for (processed = 0U; processed < POLL_BYTE_BUDGET; ++processed)
    {
        if (parser_epoch != rx_reset_epoch) { break; }
        if (!motor_transport_control_space())
        {
            break;
        }
        if (receive_overflow())
        {
            reset_line();
            bin_state = BIN_IDLE;
            reply("ERR RX_OVERFLOW buffered input discarded; resend a complete frame or line boundary\r\n");
            continue;
        }
        if (!receive_byte(&value))
        {
            break;
        }
        if (parser_epoch != rx_reset_epoch) { break; }
        if (rx_recovering) {
            if (recover_byte(value)) rx_recovering=false;
            continue;
        }
        if (bin_state != BIN_IDLE)
        {
            process_binary_byte(value);
        }
        else if (line_boundary(value))
        {
            if (line_too_long) reply("ERR LINE_TOO_LONG max=95\r\n");
            else if (line_invalid) reply("ERR CHARACTER\r\n");
            else if (line_length != 0U)
            {
                line[line_length] = '\0';
                parse_line();
            }
            reset_line();
        }
        else if ((value == MOTOR_PROTO_SOF0) && (line_length == 0U))
        {
            /* Binary frames start at a line boundary. A prior garbage byte
             * only flags the text line; recovery still works here because
             * 0xAA can never be legitimate at the start of a text line. */
            bin_state = BIN_SOF2;
        }
        else if ((value != '\t') && ((value < 0x20U) || (value > 0x7EU)))
        {
            line_invalid = true;
        }
        else if (line_length >= (LINE_CAPACITY - 1U))
        {
            line_too_long = true;
        }
        else if (!line_too_long && !line_invalid)
        {
            line[line_length++] = (char)value;
        }
    }
    motor_transport_service();
}
