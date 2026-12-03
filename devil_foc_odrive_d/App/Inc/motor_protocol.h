#ifndef MOTOR_PROTOCOL_H
#define MOTOR_PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Binary motor debug protocol over USB CDC or WinUSB, coexisting with the legacy
 * text line protocol. A frame starts after an idle line boundary and is
 * never interleaved with a partial text line.
 *
 * Frame layout (multi-byte fields little-endian):
 *
 *   0xAA 0x55 | seq u8 | cmd u8 | len u8 | payload[len] | crc16 lo hi
 *
 * CRC-16/XMODEM (polynomial 0x1021, init 0x0000) computed over cmd, len
 * and payload. Total frame size is len + 7.
 * Since FW 1.3.0 solicited responses echo request seq in the header;
 * unsolicited telemetry keeps header seq=0. ACK/NAK payload is unchanged.
 *
 * ==== 数据与逻辑分离 ====
 * 本头文件是协议的纯数据定义（帧格式/命令码/参数 ID/通道位）。
 * 实现侧的三张数据表 + 通用逻辑：
 *   - App/Src/motor_protocol.c  COMMAND_TABLE（命令分发：码+长度+处理器）、
 *     TELEMETRY_MAP（通道位->foc_telemetry_t 成员）、STATUS_FLOAT_OFFSETS
 *     （STATUS 浮点字段序）；新增命令/通道只需加表行。
 *   - Board/Src/motor_board.c   LOOP_PARAMS（27 项环路参数）与
 *     DIRECT_PARAMS（22 项直接参数：字段偏移+范围+整数性+交叉约束+只读），
 *     读写走同一份表驱动代码；新增参数只需在对应表加一行。
 * 上位机对应 protocol_spec.py（纯数据）与 protocol.py（通用编解码）。
 */

#define MOTOR_PROTO_SOF0            0xAAU
#define MOTOR_PROTO_SOF1            0x55U
#define MOTOR_PROTO_VERSION         1U
/* Longest accepted host->device payload; larger len aborts the frame. */
#define MOTOR_PROTO_MAX_RX_PAYLOAD  64U
#define MOTOR_PROTO_MAX_TX_PAYLOAD  128U

/* Firmware version reported by MOTOR_RSP_INFO. 1.10.0 adds optional
 * telemetry bits 26/27 (sensorless startup diagnostics), timeout-failure
 * classification and the sensorless alignment-current check.
 * 1.10.1 adds current-impedance position Ki and config payload v3. */
#define MOTOR_PROTO_FW_MAJOR        1U
#define MOTOR_PROTO_FW_MINOR        10U
#define MOTOR_PROTO_FW_PATCH        13U

/* Host -> device command codes. */
#define MOTOR_CMD_PING              0x01U /* [] -> INFO */
#define MOTOR_CMD_GET_STATUS        0x02U /* [motor u8] -> STATUS */
#define MOTOR_CMD_MOTOR_ACTION      0x03U /* [motor u8, action u8] -> ACK/NAK */
#define MOTOR_CMD_SET_TARGET        0x04U /* [motor u8, mode u8, value f32] -> ACK/NAK */
#define MOTOR_CMD_TELEM_CONFIG      0x05U /* [motor u8, mask u32, divider u8] -> ACK/NAK */
#define MOTOR_CMD_PARAM_GET         0x06U /* [motor u8, param u16] -> PARAM_VALUE/NAK */
#define MOTOR_CMD_PARAM_SET         0x07U /* [motor u8, param u16, value f32] -> ACK/NAK */
#define MOTOR_CMD_GET_DIAG          0x08U /* [motor u8] -> DIAG/NAK */
#define MOTOR_CMD_GET_CAPS          0x09U /* [] -> CAPS */
#define MOTOR_CMD_AUTOTUNE_START    0x0AU /* boot,motor,request,preset,flags,revision */
#define MOTOR_CMD_GET_JOB           0x0BU /* boot u32, request u32 -> JOB */
#define MOTOR_CMD_CANCEL_JOB        0x0CU /* boot u32, request u32 -> JOB */
#define MOTOR_CMD_GET_JOB_RESULT    0x0DU /* boot u32, request u32, page u8 */
#define MOTOR_CMD_GET_CONFIG_STATUS 0x0EU /* [] -> CONFIG_STATUS */
#define MOTOR_CMD_CONFIG_SAVE       0x0FU /* boot,request,revision u32 -> JOB */
#define MOTOR_CMD_CONFIG_LOAD       0x10U /* boot,request,revision u32 -> JOB */
#define MOTOR_CMD_CONFIG_DEFAULTS   0x11U /* boot,request,revision u32 -> JOB */
#define MOTOR_CMD_APPLY_ALGORITHMS  0x12U /* boot,motor,current,speed,position,revision */
#define MOTOR_CMD_FEEDBACK_STATUS   0x13U /* boot u32,motor u8 -> FEEDBACK_STATUS */
#define MOTOR_CMD_FEEDBACK_CFG_BEGIN 0x14U /* boot,txn,revision,motor,schema */
#define MOTOR_CMD_FEEDBACK_CFG_FIELD 0x15U /* boot,txn,field u16,value_bits u32 */
#define MOTOR_CMD_FEEDBACK_CFG_FINISH 0x16U /* boot,txn,op u8,crc u32 */
#define MOTOR_CMD_FEEDBACK_CFG_QUERY 0x17U /* boot,txn -> FEEDBACK_RECEIPT */
#define MOTOR_CMD_FEEDBACK_CFG_READ 0x18U /* boot,revision,motor,page */
#define MOTOR_CMD_SENSORLESS_START  0x19U /* boot,revision,motor,mode,target,flags */
#define MOTOR_CMD_IMPEDANCE_SET     0x1AU /* 41 bytes: boot,request,revision,motor,7*f32 */
#define MOTOR_CMD_IMPEDANCE_GET     0x1BU /* 5 bytes: boot u32,motor u8 */
#define MOTOR_CMD_GET_TRANSPORT_STATS 0x1CU /* boot u32 */
#define MOTOR_CMD_RUNTIME_GAINS_SET 0x1DU /* 28 bytes; motor_runtime_gains.h */
#define MOTOR_CMD_RUNTIME_GAINS_GET 0x1EU /* 10 bytes; boot,request,motor,loop */
#define MOTOR_CMD_CURRENT_IMPEDANCE_SET 0x1FU /* 41 bytes; current-unit complete target */
#define MOTOR_CMD_CURRENT_IMPEDANCE_GET 0x20U /* 5 bytes; boot u32,motor u8 */
#define MOTOR_CMD_ELECTRICAL_START   0x21U /* 14 bytes: boot, revision, request, motor, level */
#define MOTOR_CMD_ELECTRICAL_STATUS  0x22U /* 4 bytes: boot */

/* Device -> host response codes. */
#define MOTOR_RSP_INFO              0x81U /* [proto u8, motors u8, fw maj/min/patch] */
#define MOTOR_RSP_STATUS            0x82U /* 88 bytes; layout below */
#define MOTOR_RSP_ACK               0x83U /* [seq u8, code u8] */
#define MOTOR_RSP_NAK               0x84U /* [seq u8, code u8] */
#define MOTOR_RSP_TELEMETRY         0x85U /* 11 + 4*N bytes; layout below */
#define MOTOR_RSP_PARAM_VALUE       0x86U /* [motor u8, param u16, value f32] */
#define MOTOR_RSP_DIAG              0x87U /* 47 bytes; layout below */
#define MOTOR_RSP_CAPS              0x88U /* 20 bytes */
#define MOTOR_RSP_JOB               0x89U /* 28 bytes */
#define MOTOR_RSP_JOB_RESULT        0x8AU /* page 0: 48 bytes; pages 1..13: 46 */
#define MOTOR_RSP_CONFIG_STATUS     0x8BU /* 24 bytes */
#define MOTOR_RSP_FEEDBACK_STATUS   0x8CU /* 84 bytes */
#define MOTOR_RSP_FEEDBACK_RECEIPT  0x8DU /* 32 bytes */
#define MOTOR_RSP_FEEDBACK_CONFIG   0x8EU /* 14-byte header +96/32 data bytes */
#define MOTOR_RSP_IMPEDANCE_STATUS  0x8FU /* 60 bytes; mixed target and runtime snapshot */
#define MOTOR_RSP_TRANSPORT_STATS   0x90U /* 40 bytes; explicit transport diagnostics */
#define MOTOR_RSP_RUNTIME_GAINS     0x91U /* 56 bytes; queued/applied receipt + current values */
#define MOTOR_RSP_CURRENT_IMPEDANCE_STATUS 0x92U /* 60 bytes; current-unit target/runtime */
#define MOTOR_RSP_ELECTRICAL         0x93U /* 114 bytes: identity, status, 3 tone records */
/* Exact new layouts, IDs and CRC: docs/superpowers/specs/
 * 2026-11-19-sensorless-wire.md; value snapshots: motor_feedback.h.
 * These responses are independent of the legacy long-job state machine. */
/* Mixed-control layout and request reconciliation rules:
 * docs/superpowers/specs/2026-11-20-impedance-wire.md; snapshot API:
 * motor_impedance.h. SET applies all seven target fields atomically in RAM,
 * never starts the motor. Legacy SET_TARGET still accepts only modes0..3. */

/* 响应载荷约定：偏移从 payload[0] 起算，不包含 5 字节帧头和 2 字节 CRC。
 * 数值均小端，f32 为 IEEE-754 binary32；禁止直接发送带填充的 C 结构体。
 *
 * STATUS (88 字节):
 *   @0 motor u8, @1 state u8, @2 mode u8, @3 faults u32,
 *   @7 flags u8 (bit0 calibrated, bit1 aligned, bit2 last_command_ok),
 *   @8 command_count u32, @12 起 18 个 f32，@84 saturation_count u32。
 *   f32 顺序: Ia, Ib, Ic, Id, Iq, Iq_target, Vd, Vq, Vbus,
 *     mechanical_angle, mechanical_speed, position_target, position_error,
 *     electrical_angle, torque, duty_a, duty_b, duty_c。
 *   电流 A、电压 V、角度 rad、机械速度 rad/s、力矩 Nm，duty 为归一化比例；
 *   顺序与遥测掩码不同。
 *   state 对应 foc_state_t (0停止/1校准/2对齐/3运行/4故障)，mode 见 TARGET。
 *
 * TELEMETRY (11 + 4*popcount(mask) 字节):
 *   @0 motor u8, @1 sample_seq u16, @3 state u8, @4 mode u8,
 *   @5 faults u16 (仅低16位), @7 mask u32, @11 按掩码位升序排列的 f32。
 *   sample_seq 每次成功入 TX 队列后递增；队列丢样不递增，不能用于统计丢样数。
 *   divider 为毫秒周期（HAL tick），约 1kHz/divider；同 tick 多次唤醒不会增加样本，
 *   延迟后不补发历史样本。这不是硬件采样时间戳。
 *
 * DIAG (47 字节):
 *   @0 motor u8, @1 board_fault u32, @5 isr_max_cycles u32,
 *   @9 isr_max_steady u32, @13 sample_count u32,
 *   @17 driver_status1 u16, @19 driver_status2 u16,
 *   @21 ident_state u8, @22 ident_reason u8,
 *   @23 ident_pole_pairs f32, @27 ident_offset_rad f32,
 *   @31 electrical_offset_rad f32, @35 offset_b f32, @39 offset_c f32,
 *   @43 raw_b u16, @45 raw_c u16。
 *   ISR 为 CPU 周期，offset_b/c 和 raw_b/c 为 ADC 码；辨识枚举见 motor_board.h。
 *
 * ACK code=0 只确认请求已接收：动作/目标进入邮箱，参数写入同步完成，
 * 辨识发布状态后由 ISR 继续；动作完成须查 STATUS，辨识完成须查 DIAG。
 */

/* ACK/NAK codes. */
#define MOTOR_CODE_QUEUED           0x00U /* accepted / queued for the ISR */
#define MOTOR_CODE_BUSY             0x01U /* mailbox full, board fault or running */
#define MOTOR_CODE_MOTOR            0x02U /* motor index out of range */
#define MOTOR_CODE_CMD              0x03U /* unknown command, action or mode */
#define MOTOR_CODE_VALUE            0x04U /* non-finite or out-of-range value */
#define MOTOR_CODE_PARAM            0x05U /* unknown parameter id */
#define MOTOR_CODE_LENGTH           0x06U /* payload length mismatch */
#define MOTOR_CODE_READONLY         0x07U /* parameter is read-only */
#define MOTOR_CODE_REVISION         0x08U /* expected RAM revision conflicts */
#define MOTOR_CODE_SESSION          0x09U /* boot session conflicts or failed */
#define MOTOR_CODE_NOT_FOUND        0x0AU /* job or result unavailable */
#define MOTOR_CODE_TOO_LATE         0x0BU /* cancellation past commit boundary */

/* Motor actions for MOTOR_CMD_MOTOR_ACTION. */
#define MOTOR_ACTION_STOP           0x00U
#define MOTOR_ACTION_CALIBRATE      0x01U
#define MOTOR_ACTION_ALIGN          0x02U
#define MOTOR_ACTION_START          0x03U
#define MOTOR_ACTION_CLEAR          0x04U
#define MOTOR_ACTION_IDENTIFY       0x05U /* motor 0 only; observe GET_DIAG */

/* Control modes for MOTOR_CMD_SET_TARGET (mirror foc_mode_t). */
#define MOTOR_TARGET_CURRENT        0x00U
#define MOTOR_TARGET_TORQUE         0x01U
#define MOTOR_TARGET_SPEED          0x02U
#define MOTOR_TARGET_POSITION       0x03U
/* Reported by STATUS/TELEMETRY/IMPEDANCE_STATUS only; use IMPEDANCE_SET. */
#define MOTOR_MODE_IMPEDANCE         0x04U
/* Dedicated current-unit SET/GET; never accepted by legacy SET_TARGET. */
#define MOTOR_MODE_CURRENT_IMPEDANCE 0x05U

/* Telemetry channel mask bits; payload floats follow bit 0 upward. */
#define MOTOR_TELEM_IQ_A            (1UL << 0)
#define MOTOR_TELEM_ID_A            (1UL << 1)
#define MOTOR_TELEM_IQ_TARGET_A     (1UL << 2)
#define MOTOR_TELEM_SPEED_RAD_S     (1UL << 3)
#define MOTOR_TELEM_ANGLE_MECH_RAD  (1UL << 4)
#define MOTOR_TELEM_ANGLE_ELEC_RAD  (1UL << 5)
#define MOTOR_TELEM_VBUS_V          (1UL << 6)
#define MOTOR_TELEM_TORQUE_NM       (1UL << 7)
#define MOTOR_TELEM_IA_A            (1UL << 8)
#define MOTOR_TELEM_IB_A            (1UL << 9)
#define MOTOR_TELEM_IC_A            (1UL << 10)
#define MOTOR_TELEM_VD_V            (1UL << 11)
#define MOTOR_TELEM_VQ_V            (1UL << 12)
#define MOTOR_TELEM_DUTY_A          (1UL << 13)
#define MOTOR_TELEM_DUTY_B          (1UL << 14)
#define MOTOR_TELEM_DUTY_C          (1UL << 15)
#define MOTOR_TELEM_POS_TARGET_RAD  (1UL << 16)
#define MOTOR_TELEM_POS_ERROR_RAD   (1UL << 17)
#define MOTOR_TELEM_EST_ANGLE_RAD   (1UL << 18)
#define MOTOR_TELEM_EST_SPEED_RAD_S (1UL << 19)
#define MOTOR_TELEM_EMF_V           (1UL << 20)
#define MOTOR_TELEM_FLUX_WB         (1UL << 21)
#define MOTOR_TELEM_PLL_PHASE_RAD   (1UL << 22)
#define MOTOR_TELEM_CURRENT_RESIDUAL_A (1UL << 23)
#define MOTOR_TELEM_APPLIED_ALPHA_V (1UL << 24)
#define MOTOR_TELEM_APPLIED_BETA_V  (1UL << 25)
/* 2026-11-26 startup diagnostics: the drive-frame angle the current loop
 * actually used and its shortest signed offset to the estimate. Optional
 * mask bits; legacy masks and payload lengths stay byte-identical. */
#define MOTOR_TELEM_CONTROL_ANGLE_RAD  (1UL << 26)
#define MOTOR_TELEM_HANDOVER_ERROR_RAD (1UL << 27)
/* New unavailable samples use quiet NaN; status floats remain finite. */
#define MOTOR_TELEM_ALL             0x0FFFFFFFUL

/* Parameter ids (u16). Values transfer as float32. */
#define MOTOR_PARAM_CURRENT_KP      0x0101U
#define MOTOR_PARAM_CURRENT_KI      0x0102U
#define MOTOR_PARAM_SPEED_KP        0x0103U
#define MOTOR_PARAM_SPEED_KI        0x0104U
#define MOTOR_PARAM_CURRENT_LIMIT   0x0105U
#define MOTOR_PARAM_OVERCURRENT     0x0106U
#define MOTOR_PARAM_SPEED_LIMIT     0x0107U
#define MOTOR_PARAM_TORQUE_CONST    0x0108U
#define MOTOR_PARAM_POLE_PAIRS      0x0109U
#define MOTOR_PARAM_ENCODER_DIR     0x010AU
#define MOTOR_PARAM_ALIGN_CURRENT   0x010BU
#define MOTOR_PARAM_ALIGN_VOLTAGE   0x010CU
#define MOTOR_PARAM_MODULATION      0x010DU
#define MOTOR_PARAM_BUS_MIN_V       0x010EU
#define MOTOR_PARAM_BUS_MAX_V       0x010FU
#define MOTOR_PARAM_CURR_FILTER     0x0110U
#define MOTOR_PARAM_POSITION_KP     0x0111U
#define MOTOR_PARAM_POSITION_KI     0x0112U
/* Derivative gains (0 = plain PI) and per-loop algorithm selection. */
#define MOTOR_PARAM_CURRENT_KD      0x0113U
#define MOTOR_PARAM_SPEED_KD        0x0114U
#define MOTOR_PARAM_POSITION_KD     0x0115U
#define MOTOR_PARAM_CURRENT_ALGO    0x0116U /* MOTOR_ALGO_* below */
#define MOTOR_PARAM_SPEED_ALGO      0x0117U
#define MOTOR_PARAM_POSITION_ALGO   0x0118U
/* LADRC parameters per loop: b0, loop bandwidth wc, observer bandwidth wo. */
#define MOTOR_PARAM_CURRENT_B0      0x0119U
#define MOTOR_PARAM_SPEED_B0        0x011AU
#define MOTOR_PARAM_POSITION_B0     0x011BU
#define MOTOR_PARAM_CURRENT_WC      0x011CU
#define MOTOR_PARAM_SPEED_WC        0x011DU
#define MOTOR_PARAM_POSITION_WC     0x011EU
#define MOTOR_PARAM_CURRENT_WO      0x011FU
#define MOTOR_PARAM_SPEED_WO        0x0120U
#define MOTOR_PARAM_POSITION_WO     0x0121U
/* SMC parameters per loop: switching gain and boundary layer phi. */
#define MOTOR_PARAM_CURRENT_KSWITCH 0x0122U
#define MOTOR_PARAM_SPEED_KSWITCH   0x0123U
#define MOTOR_PARAM_POSITION_KSWITCH 0x0124U
#define MOTOR_PARAM_CURRENT_PHI     0x0125U
#define MOTOR_PARAM_SPEED_PHI       0x0126U
#define MOTOR_PARAM_POSITION_PHI    0x0127U
/* Motor bring-up diagnostics and scaling, see motor_board.c for the ranges.
 * CURRENT_SENSE is the shunt+gain scaling (A per ADC count); SPEED_DIVIDER
 * decimates the speed loop; ELEC_OFFSET is the align/ident zero angle and
 * writing it marks the axis aligned; OFFSET_B/C and ADC_RAW_B/C expose the
 * current-sense zero offsets and live raw counts (read-only); CALIB_SAMPLES
 * and ALIGN_TICKS size the calibration/alignment procedures. */
#define MOTOR_PARAM_CURRENT_SENSE   0x0128U
#define MOTOR_PARAM_SPEED_DIVIDER   0x0129U
#define MOTOR_PARAM_ELEC_OFFSET     0x012AU
#define MOTOR_PARAM_OFFSET_B        0x012BU /* read-only */
#define MOTOR_PARAM_OFFSET_C        0x012CU /* read-only */
#define MOTOR_PARAM_ADC_RAW_B       0x012DU /* read-only */
#define MOTOR_PARAM_ADC_RAW_C       0x012EU /* read-only */
#define MOTOR_PARAM_CALIB_SAMPLES   0x012FU
#define MOTOR_PARAM_ALIGN_TICKS     0x0130U
/* 全轴共享速度反馈一阶滤波 α（0<α≤1，默认 0.2），不是每轴独立参数。
 * 写任一合法轴会影响所有轴；越小越平滑但滞后越大。 */
#define MOTOR_PARAM_SPEED_FILTER    0x0131U
#define MOTOR_PARAM_CURRENT_IMPEDANCE_KI 0x0132U /* A/(rad*s), 0 disables integration */

/* Parameter ids in [0x012B, 0x012E] never accept MOTOR_CMD_PARAM_SET. */
#define MOTOR_PARAM_IS_READONLY(id) \
    (((id) >= MOTOR_PARAM_OFFSET_B) && ((id) <= MOTOR_PARAM_ADC_RAW_C))

/* Control algorithm codes for the *_ALGO parameters (mirror foc_ctrl.h). */
#define MOTOR_ALGO_PID              0U
#define MOTOR_ALGO_LADRC            1U
#define MOTOR_ALGO_SMC              2U

/* CRC-16/XMODEM，无共享状态；length>0 时 data 必须有效，length=0 返回 0。 */
uint16_t motor_protocol_crc(const uint8_t *data, uint32_t length);

/* 仅由命令任务分发完整且 CRC 已通过的帧；本函数不校验 CRC、不保留 payload。
 * length>0 时 payload 必须指向至少 length 字节；未知命令/长度错误回复 NAK。
 * 使用共享 TX 草稿和遥测状态，不可重入；由 motor_app_poll 保证响应队列余量。 */
void motor_protocol_process(uint8_t seq, uint8_t cmd,
                            const uint8_t *payload, uint8_t length);

/* motor_app_poll 内部每轮调用一次；同任务执行，不可从其它任务/ISR 调用。
 * 配置时 mask=0 禁用，未知位被屏蔽，divider=0 被拒绝；TX 满则丢弃本次样本。 */
void motor_protocol_poll(void);
void motor_protocol_reset_streams(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_PROTOCOL_H */
