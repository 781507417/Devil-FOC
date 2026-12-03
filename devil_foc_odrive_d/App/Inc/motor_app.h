#ifndef MOTOR_APP_H
#define MOTOR_APP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** USB CDC/WinUSB RX 回调的唯一生产者入口：复制 length 字节，不解析或控制电机。
 * data==NULL 时忽略；返回后调用方可立即复用缓冲区。
 * RX 环形缓冲可用 511 字节；溢出后丢弃不完整输入，由任务等待 CR/LF
 * 边界或 SOF+长度+CRC 完整二进制帧恢复。坏候选包整体隔离，不执行载荷片段，
 * 下次 poll 尝试输出 ERR RX_OVERFLOW。不要从多个生产者并发调用。 */
void motor_app_receive(const uint8_t *data, uint32_t length);
/* USB reset ISR: invalidate the old RX stream; never executes commands. */
void motor_app_reset_receive(void);

/** 命令任务唯一消费者，约每 1 ms 调用；ISR 中调用直接返回。
 * 每次推进 USB TX、遥测和最多 256 字节解析；TX 满时暂停消费 RX。
 * 文本行最多 95 字符，以 CR/LF 结束；二进制帧只能在文本行边界开始。
 * 内部调用 motor_protocol_poll，应用不得再额外调用一次。 */
void motor_app_poll(void);

/** 与 poll 同一任务调用，将完整数据复制到控制/遥测各 8 槽队列。
 * 另有最多 512 字节在途批次；控制帧保留独立容量，遥测满时丢弃新样本。
 * true 表示已入队，调用方可复用 data；不代表 USB 交付成功。
 * data==NULL、length 为 0 或超过 384、队列满时返回 false，不部分入队。
 * 无锁且不可重入；调用方处理失败，USB 断开不会自动停止电机。 */
bool motor_app_send_raw(const uint8_t *data, uint16_t length);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_APP_H */
