"""Read-only diagnostic interpretations. Suggestions, not root-cause proof."""
import math
import protocol


def invalid_status_fields(state):
    invalid = [key for key, value in state.items()
               if isinstance(value, float) and not math.isfinite(value)]
    if state.get('state') not in protocol.STATE_NAMES:
        invalid.append('state')
    if state.get('mode') not in protocol.MODE_NAMES:
        invalid.append('mode')
    return invalid


def explain_diag(data):
    findings = []
    board = data.get('board_fault', 0)
    if board:
        findings.append('板级故障锁存：%s。先查原因；轴clear不保证恢复板级锁存。' % protocol.board_fault_text(board))
    s1, s2 = data.get('driver_status1', 0), data.get('driver_status2', 0)
    driver_bits = [(0, 'C相低侧过流'), (1, 'C相高侧过流'),
                   (2, 'B相低侧过流'), (3, 'B相高侧过流'),
                   (4, 'A相低侧过流'), (5, 'A相高侧过流'),
                   (6, '过温预警'), (7, '过温关断'),
                   (8, 'PVDD欠压'), (9, 'GVDD欠压'), (10, 'FAULT汇总')]
    causes = [label for bit, label in driver_bits if s1 & (1 << bit)]
    if s2 & (1 << 7):
        causes.append('GVDD过压')
    if causes:
        findings.append('DRV8301锁存位：%s。寄存器是共享快照，不保证对应当前选中轴或当前时刻。' % '、'.join(causes))
    for axis in ('b', 'c'):
        offset = data.get('offset_' + axis)
        if offset is not None:
            if not math.isfinite(offset):
                findings.append('%s零偏不是有限数值：检查固件/协议，禁止据此标定。' % axis.upper())
            elif not 409.5 <= offset <= 3685.5:
                findings.append('%s零偏不在10%%~90%%窗口：先保持输出禁用，核查采样链/零偏校准。' % axis.upper())
        raw = data.get('raw_' + axis)
        if raw is not None and (raw <= 0 or raw >= 4095):
            findings.append('%s原始ADC接近/达到量程端点：可能未就绪或饱和，应核查，不直接判定接线损坏。' % axis.upper())
    if data.get('ident_state') == 3:
        reason = data.get('ident_reason')
        findings.append('辨识中止：%s。%s' %
                        (protocol.IDENT_REASON_NAMES.get(reason, str(reason)),
                         '这是用户停止记录，不单独视为硬件故障。' if reason == 5 else '未验证条件前不要自动重试。'))
    if not findings:
        findings.append('快照未显示已知异常位；这不证明电流比例、相序、保护或机械状态正确。')
    return findings
