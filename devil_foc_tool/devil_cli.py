# -*- coding: utf-8 -*-
"""Devil FOC 命令行调试工具（无 GUI，同步收发）。

用法示例:
    python devil_cli.py ports
    python devil_cli.py -p COM11 info
    python devil_cli.py -p COM11 check           # 上电体检（只读）
    python devil_cli.py -p COM11 ident           # 仅辨识（高级操作，会转动）
    python devil_cli.py -p COM11 autotune 0 save # 完整换相整定，显式可选保存
    python devil_cli.py -p COM11 autotune-status [request_id]
    python devil_cli.py -p COM11 autotune-cancel request_id
    python devil_cli.py -p COM11 config status   # 或 save/load/defaults
    python devil_cli.py -p COM11 algo apply 0 PID LADRC SMC
    python devil_cli.py -p COM11 status 0
    python devil_cli.py -p COM11 calib 0
    python devil_cli.py -p COM11 align 0
    python devil_cli.py -p COM11 current 0 1.0
    python devil_cli.py -p COM11 start 0
    python devil_cli.py -p COM11 telem 0 9 5 3   # 通道掩码 9, 分频 5, 3 秒
    python devil_cli.py -p COM11 param list
    python devil_cli.py -p COM11 param get 0 0x0109
    python devil_cli.py -p COM11 param set 0 0x0116 1   # 电流环切 LADRC
    python devil_cli.py -p COM11 diag 0               # 板级/采样链诊断
    python devil_cli.py -p COM11 text "m0 status"
    python devil_cli.py --demo check             # 内置模拟器自测
"""
import argparse
import sys
import time
import secrets
import json
from job_state import JobSession, TERMINAL

import protocol

# Windows 控制台默认 GBK，统一按 UTF-8 输出避免中文乱码
try:
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    sys.stderr.reconfigure(encoding='utf-8', errors='replace')
except Exception:
    pass


class Device(object):
    """同步请求/应答封装；transport 需实现 write/read/in_waiting/is_open/close。"""

    def __init__(self, transport):
        self.port = transport
        self.parser = protocol.MixedStreamDecoder()
        self.seq = 0
        self.rx = []          # 未匹配的响应 (seq, cmd, payload)
        self.text = ''
        self.strict_seq = False
        self._negotiated = False
        self._firmware = (0, 0, 0)
        self._motor_count = 0
        self._caps = None

    # ---- 基础收发 ----
    def send(self, cmd, payload=b''):
        self.seq = (self.seq + 1) & 0xFF
        frame = protocol.build_frame(cmd, payload, self.seq)
        written = self.port.write(frame)
        if written is not None and written != len(frame):
            raise RuntimeError('串口部分写入；命令结果未知，不自动补发')
        return self.seq

    def pump(self, timeout=0.2, return_on_data=False):
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            waiting = self.port.in_waiting
            data = self.port.read(min(waiting, 4096) if waiting else 1)
            now = time.perf_counter()
            events = self.parser.feed(data, now=now) if data else self.parser.expire(now)
            for kind, value in events:
                if kind == 'frame':
                    self.rx.append(value)
                    self.rx[:] = self.rx[-512:]
                else:
                    self.text = (self.text + value)[-65536:]
            if data and return_on_data:
                return
            if not data:
                # Memory/nonblocking transports must not spin at 100% CPU.
                time.sleep(0.0005)

    def request(self, cmd, payload=b'', want=(), timeout=0.6, retries=3):
        """发送并等待响应；ACK/NAK 按本请求的 seq 匹配。

        - 迟到的陈旧 ACK/NAK（seq 不符）会被直接丢弃，不会误当本次结果；
        - 动作类命令应传 retries=1，避免设备响应慢时重复下发。
        返回 (cmd, payload) 或 None（超时）。
        """
        if cmd != protocol.CMD_PING and not self._negotiated:
            if not self.info():
                raise RuntimeError('固件版本握手超时；未发送命令')
        if cmd in (protocol.CMD_PARAM_GET, protocol.CMD_PARAM_SET):
            pid = int.from_bytes(payload[1:3], 'little')
            if not protocol.param_supported(pid, self._firmware):
                raise RuntimeError('当前固件不支持电流阻抗 Ki')
        # Legacy responses have seq=0: never automatically repeat such reads.
        if not self.strict_seq:
            retries = 1
        if cmd in (protocol.CMD_MOTOR_ACTION, protocol.CMD_SET_TARGET, protocol.CMD_PARAM_SET,
                   protocol.CMD_AUTOTUNE_START, protocol.CMD_CANCEL_JOB, protocol.CMD_CONFIG_SAVE,
                   protocol.CMD_CONFIG_LOAD, protocol.CMD_CONFIG_DEFAULTS, protocol.CMD_APPLY_ALGORITHMS,
                   protocol.CMD_FEEDBACK_CFG_BEGIN, protocol.CMD_FEEDBACK_CFG_FIELD,
                   protocol.CMD_FEEDBACK_CFG_FINISH, protocol.CMD_SENSORLESS_START,
                   protocol.CMD_SET_IMPEDANCE, protocol.CMD_ELECTRICAL_START):
            retries = 1
        for _attempt in range(retries):
            self.rx.clear()
            seq = self.send(cmd, payload)
            deadline = time.perf_counter() + timeout
            while time.perf_counter() < deadline:
                self.pump(min(0.01, max(0, deadline - time.perf_counter())), return_on_data=True)
                result = self._match_response(seq, want, cmd, payload)
                if result is not None:
                    return result
        return None

    def _match_response(self, seq, want, request_cmd=None, request_payload=b''):
        for index, (frame_seq, real_cmd, real_payload) in enumerate(self.rx):
            if real_cmd in (protocol.RSP_ACK, protocol.RSP_NAK):
                if (len(real_payload) != 2 or real_payload[0] != seq
                        or (self.strict_seq and frame_seq != seq)):
                    continue
                if real_cmd == protocol.RSP_NAK:
                    del self.rx[index]
                    raise RuntimeError('设备拒绝: %s' % protocol.CODE_NAMES.get(real_payload[1], real_payload[1]))
                if real_cmd not in want:
                    continue
            elif real_cmd in want:
                if self.strict_seq and frame_seq != seq:
                    continue
                if real_cmd in (0x88,0x89,0x8a,0x8b,0x8c,0x8d,0x8e,0x8f,0x90) and not protocol.response_matches(request_cmd, request_payload, real_cmd, real_payload):
                    continue
                if request_cmd == protocol.CMD_PARAM_GET:
                    if len(real_payload) != 7 or real_payload[:3] != request_payload[:3]:
                        continue
                elif request_cmd in (protocol.CMD_GET_STATUS, protocol.CMD_GET_DIAG):
                    if not real_payload or real_payload[:1] != request_payload[:1]:
                        continue
            else:
                continue
            del self.rx[index]
            return real_cmd, real_payload
        return None

    # ---- 命令 ----
    def info(self):
        got = self.request(protocol.CMD_PING, b'', (protocol.RSP_INFO,))
        info = protocol.parse_info(got[1]) if got else None
        if info:
            self._negotiated = True
            self.strict_seq = tuple(map(int, info['fw'].split('.'))) >= (1, 3, 0)
            self._firmware = tuple(map(int, info['fw'].split('.')))
            self._motor_count = info['motors']
        return info

    def status(self, motor):
        got = self.request(protocol.CMD_GET_STATUS,
                           protocol.payload_get_status(motor),
                           (protocol.RSP_STATUS,))
        return protocol.parse_status(got[1]) if got else None

    def action(self, motor, action):
        if action != protocol.ACTION_STOP:
            self._require_idle()
        # 动作命令只发一次：设备响应慢时重试会重复触发校准/启动
        got = self.request(protocol.CMD_MOTOR_ACTION,
                           protocol.payload_motor_action(motor, action),
                           (protocol.RSP_ACK,), retries=1, timeout=1.2)
        return got is not None

    def target(self, motor, mode, value):
        self._require_idle()
        got = self.request(protocol.CMD_SET_TARGET,
                           protocol.payload_set_target(motor, mode, value),
                           (protocol.RSP_ACK,), retries=1)
        return got is not None

    def param_get(self, motor, pid):
        got = self.request(protocol.CMD_PARAM_GET,
                           protocol.payload_param_get(motor, pid),
                           (protocol.RSP_PARAM_VALUE,))
        if not got:
            return None
        _m, _pid, value = protocol.parse_param_value(got[1])
        return value

    def param_set(self, motor, pid, value):
        if pid == protocol.MOTOR_PARAM_CURRENT_IMPEDANCE_KI:
            return self._set_ki(motor, value)
        self._require_idle()
        if pid in protocol.PARAM_READONLY:
            raise ValueError('只读参数')
        got = self.request(protocol.CMD_PARAM_SET,
                           protocol.payload_param_set(motor, pid, value),
                           (protocol.RSP_ACK,), retries=1)
        if got is None:
            return False
        actual = self.param_get(motor, pid)
        import math
        if actual is None or not math.isclose(actual, value, rel_tol=2e-6, abs_tol=1e-9):
            raise RuntimeError('写入已 ACK，但回读未确认；不要自动重试')
        return True

    def _set_ki(self, motor, value):
        from current_impedance_codec import CAP_CURRENT_IMPEDANCE

        pid = protocol.MOTOR_PARAM_CURRENT_IMPEDANCE_KI
        value = protocol.param_parse_input(pid, str(value))
        if not self._negotiated and not self.info():
            raise RuntimeError('固件版本握手超时；未发送命令')
        if not protocol.param_supported(pid, self._firmware):
            raise RuntimeError('当前固件不支持电流阻抗 Ki')
        if not 0 <= motor < self._motor_count:
            raise ValueError('电机号无效')
        caps, config = self._job_context(CAP_CURRENT_IMPEDANCE, motor)
        for axis in range(self._motor_count):
            state = self.status(axis)
            if not state or state['state'] != 0 or state['faults'] or state.get('output_enabled'):
                raise RuntimeError('Ki 写入要求所有轴停止、无故障且输出关闭')
        diag = self.diag(0)
        if not diag or diag['board_fault'] or diag['ident_state'] == 1:
            raise RuntimeError('Ki 写入需要无故障且空闲的板级诊断')
        before = self.param_get(motor, pid)
        if before is None:
            raise RuntimeError('Ki 写入前的设备值未确认')
        protocol.param_parse_input(pid, str(before))
        current = self.config_status()
        if (not current or current['boot'] != caps['boot'] or current['busy']
                or current['ram_revision'] != config['ram_revision']):
            raise RuntimeError('Ki 写入前配置已改变')
        got = self.request(protocol.CMD_PARAM_SET, protocol.payload_param_set(motor, pid, value),
                           (protocol.RSP_ACK,), retries=1)
        if got is None:
            return False
        actual = self.param_get(motor, pid)
        if got[1][1] != protocol.CODE_QUEUED or not protocol.ki_readback_matches(value, actual):
            raise RuntimeError('Ki 的 ACK 或 float32 回读未确认；请重新应用')
        revision = (config['ram_revision'] + (not protocol.ki_readback_matches(value, before))) & 0xffffffff
        current = self.config_status()
        if (not current or current['boot'] != caps['boot'] or current['busy']
                or current['ram_revision'] != revision):
            raise RuntimeError('Ki 的 RAM 修订号未确认；请重新应用')
        return True

    def diag(self, motor):
        got = self.request(protocol.CMD_GET_DIAG,
                           protocol.payload_get_diag(motor),
                           (protocol.RSP_DIAG,))
        return protocol.parse_diag(got[1]) if got else None

    def telem_config(self, motor, mask, divider):
        return self.request(protocol.CMD_TELEM_CONFIG,
                            protocol.payload_telem_config(motor, mask, divider),
                            (protocol.RSP_ACK,), retries=1) is not None

    def collect_telemetry(self, seconds, motor=0):
        samples = []
        deadline = time.perf_counter() + seconds
        while time.perf_counter() < deadline:
            self.pump(0.05)
            self._drain_telemetry(samples)
        return [sample for sample in samples if sample['motor'] == motor]

    def _drain_telemetry(self, out):
        """一次取走 rx 中全部遥测帧，避免高帧率下积压导致分析滞后。"""
        if not self.rx:
            return
        keep = []
        for seq, cmd, payload in self.rx:
            if cmd == protocol.RSP_TELEMETRY:
                out.append(protocol.parse_telemetry(payload))
            else:
                keep.append((seq, cmd, payload))
        self.rx[:] = keep

    def text_command(self, line, wait=0.4):
        """发送文本命令并返回可打印回复。"""
        self._require_idle()
        self.rx.clear()
        self.text = ''
        self.port.write((line + '\n').encode('ascii'))
        time.sleep(wait)
        self.pump(0.4)
        return ''.join(ch for ch in self.text if 32 <= ord(ch) < 127)

    def caps(self):
        got = self.request(protocol.CMD_GET_CAPS, want=(protocol.RSP_CAPS,))
        self._caps = protocol.decode(got[0], got[1]) if got else None
        return self._caps

    def config_status(self):
        got = self.request(protocol.CMD_CONFIG_STATUS, want=(protocol.RSP_CONFIG,))
        return protocol.decode(*got) if got else None

    def _require_idle(self):
        if not self._negotiated and not self.info():
            raise RuntimeError('固件版本握手超时；未发送命令')
        if self._firmware >= (1, 4, 0):
            status = self.config_status()
            if status is None or status['busy']:
                raise RuntimeError('设备任务活动或配置状态未知，写入未下发；STOP仍可用')

    def _job_context(self, feature, motor=None, mask='config_mask'):
        caps = self.caps()
        if not caps or not caps['boot'] or caps['init_reason'] or not caps['feature_bits'] & feature:
            raise RuntimeError('固件未提供此能力或会话初始化失败')
        if motor is not None and not caps[mask] & (1 << motor):
            raise ValueError('此轴未提供该能力')
        status = self.config_status()
        if not status or status['boot'] != caps['boot'] or status['busy']:
            raise RuntimeError('配置状态未确认/设备忙，动作未发送')
        return caps, status

    def job_status(self, request_id=0, boot=None):
        caps = self._caps or self.caps()
        if not caps:
            raise RuntimeError('能力查询未确认')
        got = self.request(protocol.CMD_GET_JOB,
            protocol.encode('GET_JOB', (boot or caps['boot'], request_id)), (protocol.RSP_JOB,), retries=1)
        return protocol.decode(*got) if got else None

    def job_cancel(self, request_id):
        caps = self.caps()
        if not caps or not caps['feature_bits'] & protocol.CAP_CANCEL:
            raise RuntimeError('取消能力不可用')
        if not request_id:
            raise ValueError('取消需要明确非零 request_id')
        got = self.request(protocol.CMD_CANCEL_JOB,
            protocol.encode('CANCEL_JOB', (caps['boot'], request_id)), (protocol.RSP_JOB,), retries=1, timeout=1.2)
        return protocol.decode(*got) if got else None

    def _wait_job(self, session, got, timeout=125):
        if got:
            session.accept(protocol.decode(*got))
        deadline = time.perf_counter() + timeout
        try:
            while session.active and time.perf_counter() < deadline:
                status = self.job_status(session.request_id, session.boot)
                if status:
                    session.accept(status)
                if session.active:
                    time.sleep(.2)
        except (RuntimeError, OSError) as exc:
            session.unknown(str(exc))
        if session.active:
            session.unknown('连接/任务终态未确认；不会自动重发动作')
        if session.status and session.status['state'] in TERMINAL and session.kind == 1:
            for page in range(14):
                try:
                    result = self.request(protocol.CMD_GET_JOB_RESULT,
                        protocol.encode('GET_JOB_RESULT', (session.boot, session.request_id, page)),
                        (protocol.RSP_JOB_RESULT,), retries=1)
                    if not result:
                        break
                    values = protocol.decode(*result)
                    session.pages[page] = values
                    if page == session.pages.get(0, {}).get('candidate_count', 0):
                        break
                except RuntimeError:
                    break  # status remains authoritative; incomplete result pages are visible
        return session.report()

    def autotune(self, motor=0, save=False, request_id=None, timeout=125):
        caps, status = self._job_context(protocol.CAP_AUTOTUNE, motor, 'tune_mask')
        if save and not caps['feature_bits'] & protocol.CAP_FLASH:
            raise RuntimeError('Flash能力不可用')
        request_id = request_id or secrets.randbelow(0xffffffff) + 1
        session = JobSession(caps['boot'], request_id, 1)
        got = self.request(protocol.CMD_AUTOTUNE_START, protocol.encode('AUTOTUNE_START',
            (caps['boot'], motor, request_id, 0, int(save), status['ram_revision'])),
            (protocol.RSP_JOB,), retries=1, timeout=1.2)
        return self._wait_job(session, got, timeout)

    def config_action(self, action, request_id=None):
        caps, status = self._job_context(protocol.CAP_FLASH)
        command, kind = {'save': (protocol.CMD_CONFIG_SAVE, 2), 'load': (protocol.CMD_CONFIG_LOAD, 3), 'defaults': (protocol.CMD_CONFIG_DEFAULTS, 4)}[action]
        request_id = request_id or secrets.randbelow(0xffffffff) + 1
        session = JobSession(caps['boot'], request_id, kind)
        got = self.request(command, protocol.encode(command, (caps['boot'], request_id, status['ram_revision'])), (protocol.RSP_JOB,), retries=1, timeout=1.2)
        report = self._wait_job(session, got)
        report['config'] = self.config_status()
        if kind in (3, 4) and session.status and session.status['result_flags'] & 1:
            report['parameters'] = {str(pid): self.param_get(0, pid) for pid in protocol.PARAMS_SORTED
                                    if protocol.param_supported(pid, self._firmware)}
        return report

    def algo_apply(self, motor, current, speed, position):
        caps, status = self._job_context(protocol.CAP_PROFILES, motor)
        if any(value not in (0, 1, 2) for value in (current, speed, position)):
            raise ValueError('算法仅允许 PID/LADRC/SMC (0/1/2)')
        got = self.request(protocol.CMD_APPLY_ALGORITHMS, protocol.encode('APPLY_ALGORITHMS',
            (caps['boot'], motor, current, speed, position, status['ram_revision'])), (protocol.RSP_CONFIG,), retries=1)
        return protocol.decode(*got) if got else None


# ---------------- 输出辅助 ----------------

def show_status(s):
    print('M%d  状态=%s 模式=%s 故障=%s' %
          (s['motor'], protocol.STATE_NAMES.get(s['state'], '?'),
           protocol.MODE_NAMES.get(s['mode'], '?'),
           protocol.fault_text(s['faults'])))
    print('    校准=%s 对齐=%s 上条命令=%s #%d' %
          ('是' if s['calibrated'] else '否',
           '是' if s['aligned'] else '否',
           '成功' if s['last_command_ok'] else '失败', s['command_count']))
    print('    Iq=%.3f A  Iq_target=%.3f A  速度=%.2f rad/s  角度=%.3f rad' %
          (s['iq_a'], s['iq_target'], s['speed'], s['angle_mech']))
    print('    母线=%.2f V  力矩=%.4f Nm  占空比=(%.2f, %.2f, %.2f)  饱和=%d' %
          (s['vbus'], s['torque'], s['duty_a'], s['duty_b'], s['duty_c'],
           s['saturation_count']))


def cmd_check(dev, args):
    info = dev.info()
    if not info:
        print('✗ 无响应：请确认串口正确、板子已上电、CDC 已枚举')
        return 1
    print('协议 v%d，固件 v%s，电机数 %d' %
          (info['proto'], info['fw'], info['motors']))

    problems = []
    warnings = []
    for motor in range(info['motors']):
        try:
            s = dev.status(motor)
        except RuntimeError as exc:
            print('M%d 状态查询失败: %s' % (motor, exc))
            continue
        if not s:
            problems.append('M%d 无状态响应' % motor)
            continue
        show_status(s)
        if s['faults']:
            problems.append('M%d 存在故障位 %s' %
                            (motor, protocol.fault_text(s['faults'])))
        if s['state'] == 4:
            problems.append('M%d 处于 FAULTED，控制命令会被拒绝' % motor)
        if not s['calibrated']:
            warnings.append('M%d 未做零偏校准（需静止执行 calibrate）' % motor)
        if not s['aligned']:
            warnings.append('M%d 未对齐（可执行 align 或 autotune 完整整定）' % motor)
        try:
            kt = dev.param_get(motor, 0x0108)
            poles = dev.param_get(motor, 0x0109)
            vbus_lo = dev.param_get(motor, 0x010E)
            vbus_hi = dev.param_get(motor, 0x010F)
            if kt is not None and poles is not None:
                print('    参数: Kt=%.4f Nm/A 极对数=%.0f' % (kt, poles))
                if kt == 0.0:
                    warnings.append('M%d Kt=0，力矩(Nm)模式会被拒绝' % motor)
            if vbus_lo is not None and vbus_hi is not None:
                if not (vbus_lo <= s['vbus'] <= vbus_hi):
                    problems.append('M%d 母线 %.2f V 超出配置窗口 %.1f~%.1f V'
                                    % (motor, s['vbus'], vbus_lo, vbus_hi))
        except RuntimeError as exc:
            warnings.append('M%d 参数读取失败: %s' % (motor, exc))

    print()
    if problems:
        print('需要处理:')
        for item in problems:
            print('  ✗', item)
    if warnings:
        print('提醒:')
        for item in warnings:
            print('  !', item)
    if not problems and not warnings:
        print('✓ 体检通过')
    return 0 if not problems else 1


def cmd_ident(dev, args):
    """Advanced identify-only action; binary action and DIAG, never text."""
    motor = int(args[0]) if args else 0
    if not dev.action(motor, protocol.ACTION_IDENTIFY):
        print('辨识受理未确认，结果未知；未重发')
        return 1
    deadline = time.perf_counter() + 30.0
    while time.perf_counter() < deadline:
        diag = dev.diag(motor)
        if diag and diag['ident_state'] in (2, 3):
            print('仅辨识：%s · 极对数 %.5g · 零位 %.6g rad · 原因 %s' % (
                protocol.IDENT_STATE_NAMES.get(diag['ident_state'], '?'), diag['ident_pole_pairs'],
                diag['ident_offset_rad'], protocol.IDENT_REASON_NAMES.get(diag['ident_reason'], '?')))
            print('完整 13 点细扫/复验请使用 autotune。')
            return 0 if diag['ident_state'] == 2 else 1
        time.sleep(.2)
    print('辨识终态未知，未重发')
    return 1


def cmd_telem(dev, args):
    motor, mask, divider, seconds = args
    dev.telem_config(motor, mask, divider)
    samples = dev.collect_telemetry(seconds, motor)
    dev.telem_config(motor, 0, 1)
    if not samples:
        print('未收到遥测帧')
        return 1
    keys = [k for bit, k, _l, _u in protocol.TELEM_CHANNELS if mask & (1 << bit)]
    print('收到 %d 帧（%.1f Hz），通道: %s'
          % (len(samples), len(samples) / float(seconds), ', '.join(keys)))
    for key in keys:
        import math
        values = [s[key] for s in samples if key in s and math.isfinite(s[key])]
        if not values:
            continue
        print('  %-12s min=%9.4f max=%9.4f avg=%9.4f'
              % (key, min(values), max(values), sum(values) / len(values)))
    return 0


def cmd_diag(dev, motor):
    """读取并打印诊断帧（板级故障/ISR/驱动寄存器/ident/采样链）。"""
    d = dev.diag(motor)
    if not d:
        print('无诊断响应')
        return 1
    print('M%d 诊断:' % d['motor'])
    print('  板级故障锁存: %s' % protocol.board_fault_text(d['board_fault']))
    print('  ISR 峰值: %d 周期 (稳态 %d)，采样批数 %d'
          % (d['isr_max_cycles'], d['isr_max_steady'], d['sample_count']))
    print('  DRV8301 寄存器: %04X / %04X'
          % (d['driver_status1'], d['driver_status2']))
    state = protocol.IDENT_STATE_NAMES.get(d['ident_state'], '?')
    if d['ident_state'] in (2, 3):
        state += '（%s）' % protocol.IDENT_REASON_NAMES.get(
            d['ident_reason'], '?')
    print('  辨识: %s 极对数=%.2f 偏移=%.3f rad'
          % (state, d['ident_pole_pairs'], d['ident_offset_rad']))
    print('  电角度零位: %.3f rad' % d['elec_offset_rad'])
    print('  采样链: 零偏 B=%.0f C=%.0f LSB，原始 B=%d C=%d，偏差 B=%+.0f C=%+.0f'
          % (d['offset_b'], d['offset_c'], d['raw_b'], d['raw_c'],
             d['raw_b'] - d['offset_b'], d['raw_c'] - d['offset_c']))
    for key in ('offset_b', 'offset_c'):
        percent = d[key] / 4095.0 * 100.0
        if not 10.0 <= percent <= 90.0:
            print('  ! 零偏 %s = %.1f%% 满量程，超出 10%%~90%% 窗口'
                  % (key.split('_')[1].upper(), percent))
    return 0


def build_demo():
    """内置模拟器：内存管道 + 正弦遥测。"""
    from test_loopback import make_pair
    from demo_screenshot import SineEmulator
    host, device = make_pair()
    emulator = SineEmulator(device)
    emulator.start()
    time.sleep(0.1)
    return host, emulator


def cmd_profile(dev, args):
    """profile save|apply|show|list。"""
    import motor_profile

    sub = args[0].lower() if args else 'list'
    if sub == 'list':
        import glob
        import os
        root = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'profiles')
        paths = sorted(glob.glob(os.path.join(root, '*.json')))
        if not paths:
            print('profiles/ 下暂无配置文件')
            return 0
        for path in paths:
            try:
                profile = motor_profile.load(path)
            except (ValueError, OSError) as exc:
                print('%-46s 读取失败: %s' % (os.path.basename(path), exc))
                continue
            print('%-46s %s  %s' % (os.path.basename(path),
                                    profile.get('name', '?'),
                                    profile.get('note', '')))
        return 0

    if sub == 'show':
        path = args[1]
        print(motor_profile.describe(motor_profile.load(path)))
        return 0

    if sub == 'save':
        path = args[1]
        name = args[2] if len(args) > 2 else 'M0 电机配置'
        note = args[3] if len(args) > 3 else ''
        profile = motor_profile.collect(dev, 1, name, note)
        motor_profile.save(path, profile)
        print('已保存 %d 项参数 -> %s' % (len(profile['entries']), path))
        return 0

    if sub == 'apply':
        path = args[1]
        profile = motor_profile.load(path)
        print('应用配置: %s（%d 项）' % (profile.get('name', '?'),
                                       len(profile['parsed'])))
        s = dev.status(0)
        if s['state'] != 0:
            print('轴非停止态（%s），先停止' %
                  protocol.STATE_NAMES.get(s['state']))
            print('  stop ->', dev.action(0, protocol.ACTION_STOP))
            time.sleep(0.4)
        written, failures = motor_profile.apply(dev, profile)
        print('写入成功 %d 项' % written)
        if failures:
            print('失败 %d 项：' % len(failures))
            for pid, name, value, reason in failures:
                print('  0x%04X %s <- %g: %s' % (pid, name, value, reason))
            return 1
        print('配置已生效（参数不保存到 Flash，断电后需重新应用）')
        return 0

    print('用法: profile list | show <file> | save <file> [名称] [备注] | apply <file>')
    return 2


def cmd_sensorless(dev,args,direction=None,allow_calibration=False,json_only=False):
    from sensorless_sync import SensorlessSync
    from sensorless_codec import FeedbackConfig, status_summary, FAILURE_HINTS, TXN_NAMES, REASON_NAMES
    from pathlib import Path
    client=SensorlessSync(dev)
    sub=args[0].lower() if args else 'status'
    if sub=='status':report=client.status(int(args[1]) if len(args)>1 else 0)
    elif sub=='stop':report=dict(stop_accepted=client.stop(int(args[1]) if len(args)>1 else 0))
    elif sub=='start':
        if direction is None:raise ValueError('sensorless start motor current|speed target 必须带 --direction positive|negative')
        motor=int(args[1]);mode={'current':0,'speed':2}[args[2]]
        report=client.start(motor,mode,float(args[3]),1 if direction=='positive' else -1,allow_calibration)
    elif sub=='config':
        action=args[1] if len(args)>1 else 'read'
        motor=int(args[2]) if len(args)>2 else 0
        if action=='read':
            report=client.read_config(motor).to_dict()
            if len(args)>3:Path(args[3]).write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
        elif action=='apply':
            candidate=FeedbackConfig.from_dict(json.loads(Path(args[3]).read_text(encoding='utf-8-sig')))
            report=client.apply_config(motor,candidate)
        elif action=='query':
            caps,_=client.context(motor);report=client.query(caps['boot'],int(args[3],0) if len(args)>3 else 0)
        else:raise ValueError('sensorless config read|apply|query motor [file|txn]')
    else:raise ValueError('sensorless status|config|start|stop')
    print(json.dumps(report,ensure_ascii=False,indent=2))
    # Human-readable follow-up: phase/reason/gates decoding for quick checks.
    if not json_only and isinstance(report,dict) and report.get('phase') is not None:
        try:
            config=client.read_config(int(args[1]) if len(args)>1 and sub in ('status','start') else 0) if sub in ('status','start') else None
        except Exception:
            config=None
        for line in status_summary(report,config):print(line)
        reason=report.get('reason',0)
        if reason in FAILURE_HINTS and (report.get('phase')==7 or reason):
            print('排查：%s' % FAILURE_HINTS[reason])
    if not json_only and isinstance(report,dict) and report.get('state') is not None and 'txn' in report:
        print('事务：%s · %s' % (TXN_NAMES.get(report.get('state'),report.get('state')),
                               REASON_NAMES.get(report.get('reason'),report.get('reason'))))
    return 0 if report is not None and not (isinstance(report,dict) and (report.get('stop_accepted') is False or report.get('outcome') in ('unknown','not_committed') or report.get('state') in (1,4,5,6))) else 1


def cmd_impedance(dev, args):
    """All seven fields are explicit; status never applies or starts a target."""
    from impedance_sync import ImpedanceSync
    from impedance_codec import ImpedanceTarget
    client = ImpedanceSync(dev)
    sub = args[0].lower() if args else 'status'
    if sub == 'status' and len(args) <= 2:
        report = client.status(int(args[1]) if len(args) > 1 else 0)
    elif sub == 'apply' and len(args) == 9:
        report = client.apply(int(args[1]), ImpedanceTarget(*map(float, args[2:])))
    else:
        raise ValueError('impedance status [motor] | apply motor position_rad velocity_ff_rad_s torque_ff_Nm Kp_Nm_rad Kd_Nm_s_rad velocity_limit_rad_s torque_limit_Nm')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report is not None and (sub == 'status' or report['outcome'] == 'applied') else 1


def main():
    parser = argparse.ArgumentParser(description='Devil FOC 命令行调试工具')
    parser.add_argument('-p', '--port', help='串口，如 COM11')
    parser.add_argument('--transport',choices=('cdc','winusb'),default='cdc',help='传输类型，默认保留CDC')
    parser.add_argument('--device-path',help='WinUSB设备接口路径；通过 --transport winusb ports 显式枚举')
    parser.add_argument('--demo', action='store_true', help='使用内置模拟器')
    parser.add_argument('command')
    parser.add_argument('args', nargs='*')
    parser.add_argument('--direction', choices=('positive','negative'), help='显式无感启动方向')
    parser.add_argument('--allow-calibration', action='store_true', help='无感启动需要时允许电流校准')
    parser.add_argument('--json-only', action='store_true', help='sensorless 命令仅输出原始 JSON')
    opts = parser.parse_args()

    # 无需设备的命令先处理（不强制要求 -p）
    plain = opts.command.lower()
    if plain == 'ports':
        if opts.transport=='winusb':
            from winusb_transport import enumerate_winusb
            for info in enumerate_winusb(): print(info['path'])
            return 0
        from serial.tools import list_ports
        for info in list_ports.comports():
            print('%-8s %s' % (info.device, info.description))
        return 0
    if plain == 'profile':
        sub = opts.args[0].lower() if opts.args else 'list'
        if sub in ('list', 'show'):
            return cmd_profile(None, opts.args)

    emulator = None
    if opts.demo:
        transport, emulator = build_demo()
    elif opts.transport=='winusb':
        if not opts.device_path:
            print('请通过 --device-path 指定WinUSB接口路径；ports命令可列出设备')
            return 2
        from winusb_transport import WinUSBTransport
        transport=WinUSBTransport(opts.device_path)
    else:
        if not opts.port:
            from serial.tools import list_ports
            print('可用串口:')
            for info in list_ports.comports():
                print('  %-8s %s' % (info.device, info.description))
            print('请用 -p 指定串口')
            return 2
        from serial_link import open_serial
        transport = open_serial(opts.port)

    dev = Device(transport)
    try:
        cmd = opts.command.lower()
        if cmd=='usb-stats':
            import struct
            from transport_stats import CAP_TRANSPORT_STATS
            caps=dev.caps()
            if not caps or not caps['feature_bits']&CAP_TRANSPORT_STATS:
                print('固件未提供传输统计'); return 1
            got=dev.request(protocol.CMD_GET_TRANSPORT_STATS,struct.pack('<I',caps['boot']),
                            (protocol.RSP_TRANSPORT_STATS,),retries=1)
            print(json.dumps(protocol.decode(*got) if got else None,ensure_ascii=False,indent=2))
            return 0 if got else 1
        if cmd == 'ports':
            from serial.tools import list_ports
            for info in list_ports.comports():
                print('%-8s %s' % (info.device, info.description))
            return 0
        if cmd == 'info':
            info = dev.info()
            print(info or '无响应')
            return 0 if info else 1
        if cmd == 'status':
            motor = int(opts.args[0]) if opts.args else 0
            s = dev.status(motor)
            if not s:
                print('无状态响应')
                return 1
            show_status(s)
            return 0
        if cmd == 'check':
            return cmd_check(dev, opts.args)
        if cmd == 'ident':
            return cmd_ident(dev, opts.args)
        if cmd == 'autotune':
            motor = int(opts.args[0]) if opts.args else 0
            report = dev.autotune(motor, len(opts.args) > 1 and opts.args[1].lower() == 'save')
            print(json.dumps(report, ensure_ascii=False, indent=2))
            return 0 if report['outcome'] == 'succeeded' else 1
        if cmd == 'sensorless':
            return cmd_sensorless(dev, opts.args, opts.direction, opts.allow_calibration, json_only=opts.json_only)
        if cmd == 'impedance':
            return cmd_impedance(dev, opts.args)
        if cmd == 'autotune-status':
            report = dev.job_status(int(opts.args[0], 0) if opts.args else 0)
            print(json.dumps(report, ensure_ascii=False, indent=2))
            return 0 if report is not None else 1
        if cmd == 'autotune-cancel':
            report = dev.job_cancel(int(opts.args[0], 0))
            print(json.dumps(report, ensure_ascii=False, indent=2))
            return 0 if report is not None else 1
        if cmd == 'config':
            sub = opts.args[0].lower() if opts.args else 'status'
            if sub not in ('status', 'save', 'load', 'defaults'):
                raise ValueError('config status/save/load/defaults')
            report = dev.config_status() if sub == 'status' else dev.config_action(sub)
            print(json.dumps(report, ensure_ascii=False, indent=2))
            return 0 if report is not None and (sub == 'status' or report['outcome'] == 'succeeded') else 1
        if cmd == 'algo':
            if opts.args[0].lower() != 'apply':
                raise ValueError('algo apply motor current speed position')
            algorithms = [next((code for code, label in protocol.ALGO_NAMES.items() if label == token.upper()), int(token) if token.isdigit() else -1) for token in opts.args[2:5]]
            if len(algorithms) != 3:
                raise ValueError('需要三环算法')
            result = dev.algo_apply(int(opts.args[1]), *algorithms)
            print(json.dumps(result, ensure_ascii=False, indent=2))
            return 0 if result else 1
        if cmd in ('calib', 'calibrate', 'align', 'start', 'stop', 'clear'):
            mapping = {'calib': protocol.ACTION_CALIBRATE,
                       'calibrate': protocol.ACTION_CALIBRATE,
                       'align': protocol.ACTION_ALIGN,
                       'start': protocol.ACTION_START,
                       'stop': protocol.ACTION_STOP,
                       'clear': protocol.ACTION_CLEAR,
                       'identify': protocol.ACTION_IDENTIFY}
            motor = int(opts.args[0]) if opts.args else 0
            ok = dev.action(motor, mapping[cmd])
            print('%s M%d: %s' % (cmd, motor, '已排队' if ok else '失败'))
            return 0 if ok else 1
        if cmd in ('current', 'torque', 'speed', 'position'):
            modes = {'current': protocol.TARGET_CURRENT,
                     'torque': protocol.TARGET_TORQUE,
                     'speed': protocol.TARGET_SPEED,
                     'position': protocol.TARGET_POSITION}
            motor = int(opts.args[0])
            value = float(opts.args[1])
            ok = dev.target(motor, modes[cmd], value)
            print('%s M%d = %g: %s' % (cmd, motor, value,
                                       '已排队' if ok else '失败'))
            return 0 if ok else 1
        if cmd == 'diag':
            motor = int(opts.args[0]) if opts.args else 0
            return cmd_diag(dev, motor)
        if cmd == 'param':
            sub = opts.args[0].lower() if opts.args else 'list'
            if sub == 'list':
                group = None
                for pid in protocol.PARAMS_SORTED:
                    spec = protocol.PARAMS[pid]
                    if spec['group'] != group:
                        group = spec['group']
                        print('── %s ──' % group)
                    if spec['enum']:
                        range_text = ' / '.join(spec['enum'].values())
                    else:
                        range_text = '%g~%g' % (spec['lo'], spec['hi'])
                    print('0x%04X %-14s %-7s %-18s %s%s'
                          % (pid, spec['name'], spec['unit'], range_text,
                             spec['desc'],
                             ' [只读]' if spec['readonly'] else ''))
                return 0
            motor = int(opts.args[1])
            pid = int(opts.args[2], 0)
            if pid not in protocol.PARAMS:
                print('未知参数 ID: 0x%04X（param list 查看全部）' % pid)
                return 2
            if sub == 'get':
                value = dev.param_get(motor, pid)
                print('0x%04X %s = %s'
                      % (pid, protocol.PARAMS[pid]['name'],
                         protocol.param_display(pid, value)
                         if value is not None else value))
                return 0 if value is not None else 1
            if protocol.PARAMS[pid]['readonly']:
                print('0x%04X %s 为只读参数'
                      % (pid, protocol.PARAMS[pid]['name']))
                return 2
            text = opts.args[3]
            try:
                value = protocol.param_parse_input(pid, text)
            except ValueError as exc:
                print('数值错误: %s' % exc)
                return 2
            ok = dev.param_set(motor, pid, value)
            print('0x%04X %s <- %g: %s'
                  % (pid, protocol.PARAMS[pid]['name'], value,
                     '成功' if ok else '失败'))
            return 0 if ok else 1
        if cmd == 'profile':
            return cmd_profile(dev, opts.args)
        if cmd == 'telem':
            motor = int(opts.args[0]) if opts.args else 0
            mask = int(opts.args[1], 0) if len(opts.args) > 1 else 9
            divider = int(opts.args[2]) if len(opts.args) > 2 else 5
            seconds = float(opts.args[3]) if len(opts.args) > 3 else 3.0
            return cmd_telem(dev, (motor, mask, divider, seconds))
        if cmd == 'text':
            line = ' '.join(opts.args)
            print(dev.text_command(line).strip() or '(无文本回复)')
            return 0
        print('未知命令:', opts.command)
        return 2
    except RuntimeError as exc:
        print('✗ %s' % exc)
        return 1
    except (IndexError, ValueError) as exc:
        print('参数错误: %s（用法见本文件头部注释）' % exc)
        return 2
    finally:
        if emulator is not None:
            emulator.running = False
        transport.close()


if __name__ == '__main__':
    sys.exit(main())
