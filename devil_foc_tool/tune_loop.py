# -*- coding: utf-8 -*-
"""Guarded step tests and offline CSV analysis; no automatic gain writes.

Without --execute, a serial invocation only reads status/configuration.
--analyze accepts scope CSV (time_s + selected channel), without serial access.
Software STOP is best effort, not an emergency stop or communication watchdog.
"""
import argparse
import csv
import json
import math
import statistics
import sys
import time

import protocol
from devil_cli import Device
from serial_link import open_serial


def status_of(dev, motor):
    state = dev.status(motor)
    if state is None:
        raise RuntimeError('状态查询无响应')
    return state


def step_metrics(times, values, target, start_value, settle_band=0.02):
    """Settling is observed only; a finite record cannot prove future stability."""
    if len(times) != len(values):
        raise ValueError('时间与采样数量不同')
    if len(times) < 2:
        return None
    if not all(math.isfinite(v) for v in [target, start_value, settle_band] + list(times) + list(values)):
        raise ValueError('数据含非有限数值')
    if settle_band <= 0 or any(b < a for a, b in zip(times, times[1:])) or times[-1] <= times[0]:
        raise ValueError('容差须为正，时间不可倒退且观测跨度须大于零')
    duplicates = sum(b == a for a, b in zip(times, times[1:]))
    delta = target - start_value
    if abs(delta) < 1e-9:
        return None
    window = values[-max(2, len(values) // 4):]
    steady = statistics.fmean(window)
    sign = 1.0 if delta > 0 else -1.0
    t10 = t90 = None
    for t, v in zip(times, values):
        if t10 is None and sign * (v - start_value) >= 0.1 * abs(delta):
            t10 = t
        if t90 is None and sign * (v - start_value) >= 0.9 * abs(delta):
            t90 = t
    peak = max(values) if delta > 0 else min(values)
    band = max(settle_band * abs(delta), 1e-4)
    outside = [i for i, value in enumerate(values) if abs(value - target) > band]
    first = outside[-1] + 1 if outside else 0
    # Require at least two in-band samples after the last excursion.
    settle = times[first] if first <= len(times) - 2 and times[-1] > times[first] else None
    return {'start': start_value, 'steady': steady, 'ss_err': steady - target,
            'rise': t90 - t10 if t10 is not None and t90 is not None else None,
            'overshoot': max(0.0, (peak - target) / delta * 100.0),
            'settle': settle, 'settled_observed': settle is not None,
            'ripple': statistics.pstdev(window), 'n': len(values),
            'duration_s': times[-1] - times[0], 'duplicate_timestamps': duplicates,
            'rise_resolution_limited': t10 is not None and t90 == t10}


def print_metrics(name, unit, result):
    if result is None:
        print('%s: 数据不足或目标与起点相同' % name)
        return
    print('%s: 稳态 %.5g %s，误差 %+.5g，纹波 %.5g，超调 %.2f%%' %
          (name, result['steady'], unit, result['ss_err'], result['ripple'], result['overshoot']))
    print('10-90%%时间=%s，观察到的整定时间=%s（仅当前采样窗口）' %
          (result['rise'], result['settle']))


def analyze_csv(path, channel, target, start_value, step_time=0.0, motor=0):
    times, values = [], []
    skipped = 0
    last_time = None
    with open(path, encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        fields = reader.fieldnames or []
        if 'time_s' not in fields or channel not in fields:
            raise ValueError('CSV 需要 time_s 和 %s 列（支持波形导出和后台记录）' % channel)
        for row in reader:
            if 'motor' in fields and int(row['motor']) != motor:
                continue
            t = float(row['time_s'])
            if not math.isfinite(t) or (last_time is not None and t < last_time):
                raise ValueError('CSV 时间非有限或倒退')
            last_time = t
            if not row[channel].strip():
                skipped += 1  # channel not selected in this sample's mask, not zero
                continue
            value = float(row[channel])
            if not math.isfinite(value):
                raise ValueError('CSV 含 NaN/Inf')
            if t >= step_time:
                times.append(t - step_time)
                values.append(value)
    result = step_metrics(times, values, target, start_value)
    if result is not None:
        result.update(motor=motor if 'motor' in fields else None,
                      skipped_unselected_channel=skipped,
                      time_source='host_receive' if 'rx_monotonic' in fields else 'CSV_time')
    return result


def checked(ok, name):
    if not ok:
        raise RuntimeError('%s 未确认；停止测试，不自动重试动作' % name)


def wait_command(dev, motor, before, expected_state=None, timeout=1.5):
    deadline = time.perf_counter() + timeout
    while time.perf_counter() < deadline:
        state = status_of(dev, motor)
        if state['faults'] or state['state'] == 4:
            raise RuntimeError('设备故障: %s' % protocol.fault_text(state['faults']))
        if state['command_count'] != before:
            if not state['last_command_ok']:
                raise RuntimeError('ISR 拒绝执行命令')
            if expected_state is None or state['state'] == expected_state:
                return state
        time.sleep(0.01)
    raise RuntimeError('ACK 后未确认命令执行完成；请独占设备，勿并用 GUI/CLI')


def confirmed_action(dev, motor, action, expected_state):
    before = status_of(dev, motor)['command_count']
    checked(dev.action(motor, action), '动作')
    return wait_command(dev, motor, before, expected_state)


def cleanup(dev, motor):
    """Attempt STOP first, even when other cleanup fails; report uncertainty."""
    warnings = []
    try:
        checked(dev.action(motor, protocol.ACTION_STOP), '停止')
        state = status_of(dev, motor)
        if state['state'] not in (0, 4):
            warnings.append('停止状态尚未确认')
    except Exception as exc:
        warnings.append('停止失败: %s' % exc)
    try:
        checked(dev.telem_config(motor, 0, 1), '关闭遥测')
    except Exception as exc:
        warnings.append('关闭遥测失败: %s' % exc)
    for warning in warnings:
        print('警告: %s；不能保证电机已停止，请使用独立断电手段。' % warning, file=sys.stderr)
    return not warnings


def _collect(dev, motor, seconds, t0):
    out, parsed = [], []
    last_data = time.perf_counter()
    while time.perf_counter() - t0 < seconds:
        dev.pump(0.005)
        parsed.clear()
        dev._drain_telemetry(parsed)
        for sample in parsed:
            if sample.get('motor') != motor:
                continue
            now = time.perf_counter()
            # Receive timestamps, not device acquisition timestamps.
            stamp = now - t0
            out.append((stamp, sample))
            last_data = now
        if time.perf_counter() - last_data > 0.5:
            raise RuntimeError('遥测超过 0.5 秒无数据，中止阶跃')
    return out


def run_step(dev, motor, amplitude, seconds, mode, key, mask, divider):
    if not math.isfinite(amplitude) or not math.isfinite(seconds) or seconds <= 0:
        raise ValueError('幅值须有限，采集时长须为正')
    try:
        confirmed_action(dev, motor, protocol.ACTION_STOP, 0)
        checked(dev.telem_config(motor, mask, divider), '配置遥测')
        baseline = [sample for sample in dev.collect_telemetry(0.3, motor)
                    if sample.get('motor') == motor and key in sample]
        if not baseline:
            raise RuntimeError('没有当前电机的基线遥测，拒绝启动')
        if not all(math.isfinite(s[key]) for s in baseline):
            raise RuntimeError('基线含非有限反馈，拒绝启动')
        start_value = statistics.fmean(s[key] for s in baseline)
        before = status_of(dev, motor)['command_count']
        checked(dev.target(motor, mode, amplitude), '设置目标')
        wait_command(dev, motor, before, 0)
        # Discard pre-start buffered samples.
        dev._drain_telemetry([])
        t0 = time.perf_counter()
        confirmed_action(dev, motor, protocol.ACTION_START, 3)
        samples = _collect(dev, motor, seconds, t0)
        if not samples:
            raise RuntimeError('没有阶跃数据')
        result = step_metrics([t for t, _ in samples], [s[key] for _, s in samples], amplitude, start_value)
        print_metrics(key, '', result)
        print('时轴为主机接收时间，包含通信/启动延迟；不用于证明 20 kHz 电流环时序。')
        return result
    finally:
        if not cleanup(dev, motor) and sys.exc_info()[0] is None:
            raise RuntimeError('测试清理未确认完成')


def run_current_step(dev, motor, amplitude, seconds=1.0):
    return run_step(dev, motor, amplitude, seconds, protocol.TARGET_CURRENT,
                    'iq_a', (1 << 0) | (1 << 2) | (1 << 12), 1)


def run_speed_step(dev, motor, amplitude, seconds=3.0):
    return run_step(dev, motor, amplitude, seconds, protocol.TARGET_SPEED,
                    'speed', (1 << 3) | (1 << 0) | (1 << 2), 5)


def main(argv=None):
    parser = argparse.ArgumentParser(description='默认只读预检；--execute 才执行阶跃，--analyze 离线分析 CSV')
    parser.add_argument('-p', '--port')
    parser.add_argument('--motor', type=int, default=0)
    parser.add_argument('--loop', choices=['current', 'speed', 'both'], default='both')
    parser.add_argument('--current', type=float, default=0.3)
    parser.add_argument('--speed', type=float, default=5.0)
    parser.add_argument('--execute', action='store_true', help='明确授权使电机带电；需已核验硬件和独立断电手段')
    parser.add_argument('--analyze', metavar='CSV', help='仅离线分析，不打开串口')
    parser.add_argument('--channel', default='iq_a')
    parser.add_argument('--target', type=float)
    parser.add_argument('--start-value', type=float, default=0.0)
    parser.add_argument('--step-time', type=float, default=0.0)
    parser.add_argument('--json-out', help='把指标写入 JSON（不包含参数写入或自动整定）')
    opts = parser.parse_args(argv)
    result = {}
    try:
        if opts.analyze:
            if opts.execute or opts.target is None:
                parser.error('--analyze 需要 --target，不能与 --execute 同用')
            if not math.isfinite(opts.step_time):
                raise ValueError('阶跃时刻须为有限数')
            if opts.motor < 0:
                raise ValueError('轴号不得为负')
            result = analyze_csv(opts.analyze, opts.channel, opts.target, opts.start_value, opts.step_time, opts.motor)
            if result is None:
                raise ValueError('有效样本不足或目标与起点相同')
            print_metrics(opts.channel, '', result)
        else:
            if not opts.port:
                parser.error('在线预检需要 --port；无硬件请使用 --analyze')
            if opts.motor < 0 or not all(math.isfinite(v) for v in (opts.current, opts.speed)):
                raise ValueError('轴号/幅值非法')
            transport = open_serial(opts.port)
            dev = Device(transport)
            try:
                info = dev.info()
                if not info or opts.motor >= info['motors']:
                    raise RuntimeError('设备未响应或轴号越界')
                state = status_of(dev, opts.motor)
                diag = dev.diag(opts.motor)
                values = {pid: dev.param_get(opts.motor, pid) for pid in
                          (0x0105, 0x0107, 0x010E, 0x010F, 0x0128)}
                if any(v is None or not math.isfinite(v) for v in values.values()):
                    raise RuntimeError('参数预检失败')
                print('只读预检: 状态=%s 参数=%s' % (state, values))
                if not opts.execute:
                    print('未指定 --execute：不发停止、启动、目标、遥测配置或参数写入。')
                    return 0
                if (state['state'] != 0 or state['faults'] or not state['calibrated']
                        or not state['aligned'] or diag is None or diag.get('board_fault', 1)
                        or diag.get('ident_state', 1) == 1):
                    raise RuntimeError('执行需 STOPPED、已校准/对齐、无板级/轴故障、未辨识')
                if not values[0x010E] <= state['vbus'] <= values[0x010F]:
                    raise RuntimeError('母线超出配置窗口')
                if opts.loop in ('current', 'both'):
                    if abs(opts.current) > values[0x0105]:
                        raise ValueError('阶跃电流超过配置限幅')
                    result['current'] = run_current_step(dev, opts.motor, opts.current)
                if opts.loop in ('speed', 'both'):
                    if abs(opts.speed) > values[0x0107]:
                        raise ValueError('阶跃速度超过配置限幅')
                    result['speed'] = run_speed_step(dev, opts.motor, opts.speed)
            finally:
                transport.close()
        if opts.json_out:
            with open(opts.json_out, 'w', encoding='utf-8') as stream:
                json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        return 0
    except (RuntimeError, ValueError, OSError, KeyError) as exc:
        print('测试中止: %s' % exc, file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('用户中止；若已开始测试已尝试发送 STOP，断链时不能保证停机。', file=sys.stderr)
        return 130


if __name__ == '__main__':
    sys.exit(main())
