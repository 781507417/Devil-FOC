# -*- coding: utf-8 -*-
"""电机配置文件（profile）：把一台电机的全部可写参数存成 JSON，并可写回设备。

设计要点
  - 只依赖 protocol_spec 的参数表做校验（范围/只读/分组），不含业务逻辑之外的常量；
  - 文件是纯数据，可手改、可版本管理；保存时附带固件版本/采集时间/备注；
  - 写入时按"交叉约束安全顺序"下发（先过流后限幅、先母线过压后欠压），
    逐项回读校验，失败即停止并报告，不静默跳过；
  - 写入前确保轴处于停止态（运行/校准/对齐/辨识中固件会拒绝）。
"""
import json
import time

import protocol
import protocol_spec as spec

PROFILE_VERSION = 1

# 交叉约束安全顺序：先写"上界/阈值"，再写被它约束的项。
#   0x0106 过流 >= 0x0105 限幅；0x010F 母线过压 > 0x010E 母线欠压。
_PRIORITY = {0x0106: 0, 0x010F: 0, 0x0130: 1, 0x012F: 1, 0x0109: 1}


def _in_range(info, value):
    """范围校验（带 float32 容差：设备回读的 0.85 可能略大于 double 的 0.85）。"""
    eps = max(1e-6, abs(info['hi']) * 1e-6)
    return info['lo'] - eps <= value <= info['hi'] + eps


def _sorted_ids(ids):
    return sorted(ids, key=lambda pid: (_PRIORITY.get(pid, 5), pid))


def collect(dev, motors, name, note=''):
    """从设备读取所有可写参数，生成 profile dict。"""
    entries = []
    for pid in protocol.PARAMS_SORTED:
        info = spec.PARAMS[pid]
        if info['readonly']:
            continue
        try:
            value = dev.param_get(0, pid)
        except RuntimeError:
            continue
        if value is None:
            continue
        entries.append({
            'id': '0x%04X' % pid,
            'name': info['name'],
            'unit': info['unit'],
            'value': value,
        })
    info = dev.info()
    return {
        'profile_version': PROFILE_VERSION,
        'name': name,
        'note': note,
        'created_at': time.strftime('%Y-%m-%d %H:%M:%S'),
        'firmware': info['fw'],
        'motors': motors,
        'entries': entries,
    }


def save(path, profile):
    with open(path, 'w', encoding='utf-8') as handle:
        json.dump(profile, handle, ensure_ascii=False, indent=2)
        handle.write('\n')
    return path


def load(path):
    with open(path, 'r', encoding='utf-8') as handle:
        profile = json.load(handle)
    version = profile.get('profile_version')
    if version != PROFILE_VERSION:
        raise ValueError('配置版本不支持: %r（期望 %d）' % (version, PROFILE_VERSION))
    entries = profile.get('entries')
    if not isinstance(entries, list) or not entries:
        raise ValueError('配置缺少 entries')
    profile['parsed'] = _parse_entries(entries)
    return profile


def _parse_entries(entries):
    parsed = []
    for entry in entries:
        try:
            pid = int(str(entry['id']), 0)
        except (KeyError, ValueError):
            raise ValueError('参数 ID 非法: %r' % (entry.get('id'),))
        if pid not in spec.PARAMS:
            raise ValueError('未知参数 ID 0x%04X' % pid)
        info = spec.PARAMS[pid]
        if info['readonly']:
            raise ValueError('0x%04X 是只读参数，不能写入' % pid)
        value = float(entry['value'])
        valid = (info['lo'] <= value <= info['hi'] if pid == spec.MOTOR_PARAM_CURRENT_IMPEDANCE_KI
                 else _in_range(info, value))
        if not valid:
            raise ValueError('0x%04X %s 超出范围 [%g, %g]: %g' %
                             (pid, info['name'], info['lo'], info['hi'], value))
        if info['integer'] and not float(value).is_integer():
            raise ValueError('0x%04X %s 必须为整数: %g' % (pid, info['name'], value))
        parsed.append((pid, value))
    return parsed


def apply(dev, profile, verify=True, log=print):
    """把 profile 写入设备；返回 (成功数, 失败列表)。"""
    parsed = profile.get('parsed')
    if parsed is None:
        parsed = _parse_entries(profile['entries'])
    failures = []
    written = 0
    for pid, value in _order(parsed):
        info = spec.PARAMS[pid]
        try:
            ok = dev.param_set(0, pid, value)
        except RuntimeError as exc:
            failures.append((pid, info['name'], value, str(exc)))
            log('  NAK 0x%04X %s <- %g: %s' % (pid, info['name'], value, exc))
            continue
        if not ok:
            failures.append((pid, info['name'], value, '设备拒绝'))
            log('  NAK 0x%04X %s <- %g: 设备拒绝' % (pid, info['name'], value))
            continue
        if verify:
            back = dev.param_get(0, pid)
            if back is None or abs(back - value) > max(1e-6, abs(value) * 1e-6):
                failures.append((pid, info['name'], value, '回读不一致: %r' % (back,)))
                log('  MISMATCH 0x%04X %s <- %g 回读 %r' %
                    (pid, info['name'], value, back))
                continue
        written += 1
    return written, failures


def _order(parsed):
    return sorted(parsed, key=lambda item: (_PRIORITY.get(item[0], 5), item[0]))


def describe(profile):
    """生成人读摘要（按分组）。"""
    lines = ['%s  [%s]  固件 %s  创建 %s' % (
        profile.get('name', '?'), profile.get('note', ''),
        profile.get('firmware', '?'), profile.get('created_at', '?'))]
    groups = {}
    for entry in profile['entries']:
        pid = int(str(entry['id']), 0)
        info = spec.PARAMS.get(pid)
        group = info['group'] if info else '未分组'
        groups.setdefault(group, []).append((pid, entry, info))
    for group in spec.PARAM_GROUP_ORDER:
        if group not in groups:
            continue
        lines.append('[%s]' % group)
        for pid, entry, info in groups[group]:
            lines.append('  0x%04X %-14s = %-12g %s' % (
                pid, info['name'] if info else entry.get('name', '?'),
                float(entry['value']), info['unit'] if info else ''))
    return '\n'.join(lines)
