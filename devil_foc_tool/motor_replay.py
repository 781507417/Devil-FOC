"""Bounded read-only CSV import and deterministic replay indexing.

Only compact numeric arrays are retained. No device, serial or network module
is imported. A timestamp/generation discontinuity starts an explicit segment.
"""
from array import array
import bisect
import csv
import math
import sys
import threading
from motor_view_model import VIEW_BITS, VIEW_KEYS

MAX_ROWS = 1000000
MAX_BYTES = 128 * 1024 * 1024
META_KEYS = ('state', 'mode', 'faults', 'generation')


class ReplayCancelled(Exception):
    pass


class ReplayData:
    def __init__(self, axes, rows, segment_starts, duration, accounted_bytes):
        self.axes, self.rows = axes, rows
        self.segment_starts = segment_starts
        self.segments = len(segment_starts)
        self.duration, self.accounted_bytes = duration, accounted_bytes

    def sample_at(self, when, motor):
        axis = self.axes.get(motor)
        if axis is None or not math.isfinite(when):
            return None
        index = bisect.bisect_right(axis['time'], max(0., when)) - 1
        if index < 0:
            return None
        expected_segment = bisect.bisect_right(self.segment_starts, max(0., when)) - 1
        if int(axis['segment'][index]) != expected_segment:
            return None
        result = dict(motor=motor, rx_monotonic=axis['time'][index],
                      segment=int(axis['segment'][index]), mask=int(axis['mask'][index]))
        for key in VIEW_KEYS:
            value = axis[key][index]
            if result['mask'] & (1 << VIEW_BITS[key]):
                result[key] = value
        for key in META_KEYS:
            value = axis[key][index]
            if math.isfinite(value):
                result[key] = int(value)
        return result


def _number(text, line, key, *, allow_nan=False):
    try:
        value = float(text)
    except (ValueError, TypeError, OverflowError) as exc:
        raise ValueError('第%d行 %s 不是数值' % (line, key)) from exc
    if not math.isfinite(value) and not (allow_nan and math.isnan(value)):
        raise ValueError('第%d行 %s 必须为有限数值' % (line, key))
    return value


def load_replay(path, cancel=None, max_rows=MAX_ROWS, max_bytes=MAX_BYTES):
    """Import local CSV in a worker; reject malformed rows, never invent fields.

    Time is rebased to zero. Segments after a backwards timestamp or generation
    change begin 1ms after the previous row and are labeled by segment number.
    The view performs no interpolation across these boundaries.
    """
    cancel = cancel or threading.Event()
    if max_rows < 1 or max_bytes < 1:
        raise ValueError('回放容量必须为正')
    axes, rows, segment, accounted = {}, 0, 0, 0
    segment_starts = array('d', [0.])
    origin = last_raw = last_time = last_generation = None
    segment_start = 0.
    with open(path, 'r', encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        fields = reader.fieldnames
        if not fields or 'motor' not in fields or not ('time_s' in fields or 'rx_monotonic' in fields):
            raise ValueError('CSV需包含 motor 和 time_s 或 rx_monotonic')
        if len(fields) != len(set(fields)) or len(fields) > 128:
            raise ValueError('CSV列重复或过多')
        time_key = 'time_s' if 'time_s' in fields else 'rx_monotonic'
        value_keys = [key for key in VIEW_KEYS if key in fields]
        metadata = [key for key in META_KEYS if key in fields]
        for line, row in enumerate(reader, 2):
            if cancel.is_set():
                raise ReplayCancelled('回放导入已取消')
            if None in row or any(value is None for value in row.values()):
                raise ValueError('第%d行列数与表头不符' % line)
            if rows >= max_rows:
                raise ValueError('CSV超过%d行上限' % max_rows)
            raw_time = _number(row[time_key], line, time_key)
            motor_value = _number(row['motor'], line, 'motor')
            if motor_value not in (0., 1.):
                raise ValueError('第%d行 motor 必须为0或1' % line)
            motor = int(motor_value)
            meta = {}
            for key in metadata:
                if row[key].strip():
                    value = _number(row[key], line, key)
                    maximum = 4 if key in ('mode', 'state') else 0xffffffff
                    if not value.is_integer() or not 0 <= value <= maximum:
                        raise ValueError('第%d行 %s 超出枚举/整数范围' % (line, key))
                    meta[key] = value
            generation = meta.get('generation')
            changed = generation is not None and last_generation is not None and generation != last_generation
            if origin is None:
                origin = raw_time
            elif raw_time < last_raw or changed:
                segment += 1
                origin, segment_start = raw_time, last_time + .001
                segment_starts.append(segment_start)
            when = segment_start + raw_time - origin
            if not math.isfinite(when):
                raise ValueError('时间范围溢出')
            values = {}
            for key in value_keys:
                if row[key].strip():
                    values[key] = _number(row[key], line, key, allow_nan=True)
            if 'mask' in row and row['mask'].strip():
                mask = _number(row['mask'], line, 'mask')
                if not mask.is_integer() or not 0 <= mask <= 0x03ffffff:
                    raise ValueError('第%d行 mask 非法' % line)
                mask = int(mask)
            else:
                mask = sum(1 << VIEW_BITS[key] for key in values)
            # A blank CSV cell remains absent even when the recorded mask asks
            # for it; presence bits track real values rather than fabricating0.
            mask &= sum(1 << VIEW_BITS[key] for key in values)
            if motor not in axes:
                axes[motor] = {key: array('d') for key in ('time', 'segment', 'mask') + VIEW_KEYS + META_KEYS}
            axis = axes[motor]
            axis['time'].append(when); axis['segment'].append(segment); axis['mask'].append(mask)
            for key in VIEW_KEYS:
                axis[key].append(values.get(key, math.nan))
            for key in META_KEYS:
                axis[key].append(meta.get(key, math.nan))
            # getsizeof(array) includes allocated capacity, not only used rows.
            # Checking every row bounds peak retained array allocations tightly.
            accounted = sys.getsizeof(segment_starts) + sum(sys.getsizeof(v) for a in axes.values() for v in a.values())
            if accounted > max_bytes:
                raise ValueError('回放数据超过内存上限 %.1f MiB' % (max_bytes / 1024 / 1024))
            last_raw, last_time = raw_time, when
            if generation is not None:
                last_generation = generation
            rows += 1
    if cancel.is_set():
        raise ReplayCancelled('回放导入已取消')
    if not rows:
        raise ValueError('CSV没有数据行')
    return ReplayData(axes, rows, segment_starts, last_time, accounted)
