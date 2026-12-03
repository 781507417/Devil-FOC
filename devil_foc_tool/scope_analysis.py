"""Sample-weighted waveform statistics, independent of Qt and serial I/O.

Times are host receive timestamps. No uniform sampling, device sample rate or
frequency response is inferred. Missing/nonfinite pairs are excluded explicitly.
"""
import numpy as np


def waveform_stats(times, values, bounds=None):
    """Summarize finite pairs in inclusive bounds; std uses population ddof=0.

    count/total reports coverage within the selected time interval. RMS includes
    DC; std is the RMS of the zero-mean component. A single valid point has zero
    std and peak-to-peak. No valid points returns None for numeric metrics.
    """
    times = np.asarray(times, dtype=float)
    values = np.asarray(values, dtype=float)
    if times.ndim != 1 or values.ndim != 1 or times.shape != values.shape:
        raise ValueError('时间与数值必须是一维等长数组')
    selected = np.isfinite(times)
    if bounds is not None:
        lo, hi = sorted(map(float, bounds))
        if not np.isfinite([lo, hi]).all():
            raise ValueError('统计区间必须是有限数值')
        selected &= (times >= lo) & (times <= hi)
    return _selected_stats(values, selected)


def _selected_stats(values, selected):
    valid = selected & np.isfinite(values)
    y = values[valid]
    result = dict(total=int(selected.sum()), count=int(valid.sum()),
                  mean=None, rms=None, std=None, minimum=None, maximum=None,
                  peak_to_peak=None, latest=None)
    if not y.size:
        return result
    # Scaling avoids squaring overflow while keeping float32 telemetry precision.
    scale = float(np.max(np.abs(y)))
    scaled = y / scale if scale else y
    result.update(mean=float(np.mean(scaled) * scale),
                  rms=float(np.sqrt(np.mean(scaled * scaled)) * scale),
                  std=float(np.std(scaled) * scale),
                  minimum=float(y.min()), maximum=float(y.max()),
                  peak_to_peak=float(y.max() - y.min()), latest=float(y[-1]))
    return result


def waveform_stats_many(times, values, bounds=None):
    """Share the same time/ROI mask across raw channel arrays."""
    times = np.asarray(times, dtype=float)
    if times.ndim != 1:
        raise ValueError('时间必须是一维数组')
    selected = np.isfinite(times)
    if bounds is not None:
        lo, hi = sorted(map(float, bounds))
        if not np.isfinite([lo, hi]).all():
            raise ValueError('统计区间必须是有限数值')
        selected &= (times >= lo) & (times <= hi)
    result = {}
    for key, array in values.items():
        array = np.asarray(array, dtype=float)
        if array.shape != times.shape:
            raise ValueError('时间与数值必须是一维等长数组')
        result[key] = _selected_stats(array, selected)
    return result


def peak_envelope(times, values, pixels):
    """Render-only min/max envelope; raw samples remain unchanged.

    Finite runs are processed independently, keeping explicit NaN separators.
    Pathological alternating gaps can require more points than the ordinary
    pixel budget; correctness wins and output is still bounded by raw length.
    """
    x, y = np.asarray(times), np.asarray(values)
    n = len(x)
    pixels = max(1, int(pixels))
    if n <= pixels * 4:
        return x, y
    finite = np.isfinite(x) & np.isfinite(y)
    changes = np.flatnonzero(finite[1:] != finite[:-1]) + 1
    bounds = np.concatenate(([0], changes, [n]))
    block = max(1, int(np.ceil(n / pixels)))
    keep = []
    for start, end in zip(bounds[:-1], bounds[1:]):
        if not finite[start]:
            keep.extend((int(start), int(end - 1)))
            continue
        keep.extend((int(start), int(end - 1)))
        full = (end - start) // block
        if full:
            data = y[start:start + full * block].reshape(full, block)
            base = start + np.arange(full) * block
            keep.extend((base + data.argmin(axis=1)).tolist())
            keep.extend((base + data.argmax(axis=1)).tolist())
        tail = start + full * block
        if tail < end:
            keep.extend((int(tail + y[tail:end].argmin()), int(tail + y[tail:end].argmax())))
    indexes = np.unique(keep)
    return x[indexes], y[indexes]
