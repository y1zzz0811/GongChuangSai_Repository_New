"""Requested-color rest evidence; independent of alignment to zero."""
import math
MIN_SAMPLES = 3
MIN_SPAN_S = 0.30
MAX_GAP_S = 0.50
MAX_SPREAD_MM = 2.0
MAX_DRIFT_MM_S = 3.0

def evaluate(samples):
    if len(samples) < MIN_SAMPLES:
        return False, 'samples'
    times = [stamp for _, stamp in samples]
    if not all(math.isfinite(t) for t in times):
        return False, 'invalid time'
    if any(not 0 < b-a <= MAX_GAP_S for a, b in zip(times, times[1:])):
        return False, 'frame gap'
    if times[-1]-times[0] < MIN_SPAN_S:
        return False, 'observation span'
    relative = [t-times[0] for t in times]
    mean_t = sum(relative)/len(relative)
    denominator = sum((t-mean_t)**2 for t in relative)
    for axis in (0, 1):
        values = [point[axis] for point, _ in samples]
        if not all(math.isfinite(v) for v in values):
            return False, 'invalid coordinate'
        if max(values)-min(values) > MAX_SPREAD_MM:
            return False, 'coordinate spread'
        mean_v = sum(values)/len(values)
        drift = sum((t-mean_t)*(v-mean_v) for t, v in zip(relative, values))/denominator
        if abs(drift) > MAX_DRIFT_MM_S:
            return False, 'coordinate drift'
    return True, 'rest observed'
