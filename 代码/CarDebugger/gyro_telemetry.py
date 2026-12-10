"""Track IMU samples and heading decisions reported by the controller."""
import json
import re
from collections import deque

UINT32_MAX = (1 << 32) - 1
STALE_SECONDS = 1.25
MODES = ('heading mode monitor', 'heading mode correct', 'heading mode off')
READS = ('imu status', 'heading status', 'heading check')
SWITCHES = ('imu on', 'imu off', 'heading pilot on', 'heading pilot off')
TEST_LIMIT_MDEG = 5000
_TEST = re.compile(r'heading (test|measure) ([+-]?)([0-9]+)(?:\.([0-9]{1,3}))?')
_STATUS = re.compile(r'^HEADING mode=(off|monitor|correct) phase=(idle|sample|trim) prepared=([01]) zero_valid=([01]) config_ok=([01]) ')
_ZERO = re.compile(r'IMU ZERO yaw_mdeg=(-?\d{1,6}) bias_mdps=(-?\d{1,7})')
_RELATIVE = re.compile(r'HEADING relative_mdeg=(-?\d{1,6})')
_ZERO_STATE = re.compile(r' zero_state=(ready|warmup|no_sample|config|unstable|off)(?: |$)')
_SWITCHES = re.compile(r' imu=([01]) pilot=([01])$')
_FINAL_EVENTS = frozenset(('measured', 'passed', 'fault', 'stopped', 'angle_limit', 'unstable',
    'imu_unavailable', 'no_reference', 'trim_cancelled', 'reverse_response', 'angle_jump',
    'no_progress', 'angle_budget', 'budget', 'resolution', 'trim_unavailable', 'scene_or_pose'))

def test_target(command):
    match = _TEST.fullmatch(command)
    if match:
        kind, sign, whole, fraction = match.groups()
        value = int(whole)*1000 + int((fraction or '').ljust(3, '0'))
        low, high = (100, 2000) if kind == 'measure' else (0, TEST_LIMIT_MDEG)
        if low <= value <= high:
            return -value if sign == '-' else value
    return None


def _integer(value, lo, hi):
    return type(value) is int and lo <= value <= hi


def _parse_sample(text):
    try:
        data = json.loads(text)
    except (ValueError, RecursionError):
        return None
    if not isinstance(data, dict) or not _integer(data.get('errors'), 0, UINT32_MAX):
        return None
    yaw, rate = data.get('yaw_mdeg'), data.get('rate_mdps')
    if yaw is None and rate is None:
        seq = data.get('last_seq')
        if _integer(seq, 0, UINT32_MAX) and _integer(data.get('polling'), 0, 1):
            detail = {key: data[key] for key in ('hal','busy','timeouts','resets')
                      if _integer(data.get(key), 0, UINT32_MAX)}
            for key in ('last_error','recovery'):
                value = data.get(key)
                if isinstance(value, str) and re.fullmatch(r'[a-z_]{1,24}', value):
                    detail[key] = value
            return seq, None, dict(detail, errors=data['errors'])
    elif (_integer(yaw, -180000, 180000) and _integer(rate, -2000000, 2000000) and
          _integer(data.get('seq'), 0, UINT32_MAX) and _integer(data.get('age_ms'), 0, 100)):
        sample = {key: data[key] for key in ('yaw_mdeg', 'rate_mdps', 'age_ms', 'errors')}
        for key in ('alg', 'rate_code'):
            value = data.get(key)
            sample[key] = value if _integer(value, 0, 65535) else None
        return data['seq'], sample, (dict(first_ms=data['first_ms'])
            if _integer(data.get('first_ms'), 0, UINT32_MAX) else {})
    return None


class GyroTelemetry:
    def __init__(self):
        self.mode = self.phase = None
        self.enabled = self.pilot = self.live = self.approach = None
        self.diagnostics = {}
        self.prepared = self.zero_valid = self.config_ok = None
        self.sample = self.seq = None
        self.recent = deque(maxlen=24)
        self.zero_reply = self.relative = None
        self.zero_state = None
        self.test = None
        self.revision = self.rejected_revision = 0
        self.status_revision = 0

    def start_test(self, target, stamp, measure=False):
        self.test = dict(stage='pending', target_mdeg=target, at=stamp, measure=measure)

    def finish_test(self, stage, error=None, moved=None, reason=None):
        self.test.update(stage=stage, error_mdeg=error, moved_mdeg=moved, reason=reason)
        if stage != 'blocked':
            self.prepared = self.zero_valid = False
            self.phase = 'idle'
            self.relative = None

    def test_pending(self, now):
        if not self.test or self.test['stage'] != 'pending':
            return False
        if now - self.test['at'] >= 6:
            self.finish_test('uncertain')
            return False
        return True

    def receive(self, line, stamp):
        if line.startswith('@imu '):
            parsed = _parse_sample(line[5:])
            if parsed is None or self.enabled is False or (self.enabled is None and self.mode == 'off'):
                return True
            seq, sample, self.diagnostics = parsed
            if self.seq is not None:
                step = (seq - self.seq) & UINT32_MAX
                if step > UINT32_MAX // 2 or (step == 0 and self.sample is None):
                    return True
            if sample is not None:
                captured_at = stamp - sample.pop('age_ms') / 1000
                if seq == self.seq:
                    captured_at = min(captured_at, self.sample['at'])
                sample['at'] = captured_at
                if seq != self.seq:
                    self.recent.append(dict(yaw_mdeg=sample['yaw_mdeg'], at=captured_at))
            self.seq, self.sample = seq, sample
            return True
        status = _STATUS.match(line)
        if status:
            self.mode, self.phase = status.group(1, 2)
            self.prepared, self.zero_valid, self.config_ok = (v == '1' for v in status.group(3, 4, 5))
            zero_state = _ZERO_STATE.search(line)
            self.zero_state = zero_state[1] if zero_state else None
            switches = _SWITCHES.search(line)
            if switches:
                self.enabled, self.pilot = (value == '1' for value in switches.groups())
            self.revision += 1
            self.status_revision = self.revision
            if self.enabled is False or (self.enabled is None and self.mode == 'off'):
                self.sample = None
                self.recent.clear()
                self.live = None
            if not self.zero_valid or self.mode == 'off':
                self.relative = None
            return True
        zero = _ZERO.fullmatch(line)
        if zero:
            yaw, bias = map(int, zero.groups())
            if abs(yaw) <= 180000 and abs(bias) <= 2000000:
                self.revision += 1
                self.prepared = self.zero_valid = True
                self.zero_reply = dict(ok=True, yaw_mdeg=yaw, bias_mdps=bias, revision=self.revision)
                self.relative = None
        elif line.startswith('IMU ZERO BLOCKED:'):
            self.revision += 1
            self.zero_reply = dict(ok=False, reason=line.partition(': ')[2], revision=self.revision)
        relative = _RELATIVE.fullmatch(line)
        if relative and -180000 <= int(relative[1]) < 180000:
            self.revision += 1
            self.relative = dict(angle_mdeg=int(relative[1]), revision=self.revision)
        if line == 'HEADING BLOCKED: vehicle busy/fault.':
            self.revision += 1
            self.rejected_revision = self.revision
        if line.startswith('@headinglive '):
            live = self._event(line[13:])
            if live and all(_integer(live.get(k), -180000, 180000) for k in ('target','measured','error')):
                self.live = {key: live[key] for key in ('target','measured','error')}
                self.live['at'] = stamp
            else:
                self.live = None
            return True
        event = self._event(line[9:]) if line.startswith('@heading ') else None
        if event and event.get('point') == 'approach' and _integer(event.get('route'), 2, 3):
            label = event.get('event')
            if isinstance(label, str) and re.fullmatch(r'[a-z_]{1,24}', label):
                keys = ('target','measured','error','moved','delta','ms','iteration')
                self.approach = {key: event[key] for key in keys
                                 if _integer(event.get(key), -180000, UINT32_MAX)}
                self.approach.update(event=label, route=event['route'])
        if self.test_pending(stamp):
            if line.startswith('HEADING TEST BLOCKED:') or line == 'HEADING BLOCKED: vehicle busy/fault.':
                self.finish_test('blocked')
            elif event and _integer(event.get('route'), 0, 0) and event.get('station') == 'start' and event.get('mode') == 'correct':
                key = 'delta' if self.test['measure'] else 'target'
                label = event.get('event')
                if (_integer(event.get(key), -TEST_LIMIT_MDEG, TEST_LIMIT_MDEG) and
                        event[key] == self.test['target_mdeg'] and isinstance(label, str) and label in _FINAL_EVENTS):
                    error, moved = (event.get(k) for k in ('error','moved'))
                    self.finish_test(label if label in ('measured','passed','fault','stopped') else 'skipped',
                        error if _integer(error, -180000, 180000) else None,
                        moved if _integer(moved, -180000, 180000) else None, label)
        return False

    @staticmethod
    def _event(payload):
        try:
            data = json.loads(payload)
        except (ValueError, RecursionError):
            return None
        return data if isinstance(data, dict) else None

    def fresh_sample(self, now):
        sample = self.sample
        age = now - sample['at'] if sample is not None else None
        return {**sample, 'age_ms': round(age * 1000)} if age is not None and 0 <= age <= STALE_SECONDS else None

    def snapshot(self, now):
        self.test_pending(now)
        live = self.live if self.live and 0 <= now-self.live['at'] <= STALE_SECONDS else None
        return dict(mode=self.mode, phase=self.phase, sample=self.fresh_sample(now), revision=self.revision,
                    enabled=self.enabled, pilot=self.pilot, diagnostics=self.diagnostics, live=live, approach=self.approach,
                    recent=list(self.recent), prepared=self.prepared, zero_valid=self.zero_valid,
                    config_ok=self.config_ok, zero_state=self.zero_state, zero_reply=self.zero_reply, relative=self.relative,
                    status_revision=self.status_revision, rejected_revision=self.rejected_revision,
                    test=dict(self.test) if self.test else None)
