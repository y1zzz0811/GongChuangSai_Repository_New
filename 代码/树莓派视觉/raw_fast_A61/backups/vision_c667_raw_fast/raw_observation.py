"""ROQ/ROR full-view observation; true AGE is reported without a 200ms gate."""
from dataclasses import dataclass
import math
import re
import threading
import time

MAX_ID = 0xffffffff
REQUEST_LIMIT_S = 1.0
IDLE_RESET_S = 1.2
STABLE_SPAN_S = .120
TRACK_GAP_S = 1.0
EVIDENCE_WINDOW_S = 3.0
STABLE_FRAMES = 2
# Per-axis peak-to-peak measurement jitter; not the pickup alignment tolerance.
SPREAD_MM = 2.0
# Matches route2.c's fixed RAW/left alignment tolerance. Selecting a stricter
# motion policy inside this window also protects old single-frame firmware:
# every unqualified observation is sent as COLOR=0, never actionable colour.
PICKUP_ALIGNMENT_MM = 5.0
COLORS = {'RED': 1, 'YELLOW': 2, 'BLUE': 3, 'GREEN': 4, 'BLACK': 5, 'LIGHTBLUE': 6}


def parse_request(line):
    match = re.fullmatch(rb'ROQ,([1-9][0-9]{0,9})\r?', line)
    return int(match[1]) if match and int(match[1]) <= MAX_ID else None


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 128 else 0)) & 255
    return crc


@dataclass(frozen=True)
class Observation:
    sequence: int
    captured_at: float
    color: int = 0
    forward_mm: float = 0.
    left_mm: float = 0.
    stable: bool = False
    status: str = ''
    verified_sequence: int = 0
    awaiting_motion: bool = False


def packet(request_id, observation, now):
    """Age is calculated at the write boundary, from the LATEST raw frame."""
    age_s = now - observation.captured_at
    if not (1 <= request_id <= MAX_ID and observation.sequence > 0
            and math.isfinite(age_s) and age_s >= 0):
        return None
    age_ms = math.ceil(age_s * 1000)
    if age_ms > MAX_ID:
        return None
    color = observation.color
    if type(color) is not int or not 0 <= color <= 6:
        return None
    forward, left, stable = 0, 0, 0
    if color:
        offsets = observation.forward_mm, observation.left_mm
        if not all(math.isfinite(v) and abs(v) <= 500 for v in offsets):
            return None
        forward, left = (round(v * 1000) for v in offsets)
        stable = int(bool(observation.stable))
    frame = ((observation.sequence - 1) % MAX_ID) + 1
    body = f'ROR,{request_id},{frame},{age_ms},{color},{forward},{left},{stable}'.encode('ascii')
    result = body + f',{crc8(body):02X}\n'.encode('ascii')
    assert len(result.rstrip(b'\n')) <= 79
    return result


class Evidence:
    """Unique top in the full view, same colour/track and independent raw frames."""
    def __init__(self, center_mm=(0.,0.), radius_mm=None):
        self.center = tuple(float(v) for v in center_mm)
        self.radius = None if radius_mm is None else float(radius_mm)
        if (len(self.center) != 2 or not all(math.isfinite(v) for v in self.center)
                or self.radius is not None and not 0 < self.radius <= 500):
            raise ValueError('Invalid RAW observation ROI')
        self.clear()

    def clear(self):
        self.samples = []
        self.signature = None
        self.last_sequence = 0

    def update(self, records, sequence, stamp):
        if sequence <= self.last_sequence:
            self.clear()
            return Observation(sequence, stamp, status='ROQ repeated/regressed raw frame')
        self.last_sequence = sequence
        candidates = []
        for item in records:
            if item.get('source') != 'TOP':
                continue
            try:
                offset = tuple(float(v) for v in item['offset'])
                valid = len(offset) == 2 and all(math.isfinite(v) and abs(v) <= 500 for v in offset)
            except (KeyError, TypeError, ValueError):
                valid = False
            if not valid:
                self.samples = []; self.signature = None
                return Observation(sequence, stamp, status='ROQ invalid top coordinate')
            if self.radius is None or math.hypot(*(v-c for v, c in zip(offset, self.center))) <= self.radius:
                candidates.append((item, offset))
        if len(candidates) != 1:
            self.samples = []; self.signature = None
            return Observation(sequence, stamp, status=f'ROQ full-view candidates={len(candidates)}')
        item, offset = candidates[0]
        color = COLORS.get(item.get('color'), 0)
        if not color or item.get('height_uncertain', True):
            self.samples = []; self.signature = None
            return Observation(sequence, stamp, status='ROQ uncertain colour/top height')
        signature = (color, item.get('track_id'))
        radius = item.get('radius_px')
        if radius is not None:
            radius = float(radius)
            if not math.isfinite(radius) or radius <= 0:
                self.samples = []; self.signature = None
                return Observation(sequence, stamp, status='ROQ invalid top radius')
        if self.samples:
            old_stamp, old_offset, old_radius = self.samples[-1]
            changed = (signature != self.signature or not 0 < stamp-old_stamp <= TRACK_GAP_S
                       or any(abs(v-old) > SPREAD_MM for v, old in zip(offset, old_offset))
                       or (radius is not None and old_radius is not None and abs(radius/old_radius-1) > .15))
            if changed:
                self.samples = []
        self.signature = signature
        self.samples.append((stamp, offset, radius))
        self.samples = [s for s in self.samples if stamp-s[0] <= EVIDENCE_WINDOW_S][-16:]
        while len(self.samples) > 1 and any(max(s[1][a] for s in self.samples)-min(s[1][a] for s in self.samples) > SPREAD_MM for a in (0, 1)):
            self.samples.pop(0)
        stable = len(self.samples) >= STABLE_FRAMES and stamp-self.samples[0][0] >= STABLE_SPAN_S-1e-9
        return Observation(sequence, stamp, color, *offset, stable,
                           f'ROQ colour={color} stable={int(stable)} frames={len(self.samples)}')


class Monitor:
    """Camera-2 worker produces evidence continuously, including between ROQs."""
    def __init__(self, detect_records, center_mm, radius_mm, clock=None, motion_gate=None):
        self.detector = detect_records
        self.evidence = Evidence(center_mm, radius_mm)
        self.clock = clock or (lambda: time.monotonic())
        self.motion_gate = motion_gate
        self.pending_motion = None
        self.lock = threading.Lock()
        self.active = False
        self.activated_at = 0.
        self.generation = 0
        self.latest = None
        self.records = ()
        self.status = ''

    def activate(self):
        with self.lock:
            if not self.active:
                self.generation += 1
                self.active = True
                self.activated_at = self.clock()
                self.evidence.clear()
                self.latest = None
                self.pending_motion = None
                self.status = 'ROQ waiting for fresh capture'

    def cancel(self):
        with self.lock:
            self.generation += 1
            self.active = False
            self.evidence.clear()
            self.latest = None
            self.pending_motion = None
            self.records = ()
            self.status = ''

    def process(self, frame, sequence, captured_at, history_reader=None):
        with self.lock:
            if not self.active:
                return
            generation = self.generation
            if self.latest is not None and sequence == self.latest.sequence:
                return
            # This frame was already inadmissible in A57. Discard it BEFORE
            # Hough/refinement instead of spending a full detection on it.
            if not math.isfinite(captured_at) or captured_at < self.activated_at or self.clock() < captured_at:
                self.evidence.clear()
                self.latest = None
                self.records = ()
                self.status = 'ROQ waiting: pre-activation or invalid capture time'
                self.pending_motion = None
                return
            pending = self.pending_motion
        if pending is not None:
            frame, sequence, captured_at, records, measurement = pending
        else:
            records = self.detector(frame)
            measurement = None
        now = self.clock()
        with self.lock:
            if not self.active or self.generation != generation:
                return
            if not math.isfinite(captured_at) or captured_at < self.activated_at or now < captured_at:
                self.evidence.clear()
                self.latest = None
                self.records = ()
                self.status = 'ROQ waiting: pre-activation or invalid capture time'
                self.pending_motion = None
                return
            if measurement is None:
                measurement = self.evidence.update(records, sequence, captured_at)
        motion = None
        if self.motion_gate is not None and measurement.color:
            item = next(item for item in records if item.get('source') == 'TOP')
            history = history_reader() if history_reader is not None else ()
            motion = self.motion_gate.evaluate(frame, sequence, captured_at, item, history)
        with self.lock:
            if not self.active or self.generation != generation:
                return
            self.pending_motion = None
            if motion is not None:
                aligned = (abs(measurement.forward_mm) <= PICKUP_ALIGNMENT_MM
                           and abs(measurement.left_mm) <= PICKUP_ALIGNMENT_MM)
                ready = motion.pickup if aligned else motion.correction
                if ready:
                    measurement = Observation(sequence, captured_at, measurement.color,
                        measurement.forward_mm, measurement.left_mm, True,
                        motion.status, motion.sequence)
                else:
                    if motion.waiting:
                        self.pending_motion = (frame, sequence, captured_at, records, measurement)
                    measurement = Observation(sequence, captured_at, status=motion.status,
                                              verified_sequence=motion.sequence, awaiting_motion=motion.waiting)
            self.latest = measurement
            self.records = tuple(records)
            self.status = self.latest.status

    def snapshot(self):
        with self.lock:
            return self.latest, self.records, self.status


class Responder:
    """One ROQ -> at most one fresh ROR, on RingLink's existing UART owner."""
    def __init__(self, port, camera, report, clock=None):
        self.port, self.camera, self.report = port, camera, report
        self.clock = clock or (lambda: time.monotonic())
        self.monitor = getattr(camera, 'raw_observer', None)
        self.pending = None
        self.mode_active = False
        self.last_request_at = 0.
        self.last_id = None

    def begin(self, request_id, now):
        # Repeated IDs cannot cause a second response, or extend its deadline.
        if request_id == self.last_id:
            return
        self.last_id = request_id
        self.pending = (request_id, now, self.camera.capture.snapshot()[1]+1)
        self.last_request_at = now
        self.mode_active = True
        if self.monitor is not None:
            self.monitor.activate()
        self.camera.set_vision_request_mode('ROQ')
        self.report(f'ROQ RX id={request_id}; waiting for post-request raw frame', now)

    def cancel(self):
        self.pending = None
        self.last_id = None
        self.mode_active = False
        if self.monitor is not None:
            self.monitor.cancel()

    def poll(self, now):
        if not self.mode_active:
            return
        if self.pending is not None:
            request, received, barrier = self.pending
            if now-received >= REQUEST_LIMIT_S:
                self.pending = None
                if self.monitor is not None:
                    self.monitor.cancel(); self.monitor.activate()
                self.report(f'ROQ expired id={request}; no post-request measurement, no cached reply', now)
            elif self.monitor is not None:
                observation, _, status = self.monitor.snapshot()
                if observation is not None and observation.sequence > barrier and observation.captured_at > received:
                    if observation.awaiting_motion:
                        return
                    # A delayed UART poll cannot revive an old motion decision.
                    # Original localisation AGE/FRAME stay truthful; new capture
                    # frames only verify motion, never masquerade as localisation.
                    if (observation.verified_sequence and
                            self.camera.capture.snapshot()[1] > observation.verified_sequence+2):
                        return
                    before_write = self.clock()
                    response = packet(request, observation, before_write)
                    if response is not None and before_write-received < REQUEST_LIMIT_S:
                        if self.port.write(response) != len(response):
                            raise OSError('ROR UART short write')
                        self.pending = None
                        self.report('ROR TX '+response.decode('ascii').strip(), self.clock())
                elif status:
                    self.report(status, now)
        if now-self.last_request_at > IDLE_RESET_S:
            self.cancel()
            self.camera.set_vision_request_mode(None)
