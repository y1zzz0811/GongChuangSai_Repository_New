"""Route-2 unified QR/ring/TOP/RAW service using the new top-edge detector.

Original programs are unchanged. One dual-camera worker owns the UART.
RAW uses --raw-config; static_manual=true shares the independent static gate.
"""
import argparse
from pathlib import Path
import sys
import threading
from collections import deque
import cv2
import numpy as np
import dual_camera_recognition as dual
from route2_vision import RawTarget
from raw_pickup_axis_vision import FixedSurfaceTopVision
from top_center_uart import StaticRawGate


class TopAdapter:
    def __init__(self, metric, grid_mm=10, height_mm=60, diameter_mm=30,
                 search_mm=None, base_diameter_mm=50, base_height_mm=0,
                 min_top_score=5, surface='ground'):
        # Keep the old argument compatible; no distance gate below the
        # wire protocol's +/-500mm limit is applied to a detected TOP.
        self.vision = FixedSurfaceTopVision(metric, grid_mm, 80, 60, diameter_mm,
                                           base_diameter_mm, surface=surface)
        self.vision.allow_face_fallback = True

    def detect_records(self, frame):
        self.vision.detect(frame)
        x, y, w, h = self.vision.roi
        records = []
        for item in self.vision.axis_records:
            if item.get('edge_fallback', False):
                # A centre alone can be inside the ROI while the fitted rim
                # crosses into the background outside the working area.
                rim = item['rim']
                if not (np.all(rim[:, 0] >= x) and np.all(rim[:, 0] < x + w)
                        and np.all(rim[:, 1] >= y) and np.all(rim[:, 1] < y + h)):
                    continue
            records.append(item)
        return records

    def detect(self, frame):
        eligible = [item for item in self.detect_records(frame)
                    if np.isfinite(item['offset']).all() and np.all(np.abs(item['offset']) <= 500)]
        if len(eligible) != 1:
            return f'TOP candidates={len(eligible)} (protocol +/-500mm)', None
        item = eligible[0]
        status = 'TOP EDGE FALLBACK' if item.get('edge_fallback', False) else 'TOP EDGE'
        return status, (item['center'], item['rim'], item['offset'], item['score'])


class EdgeRawTarget(RawTarget):
    def __init__(self, metric, settings):
        self.static_manual = settings.get('static_manual', False)
        if type(self.static_manual) is not bool:
            raise ValueError('static_manual must be true or false')
        self.static_test = self.static_manual
        self.rotating_raw = settings.get('rotating_raw', False)
        if type(self.rotating_raw) is not bool or (self.rotating_raw and not self.static_test):
            raise ValueError('rotating_raw requires static_manual=true')
        if self.static_test:
            if settings.get('unlimited_stop') is not True:
                raise ValueError('static_manual requires explicit unlimited_stop=true')
            # Match the independent --raw-static-test path. Legacy Lab/window
            # fields are not alignment gates for a measured coordinate reply.
            self.unlimited_stop, self.dwell, self.action = True, float('inf'), 0.0
            self.static_gate = StaticRawGate()
        else:
            super().__init__(metric, settings)
        self.vision = TopAdapter(metric, search_mm=500 if self.static_test else 30, surface='tray')
        self.status = 'RAW WAIT: fresh requested-color target'
        self.detect_lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.preseen = {key: deque(maxlen=3) for key in StaticRawGate.colors.values()}
        self.last_motion = {key: None for key in self.preseen}
        self.last_observed = {key: float('-inf') for key in self.preseen}

    def _records(self, frame):
        with self.detect_lock:
            return self.vision.detect_records(frame)

    def _remember(self, records, stamp):
        # Keep only unique, current top-face candidates. An old coordinate is
        # never returned to the controller; it can only seed stability checks.
        for color_id in self.preseen:
            if stamp <= self.last_observed[color_id]:
                continue
            self.last_observed[color_id] = stamp
            matches = [item for item in records
                       if item.get('source') == 'TOP' and not item.get('height_uncertain', True)
                       and StaticRawGate.colors.get(item.get('color')) == color_id]
            history = self.preseen[color_id]
            if len(matches) != 1:
                history.clear()
                continue
            offset = np.asarray(matches[0]['offset'], dtype=float)
            if not np.isfinite(offset).all() or np.any(np.abs(offset) > 500):
                history.clear()
                continue
            if history and stamp <= history[-1][0]:
                continue
            if history and stamp-history[-1][0] > 0.6:
                history.clear()
            if history and np.linalg.norm(offset-history[-1][1]) >= 3.0:
                self.last_motion[color_id] = stamp
                history.clear()
            history.append((stamp, offset.copy()))

    def prescan(self, frame, stamp):
        records = self._records(frame)
        with self.state_lock:
            self._remember(records, stamp)
        return records

    def recent_stopped_sample(self, color_id, now):
        with self.state_lock:
            return self._recent_stopped_sample(color_id, now)

    def _recent_stopped_sample(self, color_id, now):
        history = self.preseen.get(color_id, ())
        motion = self.last_motion.get(color_id)
        if (motion is None or not 0 <= now-motion <= 4.0 or len(history) < 3
                or not 0 <= now-history[-1][0] <= 0.45
                or history[-1][0]-history[0][0] < 0.25
                or np.max(np.ptp(np.array([point for _, point in history]), axis=0)) > 2.0):
            return None
        return history[-1]

    def observe(self, frame, stamp, target, tracker, moved_mm=(0.0, 0.0)):
        records = self._records(frame)
        with self.state_lock:
            self._remember(records, stamp)
        if self.static_test:
            item, self.status = self.static_gate.measure(records, frame, stamp, target, tracker)
            if self.rotating_raw and item is not None and self.recent_stopped_sample(target, stamp) is None:
                self.status = 'RAW WAIT: rotating target has not settled in current cycle'
                return None
            return None if item is None else item['offset']
        matched = []
        for item in records:
            if np.any(np.abs(item['offset']) > 30):
                continue
            center, rim = item['center'], item['rim']
            u, v = np.rint(center).astype(int)
            radius = int(np.linalg.norm(rim - center, axis=1).min() / 3)
            if not (radius >= 2 and radius <= u < frame.shape[1] - radius
                    and radius <= v < frame.shape[0] - radius):
                continue
            patch = frame[v-radius:v+radius+1, u-radius:u+radius+1]
            lab = np.median(cv2.cvtColor(patch, cv2.COLOR_BGR2LAB), axis=(0, 1))
            colors = [key for key, bounds in self.colors.items()
                      if np.all(bounds[0] <= lab) and np.all(lab <= bounds[1])]
            if colors == [target]:
                matched.append(item['offset'])
        if len(matched) != 1:
            tracker.update(None, stamp)
            return None
        offset = matched[0]
        stopped = tracker.update(offset, stamp) == 'STOP OBSERVED'
        moved_mm = np.asarray(moved_mm, dtype=float)
        if (stopped and np.isfinite(moved_mm).all()
                and np.linalg.norm(offset + moved_mm - self.pickup) <= self.window):
            return offset
        return None


def main(argv=None):
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--surface', choices=['ground', 'tray'], default='ground',
                        help='TOP target plane; RAW always uses the tray plane')
    settings, remaining = parser.parse_known_args(argv)
    # Dependency substitution is limited to this launcher's process. The
    # existing RingLink handles QR/ground/TOP/RAW frames and their deadlines.
    dual.StackVision = lambda *args, **kwargs: TopAdapter(*args, **kwargs, surface=settings.surface)
    dual.RawTarget = EdgeRawTarget
    if '--help' not in remaining and '-h' not in remaining:
        print(f'Unified route2 UART: TOP surface={settings.surface}; RAW surface=tray; '
              'normal VQ=ring; TOP=ring ID; RAW=color ID', flush=True)
        if '--raw-config' not in remaining:
            print('RAW NOT CONFIGURED: provide --raw-config; static_manual=true uses the single-item static gate', flush=True)
        if '--no-uart' not in remaining:
            if '--route2-vision' not in remaining and '--pickup-test' not in remaining:
                remaining.append('--route2-vision')
            if '--ring-metric' not in remaining:
                remaining.extend(['--ring-metric', str(Path(__file__).resolve().with_name('ring_metric_20261129_camera2.json'))])
            if '--vision-debug' not in remaining:
                remaining.append('--vision-debug')
    dual.main(remaining)


if __name__ == '__main__':
    main(sys.argv[1:])
