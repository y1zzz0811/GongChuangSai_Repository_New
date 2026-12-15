"""Small target-rim matches on capture frames; never runs a second circle search.

The full detector still supplies colour, uniqueness and calibrated coordinates.
An uncertain match denies action; missing history is never treated as a stop.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np
from raw_pickup_axis_vision import classify_surface_color


@dataclass(frozen=True)
class MotionResult:
    correction: bool = False
    pickup: bool = False
    waiting: bool = False
    sequence: int = 0
    status: str = 'motion: no evidence'


class MotionGate:
    def __init__(self, pixel_displacements, settings=None):
        self.convert = pixel_displacements
        values = dict(correction_span_ms=120., pickup_span_ms=160.,
                      correction_speed_mm_s=8., pickup_speed_mm_s=4.,
                      correction_spread_mm=1.5, pickup_spread_mm=.8,
                      match_score=.82, search_px=12., maximum_gap_ms=100.)
        supplied = settings or {}
        if not isinstance(supplied, dict) or set(supplied)-set(values):
            raise ValueError('Unknown/invalid motion-check settings')
        values.update(supplied)
        if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in values.values()):
            raise ValueError('Motion-check settings must be finite positive numbers')
        if not (.5 <= values['match_score'] < 1 and 4 <= values['search_px'] <= 24
                and 60 <= values['correction_span_ms'] <= values['pickup_span_ms'] <= 400
                and values['pickup_speed_mm_s'] <= values['correction_speed_mm_s'] <= 30
                and values['pickup_spread_mm'] <= values['correction_spread_mm'] <= 3
                and 40 <= values['maximum_gap_ms'] <= 150):
            raise ValueError('Invalid motion-check limits/order')
        self.settings = values

    @staticmethod
    def gradients(image, channel):
        small = cv2.resize(image, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
        gray = small[:,:,channel]
        gray = cv2.GaussianBlur(gray, (3, 3), 0)
        return cv2.merge((cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3, scale=.25),
                          cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3, scale=.25)))

    def evaluate(self, frame, sequence, stamp, item, history):
        """Match the original target to recent captures, preserving its coordinates."""
        deny = lambda reason, waiting=False: MotionResult(waiting=waiting, status='motion: '+reason)
        if not history:
            return deny('waiting for capture history', True)
        try:
            center = np.asarray(item['center'], float)
            rim = np.asarray(item['rim'], float)
            if center.shape != (2,) or rim.ndim != 2 or rim.shape[1] != 2 or len(rim) < 24:
                return deny('invalid target outline')
            if not np.isfinite(center).all() or not np.isfinite(rim).all():
                return deny('invalid target outline')
            # A little background around the rim is needed to see translation;
            # distant gripper/background edges are excluded by the annulus mask.
            lower = (np.floor(rim.min(axis=0)/2)*2-8).astype(int)
            upper = (np.ceil(rim.max(axis=0)/2)*2+10).astype(int)
            margin = int(math.ceil(self.settings['search_px']/2))*2
            height, width = frame.shape[:2]
            if np.any(lower-margin < 0) or np.any(upper+margin > (width, height)):
                return deny('target too close to image edge for motion match')
            x0, y0 = lower; x1, y1 = upper
            reference = frame[y0:y1, x0:x1]
            # Grayscale alone loses e.g. yellow against a gray surface.
            # Select once from the reference, then use the SAME channel for
            # every capture so colour/exposure changes cannot switch tracking.
            channel = int(np.argmax(cv2.meanStdDev(reference)[1]))
            template = self.gradients(reference, channel)
            disk = np.zeros(template.shape[:2], np.uint8)
            polygon = np.rint((rim-lower)/2).astype(np.int32)
            cv2.fillPoly(disk, [polygon], 255)
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
            annulus = cv2.subtract(cv2.dilate(disk, kernel), cv2.erode(disk, kernel))
            energy = np.linalg.norm(template, axis=2)
            yy, xx = np.indices(disk.shape)
            angles = np.arctan2(yy-(center[1]-y0)/2, xx-(center[0]-x0)/2)
            sectors = np.minimum(((angles+np.pi)*(4/np.pi)).astype(int), 7)
            # A single static gripper edge cannot dominate the reference.
            coverage = sum(np.count_nonzero((annulus > 0) & (sectors == s) & (energy >= 8)) >= 5
                           for s in range(8))
            if coverage < 5:
                return deny('insufficient target-rim texture')
            interior = np.zeros_like(disk)
            cv2.fillPoly(interior, [np.rint(((rim-center)*.55+center-lower)/2).astype(np.int32)], 255)
            iy, ix = np.nonzero(interior)
            colour_points = 2*np.column_stack((ix, iy))+lower
            window = self.settings['pickup_span_ms']/1000+.08
            samples = []
            previous_seq, previous_stamp = sequence, stamp
            for image, seq, captured in history:
                if seq <= sequence:
                    continue
                if (seq <= previous_seq or not math.isfinite(captured) or captured <= previous_stamp
                        or image.shape != frame.shape):
                    return deny('invalid/regressed capture history')
                previous_seq, previous_stamp = seq, captured
                samples.append((image, seq, captured))
            if not samples:
                return deny('waiting for independent capture', True)
            end = samples[-1][2]
            samples = [s for s in samples if end-s[2] <= window+1e-9]
            # Keep all captures in the short window (normally 5-7). Their
            # order matters: a target leaving and returning is not stationary.
            if any(b[2]-a[2] > self.settings['maximum_gap_ms']/1000+1e-9
                   for a, b in zip(samples, samples[1:])):
                return deny('capture gap too large')
            shifts = [np.zeros(2)]
            stamps = [stamp]
            half_margin = margin//2
            for image, seq, captured in samples:
                search = self.gradients(image[y0-margin:y1+margin, x0-margin:x1+margin], channel)
                match = cv2.matchTemplate(search, template, cv2.TM_CCORR_NORMED, mask=annulus)
                match = np.where(np.isfinite(match), match, -1.)
                _, score, _, point = cv2.minMaxLoc(match)
                px, py = point
                if score < self.settings['match_score'] or px in (0, match.shape[1]-1) or py in (0, match.shape[0]-1):
                    return deny('target moving/lost or match uncertain')
                # A second, spatially separate peak indicates ambiguous tracking.
                other = match.copy()
                other[max(0,py-2):py+3, max(0,px-2):px+3] = -1
                if score-float(other.max()) < .025:
                    return deny('ambiguous target-rim match')
                subpixel = []
                for axis, pos in [(0, px), (1, py)]:
                    left = match[py, px-1] if axis == 0 else match[py-1, px]
                    right = match[py, px+1] if axis == 0 else match[py+1, px]
                    curve = float(left)-2*score+float(right)
                    subpixel.append(float(np.clip(.5*(float(left)-float(right))/curve, -.5, .5)) if curve < -1e-6 else 0.)
                shift = 2*(np.asarray((px, py), float)+subpixel-half_margin)
                locations = np.rint(colour_points+shift).astype(int)
                colour_pixels = image[locations[:,1],locations[:,0]].reshape(-1,1,3)
                hsv = cv2.cvtColor(colour_pixels, cv2.COLOR_BGR2HSV).reshape(-1,3)
                if classify_surface_color(hsv) != item.get('color'):
                    return deny('target colour changed/occluded')
                shifts.append(shift)
                stamps.append(captured)
            offsets = np.asarray(self.convert(center, np.asarray(shifts)), float)
            if offsets.shape != (len(stamps), 2) or not np.isfinite(offsets).all():
                return deny('invalid calibrated motion')
            stamps = np.asarray(stamps)
            span = float(stamps[-1]-stamps[0])
            # Include the original full-detection frame in displacement checks:
            # never send old coordinates for a target that has since moved away.
            spread = float(np.max(np.linalg.norm(offsets[:,None,:]-offsets[None,:,:], axis=2)))
            recent = stamps >= stamps[-1]-window
            time_axis = stamps[recent]-stamps[recent].mean()
            if len(time_axis) < 2 or float(time_axis@time_axis) < 1e-9:
                return deny('waiting for motion span', True)
            velocity = (time_axis[:,None]*offsets[recent]).sum(axis=0)/(time_axis@time_axis)
            speed = float(np.linalg.norm(velocity))
            recent_span = float(stamps[-1]-stamps[recent][0])
            def allows(kind):
                return (recent_span+1e-9 >= self.settings[kind+'_span_ms']/1000
                        and speed <= self.settings[kind+'_speed_mm_s']
                        and spread <= self.settings[kind+'_spread_mm'])
            correction, pickup = allows('correction'), allows('pickup')
            waiting = recent_span+1e-9 < self.settings['pickup_span_ms']/1000
            return MotionResult(correction, pickup, waiting, samples[-1][1],
                f'motion: corr={int(correction)} pick={int(pickup)} {speed:.1f}mm/s '
                f'spread={spread:.2f}mm span={recent_span*1000:.0f}ms age_span={span*1000:.0f}ms')
        except (KeyError, TypeError, ValueError, IndexError, cv2.error):
            return deny('invalid target/capture data')
