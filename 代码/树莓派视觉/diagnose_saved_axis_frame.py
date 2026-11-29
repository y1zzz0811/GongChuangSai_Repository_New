from collections import Counter
from pathlib import Path
import cv2
import numpy as np
import raw_pickup_axis_vision as axis
from ring_metric import RingMetric

cv2.setNumThreads(2)
frame = cv2.imread(str(Path(__file__).with_name('pickup_axis_raw_1795506803048039407.png')))
metric = RingMetric.load(Path(__file__).with_name('ring_metric_Z184_image_center.json'))

for surface in ('tray', 'ground'):
    vision = axis.FixedSurfaceTopVision(metric, 10, 80, 60, 30, 50, None, surface)
    counts = Counter()
    scores = []
    seeds = []
    rejects = Counter()
    old_hough = cv2.HoughCircles
    old_refine = axis.refine_top_disk
    old_validate = axis.validate_top_surface
    old_score = vision.score

    def hough(*args, **kwargs):
        result = old_hough(*args, **kwargs)
        counts['hough_calls'] += 1
        if result is not None:
            counts['seeds'] += len(result[0])
            seeds.extend(result[0].tolist())
        return result

    def score(*args, **kwargs):
        result = old_score(*args, **kwargs)
        counts['score_calls'] += 1
        scores.append(float(np.max(result)))
        return result

    def refine(*args, **kwargs):
        result = old_refine(*args, **kwargs)
        counts['refine_calls'] += 1
        if result is not None:
            counts['refine_pass'] += 1
        else:
            lab, center, radius = args
            x0 = max(0, int(center[0] - radius * 1.8))
            x1 = min(lab.shape[1], int(center[0] + radius * 1.8) + 1)
            y0 = max(0, int(center[1] - radius * 1.8))
            y1 = min(lab.shape[0], int(center[1] + radius * 1.8) + 1)
            yy, xx = np.mgrid[y0:y1, x0:x1]
            inner = (xx-center[0])**2 + (yy-center[1])**2 < (radius * 0.60)**2
            patch = lab[y0:y1, x0:x1]
            if inner.sum() < 100:
                rejects['inner_small'] += 1
                return result
            values = patch[inner]
            median = np.median(values, axis=0)
            spread = np.quantile(np.abs(values-median), 0.90, axis=0)
            tolerance_l = np.clip(spread[0]*2, 12, 24)
            tolerance_c = np.clip(np.linalg.norm(spread[1:])*2, 6, 12)
            mask = ((np.abs(patch[..., 0]-median[0]) <= tolerance_l)
                    & (np.linalg.norm(patch[..., 1:]-median[1:], axis=2) <= tolerance_c)).astype(np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
            _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
            sx, sy = np.rint(center-[x0,y0]).astype(int)
            if not (0 <= sx < mask.shape[1] and 0 <= sy < mask.shape[0]):
                rejects['seed_outside'] += 1
                return result
            label = labels[sy, sx]
            if label == 0:
                rejects['seed_background'] += 1
                return result
            bx, by, bw, bh, pixels = stats[label]
            if bx <= 0 or by <= 0 or bx+bw >= mask.shape[1] or by+bh >= mask.shape[0]:
                rejects['component_touches_patch'] += 1
                return result
            component = (labels == label).astype(np.uint8)
            contours, _ = cv2.findContours(component, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            if not contours:
                rejects['no_contour'] += 1
                return result
            contour = max(contours, key=cv2.contourArea)
            if len(contour) < 20:
                rejects['short_contour'] += 1
                return result
            area = cv2.contourArea(contour)
            perimeter = cv2.arcLength(contour, True)
            hull_area = cv2.contourArea(cv2.convexHull(contour))
            if (area < 100 or perimeter <= 0 or hull_area <= 0
                    or 4*np.pi*area/perimeter**2 < 0.78 or area/hull_area < 0.93):
                rejects['not_round_or_convex'] += 1
                return result
            (cx,cy),(width,height),_ = cv2.fitEllipse(contour)
            fitted_center = np.array([cx+x0, cy+y0])
            fitted_radius = (width+height)/4
            if (min(width,height)/max(width,height) < 0.80
                    or not 0.82 <= pixels/(np.pi*width*height/4) <= 1.12
                    or np.linalg.norm(fitted_center-center) > radius*0.25):
                rejects['ellipse_or_center'] += 1
                return result
            radial = np.linalg.norm(contour[:,0,:]-[cx,cy], axis=1)
            if np.quantile(np.abs(radial-fitted_radius),0.90)/fitted_radius > 0.12:
                rejects['radial_variation'] += 1
                return result
            rejects['unknown'] += 1
        return result

    def validate(*args, **kwargs):
        result = old_validate(*args, **kwargs)
        counts['validate_calls'] += 1
        if result is not None:
            counts['validate_pass'] += 1
        return result

    cv2.HoughCircles = hough
    axis.refine_top_disk = refine
    axis.validate_top_surface = validate
    vision.score = score
    try:
        status, _ = vision.detect(frame)
    finally:
        cv2.HoughCircles = old_hough
        axis.refine_top_disk = old_refine
        axis.validate_top_surface = old_validate
    print(surface, status, dict(counts), 'best_score', max(scores, default=None),
          'rejects', dict(rejects), 'top_seeds', seeds[:8], 'map_size', vision.visible.shape[::-1])
