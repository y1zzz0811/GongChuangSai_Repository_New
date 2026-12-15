"""Full camera view using raw_fast's existing RAW calibration and top detector."""
import numpy as np
import cv2
from raw_pickup_axis_vision import FixedSurfaceTopVision
from raw_pickup_axis_vision import RAW_FWD_SCALE


class FullViewDetector:
    def __init__(self, reference, settings):
        metric = reference.calibration
        self.radius_mm = None
        self.center_mm = (0.,0.)
        width, height = metric.image_size
        roi = (0,0,width,height)
        self.vision = FixedSurfaceTopVision(metric, 10, 80, 60, 30, 50, roi=roi, surface='tray')
        self.vision.allow_face_fallback = True
        # Match the original raw_fast six-colour admission rule. The user
        # explicitly requested UNKNOWN arcs/tops be discarded, including
        # neutral gripper plastic; do not count them as ambiguous material.
        self.vision.retain_unknown_color = False
        self.vision.native_edge_score = True
        self.vision.fast_material_proposals = True
        # OpenCV builds its Lab lookup table lazily (~0.4s on this Pi).
        # Pay that one-time cost before camera workers/ROQs are started.
        cv2.cvtColor(np.zeros((1,1,3), np.uint8), cv2.COLOR_BGR2LAB)
        self.roi_outline = np.array([[0,0],[width-1,0],[width-1,height-1],[0,height-1]],dtype=float)

    def pixel_displacements(self, center, displacements):
        rays = self.vision.calibration._plane_points(center+displacements)
        if rays is None:
            return np.full_like(displacements, np.nan)
        delta = (rays-rays[0])*self.vision.depth
        delta[:,0] *= RAW_FWD_SCALE
        return delta

    def __call__(self, frame):
        self.vision.detect(frame)
        height, width = frame.shape[:2]
        result = []
        for original in self.vision.axis_records:
            rim = original['rim']
            if original.get('edge_fallback', False) and not (
                    np.all(rim[:,0] >= 0) and np.all(rim[:,0] < width)
                    and np.all(rim[:,1] >= 0) and np.all(rim[:,1] < height)):
                continue
            item = dict(original)
            item['radius_px'] = float(np.mean(np.linalg.norm(rim-item['center'], axis=1)))
            result.append(item)
        return result
