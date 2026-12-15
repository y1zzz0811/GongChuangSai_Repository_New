from pathlib import Path
import cv2
import raw_pickup_axis_vision as axis
from ring_metric import RingMetric

cv2.setNumThreads(2)
root = Path(__file__).parent
metric = RingMetric.load(root / 'ring_metric_Z184_image_center.json')
vision = axis.FixedSurfaceTopVision(metric, 10, 80, 60, 30, 50, None, 'tray')
original = axis.refine_top_disk
paths = sorted(root.glob('pickup_axis_raw_*.png')) + sorted(root.glob('pickup_*checked.png'))
for path in paths:
    frame = cv2.imread(str(path))
    if frame is None or frame.shape[:2] != (600, 800):
        continue
    axis.refine_top_disk = original
    old_status, _ = vision.detect(frame)
    old = [(r['color'], tuple(round(float(x)) for x in r['center'])) for r in vision.axis_records]
    axis.refine_top_disk = lambda lab, center, radius: original(lab, center, radius) or (center, radius)
    new_status, _ = vision.detect(frame)
    new = [(r['color'], tuple(round(float(x)) for x in r['center']), round(r['score'], 3)) for r in vision.axis_records]
    print(path.name, old_status, old, '=>', new_status, new, flush=True)
