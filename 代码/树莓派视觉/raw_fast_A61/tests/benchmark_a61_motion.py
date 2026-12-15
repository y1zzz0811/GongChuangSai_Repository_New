"""Time motion verification on saved frames; no camera, UART or motor access."""
from pathlib import Path
import json
import statistics
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT.parent/'.cv-deps'))
sys.path.insert(0,str(ROOT/'backups/vision_c667_raw_fast'))
import cv2
import numpy as np
from route2_top_center import EdgeRawTarget
from ring_metric import RingMetric

cv2.setNumThreads(2)
modules=ROOT/'backups/vision_c667_raw_fast'
monitor=EdgeRawTarget(RingMetric.load(modules/'ring_metric_20261129_camera2.json'),
    json.loads((modules/'raw_config.json').read_text())).observation_monitor
summary=[]
for name in ('scene_yellow_raw.jpg','synthetic_raw_red.png','scene_red_blue_raw.jpg'):
    frame=cv2.imdecode(np.frombuffer((ROOT/'tests/data'/name).read_bytes(),np.uint8),1)
    detections=[]
    for repeat in range(4):
        start=time.perf_counter();targets=monitor.detector(frame)
        if repeat:detections.append((time.perf_counter()-start)*1000)
    for item in targets:
        history=[(frame,i+1,.04*i) for i in range(1,7)]
        times=[]
        for repeat in range(6):
            start=time.perf_counter()
            result=monitor.motion_gate.evaluate(frame,1,0.,item,history)
            elapsed=(time.perf_counter()-start)*1000
            assert result.pickup,result.status
            if repeat:times.append(elapsed)
        report={'image':name,'colour':item['color'],'full_detection_median_ms':round(statistics.median(detections),3),
                'motion_6_captures_median_ms':round(statistics.median(times),3),'static_passed':True}
        summary.append(report);print(json.dumps(report),flush=True)
print('MOTION_SUMMARY',json.dumps({'targets':len(summary),'all_static_passed':True,
    'median_motion_ms':round(statistics.median(s['motion_6_captures_median_ms'] for s in summary),3)}),flush=True)
