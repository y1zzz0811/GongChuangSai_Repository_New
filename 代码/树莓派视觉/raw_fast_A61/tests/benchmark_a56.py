"""Compare A55 and candidate on saved images only; no camera/UART/GUI access."""
from pathlib import Path
import argparse
import importlib.util
import json
import os
import statistics
import sys
import time
import types

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT.parent/'.cv-deps'))
sys.path.insert(0,str(ROOT/'backups/vision_c667_raw_fast'))
import cv2
import numpy as np
from raw_pickup_axis_vision import FixedSurfaceTopVision
from ring_metric import RingMetric


def load(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def signature(vision):
    return [(r['color'],r['offset'].tolist(),r['score'],r['edge_fallback']) for r in vision.axis_records]


def read_image(path):
    return cv2.imdecode(np.frombuffer(path.read_bytes(),np.uint8),cv2.IMREAD_COLOR)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline',type=Path,required=True)
    parser.add_argument('--pictures',type=Path)
    parser.add_argument('--repeats',type=int,default=3)
    args=parser.parse_args()
    if hasattr(os,'nice'):os.nice(10)
    cv2.setNumThreads(2)  # Same setting as the real dual-camera entry.
    p=ROOT/'backups/vision_c667_raw_fast'
    metric=RingMetric.load(p/'ring_metric_20261129_camera2.json')
    before=load('reference_axis',args.baseline/'raw_pickup_axis_vision.py')
    before_stack=load('reference_stack',args.baseline/'stacking_vision.py')
    old=before.FixedSurfaceTopVision(metric,10,80,60,30,50,roi=(0,0,800,600),surface='tray')
    old.score=types.MethodType(before_stack.StackVision.score,old)
    new=FixedSurfaceTopVision(metric,10,80,60,30,50,roi=(0,0,800,600),surface='tray')
    legacy=before.FixedSurfaceTopVision(metric,10,80,60,30,50,surface='tray')
    legacy.score=types.MethodType(before_stack.StackVision.score,legacy)
    for v in (old,new,legacy):v.allow_face_fallback=True
    old.retain_unknown_color=new.retain_unknown_color=True
    cases=[(f.name,read_image(f)) for f in sorted((ROOT/'tests/data').glob('*')) if f.suffix in ('.jpg','.png')]
    if args.pictures:
        for f in sorted(args.pictures.glob('*_camera2_raw.jpg'))[-6:]:cases.append((f.name,read_image(f)))
    rng=np.random.default_rng(66756)
    # Exact numerical equivalence on mixed valid/invalid circle proposals.
    frame=cases[0][1];image=cv2.remap(frame,*new.rectification_maps,cv2.INTER_LINEAR)
    lab=cv2.GaussianBlur(cv2.cvtColor(image,cv2.COLOR_BGR2LAB),(5,5),1.).astype(np.float32)
    candidates=np.column_stack((rng.uniform(0,lab.shape[1],1000),rng.uniform(0,lab.shape[0],1000),rng.uniform(36,59,1000))).astype(np.float32)
    for base in (False,True):np.testing.assert_array_equal(new.score(lab,candidates,base),old.score(lab,candidates,base))
    print('EXACT_SCORE_EQUIVALENCE: 2000 proposals passed',flush=True)
    summaries=[]
    cv2.cvtColor(np.zeros((1,1,3),np.uint8),cv2.COLOR_BGR2LAB)
    for name,frame in cases:
        assert frame is not None and frame.shape==(600,800,3),name
        times={'A55':[],'A56':[]};expected=None
        # Alternate execution order so transient background load does not
        # systematically favour one implementation.
        for i in range(args.repeats+1):
            for label,v in ([('A55',old),('A56',new)] if i%2==0 else [('A56',new),('A55',old)]):
                t=time.perf_counter();v.detect(frame);elapsed=(time.perf_counter()-t)*1000
                if i:times[label].append(round(elapsed,2))
                current=signature(v)
                if expected is None:expected=current
                assert current==expected,(name,label,current,expected)
        t=time.perf_counter();legacy.detect(frame);legacy_ms=(time.perf_counter()-t)*1000
        report={'image':name,'ms':times,'median_before_ms':round(statistics.median(times['A55']),2),
            'median_after_ms':round(statistics.median(times['A56']),2),'original_crop_ms':round(legacy_ms,2),
            'records':expected,'identical':True}
        summaries.append(report);print(json.dumps(report),flush=True)
    print('SUMMARY',json.dumps({'scene_count':len(summaries),'all_identical':True,
        'sum_medians_before_ms':round(sum(r['median_before_ms'] for r in summaries),2),
        'sum_medians_after_ms':round(sum(r['median_after_ms'] for r in summaries),2)}),flush=True)


if __name__=='__main__':main()
