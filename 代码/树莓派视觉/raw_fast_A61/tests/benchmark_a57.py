"""Saved-image benchmark against original raw_fast and A56; no hardware IO."""
from pathlib import Path
import argparse
import hashlib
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
from ring_metric import RingMetric
from route2_top_center import EdgeRawTarget
import raw_edge_score


def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    value=importlib.util.module_from_spec(spec);spec.loader.exec_module(value)
    return value


def records(v,frame):
    v.detect(frame);height,width=frame.shape[:2];out=[]
    for r in v.axis_records:
        rim=r['rim']
        if r.get('edge_fallback',False) and not (
                np.all(rim[:,0]>=0) and np.all(rim[:,0]<width) and np.all(rim[:,1]>=0) and np.all(rim[:,1]<height)):
            continue
        out.append(r)
    return out


def signature(items):
    return [(r['color'],r['offset'].tolist(),r['score'],bool(r['edge_fallback'])) for r in items]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--a56',type=Path,required=True)
    parser.add_argument('--original',type=Path,default=ROOT/'tests/reference_raw_fast')
    parser.add_argument('--pictures',type=Path)
    parser.add_argument('--repeats',type=int,default=3)
    args=parser.parse_args()
    if hasattr(os,'nice'):os.nice(10)
    cv2.setNumThreads(2)
    assert raw_edge_score._native is not None,'Native accelerator was not loaded'
    p=ROOT/'backups/vision_c667_raw_fast';metric=RingMetric.load(p/'ring_metric_20261129_camera2.json')
    old_axis=module('original_raw_axis',args.original/'raw_pickup_axis_vision.py')
    old_stack=module('original_raw_stack',args.original/'stacking_vision.py')
    old=old_axis.FixedSurfaceTopVision(metric,10,80,60,30,50,roi=(0,0,800,600),surface='tray')
    old.allow_face_fallback=True;old.score=types.MethodType(old_stack.StackVision.score,old)
    crop=old_axis.FixedSurfaceTopVision(metric,10,80,60,30,50,surface='tray')
    crop.allow_face_fallback=True;crop.score=types.MethodType(old_stack.StackVision.score,crop)
    a56_axis=module('a56_axis',args.a56/'raw_pickup_axis_vision.py')
    a56_stack=module('a56_stack',args.a56/'stacking_vision.py')
    a56=a56_axis.FixedSurfaceTopVision(metric,10,80,60,30,50,roi=(0,0,800,600),surface='tray')
    a56.allow_face_fallback=True;a56.retain_unknown_color=True;a56.score=types.MethodType(a56_stack.StackVision.score,a56)
    new=EdgeRawTarget(metric,json.loads((p/'raw_config.json').read_text())).observation_monitor.detector
    paths=list(sorted((ROOT/'tests/data').glob('*')))
    if args.pictures:paths+=list(sorted(args.pictures.glob('*_camera2_raw.jpg'))[-6:])
    cases=[];seen=set()
    for path in paths:
        if path.suffix not in ('.jpg','.png'):continue
        data=path.read_bytes();digest=hashlib.sha256(data).hexdigest()
        if digest in seen:continue
        seen.add(digest);cases.append((path.name,cv2.imdecode(np.frombuffer(data,np.uint8),1)))
    reports=[]
    for name,frame in cases:
        expected=signature(records(old,frame));noise=0;times={k:[] for k in ['original_crop','original_full_view','A56','A57']}
        for iteration in range(args.repeats+1):
            order=list(times) if iteration%2==0 else list(reversed(times))
            for label in order:
                start=time.perf_counter()
                detector={'original_crop':crop,'original_full_view':old,'A56':a56}
                current=new(frame) if label=='A57' else records(detector[label],frame)
                elapsed=(time.perf_counter()-start)*1000
                if iteration:times[label].append(round(elapsed,2))
                current_signature=signature(current)
                if label=='A56':
                    noise=sum(r['color']=='UNKNOWN' for r in current)
                    current_signature=[r for r in current_signature if r[0]!='UNKNOWN']
                if label!='original_crop':assert current_signature==expected,(name,label,expected,current_signature)
        report={'image':name,'ms':times,'median_ms':{k:round(statistics.median(v),2) for k,v in times.items()},
                'known_matches_original':True,'a56_unknown_count':noise,'a57_records':expected,
                'proposal_counts':getattr(new.vision,'proposal_counts',None)}
        reports.append(report);print(json.dumps(report),flush=True)
    totals={k:round(sum(r['median_ms'][k] for r in reports),2) for k in times}
    print('SUMMARY',json.dumps({'scene_count':len(reports),'all_known_match_original':True,'sum_median_ms':totals,
           'improvement_vs_A56_percent':round((1-totals['A57']/totals['A56'])*100,2),
           'improvement_vs_original_full_view_percent':round((1-totals['A57']/totals['original_full_view'])*100,2)}),flush=True)


if __name__=='__main__':main()
