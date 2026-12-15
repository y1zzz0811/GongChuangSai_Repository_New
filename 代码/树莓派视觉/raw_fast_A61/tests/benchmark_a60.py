"""Compare saved-image detections in isolated A57/A60 processes; no hardware."""
from pathlib import Path
import argparse
import json
import os
import statistics
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]


def worker(module_path):
    sys.path.insert(0,str(ROOT.parent/'.cv-deps'))
    sys.path.insert(0,str(module_path))
    import time
    import cv2
    import numpy as np
    from route2_top_center import EdgeRawTarget
    from ring_metric import RingMetric
    from raw_edge_score import _native
    cv2.setNumThreads(2)
    detector=EdgeRawTarget(RingMetric.load(module_path/'ring_metric_20261129_camera2.json'),
        json.loads((module_path/'raw_config.json').read_text())).observation_monitor.detector
    print(json.dumps({'ready':True,'native':_native is not None}),flush=True)
    for line in sys.stdin:
        request=json.loads(line)
        if request.get('stop'):return
        frame=cv2.imdecode(np.frombuffer(Path(request['path']).read_bytes(),np.uint8),1)
        if request.get('brightness')!=1:
            frame=cv2.convertScaleAbs(frame,alpha=request['brightness'])
        started=time.perf_counter();items=detector(frame);elapsed=(time.perf_counter()-started)*1000
        signature=[(r['color'],r['offset'].tolist(),r['center'].tolist(),r['score'],bool(r['edge_fallback'])) for r in items]
        print(json.dumps({'ms':elapsed,'records':signature}),flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--worker',type=Path)
    parser.add_argument('--baseline',type=Path)
    parser.add_argument('--repeats',type=int,default=5)
    parser.add_argument('--labels',nargs=2,default=['A57','A60'])
    args=parser.parse_args()
    if args.worker:return worker(args.worker)
    if args.baseline is None:parser.error('--baseline is required')
    if hasattr(os,'nice'):os.nice(10)
    processes={}
    before,after=args.labels
    def read(label):
        process=processes[label];line=process.stdout.readline()
        if not line:raise RuntimeError(label+' exited: '+process.stderr.read())
        return json.loads(line)
    def call(label,request):
        process=processes[label];process.stdin.write(json.dumps(request)+'\n');process.stdin.flush()
        return read(label)
    try:
        for label,path in [(before,args.baseline),(after,ROOT/'backups/vision_c667_raw_fast')]:
            processes[label]=subprocess.Popen([sys.executable,'-B',str(Path(__file__).resolve()),'--worker',str(path.resolve())],
                stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,encoding='utf-8')
            ready=read(label);assert ready.get('ready') and ready.get('native'),(label,ready)
        summaries=[]
        paths=[p for p in sorted((ROOT/'tests/data').glob('*')) if p.suffix in ('.jpg','.png')]
        for path in paths:
            for brightness in [1.,.8,1.15]:
                request={'path':str(path.resolve()),'brightness':brightness};times={label:[] for label in processes}
                expected=call(before,request)['records'];assert call(after,request)['records']==expected,(path,brightness)
                for repeat in range(args.repeats):
                    for label in ([before,after] if repeat%2==0 else [after,before]):
                        result=call(label,request);assert result['records']==expected,(path,brightness,label)
                        times[label].append(round(result['ms'],3))
                medians={label:round(statistics.median(values),3) for label,values in times.items()}
                report={'image':path.name,'brightness':brightness,'median_ms':medians,'ms':times,'records':expected,'identical':True}
                summaries.append(report);print(json.dumps(report),flush=True)
        totals={label:round(sum(r['median_ms'][label] for r in summaries),3) for label in processes}
        print('SUMMARY',json.dumps({'cases':len(summaries),'identical':True,'sum_medians_ms':totals,
            'improvement_percent':round((1-totals[after]/totals[before])*100,2)}),flush=True)
    finally:
        for process in processes.values():
            if process.poll() is None:
                process.stdin.write('{"stop":true}\n');process.stdin.flush()
                process.wait(timeout=5.)
            process.stdin.close();process.stdout.close();process.stderr.close()


if __name__=='__main__':main()
