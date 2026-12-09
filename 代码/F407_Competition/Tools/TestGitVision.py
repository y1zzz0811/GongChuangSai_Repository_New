"""Pin and exercise the real GitHub launcher snapshots; no cameras/UART opened."""
import argparse
import ast
import contextlib
import io
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import patch

parser=argparse.ArgumentParser()
parser.add_argument('--snapshot',type=Path,default=Path('E:/UserFiles/Desktop/工创赛/tmp/github_vision_7c084743'))
parser.add_argument('--worker',type=Path)
args=parser.parse_args()
if args.worker:
    sys.path.insert(0,str(args.worker))
    import numpy as np
    from route2_vision import RingLink,crc8
    class Port:
        def __init__(self):self.rx=bytearray();self.tx=[]
        @property
        def in_waiting(self):return len(self.rx)
        def read(self,size):result=bytes(self.rx[:size]);del self.rx[:size];return result
        def write(self,data):self.tx.append(data);return len(data)
    class Capture:
        def __init__(self):self.sequence=0;self.stamp=100.;self.frame=np.zeros((4,4,3),dtype=np.uint8)
        def snapshot(self):return self.frame,self.sequence,None
        def timed_snapshot(self):return self.frame,self.sequence,None,self.stamp
    class Camera:
        def __init__(self):self.capture=Capture()
        def set_vision_request_mode(self,*args):pass
        def set_vision_status(self,*args):pass
        def set_vision_reply(self,*args):pass
        def snapshot(self):return dict(sequence=self.capture.sequence,captured_at=self.capture.stamp,rings={'3':dict(offset_mm=(10.,12.))}),None
    class Detector:
        static_test=static_manual=unlimited_stop=True
        dwell=float('inf');action=0
        def detect(self,frame):return 'TOP',(None,None,(10.,12.),1.)
        def detect_color(self,frame,color):return 'TOP COLOR',(None,None,(10.,12.),1.)
        def observe(self,frame,stamp,target,tracker,moved_mm):return (10.,12.)
    packets={}
    for name,request in [('ring','VQ,1,3'),('top','VQ,1,3,TOP'),('raw','VQ,1,3,RAW'),
                         ('raw_follow','VQ,1,3,RAW,27,-12'),('top_color','VQ,1,3,TOP,6')]:
        clock=[100.];port=Port();camera=Camera();detector=Detector();link=RingLink(port,camera,top=detector,raw=detector)
        with patch('route2_vision.time.monotonic',lambda:clock[0]),contextlib.redirect_stdout(io.StringIO()):
            port.rx.extend((request+'\n').encode());link.poll(clock[0])
            for i in range(1,6):
                clock[0]=100.+i*.4;camera.capture.sequence+=2;camera.capture.stamp=clock[0];link.poll(clock[0])
        if name=='top_color' and 'vision_c666_no_track' not in str(args.worker):
            assert not port.tx;continue
        assert len(port.tx)==1,(name,port.tx)
        body,checksum=port.tx[0].strip().rsplit(b',',1);assert crc8(body)==int(checksum,16)
        fields=body.decode().split(',');assert fields[:3]==['VR','1','3'] and fields[5:7]==['10000','12000']
        if name=='top_color':assert fields[-2:]==['TOP','6']
        packets[name]=port.tx[0].decode()
    print(json.dumps(packets));raise SystemExit(0)

root=args.snapshot;results={}
for name in ['vision_before_rotating_raw_20261129','vision_c666_no_track']:
    result=subprocess.run([sys.executable,str(Path(__file__).resolve()),'--worker',str(root/'backups'/name)],capture_output=True,text=True,check=True)
    results[name]=json.loads(result.stdout)
assert 'top_color' not in results['vision_before_rotating_raw_20261129']
assert 'top_color' in results['vision_c666_no_track']
project=Path(__file__).resolve().parents[1]
samples=results['vision_c666_no_track']
source='''#define main original_protocol_suite
#include "test_qr_bridge.c"
#undef main
int main(void) {
  (void)original_protocol_suite;
  int32_t forward,left;
'''
for kind,packet in samples.items():
    call={'ring':'QrBridge_RequestRing(3U)','top':'QrBridge_RequestTop(3U)',
          'raw':'QrBridge_RequestRaw(3U,0,0,0U)','raw_follow':'QrBridge_RequestRaw(3U,27,-12,1U)',
          'top_color':'QrBridge_RequestTopColor(3U,6U)'}[kind]
    source+=f'  reset();assert({call});send({json.dumps(packet)});assert(QrBridge_ReadRing(&forward,&left)==1 && forward==10000 && left==12000);\n'
source+='  puts("PASS5 actual GitHub c666 serializer frames accepted by production MCU parser");return 0;\n}\n'
(project/'Tests/host/test_git_vision.c').write_text(source,encoding='utf-8')
command=['gcc','-std=c11','-DROUTE_LIBRARY_TEST','-Wall','-Wextra','-Werror','-ITests/host/include','-ICore/Inc',
         'Tests/host/test_git_vision.c','Tests/host/servo_hal_stub.c']
command+=['Core/Src/'+name+'.c' for name in ['route_library','arm_units','emm_bus','app_console','qr_bridge','mission','servo']]
command+=['-o','Tests/host/test_git_vision.exe']
subprocess.run(command,cwd=project,check=True)
subprocess.run([str(project/'Tests/host/test_git_vision.exe')],cwd=project,check=True)
report=dict(commit='7c0847433ef25bb2fc32c52c321edada3b31fbac',recommended_launcher='c666.py',packets=results)
(project/'Tests/host/github_vision_compatibility.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print('PASS pinned old/c666 request/CRC compatibility; old has no color TOP; c666 matches C6.67')
