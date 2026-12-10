"""Future serial telemetry contract. Parsing only: never produces motion commands."""
import json
import math
import re

FRAME='map-mm-y-down'


def parse_motion(text):
    try:
        d=json.loads(text)
        if not isinstance(d,dict) or d.get('source')!='encoder' or d.get('kind') not in ('translation','rotation'):
            return None
        if not isinstance(d.get('seq'),int) or isinstance(d['seq'],bool) or d['seq']<0:
            return None
        wheels=d.get('wheel_rpm_milli')
        if not isinstance(wheels,list) or len(wheels)!=4 or not all(finite(v,0,3000000) for v in wheels):
            return None
        if not finite(d.get('speed_mm_s'),0,100000) or not finite(d.get('turn_mdeg_s'),0,10000000):
            return None
        fields=('seq','source','kind','wheel_rpm_milli','speed_mm_s','turn_mdeg_s')
        result={k:d[k] for k in fields}
        if 'progress_permille' in d:
            if not finite(d['progress_permille'],0,1000):
                return None
            result['progress_permille']=d['progress_permille']
        return result
    except (ValueError,TypeError,OverflowError):
        return None


PHASES={'idle','preflight-stop','config','options','enable','baseline','preload','trigger','reference','check-lift',
        'moving','pause','stopping','fault','wait-qr','wait-operator','wait-work','address','done','heading'}


def parse_state(text):
    m=re.fullmatch(r'([01]) ([01]) ([a-z-]+) ([a-z-]+) (\d{1,3}) (\d{1,3}) (\d{1,3}) ([0-3]) (\d{1,3}) (\d{1,4}) (\d{1,4}) ([01])',text,re.ASCII)
    if not m or m[3] not in PHASES or m[4] not in PHASES:
        return None
    path,step,total,group,work,s1,s2,busy=map(int,m.groups()[4:])
    if step>total or total>255 or path>255 or not all(v==0 or 500<=v<=2500 for v in (s1,s2)):
        return None
    return dict(armed=m[1]=='1',fault=m[2]=='1',chassis=m[3],arm=m[4],path=path,step=step,total=total,
                group=group,work=work,pwm=[s1,s2],servo_busy=bool(busy))


def parse_axes(text):
    if not re.fullmatch(r'[1-7](?: \d{1,7}){6}',text,re.ASCII):
        return None
    mask,*values=map(int,text.split())
    if any(v>3000000 for v in values[:3]) or any(v>1000 for v in values[3:]):
        return None
    return dict(rpm_milli=[v if mask&(1<<i) else None for i,v in enumerate(values[:3])],
                progress_permille=[v if mask&(1<<i) else None for i,v in enumerate(values[3:])])


def parse_prep(text):
    if not re.fullmatch(r'[0-2] [0-3]',text):
        return None
    zero,check=map(int,text.split())
    if check in (1,2) and zero!=1:
        return None
    return dict(zero=('unset','recorded','sampling')[zero],
                check=('unchecked','checking','verified','mismatch')[check])


def parse_lift(text):
    if not re.fullmatch(r'\d{1,10} (?:-1|\d{1,3}) [01]',text,re.ASCII):
        return None
    position,flags,verified=map(int,text.split())
    if position>4294967295 or flags>255 or (verified and flags>=0 and not flags&2):
        return None
    return dict(position_mm=position/1000,flags=None if flags==-1 else flags,
                verified=bool(verified),top_check=flags==-1)


def finite(value, lo, hi):
    return isinstance(value,(int,float)) and not isinstance(value,bool) and math.isfinite(value) and lo<=value<=hi


def parse_pose(text):
    try:
        data=json.loads(text)
        if not isinstance(data,dict) or data.get('frame')!=FRAME:
            return None
        if data.get('source') not in ('vision','fusion','odometry'):
            return None
        if not all(finite(data.get(k),*bounds) for k,bounds in [('x_mm',(-1000,3400)),('y_mm',(-1000,3400)),('heading_deg',(0,360))]):
            return None
        if not isinstance(data.get('seq'),int) or isinstance(data['seq'],bool) or data['seq']<0:
            return None
        return {k:data[k] for k in ('frame','source','seq','x_mm','y_mm','heading_deg')}
    except (ValueError,TypeError):
        return None


def parse_vision(text):
    try:
        data=json.loads(text)
        if not isinstance(data,dict) or not isinstance(data.get('frame_id'),int) or isinstance(data['frame_id'],bool) or data['frame_id']<0:
            return None
        if not finite(data.get('latency_ms'),0,60000):
            return None
        detections=data.get('detections')
        if not isinstance(detections,list) or len(detections)>20:
            return None
        clean=[]
        for d in detections:
            if not isinstance(d,dict) or d.get('color') not in ('red','yellow','blue','green','black','cyan','unknown'):
                return None
            if d.get('shape') not in ('cylinder','cube','triangle','sphere','cone','unknown') or not finite(d.get('confidence'),0,1):
                return None
            box=d.get('bbox')
            if not isinstance(box,list) or len(box)!=4 or not all(finite(v,0,1) for v in box) or box[2]<=0 or box[3]<=0 or box[0]+box[2]>1 or box[1]+box[3]>1:
                return None
            clean.append({k:d[k] for k in ('color','shape','confidence','bbox')})
        code=data.get('task_code','')
        if not isinstance(code,str) or len(code)>32:
            return None
        result=dict(frame_id=data['frame_id'],latency_ms=data['latency_ms'],task_code=code,detections=clean)
        offset=data.get('offset_mm')
        if offset is not None:
            if not isinstance(offset,list) or len(offset)!=2 or not all(finite(v,-1000,1000) for v in offset):
                return None
            result['offset_mm']=offset
        return result
    except (ValueError,TypeError):
        return None
