"""Route 1 geometry, upper-left origin, x right / y down, millimetres.

This is commanded geometry, never a measurement of the vehicle's ground pose.
Heading is clockwise from map right: right=0, down=90, left=180, up=270.
"""
import math
import re
from motion_model import ROUTE_ARM_START, apply_work

SEGMENTS = [
    ('to_scan','出发与扫码', [('right','center'),('forward','scan_go'),('scan',None)]),
    ('to_raw','原料取料与装盘', [('backward','scan_back'),('right','raw_shift'),('raw',None)]),
    ('to_rough','粗加工取放', [('forward','rough_go'),('turn-right','rough_turn'),('rough',None)]),
    ('to_temp','暂存放料', [('backward','rough_exit'),('left','temp_shift'),('forward','temp_go'),('right','temp_offset'),('turn-right','temp_turn'),('temp',None)]),
    ('to_home','返回启停区', [('turn-left','home_turn'),('left','home_offset'),('forward','home_go'),('right','home_cross'),('forward','home_entry'),('right','home_shift')]),
]
LONGITUDINAL_SEGMENTS = [
    SEGMENTS[0],
    (*SEGMENTS[1][:2], [('turn-left','temp_turn'),('left','scan_back'),('turn-right','temp_turn'),
                       ('right','raw_shift'),('raw',None)]),
    (*SEGMENTS[2][:2], [('turn-right','temp_turn'),('left','rough_go'),('turn-right','temp_turn'),('rough',None)]),
    (*SEGMENTS[3][:2], [('backward','rough_exit'),('left','temp_shift'),('turn-right','temp_turn'),
                       ('left','temp_go'),('forward','temp_offset'),('temp',None)]),
    (*SEGMENTS[4][:2], [('backward','home_offset'),('left','home_go'),('turn-left','home_turn'),
                       ('right','home_cross'),('forward','home_entry'),('right','home_shift')]),
]
LEGACY_TOTAL = sum(len(entries) for _, _, entries in SEGMENTS)
LONGITUDINAL_TOTAL = sum(len(entries) for _, _, entries in LONGITUDINAL_SEGMENTS)
ROUTE_TOTALS = (LEGACY_TOTAL, LONGITUDINAL_TOTAL)

def use_longitudinal(values):
    return (values['rough_turn'], values['temp_turn'], values['home_turn']) == (180, 90, 90)

LABELS = {'right':'右移','left':'左移','forward':'前进','backward':'后退','turn-right':'右转','turn-left':'左转',
          'scan':'停稳等待任务码','raw':'等待人工摆料，next 后取料装盘','rough':'自动取出、放下、夹回并装盘','temp':'自动取出并放到暂存区'}


def build_plan(values, longitudinal=False):
    pose = {'x':2250.0,'y':150.0,'heading':90.0}
    result = []
    for group, title, entries in (LONGITUDINAL_SEGMENTS if longitudinal else SEGMENTS):
        for action, parameter in entries:
            start = dict(pose)
            value = values[parameter] if parameter else 0
            if action.startswith('turn-'):
                pose['heading'] = (pose['heading']+(value if action=='turn-right' else -value))%360
            elif parameter:
                offset = {'forward':0,'backward':180,'left':-90,'right':90}[action]
                angle = math.radians(pose['heading']+offset)
                pose['x'] = round(pose['x']+math.cos(angle)*value,6)
                pose['y'] = round(pose['y']+math.sin(angle)*value,6)
            unit = '°' if action.startswith('turn-') else 'mm'
            result.append(dict(index=len(result)+1,segment=group,title=title,action=action,param=parameter,
                               value=value,description=LABELS[action]+(f' {value:g} {unit}' if parameter else ''),
                               start=start,end=dict(pose)))
    return result


class RouteTracker:
    def __init__(self, defaults):
        self.defaults = dict(defaults)
        self.clear()

    def clear(self):
        self.pending = False
        self.active = False
        self.confirmed = False
        self.phase = 'unknown'
        self.total = LEGACY_TOTAL
        self.step = 0
        self.completed = 0
        self.values = dict(self.defaults)
        self.known = set()
        self.last_at = 0
        self.status = None
        self.motion_at=0
        self.rpm=0
        self.work=None
        self.arm=dict(ROUTE_ARM_START)
        self.note = '尚未收到本次路线的执行回包。'

    def request_start(self, values):
        self.clear()
        self.pending = True
        self.values.update(values)
        self.known = set(values)
        self.phase = 'awaiting-start'
        self.note = '已发送启动请求，等待固件接受；尚不能确认小车已运动。'

    def stop(self):
        if self.active or self.pending:
            self.active = self.pending = False
            self.phase = 'interrupted'
            self.note = '停止请求已发送；途中实际位置未知，不把目标点当作到位点。'

    def manual_motion(self):
        if self.phase!='unknown':
            self.active=self.pending=False
            self.phase='manual-motion'
            self.note='已发出路线以外的底盘/任务运动，原路线推算位置失效。请重新定位或从路线起点重跑。'

    def sync_live(self, status, values, stamp):
        phase=status['chassis']
        if status['fault'] or phase=='stopping':
            self.stop()
            return
        if status['path']!=1 or status['total'] not in ROUTE_TOTALS or not 1<=status['step']<=status['total']:
            return
        if self.phase in ('interrupted','model-mismatch','manual-motion','rejected') and not self.pending:
            return
        if phase=='idle':
            return
        self.total=status['total']
        step=status['step']
        if not self.confirmed:
            self.values.update(values)
            self.known.update(values)
            self.confirmed=True
        old_step,old_phase=self.step,self.phase
        self.active=phase!='done'
        self.pending=False
        self.step=step
        self.completed=step if phase in ('pause','done') else step-1
        self.phase='arrived' if phase=='pause' else phase
        self.last_at=stamp
        if step!=old_step:
            self.rpm=0
        if phase=='moving' and (step!=old_step or old_phase!='moving'):
            self.motion_at=stamp
        if phase=='wait-work' and status['group'] and status['work']:
            if not self.work or (self.work['group'],self.work['step'])!=(status['group'],status['work']):
                self.work=dict(group=status['group'],step=status['work'],at=stamp)
        elif self.work:
            if 'action' in self.work:
                self.arm=apply_work(self.work['start'],self.work['action'])
            self.work=None
        self.note='依据固件的路线步骤和电机反馈跟随实车运行。'

    def receive(self, line, values, stamp):
        if line=='ROUTE1 START.':
            self.request_start(values)
            self.phase='preflight-stop'
            self.last_at=stamp
            return
        if self.pending and re.search(r'BLOCKED|Invalid path|Fault/|Route change blocked|Busy:',line,re.I):
            self.pending=False
            self.phase='rejected'
            self.note='启动请求未被固件接受。'
            return
        status=re.match(r'^state=(\S+) step=(\d+)/(\d+) ',line)
        if status:
            self.status=(status[1],int(status[2]),int(status[3]))
        # A path status permits attaching to a run already in progress. No start is invented.
        if re.match(r'^path=1 work=\d+',line) and not self.active and self.phase not in ('interrupted','rejected'):
            if not self.status or self.status[2] not in ROUTE_TOTALS or not 1<=self.status[1]<=self.status[2]:
                return
            self.phase,self.step,self.total=self.status
            self.confirmed=True
            self.pending=False
            self.completed=self.step-1
            self.active=self.phase not in ('idle','fault','stopping')
            self.last_at=stamp
            self.motion_at=stamp
            self.rpm=0
            self.work=None
            self.values.update(values)
            self.known.update(values)
            self.note='从固件当前步骤恢复的路线推算，未测量地面位置。'
        run=re.match(r'^CHASSIS RUN (\d+)/(\d+)$',line)
        if run and self.active and int(run[1])==self.step and int(run[2])==self.total:
            self.motion_at=stamp
            self.phase='moving'
        work=re.match(r'^WORK group=([123]) step=(\d+) axis=(0|1|2|255) negative=([01]) amount=(\d+) rpm=(\d+) claw=([012])$',line)
        if work and self.active:
            if self.work and 'action' in self.work:
                self.arm=apply_work(self.work['start'],self.work['action'])
            action=dict(axis=int(work[3]),negative=int(work[4]),amount=int(work[5])/1000,claw=int(work[7]))
            self.work=dict(group=int(work[1]),step=int(work[2]),action=action,start=dict(self.arm),
                           end=apply_work(self.arm,action),at=stamp,rpm=int(work[6]))
            self.phase='wait-work'
            self.last_at=stamp
        m=re.match(r'^STEP (\d+)/(\d+): ([a-z-]+) (\d+) (mm|deg) ',line)
        if m and int(m[2]) in ROUTE_TOTALS and (self.pending or self.active):
            i=int(m[1])
            self.total=int(m[2])
            plan=build_plan(self.values, self.total==LONGITUDINAL_TOTAL)
            if not 1<=i<=len(plan) or m[3]!=plan[i-1]['action'] or m[5]!=('deg' if m[3].startswith('turn-') else 'mm'):
                self.note='执行动作与网页路线模型不一致，位置推算已停止。'
                self.active=self.pending=False
                self.phase='model-mismatch'
                return
            p=plan[i-1]['param']
            self.values[p]=int(m[4])
            self.known.add(p)
            self.active=True
            self.confirmed=True
            self.pending=False
            self.step=i
            self.completed=i-1
            self.phase='moving'
            self.last_at=stamp
            self.motion_at=stamp
            rpm=re.search(r' rpm=(\d+)',line)
            self.rpm=int(rpm[1]) if rpm else 0
            if self.work and 'action' in self.work:
                self.arm=apply_work(self.work['start'],self.work['action'])
            self.work=None
        if not self.active and not self.pending:
            return
        if line in ('M1..4 encoders verified.','M1..4 driver arrival; route encoder checks OFF.') and self.step:
            self.completed=max(self.completed,self.step)
            self.phase='arrived'
            self.last_at=stamp
        station_events = [(r'^ROUTE1: check QR\.', 'scan', 'wait-qr'),
                          (r'^ROUTE1 raw:', 'raw', 'wait-operator'),
                          (r'^ROUTE1 rough:', 'rough', 'wait-work'),
                          (r'^ROUTE1 temp:', 'temp', 'wait-work')]
        for pattern, action, phase in station_events:
            if re.search(pattern,line):
                plan=build_plan(self.values, self.total==LONGITUDINAL_TOTAL)
                self.step=next(step['index'] for step in plan if step['action']==action)
                self.active=True
                self.confirmed=True
                self.pending=False
                self.completed=self.step-1
                self.phase=phase
                self.last_at=stamp
                break
        if line=='ROUTE1 QR OK.':
            self.completed=max(self.completed,3)
            self.last_at=stamp
        if line.startswith('DONE: verify ground pose.') and self.active:
            self.step=self.completed=self.total
            self.phase='done'
            self.active=False
            self.last_at=stamp
        if line.startswith(('FAULT ','STOP:')):
            self.stop()
            return
        self.note='依据固件步骤与命令距离推算；含打滑和累计误差，不是连续实测定位。'

    def snapshot(self, fallback):
        has_run = self.phase!='unknown'
        plan=build_plan(self.values if has_run else {**self.defaults,**fallback}, self.total==LONGITUDINAL_TOTAL)
        completed=min(max(self.completed,0),len(plan))
        position=plan[completed-1]['end'] if completed else plan[0]['start']
        return dict(active=self.active,pending=self.pending,phase=self.phase,step=self.step,completed=completed,
                    total=len(plan),plan=plan,position=position,last_at=self.last_at,note=self.note,
                    values=dict(self.values if has_run else {**self.defaults,**fallback}),motion_at=self.motion_at,rpm=self.rpm,work=self.work,arm=dict(self.arm),
                    parameters_complete=len(self.known)==len(self.defaults) if has_run else len(fallback)==len(self.defaults),
                    position_valid=self.confirmed and self.phase not in ('awaiting-start','rejected','model-mismatch','unknown','manual-motion'))
