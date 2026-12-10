"""Local F407 bridge. Hardware opens only after an explicit connection."""
from __future__ import annotations

import argparse
import collections
import copy
import http.cookies
import ipaddress
import json
import mimetypes
from pathlib import Path
import re
import secrets
import socket
import threading
import time
from route_model import RouteTracker, build_plan, use_longitudinal
from telemetry import parse_pose, parse_vision, parse_motion, parse_state, parse_axes, parse_prep, parse_lift
from motion_model import DEFAULT_SETTINGS, build_timeline
from route2_status import Route2Status, NAV_FIELDS
from startup_flow import StartupMixin, AUTO_QUERIES
from light_control import LightMixin
from gyro_telemetry import GyroTelemetry, MODES as GYRO_MODES, READS as GYRO_READS, SWITCHES as GYRO_SWITCHES, test_target
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

ROOT = Path(__file__).resolve().parent
TARGET_FIRMWARE = 'C6.67'
WEB_BUILD = '2026-12-10-C6.67-A23'
CHASSIS_MAX_RPM = 500
ARM_MAX_RPM = {'5':500, '6':500, '7':500}
ARM_SHARED_MAX_RPM = min(ARM_MAX_RPM.values())
LEASE_SECONDS = 8
COMMAND_INTERVAL_SECONDS = .18
# Mirrors the paired firmware's route_library.c and route_config.h.
ROUTE = []
for name, label, default in [
    ('center','出发横移',125),('scan_go','扫码前进',1200),
    ('scan_back','扫码至上侧车道',1035),('raw_shift','原料横移',925),
    ('rough_go','原料至粗加工主段',1710),('rough_turn','粗加工右转',180),
    ('rough_exit','粗加工避让',25),('temp_shift','暂存横移',850),
    ('temp_go','左侧车道至暂存',850),('temp_offset','暂存避让',35),
    ('temp_turn','暂存右转',90),('home_turn','回库左转',90),
    ('home_offset','回库避让',35),('home_go','左侧回库长段',885),
    ('home_cross','回库横移',1775),('home_entry','回库入口',165),
    ('home_shift','回库归位',125),('drive_rpm','路线平移速度',0),
    ('turn_rpm','路线转向速度',0),('arm_turn','工位与托盘回转',180),
    ('arm_raw','原料取料下降',60),('arm_pick','地面取料下降',140),
    ('arm_rough_place','粗加工首层放料下降',140),
    ('arm_temp','暂存下降',140),('arm_drop','托盘放料 h1',0),
    ('arm_tray_pick','托盘取料 h2',30),('arm_rpm','路线机械臂速度',0),
]:
    arm = name.startswith('arm_') and name != 'arm_rpm'
    rpm = name.endswith('rpm')
    angle = 'turn' in name and not rpm
    ROUTE.append(dict(name=name, label=label, default=default,
                      unit='RPM' if rpm else '°' if angle else 'mm',
                      min=0 if rpm or name=='arm_drop' else .001 if arm else 1 if angle else 10,
                      max=ARM_SHARED_MAX_RPM if name=='arm_rpm' else CHASSIS_MAX_RPM if rpm
                      else 180 if name=='arm_turn' else 200 if arm else 360 if angle else 3000,
                      step=.001 if arm else 1, scale=1000 if arm else 1))
ROUTE_BY_NAME = {p['name']: p for p in ROUTE}


class Rejected(Exception):
    pass


STOP_COMMANDS = {'!', 'stop', 'stopall', 'route stop', 'servo stop',
                 'chassis stop', 'chassis stopall', 'arm stop', 'arm stopall', 'arm off'}
READ_ONLY = re.compile(r'^(?:help|status|(?:chassis|arm|servo|route2|obs) status|(?:chassis|arm|servo) help|route(?: show(?: [1-9]\d{0,2})?| export| status| nav)?|arm (?:config (?:show|export)|cal show|speed show|preset show|ref (?:status|check)|convert [567] (?:deg|mm|pulses) [\d.]+)|mission status|qr (?:status|skip status)|chassis geometry)$')


def normalize(command):
    if not isinstance(command, str) or not command or len(command) > 150:
        raise Rejected('请输入一条不超过 150 字符的指令。')
    if any(ord(c) < 32 or ord(c) > 126 for c in command):
        raise Rejected('仅接受单行 ASCII 文本指令，不能粘贴多行或控制字符。')
    command = ' '.join(command.lower().split())
    if not re.fullmatch(r'[a-z0-9 .+!_-]+', command):
        raise Rejected('指令包含不支持的字符。')
    if command not in STOP_COMMANDS and not re.match(r'^(help|status|start|clearfault|telemetry|chassis|arm|servo|route|route2|obs|mission|qr|light|imu|heading)( |$)', command):
        raise Rejected('请使用当前固件支持的文本指令。')
    if command.startswith(('heading test ', 'heading measure ')):
        if test_target(command) is None:
            if command.startswith('heading measure '):
                raise Rejected('单次转角绝对值需在 0.1° 到 2° 之间，最多三位小数。')
            raise Rejected('测试角度需在 −5° 到 +5° 之间，最多三位小数。')
    elif command.split()[0] in ('imu','heading') and command not in (*GYRO_READS, *GYRO_MODES, *GYRO_SWITCHES, 'imu zero'):
        raise Rejected('陀螺仪指令支持 imu status/zero/on/off、heading status/check、heading mode/pilot 和 heading test/measure DEG。')
    if '!' in command and command != '!':
        raise Rejected('全车停止请单独发送 !。')
    if command == 'light' or command.startswith('light '):
        if command not in ('light status','light on','light off'):
            match = re.fullmatch(r'light level ([0-9]{1,3})', command)
            if not match or not 1 <= int(match[1]) <= 255:
                raise Rejected('补光指令仅支持 light status/on/off/level 1..255。')
    start = re.fullmatch(r'route start (\d+)', command)
    if start:
        command = f'route start {int(start[1])}'
    if command.startswith('route nav ') and command != 'route nav reset':
        fields = command.split()
        if len(fields) != 3 + NAV_FIELDS or fields[2] != 'set':
            raise Rejected('地图参数数量或命令格式无效。')
        for value in fields[3:]:
            number(value, 1, 3000)
    if command.startswith('route2 '):
        args=command.split()
        if len(args) in (5,6) and args[1]=='limits':
            for value,maximum in zip(args[2:],(100,100,20,80)):
                number(value,0,maximum)
        elif re.fullmatch(r'route2 rawlimit [0-9]{1,3}',command):
            number(args[2],0,100)
        elif re.fullmatch(r'route2 ack [0-9]{1,10} (ok|fail)',command):
            number(args[2],1,4294967295)
        elif re.fullmatch(r'route2 trial (raw_load|rough_place|rough_pick|temp_place|temp_stack) [1-3]',command):
            pass
        elif len(args) in (4,5) and args[1]=='pickup':
            number(args[2],1,3)
            number(args[3],0,100)
            if len(args)==5:
                number(args[4],0,80)
        elif len(args) in (5,6) and args[1:3]==['single','ground']:
            number(args[3],1,3)
            number(args[4],0,100)
            if len(args)==6:
                number(args[5],0,80)
        elif len(args) in (5,7) and args[1:3]==['single','raw']:
            number(args[3],1,3)
            number(args[4],1,6)
            if len(args)==7:
                number(args[5],0,100)
                number(args[6],0,80)
        elif len(args) in (6,7) and args[1]=='single' and args[2] in ('ring','stack','stackcolor'):
            number(args[3],1,3)
            number(args[4],1,6 if args[2]=='stackcolor' else 3)
            number(args[5],0,100)
            if len(args)==7:
                number(args[6],0,80)
        elif command not in ('route2 status','route2 vision on','route2 vision off','route2 rawvision on','route2 rawvision off','route2 pickparallel on','route2 pickparallel off'):
            raise Rejected('路线 2 指令格式无效。')
    if command.startswith('obs ') and command not in ('obs none','obs status'):
        args=command.split()
        if len(args)<4 or args[1]!='set':
            raise Rejected('障碍物快照格式无效。')
        number(args[2],1,4294967295)
        count=int(number(args[3],0,4))
        if len(args)!=4+3*count:
            raise Rejected('障碍物数量与坐标不匹配。')
        for i in range(4,len(args),3):
            for value,minimum in zip(args[i:i+3],(0,0,1)):
                number(value,minimum,2400)
    if command.startswith('servo preset s2 '):
        m=re.fullmatch(r'servo preset s2 (\d+) (\d+) (\d+)',command)
        if not m or not 500<=int(m[1])<int(m[2])<int(m[3])<=2500:
            raise Rejected('S2 三状态需为递增整数脉宽：500 ≤ 状态1 < 状态2 < 状态3 ≤ 2500 µs。')
    match = re.fullmatch(r'route set (\w+) ([\d.]+)', command)
    if command.startswith('route set'):
        if not match or match[1] not in ROUTE_BY_NAME:
            raise Rejected('路线参数名或数值无效。')
        p = ROUTE_BY_NAME[match[1]]
        value = number(match[2], p['min'], p['max'], p['scale'] == 1000)
        if p['scale'] == 1 and value != int(value):
            raise Rejected('底盘距离、角度及 RPM 必须是整数。')
    speed = re.fullmatch(r'arm speed ([567]|all) (.+)', command)
    if speed:
        number(speed[2],1,ARM_MAX_RPM.get(speed[1],ARM_SHARED_MAX_RPM))
    arm_motion = re.fullmatch(r'arm (?:plan )?(rotate (?:cw|ccw)|lift (?:up|down)|rail (?:forward|backward)) (.+)', command)
    if arm_motion:
        axis, max_travel = {'rotate':('5',180), 'lift':('6',200), 'rail':('7',100)}[arm_motion[1].split()[0]]
        distance, *rpm = arm_motion[2].split()
        if len(rpm)>1:
            raise Rejected('机械臂指令格式为方向、行程及可选转速。')
        number(distance,.001,max_travel,True)
        if rpm:
            number(rpm[0],1,ARM_MAX_RPM[axis])
    arm_pulses = re.fullmatch(r'arm (?:move|plan) ([567]) [01] \d+ (\S+)', command)
    if arm_pulses:
        number(arm_pulses[2],1,ARM_MAX_RPM[arm_pulses[1]])
    for pattern, lo, hi, decimal in [
        (r'chassis (?:forward|backward|left|right|square) (.+)',10,3000,False),
        (r'chassis turn (?:left|right) (.+)',1,360,False),
        (r'chassis speed (?:linear |turn )?(.+)',1,CHASSIS_MAX_RPM,False),
        (r'chassis cal (?:straight|turn) (.+)',100,5000,False),
        (r'servo speed s[12] (.+)',1,360,False),
        (r'servo pulse s1 ([\d.]+)',500,850,False),
        (r'servo setup s1 ([\d.]+) unloaded',500,800,False),
        (r'servo (?:pulse|setup) s2 ([\d.]+)(?: unloaded)?',500,2500,False),
    ]:
        m = re.fullmatch(pattern, command)
        if m:
            number(m[1],lo,hi,decimal)
    return command


def number(value, lo, hi, decimal=False):
    if not re.fullmatch(r'\d+(?:\.\d{1,3})?' if decimal else r'\d+', value):
        raise Rejected('数值格式无效（物理行程最多三位小数，其他值为整数）。')
    n = float(value)
    if not lo <= n <= hi:
        raise Rejected(f'数值需在 {lo}～{hi} 之间。')
    return n


class Bridge(StartupMixin, LightMixin):
    def __init__(self):
        self.lock = threading.RLock()
        self.init_startup()
        self.events = collections.deque(maxlen=4000)
        self.seq = 0
        self.connected = False
        self.mode = 'disconnected'
        self.port = ''
        self.serial = None
        self.generation = 0
        self.owner = ''
        self.deadline = 0
        self.last_send = 0
        self.observed = {}
        self.route_values = {}
        self.arm_cal = {}
        self.pose = None
        self.vision = None
        self.tracker = RouteTracker({p['name']:p['default'] for p in ROUTE})
        self.demo_values = {p['name']:p['default'] for p in ROUTE}
        self.demo_state = 'idle'
        self.demo_arm = False
        self.demo_servo = [0,0]
        self.demo_route = False
        self.settings=copy.deepcopy(DEFAULT_SETTINGS)
        self.settings_known=set()
        self.motion=None
        self.reset_live()
        self.servo_presets={}
        self.capabilities=set()
        self.init_light()

    def reset_live(self):
        self.gyro = GyroTelemetry()
        self.gyro_last_query = -1
        self.gyro_status_until = 0
        self.demo_gyro_seq = 0
        self.demo_gyro_zero = None
        self.servo_claw={}
        self.route2 = Route2Status()
        self.qr_skip = None
        self.firmware = None
        self.live = self.axes = self.clear_result = None
        self.prep = self.lift = None
        self.zero_axes = set()
        self.safety = {}

    def observe_safety(self, stamp, **fields):
        for key, value in fields.items():
            self.safety[key] = dict(value=value, at=stamp)

    def receive_live(self, data, stamp):
        if self.live and (data['path'],data['step'])!=(self.live['path'],self.live['step']):
            if self.motion and self.motion['step']!=data['step']:
                self.motion=None
        if data['chassis']!='moving':
            self.motion=None
        if data['arm']!='moving':
            self.axes=None
        self.live={**data,'at':stamp}
        self.observe_safety(stamp,armed=data['armed'],fault=data['fault'])
        self.tracker.sync_live(data,self.route_values,stamp)

    def log(self, kind, message):
        if kind=='rx' and message.strip().lstrip('> ').startswith('@r2align '):
            return
        with self.lock:
            self.seq += 1
            self.events.append(dict(id=self.seq,time=time.time(),kind=kind,text=message))

    def receive(self, line):
        line = line.strip().lstrip('> ')
        if not line:
            return
        with self.lock:
            stamp = time.time()
            skip = re.fullmatch(r'@qrskip ([01])', line)
            if skip:
                self.qr_skip = skip[1] == '1'
                return
            if self.receive_light(line,stamp):
                return
            if self.gyro.receive(line,stamp):
                if line.startswith('HEADING mode=') and time.monotonic()<self.gyro_status_until:
                    self.gyro_status_until=0
                    self.log('rx',line)
                return
            self.route2.receive(line,stamp)
            self.receive_startup(line,stamp)
            if line.startswith('@r2state ') and self.route2.state and self.route2.state['at']==stamp:
                self.mark_device('route2',stamp)
            if line.startswith('@r2single ') and self.route2.single and self.route2.single['at']==stamp:
                self.mark_device('single',stamp)
            job=self.active_action
            if job and job['submitted'] and line=='ROUTE2 ARM TRIAL DONE':
                job.update(stage='complete',message='单件已完成，请核对实物结果')
            elif (job and job['submitted'] and job['spec']['action'] in ('route2','route3') and
                  line.startswith('@r2state ') and self.route2.state and self.route2.state['at']==stamp and
                  self.route2.state['mission']==2 and self.route2.route_id==int(job['spec']['action'][-1])):
                job.update(stage='complete',message='路线已完成，请核对回库和物料结果')
            elif job and job['submitted'] and line.startswith(('ROUTE2 BLOCKED:', 'HEADING BLOCKED:')):
                job.update(stage='failed',message=line)
            if line.startswith('STOP:'):
                self.invalidate_startup('主控已停止，待启动流程取消')
            if line.startswith('@r2single '):
                return
            if line.startswith(('@r2mode ','@r2state ','@r2pickparallel ','@r2nav ','@navcfg ','@r2decision ','@r2choice ','@armwait ','@r2trial ','@r2align ')):
                return
            if line.startswith('@state '):
                data=parse_state(line[7:])
                if data:
                    self.receive_live(data,stamp)
                    self.mark_device('live',stamp)
                return
            if line.startswith('@axes '):
                data=parse_axes(line[6:])
                if data:
                    self.axes={**data,'at':stamp}
                return
            if line.startswith('@prep '):
                data=parse_prep(line[6:])
                if data:
                    self.prep={**data,'at':stamp}
                    self.mark_device('prep',stamp)
                    if data['zero']!='recorded':
                        self.zero_axes.clear()
                return
            if line.startswith('@lift '):
                data=parse_lift(line[6:])
                work=self.tracker.work
                if data and self.tracker.active and work:
                    self.lift={**data,'at':stamp,'group':work['group'],'step':work['step']}
                return
            if line.startswith('@motion '):
                data=parse_motion(line[8:])
                if data and (not self.motion or data['seq']>self.motion['seq']):
                    self.motion={**data,'at':stamp,'mode':self.mode,'step':self.tracker.step}
                return
            self.log('rx',line)
            firmware = re.match(r'^F407 Competition (C\d+\.\d+)\.',line)
            if firmware:
                self.reset_light()
                self.invalidate_startup('主控复位，待启动流程取消')
                self.clear_device_meta()
                self.tracker.clear();self.motion=None;self.pose=self.vision=None
                self.reset_live()
                self.firmware=firmware[1]
                self.route_values.clear();self.arm_cal.clear();self.servo_presets={};self.capabilities.clear()
                self.settings=copy.deepcopy(DEFAULT_SETTINGS);self.settings_known.clear();self.observed.clear()
            self.tracker.receive(line,self.route_values,stamp)
            zero=re.fullmatch(r'ARM REF M([567]) zero=[+-]\d+ counts',line)
            if zero:
                self.zero_axes.add(int(zero[1]))
            elif line.startswith(('ARM REF unset','ARM REF failed','ARM REF sampling','STOP USART6','RAM cal;','RAM dir;','USART6: ONE driver')):
                self.zero_axes.clear()
                self.prep=None
            if line.startswith(('ROUTE1 START.','WORK ')):
                self.lift=None
            armed=re.match(r'^arm state=\S+ armed=([01])(?: |$)',line)
            if armed:
                self.observe_safety(stamp,armed=armed[1]=='1')
            elif line in ('Armed; no homing/limit protection.','DEMO: arm unlocked; no motion.'):
                self.observe_safety(stamp,armed=True)
            elif 'arm locked' in line.lower() or re.match(r'^RAM (cal|dir); plan cleared; locked\.',line):
                self.observe_safety(stamp,armed=False)
            if line=='Cleared; arm locked; no resume.':
                self.observe_safety(stamp,armed=False,fault=False)
                self.clear_result=dict(outcome='cleared',at=stamp)
            elif self.clear_result and self.clear_result['outcome']=='pending' and re.match(
                    r'^(Busy: wait for stop ACKs|Retry stopall before clearfault|Servo init fault)',line):
                self.clear_result=dict(outcome='rejected',at=stamp,text=line)
            if line.startswith(('STEP ','CHASSIS RUN ','M1..4 encoders verified.','M1..4 driver arrival;','STOP:','ROUTE1 START.')):
                self.motion=None
            if line.startswith(('START: preflight','WORK ','DONE: arm encoders verified.','DONE: arm driver arrival;','DONE: zero-depth route action;','STOP USART6')):
                self.axes=None
            if line.startswith(('DONE: arm encoders verified.','DONE: arm driver arrival;','DONE: zero-depth route action;')) and self.tracker.work:
                self.tracker.work['axis_done']=True
            if line=='servo capabilities=preset-s2-v1':
                self.capabilities.add('preset-s2-v1')
            preset=re.match(r'^tray 1=(\d+) 2=(\d+) 3=(\d+) us$',line)
            if preset:
                values=list(map(int,preset.groups()))
                if 500 <= values[0] < values[1] < values[2] <= 2500:
                    self.servo_presets=dict(values=values,at=stamp)
            claw=re.fullmatch(r'claw open=(\d+) close=(\d+) us',line)
            if claw and 500<=int(claw[1])<int(claw[2])<=850:
                self.servo_claw=dict(open=int(claw[1]),close=int(claw[2]))
            speeds=re.search(r'(?:RAM RPM |; )linear(?:-rpm)?=(\d+) turn(?:-rpm)?=(\d+)',line)
            if speeds:
                self.settings.update(linear_rpm=int(speeds[1]),turn_rpm=int(speeds[2]));self.settings_known.add('chassis')
            geom=re.search(r'geometry L=(\d+) W=(\d+) mm; wheel=(\d+)mm',line)
            if geom:
                self.settings.update(length_mm=int(geom[1]),width_mm=int(geom[2]),wheel_mm=int(geom[3]))
            servo_speed=re.match(r'^s([12]) target=\d+ us speed=(\d+) deg/s',line)
            if servo_speed:
                self.settings['s'+servo_speed[1]+'_speed']=int(servo_speed[2]);self.settings_known.add('servo')
            arm_speed=re.match(r'^Speed M([567])=(\d+)',line)
            if arm_speed:
                self.settings['arm_rpm'][arm_speed[1]]=int(arm_speed[2]);self.settings_known.add('arm')
            arm_speeds=re.match(r'^RPM M5=(\d+) M6=(\d+) M7=(\d+)',line)
            if arm_speeds:
                for i in range(3):self.settings['arm_rpm'][str(i+5)]=int(arm_speeds[i+1])
                self.settings_known.add('arm')
            if line.startswith('@pose '):
                parsed=parse_pose(line[6:])
                if parsed and (not self.pose or parsed['seq']>self.pose['seq']):
                    self.pose={**parsed,'at':stamp,'mode':self.mode}
                elif not parsed:
                    self.log('error','位姿帧格式无效，已保留上一帧；详见遥测接口说明。')
            if line.startswith('@vision '):
                parsed=parse_vision(line[8:])
                if parsed and (not self.vision or parsed['frame_id']>self.vision['frame_id']):
                    self.vision={**parsed,'at':stamp,'mode':self.mode}
                elif not parsed:
                    self.log('error','视觉帧格式无效，已保留上一帧；详见遥测接口说明。')
            cal=re.match(r'^CAL M([567]): (\d+) pulses / ([\d.]+) (deg|mm); (CW|UP|FORWARD) DIR=([01])$',line)
            if cal:
                self.arm_cal[cal[1]]=dict(pulses=int(cal[2]),travel=float(cal[3]),unit=cal[4],positive_dir=int(cal[6]),at=stamp)
            elif re.match(r'^CAL M[567]:',line):
                self.arm_cal.pop(line[5],None)
            for pattern, key in [(r'^state=(\S+)', 'chassis'),
                                  (r'^arm state=(\S+)', 'arm'),
                                  (r'^servo ready=.*', 'servo'),
                                  (r'^mission=.*', 'mission')]:
                m = re.search(pattern,line)
                if m:
                    self.observed[key] = dict(text=line,at=stamp)
            if line.startswith('STOP ACK M1..4.'):
                self.observed['stop_chassis'] = dict(text=line,at=stamp)
            if line.startswith('STOP ACK M5..7;'):
                self.observed['stop_arm'] = dict(text=line,at=stamp)
            if re.match(r'^(FAULT |STOP ACK missing|Servo PWM fault)|^servo ready=\d+ fault=1 ',line):
                self.observed['fault'] = dict(text=line,at=stamp)
                self.observe_safety(stamp,fault=True)
                self.motion=self.axes=None
            m = re.match(r'^(?:RAM )?(\w+)=([\d.]+)(?: |$)',line)
            if m and m[1] in ROUTE_BY_NAME:
                self.route_values[m[1]] = float(m[2])
                self.mark_device('route_values',stamp,m[1])

    def snapshot(self, client='', since=0):
        with self.lock:
            now=time.time()
            gyro=self.gyro.snapshot(now)
            gyro['test_block']=self.heading_test_block(now, measure=self.gyro.enabled is not None)
            gyro['command_cooldown']=time.monotonic()-self.last_send < COMMAND_INTERVAL_SECONDS
            route=self.tracker.snapshot(self.route_values)
            route['timeline']=build_timeline(route['plan'],route['values'],self.settings,self.arm_cal)
            preview_values={**{p['name']:p['default'] for p in ROUTE},**self.route_values}
            if 'arm_rough_place' not in self.route_values and 'arm_pick' in self.route_values:
                preview_values['arm_rough_place']=self.route_values['arm_pick']
            version=(self.route2.nav_profile or {}).get('version', 4 if self.mode!='serial' else 3)
            preview_plan=build_plan(preview_values, version>=4 and use_longitudinal(preview_values))
            route['preview']=dict(plan=preview_plan,values=preview_values,parameters_complete=len(self.route_values)==len(ROUTE),
                                  timeline=build_timeline(preview_plan,preview_values,self.settings,self.arm_cal))
            return dict(connected=self.connected, mode=self.mode, port=self.port,
                        owner=self.owner, mine=bool(client and self.owner==client),
                        generation=self.generation,flow_epoch=self.flow_epoch,scene=copy.deepcopy(self.scene),
                        device_meta=copy.deepcopy(self.device_meta),route_parameter_names=list(ROUTE_BY_NAME),
                        startup=self.public_job(self.active_action),
                        lease_remaining=max(0,self.deadline-time.monotonic()),
                        observed=dict(self.observed), route_values=dict(self.route_values),
                        arm_cal=dict(self.arm_cal), route=route,
                        motion=self.motion,settings=copy.deepcopy(self.settings),settings_known=sorted(self.settings_known),
                        live=self.live,axes=self.axes,safety=dict(self.safety),clear_result=self.clear_result,
                        prep=self.prep,lift=self.lift,zero_recorded=len(self.zero_axes)==3,
                        route2=self.route2.snapshot(),qr_skip=self.qr_skip,firmware=self.firmware,
                        target_firmware=TARGET_FIRMWARE,server_build=WEB_BUILD,
                        servo_claw=dict(self.servo_claw),
                        servo_presets=dict(self.servo_presets),capabilities=sorted(self.capabilities),
                        light=self.light_snapshot(),
                        gyro=gyro,
                        pose=self.pose,vision=self.vision,server_time=time.time(),
                        events=[x for x in self.events if x['id']>since], cursor=self.seq,
                        truncated=bool(self.events and since and since<self.events[0]['id']-1))

    def claim(self, client):
        if not client or not re.fullmatch(r'[a-zA-Z0-9-]{8,80}',client):
            raise Rejected('设备标识无效。')
        with self.lock:
            self.watchdog()
            if self.owner and self.owner != client:
                raise Rejected('另一台设备正在控制，请先在该设备释放控制权。')
            if self.owner!=client:
                self.cancel_light_requests()
                self.invalidate_startup('控制权变化，待启动流程取消')
            self.owner = client
            self.deadline = time.monotonic()+LEASE_SECONDS

    def require_owner(self, client):
        self.watchdog()
        if not client or self.owner != client:
            raise Rejected('请先取得控制权。')

    def heartbeat(self, client):
        with self.lock:
            self.require_owner(client)
            self.deadline = time.monotonic()+LEASE_SECONDS

    def watchdog(self):
        with self.lock:
            if self.owner and time.monotonic() > self.deadline:
                self.stop('控制设备心跳超时；停止请求已尝试发送，实车需确认停稳。')
                self.owner = ''
                self.cancel_light_requests()

    def release(self, client):
        with self.lock:
            self.require_owner(client)
            self.stop('控制权已释放。')
            self.owner = ''
            self.cancel_light_requests()

    def connect(self, client, mode, port=''):
        with self.lock:
            self.require_owner(client)
            if self.connected:
                raise Rejected('请先断开当前连接。')
            if mode not in ('demo','serial'):
                raise Rejected('连接模式无效。')
            ser = None
            if mode == 'serial':
                try:
                    import serial
                    from serial.tools import list_ports
                except ImportError:
                    raise Rejected('尚未安装 pyserial，请按 README 安装串口依赖。')
                if port not in [p.device for p in list_ports.comports()]:
                    raise Rejected('串口不存在，请刷新列表。')
                # No DTR/RTS toggle request, no motion on opening. Board wiring still matters.
                ser = serial.Serial(port=None,baudrate=115200,timeout=.1,write_timeout=.15)
                ser.dtr = False
                ser.rts = False
                ser.port = port
                try:
                    ser.open()
                except Exception as exc:
                    raise Rejected(f'打开串口失败：{exc}')
            self.invalidate_startup('串口重新连接，旧流程取消')
            self.clear_device_meta()
            self.serial = ser
            self.mode = mode
            self.port = port if mode=='serial' else '演示设备 · 不连接小车'
            self.connected = True
            self.generation += 1
            self.reset_light()
            self.demo_light=dict(requested_on=False,level=32,target_rev=1,tx_count=1)
            generation = self.generation
            self.observed.clear()
            self.route_values.clear()
            self.arm_cal.clear()
            self.pose=self.vision=None
            self.tracker.clear()
            self.reset_live()
            self.settings=copy.deepcopy(DEFAULT_SETTINGS);self.settings_known.clear();self.motion=None;self.servo_presets={};self.capabilities.clear()
            self.demo_tray=[1050,1650,2320]
            self.demo_cal={
                '5':dict(pulses=3200,travel=360,unit='deg',positive_dir=0),
                '6':dict(pulses=3200,travel=73,unit='mm',positive_dir=0),
                '7':dict(pulses=3200,travel=62.830,unit='mm',positive_dir=1)}
            self.demo_values = {p['name']:p['default'] for p in ROUTE}
            self.demo_state, self.demo_arm, self.demo_servo, self.demo_route = 'idle', False, [0,0], False
            self.log('system',f'已连接：{self.port}；115200 / 8N1。尚未发送运动指令。')
            if ser:
                threading.Thread(target=self.reader,args=(ser,generation),daemon=True).start()
            else:
                self.receive('DEMO: 界面演示，仅模拟部分回包，不代表固件或实车验证。')
                self.observe_safety(time.time(),armed=False,fault=False)
                self.demo_rail=0
                self.receive('@prep 0 0')
                self.receive('@qrskip 0')

    def disconnect(self, client):
        with self.lock:
            self.require_owner(client)
            self.stop('断开连接前发送停止请求。')
            self.close()

    def close(self):
        with self.lock:
            self.invalidate_startup('串口已关闭，旧流程取消')
            self.clear_device_meta()
            self.generation += 1
            self.reset_light()
            if self.serial:
                try:
                    self.serial.close()
                except Exception:
                    pass
            self.serial = None
            self.connected, self.mode, self.port = False, 'disconnected', ''
            self.observed.clear()
            self.route_values.clear()
            self.arm_cal.clear()
            self.pose=self.vision=None
            self.tracker.clear()
            self.reset_live()
            self.motion=None;self.servo_presets={};self.capabilities.clear();self.settings_known.clear();self.settings=copy.deepcopy(DEFAULT_SETTINGS)

    def reader(self, ser, generation):
        buffer = b''
        try:
            while self.connected and self.generation == generation:
                chunk = ser.read(min(max(ser.in_waiting,1),4096))
                if not chunk:
                    continue
                buffer += chunk
                while b'\n' in buffer or b'\r' in buffer:
                    parts = re.split(b'[\r\n]',buffer,maxsplit=1)
                    buffer = parts[1]
                    with self.lock:
                        if self.generation != generation:
                            return
                        self.receive(parts[0].decode('utf-8',errors='replace'))
                if len(buffer)>8192:
                    self.log('error','串口单行超长，已截断；请检查波特率。')
                    buffer = b''
        except Exception as exc:
            with self.lock:
                if self.generation == generation:
                    self.log('error',f'串口已失联：{exc}。无法保证停止请求送达，请检查实车。')
                    self.close()

    def write(self, cmd):
        if not self.connected:
            raise Rejected('尚未连接设备。')
        if self.mode == 'serial':
            payload = b'!' if cmd=='!' else (cmd+'\r').encode('ascii')
            try:
                count = self.serial.write(payload)
                if count != len(payload):
                    raise OSError('串口写入不完整')
            except Exception as exc:
                self.log('error',f'发送失败：{exc}；请检查实车。')
                self.close()
                raise Rejected('串口发送失败，连接已关闭。')
        if cmd=='route start 1':
            self.tracker.request_start(self.route_values)
            self.lift=None
        elif re.match(r'^chassis (?:forward|backward|left|right|turn|square) ',cmd) or cmd=='start':
            self.tracker.manual_motion()
        self.log('tx',cmd)
        if cmd.startswith('servo preset s2 '):
            self.servo_presets={}
        if cmd.startswith('route set '):
            key=cmd.split()[2]
            self.device_meta['route_values'].pop(key,None)
        elif cmd=='route reset':
            self.device_meta['route_values'].clear()
        if cmd=='clearfault':
            self.clear_result=dict(outcome='pending',at=time.time())
        if self.mode == 'demo':
            self.demo(cmd)

    def stop(self, reason='人工全车停止'):
        with self.lock:
            self.invalidate_startup('已请求停止，待发送步骤全部取消')
            self.tracker.stop()
            self.route2.prompt=None
            self.motion=self.axes=None
            self.prep=None
            self.zero_axes.clear()
            self.observed.pop('stop_chassis',None)
            self.observed.pop('stop_arm',None)
            if self.connected:
                try:
                    self.write('!')
                except Rejected:
                    pass
            self.log('system',reason)

    def heading_test_block(self, now, measure=False):
        if self.gyro.test_pending(now):
            return '等待主控返回本次测试结果。'
        if self.gyro.mode != 'correct':
            return '先切换到校正模式。'
        if self.gyro.enabled is None and not self.gyro.config_ok:
            return '确认 IMU 有新鲜读数，配置为六轴、100 Hz。'
        if not self.gyro.fresh_sample(now):
            return '等待 IMU 给出有效角度。'
        if not measure and (not self.gyro.prepared or not self.gyro.zero_valid):
            return '车身停稳后，点「设主控基准」。'
        route2=self.route2.state or {}
        if (self.gyro.phase != 'idle' or self.tracker.active or self.tracker.pending
                or route2.get('active') or route2.get('pending')):
            return '请等待当前动作或任务结束。'
        live=self.live
        if live and 0 <= now-live['at'] <= 2:
            if (live['fault'] or live['servo_busy'] or live['chassis'] not in ('idle','done')
                    or live['arm'] not in ('idle','done')):
                return '请等整车停稳并处理故障。'
            if not live['armed'] or not live['pwm'][0]:
                return '请按原流程解锁机械臂并设置夹爪参考。'
        if self.mode == 'serial' and self.prep and 0 <= now-self.prep['at'] <= 2 and self.prep['zero'] != 'recorded':
            return '请按原流程设置机械臂参考。'
        return ''

    def send(self, client, command, confirmed=False, _flow_id=None):
        command = normalize(command)
        measure = command.startswith('heading measure ')
        target = test_target(command) if measure or command.startswith('heading test ') else None
        with self.lock:
            if command in STOP_COMMANDS:
                self.stop()
                return
            self.require_owner(client)
            if command=='imu status':
                now=time.monotonic()
                if now-self.last_send<COMMAND_INTERVAL_SECONDS or now-self.gyro_last_query<.85:
                    raise Rejected('发送过快，请等待回包后再操作。')
                self.write(command)
                self.gyro_last_query=now
                return
            if command in ('heading status','heading check'):
                now=time.monotonic()
                if now-self.last_send<COMMAND_INTERVAL_SECONDS or now-self.gyro_last_query<COMMAND_INTERVAL_SECONDS:
                    raise Rejected('发送过快，请等待回包后再操作。')
                if command=='heading check':
                    self.gyro.relative=None
                self.gyro_status_until=now+2
                self.write(command)
                self.last_send=now
                return
            if command in GYRO_MODES and self.gyro.mode is None:
                raise Rejected('尚未收到主控的陀螺仪模式，请先读取状态。')
            if (command in GYRO_SWITCHES or measure) and self.gyro.enabled is None:
                raise Rejected('请使用 A22 或之后的主控固件，并读取陀螺仪状态。')
            if command=='imu zero' and (self.gyro.enabled is False or
                    (self.gyro.enabled is None and self.gyro.mode not in ('monitor','correct'))):
                raise Rejected('请先开启陀螺仪并等待主控回报。')
            if command.startswith('light '):
                try:
                    self.queue_light(client,command)
                except ValueError as exc:
                    raise Rejected(str(exc)) from exc
                return
            if command in ('qr skip on','qr skip off') and self.qr_skip is None:
                raise Rejected('尚未读到主控的扫码开关状态。请使用 A14 固件并刷新设备状态。')
            if command=='route start 3' and not self.route2.nav_profile:
                raise Rejected('请使用支持启停区 2 正式路线的 A6 固件，并读取地图参数。')
            if command.startswith('route nav ') and not self.route2.map_supported:
                raise Rejected('当前主控未回报地图编辑能力。请更新到 A6 并读取设备状态。')
            if self.active_action and self.active_action['stage'] not in ('sent','complete','failed','canceled','uncertain') and _flow_id!=self.active_action['id'] and not READ_ONLY.fullmatch(command):
                raise Rejected('正在准备启动，请先取消该流程再修改设备。')
            if time.monotonic()-self.last_send < COMMAND_INTERVAL_SECONDS:
                raise Rejected('发送过快，请等待回包后再操作。')
            if command.startswith('servo preset s2 ') and 'preset-s2-v1' not in self.capabilities:
                raise Rejected('设备尚未确认支持 S2 预设编辑。先查询 servo status；实车需更新 C6.17 固件。')
            if (target is not None or command.startswith(('servo setup ', 'arm addr ', 'route start ', 'route2 ack ', 'route2 limits ', 'route2 trial ', 'route2 pickup ', 'route2 single ')) or command in ('route next','start','clearfault','arm ref set','obs none','route2 pickparallel on','heading pilot on')) and not confirmed:
                raise Rejected('该操作需要先核对界面中的操作条件。')
            if command.startswith('servo setup s2 '):
                setup=re.fullmatch(r'servo setup s2 ([0-9]+) unloaded',command)
                if not setup:
                    raise Rejected('S2 参考需要整数脉宽和 unloaded 空载确认。')
                values=self.servo_presets.get('values')
                if not values:
                    raise Rejected('请先读取设备预设，等主控回报三个 S2 槽位脉宽。')
                if int(setup[1]) not in values:
                    active=' / '.join(map(str,values))
                    raise Rejected(f'S2 参考脉宽 {setup[1]} µs 不在设备当前预设 {active} µs 内，请重新选择槽位。')
            if command.startswith('servo setup '):
                setup=re.fullmatch(r'servo setup s([12]) ([0-9]+) unloaded',command)
                if not setup:
                    raise Rejected('建立舵机参考需使用有效状态脉宽和 unloaded 空载确认。')
                if setup[1]=='1' and int(setup[2]) not in (
                        self.servo_claw.get('open',500),self.servo_claw.get('close',800)):
                    raise Rejected('S1参考只能选择设备开/关预设；中间脉宽调试请用 servo pulse s1 US。')
                if self.live and time.time()-self.live['at']<=2:
                    channel=int(setup[1])
                    if self.live['pwm'][channel-1]:
                        raise Rejected(f'S{channel}已有输出参考，请使用正常开合、槽位或脉宽指令，不要重复setup。')
                    if self.live['servo_busy']:
                        raise Rejected('舵机正在渐变，请等待完成。')
            if command.startswith('route2 ack '):
                prompt=self.route2.prompt
                if not prompt or prompt['id']!=int(command.split()[2]) or time.time()-prompt['at']>=30:
                    raise Rejected('当前确认已变化或过期，请读取路线 2 状态。')
            if target is not None:
                now=time.time()
                block=self.heading_test_block(now,measure)
                if block:
                    raise Rejected(block)
                self.gyro.start_test(target,now,measure)
            if command not in ('servo preset export', 'imu zero', 'qr skip on', 'qr skip off', *GYRO_MODES, *GYRO_SWITCHES) and not READ_ONLY.fullmatch(command):
                self.observed.pop('stop_chassis',None)
                self.observed.pop('stop_arm',None)
            self.write(command)
            self.last_send = time.monotonic()

    def later(self, lines, delay=1, phase='idle'):
        generation = self.generation
        def done():
            with self.lock:
                if generation != self.generation or self.mode != 'demo' or not self.connected:
                    return
                self.demo_state = phase
                for line in lines:
                    self.receive(line)
        timer = threading.Timer(delay,done)
        timer.daemon = True
        timer.start()

    def demo(self, cmd):
        if cmd.startswith('light '):
            self.demo_light_command(cmd)
        elif cmd in ('qr skip status','qr skip on','qr skip off'):
            if cmd=='qr skip status':
                self.receive(f'@qrskip {int(bool(self.qr_skip))}')
            elif self.demo_state not in ('idle','done'):
                self.receive('Busy/fault: QR skip unchanged.')
            else:
                self.receive(f'@qrskip {int(cmd.endswith(" on"))}')
        elif cmd.startswith(('heading test ', 'heading measure ')):
            target=self.gyro.test['target_mdeg']
            result=dict(route=0,station='start',mode='correct',target=target,error=0,event='passed')
            if self.gyro.test['measure']:
                result.update(delta=target,moved=target,event='measured')
            self.demo_gyro_zero=None
            self.later(['@heading '+json.dumps(result)],.6)
        elif cmd in (*GYRO_READS, *GYRO_MODES, *GYRO_SWITCHES, 'imu zero'):
            mode=self.gyro.mode or 'monitor'
            enabled=self.gyro.enabled is not False
            pilot=bool(self.gyro.pilot)
            yaw=(self.demo_gyro_seq*4500+180000)%360000-180000
            if cmd in GYRO_MODES:
                mode=cmd.split()[-1]
            elif cmd in ('imu on','imu off'):
                enabled=cmd.endswith(' on')
                if not enabled:
                    self.demo_gyro_zero=None
            elif cmd in ('heading pilot on','heading pilot off'):
                pilot=cmd.endswith(' on')
            elif cmd=='imu status':
                if not enabled:
                    self.receive('@imu '+json.dumps(dict(yaw_mdeg=None,rate_mdps=None,errors=0,polling=0,last_seq=self.demo_gyro_seq)))
                else:
                    self.demo_gyro_seq+=1
                    yaw=(self.demo_gyro_seq*4500+180000)%360000-180000
                    self.receive('@imu '+json.dumps(dict(yaw_mdeg=yaw,rate_mdps=4500,age_ms=0,seq=self.demo_gyro_seq,errors=0,alg=1,rate_code=9)))
            elif cmd=='imu zero':
                self.demo_gyro_zero=yaw
                self.receive(f'IMU ZERO yaw_mdeg={yaw} bias_mdps=0')
                return
            prepared=int(self.demo_gyro_zero is not None)
            zero_state='ready' if enabled else 'off'
            self.receive(f'HEADING mode={mode} phase=idle prepared={prepared} zero_valid={prepared} config_ok=1 session=0 iterations=0 total_mdeg=0 result=idle zero_state={zero_state} imu={int(enabled)} pilot={int(pilot)}')
            if cmd=='heading check' and prepared:
                angle=(yaw-self.demo_gyro_zero+180000)%360000-180000
                self.receive(f'HEADING relative_mdeg={angle}')
        elif cmd=='!':
            self.generation += 1  # cancel every simulated in-flight action
            if self.gyro.test_pending(time.time()):
                self.gyro.finish_test('stopped')
                self.demo_gyro_zero=None
            self.demo_state, self.demo_arm, self.demo_servo, self.demo_route = 'idle',False,[0,0],False
            for line in ('STOP ACK M1..4.','STOP ACK M5..7; verify standstill.'):
                self.receive(line)
            self.receive('@prep 0 0')
            self.demo('servo status')
            self.observe_safety(time.time(),armed=False)
        elif cmd.startswith('servo preset s2 '):
            self.demo_tray=[int(v) for v in cmd.split()[3:]]
            self.receive('RAM S2 presets updated; output unchanged.')
            self.demo('servo status')
        elif cmd=='servo preset export':
            for i,v in enumerate(self.demo_tray,1): self.receive(f'#define SERVO_TRAY_{i}_US {v}U')
        elif cmd.startswith('chassis speed '):
            parts=cmd.split()
            if len(parts)==3:
                self.settings.update(linear_rpm=int(parts[2]),turn_rpm=int(parts[2]))
            else:
                self.settings[parts[2]+'_rpm']=int(parts[3])
            self.receive(f'RAM RPM linear={self.settings["linear_rpm"]} turn={self.settings["turn_rpm"]}')
        elif re.fullmatch(r'arm speed (?:[567]|all) \d+', cmd):
            _,_,axis,value=cmd.split()
            axes=ARM_MAX_RPM if axis=='all' else (axis,)
            self.settings['arm_rpm'].update((key,int(value)) for key in axes)
            self.demo('arm speed show')
        elif cmd=='arm speed defaults':
            self.settings['arm_rpm']=DEFAULT_SETTINGS['arm_rpm'].copy()
            self.demo('arm speed show')
        elif cmd=='arm speed show':
            self.receive('RPM '+' '.join(f'M{axis}={rpm}' for axis,rpm in self.settings['arm_rpm'].items())+' (RAM)')
        elif cmd.startswith('servo speed '):
            self.settings[cmd.split()[2]+'_speed']=int(cmd.split()[3]);self.demo('servo status')
        elif cmd in ('arm cal show','arm config show'):
            for axis,p in self.demo_cal.items():
                direction={'5':'CW','6':'UP','7':'FORWARD'}[axis]
                self.receive(f'CAL M{axis}: {p["pulses"]} pulses / {p["travel"]:.3f} {p["unit"]}; {direction} DIR={p["positive_dir"]}')
        elif cmd.startswith('arm cal dir '):
            _,_,_,axis,value=cmd.split()
            self.demo_cal[axis]['positive_dir']=int(value)
            self.demo_arm=False
            self.receive('RAM dir; plan cleared; locked.')
            self.demo('arm cal show')
        elif cmd.startswith('arm cal set '):
            _,_,_,axis,pulses,travel=cmd.split()
            self.demo_cal[axis].update(pulses=int(pulses),travel=float(travel))
            self.demo_arm=False
            self.receive('RAM cal; plan cleared; locked.')
            self.demo('arm cal show')
        elif cmd in ('status','chassis status','arm status','servo status','route status'):
            if cmd in ('status','chassis status','route status'):
                r=self.tracker.snapshot(self.route_values)
                self.receive(f'state={self.demo_state} step={r["step"]}/{21 if self.demo_route else 0} action=forward target=0 pulses')
                if self.demo_route:
                    self.receive('path=1 work=0')
            if cmd in ('status','arm status'):
                self.receive(f'arm state={self.demo_state} armed={int(self.demo_arm)} plan=0')
            if cmd in ('status','servo status'):
                self.receive('servo capabilities=preset-s2-v1')
                self.receive(f'servo ready=1 fault=0 S1={self.demo_servo[0]} us S2={self.demo_servo[1]} us busy=0')
                for channel in (1,2):self.receive(f's{channel} target={self.demo_servo[channel-1]} us speed={self.settings["s"+str(channel)+"_speed"]} deg/s')
                self.receive(f'tray 1={self.demo_tray[0]} 2={self.demo_tray[1]} 3={self.demo_tray[2]} us')
                self.receive('claw open=500 close=800 us')
        elif cmd in ('route show 1','route show','route'):
            for p in ROUTE:
                self.receive(f"{p['name']}={self.demo_values[p['name']]:g} {p['unit']}")
            self.receive('DEMO: to_scan → to_raw → to_rough → to_temp → to_home')
        elif cmd.startswith('route set '):
            _,_,key,value = cmd.split()
            self.demo_values[key] = float(value)
            self.receive(f'RAM {key}={value} {ROUTE_BY_NAME[key]["unit"]}')
        elif cmd=='route export':
            self.receive('/* DEMO route_config.h: 演示参数 */')
            for p in ROUTE:
                self.receive(f'#define RP_{p["name"].upper()} {round(self.demo_values[p["name"]]*p["scale"])}U')
        elif cmd=='route reset':
            self.demo_values = {p['name']:p['default'] for p in ROUTE}
            self.route_values.clear()
            self.receive('Route defaults restored.')
        elif cmd=='arm on':
            self.demo_arm = True
            self.receive('DEMO: arm unlocked; no motion.')
        elif cmd=='arm ref set' and self.demo_state=='idle':
            self.demo_rail=0
            self.receive('@prep 1 0')
        elif cmd=='arm ref check' and self.demo_state=='idle':
            if self.prep and self.prep['zero']=='recorded':
                self.receive('@prep 1 2')
        elif cmd.startswith('servo setup '):
            _,_,channel,value,_ = cmd.split()
            self.demo_servo[int(channel[-1])-1] = int(value)
            self.demo('servo status')
        elif cmd=='route start 1':
            if not self.demo_arm or not self.demo_servo[0]:
                self.receive('START BLOCKED: DEMO requires arm on and S1 setup.')
                return
            if not self.prep or self.prep['zero']!='recorded':
                self.receive('START BLOCKED: DEMO requires arm ref set.')
                return
            self.demo_route = True
            self.receive('@prep 1 2')
            self.demo_state = 'wait-operator'
            self.receive('ROUTE1 raw: place material; route next when clear.')
            self.receive('state=wait-operator step=6/21 action=right target=0 pulses')
            self.receive('DEMO: 为便于界面预览，已省略扫码和到站运动。')
        elif cmd=='route next':
            if not self.demo_route or self.demo_state!='wait-operator':
                self.receive('Route is not waiting for next.')
            else:
                self.demo_state = 'wait-work'
                self.receive('@prep 1 0')
                self.receive('DEMO: 跳到 D 点，演示重新夹取后的上升。')
                self.receive('ROUTE1 rough: station.')
                depth = round(self.demo_values['arm_pick'] * 1000)
                rpm = self.demo_values['arm_rpm'] or self.settings['arm_rpm']['6']
                self.receive(f'WORK group=2 step=8 axis=1 negative=1 amount={depth} rpm={rpm:g} claw=0')
                self.receive(f'WORK group=2 step=10 axis=1 negative=0 amount={depth} rpm={rpm:g} claw=0')
                self.receive(f'@lift {depth} 1 0')
                self.later([f'@lift {depth // 2} 1 0'],1.4,'wait-work')
                self.later(['@lift 0 3 1','DONE: arm encoders verified.'],3,'wait-work')
                turn = round(self.demo_values['arm_turn'] * 1000)
                turn_rpm = self.demo_values['arm_rpm'] or self.settings['arm_rpm']['5']
                self.later([f'WORK group=2 step=11 axis=0 negative=1 amount={turn} rpm={turn_rpm:g} claw=0',
                            '@lift 0 -1 1'],4.5,'wait-work')
                self.later(['DEMO: 其余动作已省略。','DONE: verify ground pose.'],7)
        elif re.match(r'chassis (forward|backward|left|right|turn|square) |arm (rotate|lift|rail|move) ',cmd):
            if cmd.startswith('arm ') and not self.demo_arm:
                self.receive('Arm locked; arm on first.')
                return
            if self.demo_state != 'idle':
                self.receive('Busy: status/stopall.')
                return
            self.demo_state = 'wait-position'
            if cmd.startswith('arm ') and self.prep and self.prep['zero']=='recorded':
                self.receive('@prep 1 0')
                rail=re.fullmatch(r'arm rail (forward|backward) ([\d.]+)(?: \d+)?',cmd)
                if rail:
                    self.demo_rail+=float(rail[2])*(1 if rail[1]=='forward' else -1)
            self.receive('START: DEMO only; ! stops.')
            self.later(['DONE: DEMO action completed.'])
        elif cmd=='clearfault':
            self.demo_arm=False
            self.receive('Cleared; arm locked; no resume.')
        elif cmd=='obs none':
            self.receive('OBS NONE')
        elif cmd=='obs status':
            scene=self.scene or dict(sequence=0,valid=False,count=0)
            self.receive(f"@obs {scene['sequence']} {int(scene['valid'])} {scene['count']}")
        elif cmd in ('route2 status','route show 2','route show 3'):
            self.receive('@r2state 0 0 0 1 idle 0 0 0 0 0 0 0 0 0 unset 0')
        elif cmd in ('route start 2','route start 3'):
            self.receive('ROUTE2 BLOCKED: 演示设备仅提供路线 2/3 状态示例。')
        else:
            self.receive('DEMO: 此指令只记录到日志；详细反馈请连接配套固件实车核对。')


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address, bridge, token):
        super().__init__(address, Handler)
        self.bridge, self.token = bridge, token
        self.sessions = set()
        self.allowed_hosts = {'localhost','127.0.0.1','::1'}
        try:
            self.allowed_hosts.update(socket.gethostbyname_ex(socket.gethostname())[2])
        except OSError:
            pass
        if address[0] != '0.0.0.0':
            self.allowed_hosts.add(address[0])


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass  # never log access tokens or request bodies

    def json(self, payload, status=200, cookie=None):
        body = json.dumps(payload,ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type','application/json; charset=utf-8')
        self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-CarDebugger-Build',WEB_BUILD)
        self.send_header('X-Content-Type-Options','nosniff')
        if cookie:
            self.send_header('Set-Cookie',cookie)
        self.end_headers()
        self.wfile.write(body)

    def trusted_request(self):
        host = self.headers.get('Host','')
        try:
            hostname = urlsplit('http://'+host).hostname
        except ValueError:
            raise Rejected('Host 无效。')
        if hostname not in self.server.allowed_hosts:
            raise Rejected('不允许此访问地址，请使用启动窗口显示的本机地址。')
        origin = self.headers.get('Origin')
        if origin and origin != 'http://'+host:
            raise Rejected('不接受其他网页发起的跨站请求。')

    def authenticated(self):
        jar = http.cookies.SimpleCookie()
        try:
            jar.load(self.headers.get('Cookie',''))
            return jar.get('car_session') and jar['car_session'].value in self.server.sessions
        except http.cookies.CookieError:
            return False

    def do_GET(self):
        try:
            self.trusted_request()
            parts = urlsplit(self.path)
            if parts.path.startswith('/api/'):
                if not self.authenticated():
                    self.json({'error':'请使用启动窗口中的访问码登录。'},401)
                    return
                if parts.path=='/api/state':
                    q = parse_qs(parts.query)
                    self.server.bridge.watchdog()
                    self.json(self.server.bridge.snapshot(q.get('client',[''])[0],int(q.get('since',['0'])[0])))
                elif parts.path=='/api/catalog':
                    self.json({'route':ROUTE,'firmware':f'F407 Competition {TARGET_FIRMWARE}'})
                elif parts.path=='/api/light-log':
                    with self.server.bridge.lock:
                        self.json({'version':1,'timezone':'Asia/Shanghai',
                                   'events':list(self.server.bridge.light_events),
                                   'total_events':self.server.bridge.light_event_seq,
                                   'retained_limit':2000})
                elif parts.path=='/api/ports':
                    try:
                        from serial.tools import list_ports
                        self.json({'installed':True,'ports':[dict(device=p.device,label=p.description) for p in list_ports.comports()]})
                    except ImportError:
                        self.json({'installed':False,'ports':[]})
                else:
                    self.json({'error':'接口不存在。'},404)
                return
            static = {'/':'index.html','/index.html':'index.html','/app.mjs':'app.mjs','/map.mjs':'map.mjs','/motion_view.mjs':'motion_view.mjs','/animation.mjs':'animation.mjs','/vehicle_status.mjs':'vehicle_status.mjs','/route_controls.mjs':'route_controls.mjs','/presets.mjs':'presets.mjs','/vision.mjs':'vision.mjs','/style.css':'style.css','/rules-map.png':'rules-map.png'}
            static.update({'/correction_view.mjs':'correction_view.mjs','/route2.mjs':'route2.mjs','/route2-map.svg':'route2-map.svg','/route2_decisions.mjs':'route2_decisions.mjs',
                           '/single_tests.mjs':'single_tests.mjs','/readiness.mjs':'readiness.mjs','/status_refresh.mjs':'status_refresh.mjs','/startup.mjs':'startup.mjs',
                           '/route_editor.mjs':'route_editor.mjs','/route_geometry.mjs':'route_geometry.mjs','/quick_prep.mjs':'quick_prep.mjs',
                           '/light.mjs':'light.mjs','/gyro.mjs':'gyro.mjs'})
            if parts.path not in static:
                self.send_error(404)
                return
            file = ROOT/'web'/static[parts.path]
            data = file.read_bytes()
            self.send_response(200)
            mime = 'text/javascript' if file.suffix=='.mjs' else mimetypes.guess_type(str(file))[0]
            self.send_header('Content-Type',mime+'; charset=utf-8')
            self.send_header('Content-Length',str(len(data)))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-CarDebugger-Build',WEB_BUILD)
            self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Content-Security-Policy',"default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data:; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'self'")
            self.end_headers()
            self.wfile.write(data)
        except (Rejected, ValueError) as exc:
            self.json({'error':str(exc)},400)
        except (BrokenPipeError,ConnectionResetError):
            pass

    def do_POST(self):
        try:
            self.trusted_request()
            length = int(self.headers.get('Content-Length','0'))
            if length < 0 or length > 4096:
                raise Rejected('请求大小无效。')
            if self.headers.get('Content-Type','').split(';')[0] != 'application/json':
                raise Rejected('请求格式无效。')
            data = json.loads(self.rfile.read(length))
            if not isinstance(data,dict):
                raise Rejected('请求必须为对象。')
            path = urlsplit(self.path).path
            if path=='/api/login':
                token = data.get('token','')
                if not isinstance(token,str) or not secrets.compare_digest(token,self.server.token):
                    self.json({'error':'访问码不正确。'},401)
                    return
                if len(self.server.sessions)>100:
                    raise Rejected('登录会话过多，请重启服务。')
                session = secrets.token_urlsafe(32)
                self.server.sessions.add(session)
                self.json({'ok':True},cookie=f'car_session={session}; HttpOnly; SameSite=Strict; Path=/')
                return
            if not self.authenticated():
                self.json({'error':'尚未登录。'},401)
                return
            b, client = self.server.bridge, data.get('client','')
            if not isinstance(client,str):
                raise Rejected('设备标识格式无效。')
            if path=='/api/claim': b.claim(client)
            elif path=='/api/heartbeat': b.heartbeat(client)
            elif path=='/api/release': b.release(client)
            elif path=='/api/connect': b.connect(client,data.get('mode'),data.get('port',''))
            elif path=='/api/disconnect': b.disconnect(client)
            elif path=='/api/stop': b.stop()
            elif path=='/api/action-preview':
                self.json(b.preview_action(client,data.get('action'),data.get('params'))); return
            elif path=='/api/start-action':
                self.json(b.start_action(client,data)); return
            elif path=='/api/cancel-start-action':
                self.json(b.cancel_start_action(client,data.get('request_id'))); return
            elif path=='/api/command': b.send(client,data.get('command'),data.get('confirmed') is True)
            else:
                self.json({'error':'接口不存在。'},404)
                return
            self.json({'ok':True,'note':'仅表示服务已处理请求；是否执行请查看固件回包。'})
        except (Rejected,ValueError,TypeError) as exc:
            self.json({'error':str(exc)},400)
        except (BrokenPipeError,ConnectionResetError):
            pass


def main():
    parser = argparse.ArgumentParser(description=f'{TARGET_FIRMWARE} 小车本地调试工作台')
    parser.add_argument('--host',default='127.0.0.1')
    parser.add_argument('--port',type=int,default=8765)
    args = parser.parse_args()
    bridge = Bridge()
    try:
        server = Server((args.host,args.port),bridge,secrets.token_hex(4))
    except OSError as exc:
        if getattr(exc,'winerror',None)==10048 or getattr(exc,'errno',None)==98:
            print(f'端口 {args.port} 已有工作台服务。请在小车停稳后关闭旧服务，再重新运行；当前更新未加载。',flush=True)
            raise SystemExit(1)
        raise
    print(f'\n小车调试工作台：http://127.0.0.1:{server.server_port}\n访问码：{server.token}\n',flush=True)
    if args.host=='0.0.0.0':
        for host in sorted(server.allowed_hosts):
            try:
                addr = ipaddress.ip_address(host)
                if not addr.is_loopback and addr.version==4:
                    print(f'手机同一局域网访问：http://{host}:{server.server_port}',flush=True)
            except ValueError:
                pass
        print('仅用于可信局域网；若系统询问网络访问，请仅允许专用网络。',flush=True)
    def watchdog():
        while True:
            time.sleep(.25)
            bridge.watchdog()
    threading.Thread(target=watchdog,daemon=True).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop('服务关闭。')
        bridge.close()
        server.server_close()


if __name__=='__main__':
    main()
