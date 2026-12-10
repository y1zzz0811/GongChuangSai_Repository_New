"""Route 2 console telemetry. The STM32 owns all movement and task decisions."""
import re

NAV_FIELDS = 15

OPERATIONS = ('go_qr', 'read_qr', 'go_raw', 'load_raw', 'go_rough', 'place_rough',
              'reload_rough', 'go_temp', 'place_temp', 'go_home', 'vision_pick', 'vision_ring', 'vision_stack')
PHASES = ('qr','base_shift','base_ack','drive','home_ack','align','tray','work','return_check',
          'item_ack','observe_turn','observe','wait_ring','shift_turn','shift_move','restore_turn',
          'held_observe','held_ring','trial_ack','wait_raw','first_item_check',
          'pickup_observe','pickup_result','pickup_park','pickup_move','pickup_face','pickup_rail',
          'raw_adjust','pickup_coarse','correction_wait','heading',
          'coarse_pick_check','coarse_pick_stage','coarse_pick_move')
ARM_STEPS = ('none','face_station','open_claw','lower_pick','grip','lift_pick',
             'face_tray','lower_place','release','lift_place','complete','rail_apply','rail_restore')
CHOICES = ('timeout','release','aligned','held','retries','rail_extended','minimum_shift',
           'shift_budget','station_edge','shift','foreaft','rail','rail_blocked','pickup','parallel')


class Route2Status:
    def __init__(self):
        self.navigation = None
        self.nav_profile = None
        self.nav_error = None
        self.map_supported = False
        self.vision_mode = None
        self.pick_parallel = None
        self.state = self.prompt = self.ring = self.message = None
        self.decision = None
        self.trace = []
        self.arm_wait = self.arm_fault = None
        self.named_steps = False
        self.trial = self.trial_result = None
        self.single = None
        self.correction = None
        self.route_id = 2

    def record(self, event):
        self.trace = [*self.trace[-19:],event]

    def receive(self, line, now):
        parallel=re.fullmatch(r'@r2pickparallel ([01])',line)
        if parallel:
            self.pick_parallel=parallel[1]=='1'
            return
        if line.startswith('NAV REJECT:') or line == 'Route change blocked: busy/fault.':
            self.nav_error = dict(text=line, at=now)
            return
        if line.startswith('@navcfg '):
            tokens = line.split()
            if len(tokens) < 2:
                return
            _, version, *fields = tokens
            trim_count = {'1': 0, '2': 1, '3': 2, '4': 2, '5': 2, '6': 2}.get(version)
            if (trim_count is None or len(fields) != NAV_FIELDS+trim_count or
                    not all(re.fullmatch(r'[0-9]{1,4}', field) for field in fields)):
                return
            values = list(map(int, fields[:NAV_FIELDS]))
            trim = list(map(int, fields[NAV_FIELDS:]))
            rough_trim, scan_trim = (trim+[0,0])[:2]
            scan_shift = values[0]-values[3]
            if (not all(1 <= value <= 3000 for value in values) or
                    not all(0 <= extra <= 200 for extra in trim) or values[5]+rough_trim > 3000 or
                    (version in ('3','4','5','6') and not 10 <= scan_shift <= 3000-scan_trim)):
                return
            self.nav_profile = dict(values=values, at=now, version=int(version),
                                    rough_trim_mm=rough_trim, scan_raw_trim_mm=scan_trim)
            self.map_supported = True
            return
        if line.startswith('@r2nav '):
            fields=line.split()[1:]
            if len(fields)!=9 or not all(re.fullmatch(r'[0-9]{1,4}',field) for field in fields):
                return
            values=list(map(int,fields))
            exit_raw,forward,turn,approach,exit_rough,raw_y,turn_y,rough_y,lane_y=values
            if (not all(1<=v<=3000 for v in (exit_raw, forward, approach, raw_y, lane_y)) or not 0<=exit_rough<=3000 or not 1<=turn<=360 or
                    raw_y+exit_raw+forward!=turn_y or turn_y+approach!=rough_y or rough_y-exit_rough!=lane_y):
                return
            names=('raw_exit_mm','raw_forward_mm','turn_deg','rough_approach_mm','rough_exit_mm',
                   'raw_y','rough_turn_y','rough_y','lane_y')
            self.navigation=dict(zip(names,values),at=now)
            return
        mode = re.match(r'^[Rr][Oo][Uu][Tt][Ee]2 vision=([01]) rawvision=([01])(?: |$)', line)
        if mode:
            self.vision_mode = dict(vision=mode[1]=='1',rawvision=mode[2]=='1',at=now)
        if line=='@r2align none':
            self.correction=None
            return
        alignment=re.fullmatch(r'@r2align ([1-4]) (coarse|parallel|shift|rail) (preparing|moving|settling|done|stopped) (-?\d{1,3}) (-?\d{1,2}) (-?\d{1,2}) (0|20|30) ([0-3]) (\d{1,10})',line)
        if alignment:
            number,mode,state,side,fore,rail,rpm,pending,elapsed=alignment.groups()
            side,fore,rail,rpm,pending,elapsed=map(int,(side,fore,rail,rpm,pending,elapsed))
            motor=side or fore
            expected_rpm=(20 if abs(motor)<=10 else 30) if motor else 0
            valid=(abs(side)<=500 and abs(fore)<=80 and abs(rail)<=40 and elapsed<=4294967295
                   and rpm==expected_rpm and not (state in ('settling','done') and pending)
                   and not (pending & ~(int(bool(motor)) | (2 if rail else 0))))
            valid=valid and (state!='preparing' or mode=='parallel')
            valid=valid and ((mode=='coarse' and fore and not side and not rail) or
                            (mode=='parallel' and side and rail and not fore) or
                            (mode=='shift' and side and not fore and not rail) or
                            (mode=='rail' and rail and not side and not fore))
            if valid:
                value=dict(round=int(number),mode=mode,state=state,side=side,fore=fore,rail=rail,
                           rpm=rpm,pending=pending,elapsed_ms=elapsed,at=now)
                if not self.correction or any(self.correction.get(k)!=v for k,v in value.items() if k not in ('at','elapsed_ms')):
                    self.record(dict(correction=value,at=now))
                self.correction=value
            return
        mode=re.fullmatch(r'@r2mode ([23])',line)
        if mode:
            self.route_id=int(mode[1])
            return
        single=re.fullmatch(r'@r2single (none|ground|raw|ring|stack) ([1-3]) ([0-3]) ([0-9]{1,3}) ([0-9]{1,10})(?: ([0-6])(?: ([0-9]{1,2}) ([0-9]{1,10})(?: ([01])(?: ([01]))?)?)?)?(?: ([01]))?',line)
        if single:
            kind,slot,ring,budget,used,color,fwd_budget,fwd_used,unlimited,fore_unlimited,top_color=single.groups()
            slot,ring,budget,used=map(int,(slot,ring,budget,used))
            fore,fore_used=int(fwd_budget or 0),int(fwd_used or 0)
            no_lateral_limit=unlimited=='1'
            no_forward_limit=fore_unlimited=='1'
            lateral_valid=(budget==0 and used<=4294967295) if no_lateral_limit else used<=budget<=100
            fore_valid=(fore==0 and fore_used<=4294967295) if no_forward_limit else fore_used<=fore<=80
            color_valid=(bool(color and int(color)) if kind=='raw' else
                         kind=='stack' and top_color=='1' or not bool(color and int(color)))
            if lateral_valid and fore_valid and color_valid:
                self.single=dict(kind=kind,slot=slot,ring=ring,budget=budget,used=used,
                                 color=int(color or 0),raw_supported=color is not None,
                                 joint_supported=fwd_budget is not None,forward_budget=fore,
                                 forward_used=fore_used,lateral_unlimited=no_lateral_limit,forward_unlimited=no_forward_limit,
                                 top_color_supported=top_color=='1',at=now)
            return
        trial=re.fullmatch(r'@r2trial ([01])',line)
        if trial:
            self.trial=bool(int(trial[1]))
            return
        if line=='ROUTE2 ARM TRIAL DONE':
            self.trial=False
            self.trial_result='done'
        elif self.trial and line.startswith('STOP:'):
            self.trial_result='stopped'
        elif line=='ROUTE2 ARM TRIAL START':
            self.trial=True
        wait=re.fullmatch(r'@armwait ([67]) (position|stabilizing|driver_arrival|top_clearance|start_reference|none)',line)
        if wait and self.decision and self.decision.get('operation'):
            self.arm_wait=None if wait[2]=='none' else dict(axis=int(wait[1]),reason=wait[2])
            return
        if line.startswith(('START: preflight','DONE: arm encoders verified.','DONE: arm driver arrival;','DONE: zero-depth route action;','STOP:')):
            if line.startswith('START: preflight'):
                self.arm_fault=None
            if not line.startswith('STOP:'):
                self.arm_wait=None
        if self.decision and self.decision.get('operation') and re.match(
                r'^(FAULT at [a-z-]+ M[5-7]:|START BLOCKED: M[5-7] offset=|ARM REF failed: M[5-7] encoder reply)',line):
            self.arm_fault=dict(text=line,wait=self.arm_wait)
            self.record(dict(arm_fault=line,at=now))
            return
        if line.startswith('@r2decision '):
            fields=line.split()
            if fields[1:] in (['idle'],['prepare']):
                decision=dict(phase=fields[1])
            elif (len(fields) in (9,10) and fields[1] in OPERATIONS and fields[2] in PHASES and
                  (len(fields)==9 or fields[9] in ARM_STEPS) and
                  re.fullmatch(r'[12] [1-3] [0-6] [0-3] [12] (?:[0-9]|1[0-2])',' '.join(fields[3:9]))):
                batch,item,color,ring,layer,step=map(int,fields[3:9])
                decision=dict(operation=fields[1],phase=fields[2],batch=batch,item=item,color=color,
                              ring=ring,layer=layer,step=step)
                if len(fields)==10:
                    self.named_steps=True
                    if fields[9]!='none':
                        decision['arm_step']=fields[9]
            else:
                return
            if decision!=self.decision:
                self.decision=decision
                self.record(dict(decision,at=now))
            return
        choice=re.fullmatch(r'@r2choice ([a-z_]+)(?: (-?[0-9]{1,3}))?',line)
        if choice and choice[1] in CHOICES and bool(choice[2])==(choice[1] in ('shift','foreaft','rail')):
            ring=self.ring if choice[1]!='timeout' else None
            self.record(dict(choice=choice[1],mm=int(choice[2]) if choice[2] else None,ring=ring,at=now))
            return
        if line.startswith('@r2state '):
            fields = line.split()
            if len(fields) not in (16,17) or fields[5] not in (*OPERATIONS, 'idle'):
                return
            if len(fields)==17 and fields[16] not in tuple(map(str,range(32))):
                return
            flags=int(fields[16]) if len(fields)==17 else 0
            numeric = fields[1:5] + fields[6:15]
            if not all(re.fullmatch(r'[0-9]{1,10}', value) for value in numeric):
                return
            active,pending,mission,home,stack,clear,vision,d,e,m7,request,grabs,places = map(int,numeric)
            code=fields[15]
            if (max(active,pending,clear,vision)>1 or mission>4 or home not in (1,2) or
                    stack>200000 or d>100 or e>100 or m7>20 or request>4294967295 or
                    max(grabs,places)>12 or not re.fullmatch(r'unset|[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}',code)):
                return
            self.state=dict(active=bool(active),pending=bool(pending),mission=mission,home=home,
                            operation=fields[5],stack_mm=stack/1000,scene_clear=bool(clear),vision=bool(vision),
                            limits=[d,e,m7],lateral_unlimited=bool(flags&4),forward_unlimited=bool(flags&8),
                            top_color_supported=bool(flags&16),request=request,grabs=grabs,places=places,code=None if code=='unset' else code,at=now)
            if len(fields)==17:
                readiness=int(fields[16])
                self.state.update(geometry_ready=bool(readiness&1),claw_ready=bool(readiness&2))
            if not request or self.prompt and self.prompt['id']!=request:
                self.prompt=None
            return
        prompt=re.fullmatch(r'@route2 ([1-9][0-9]{0,9}) (base|home|ready|done) ([a-z_]+) ([12]) ([1-3]) ([0-6]) ([0-3]) ([12]) ([1-3])',line)
        if prompt and prompt[3] in OPERATIONS and int(prompt[1])<=4294967295:
            batch,item,color,ring,layer,slot=map(int,prompt.groups()[3:])
            request=int(prompt[1])
            if not self.prompt or self.prompt['id']!=request:
                self.prompt=dict(id=request,kind=prompt[2],operation=prompt[3],batch=batch,item=item,
                                 color=color,ring=ring,layer=layer,slot=slot,at=now)
            return
        ack=re.fullmatch(r'ROUTE2 ACK ([0-9]{1,10}) (ok|fail)',line)
        if ack:
            self.record(dict(ack=ack[2],id=int(ack[1]),at=now))
            if self.prompt and self.prompt['id']==int(ack[1]):
                self.prompt=None
        ring=re.fullmatch(r'ROUTE2 (ring|top|pickup|raw) ([1-6]) fwd=(-?[0-9]{1,8}) left=(-?[0-9]{1,8}) um',line)
        if ring and (ring[1]=='raw' or int(ring[2])<=3):
            self.ring=dict(target=ring[1],ring=int(ring[2]),forward_mm=int(ring[3])/1000,
                           left_mm=int(ring[4])/1000,at=now)
        if line in ('ROUTE2 COMMISSIONING START','ROUTE2 ARM TRIAL START'):
            self.correction=None
            self.prompt=self.ring=self.message=None
            self.decision=None
            self.trace=[]
            self.trial_result=None
            self.arm_wait=self.arm_fault=None
        elif line.startswith(('ROUTE2 BLOCKED:', 'ROUTE2 confirm ', 'MISSION: ', 'ROUTE2 vision timeout.', 'ROUTE2 vision correction blocked',
                              'ROUTE2 vision request canceled.', 'ROUTE2 raw vision request canceled.',
                              'ROUTE2 raw vision timeout', 'ROUTE2 raw alignment', 'PICKUP TEST ')):
            self.message=dict(text=line,at=now)
        elif line.startswith('STOP:'):
            self.prompt=None
            if self.trace:
                self.record(dict(stop=line.removeprefix('STOP:').strip(),at=now))

    def snapshot(self):
        return dict(route_id=self.route_id,state=self.state,prompt=self.prompt,ring=self.ring,message=self.message,vision_mode=self.vision_mode,pick_parallel=self.pick_parallel,navigation=self.navigation,
                    nav_profile=self.nav_profile,nav_error=self.nav_error,map_supported=self.map_supported,
                    decision=self.decision,trace=self.trace,arm_wait=self.arm_wait,arm_fault=self.arm_fault,named_steps=self.named_steps,trial=self.trial,trial_result=self.trial_result,single=self.single,correction=self.correction)
