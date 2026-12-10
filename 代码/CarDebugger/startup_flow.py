"""Readiness and idempotent startup for the desktop UI. No hardware is opened here."""
import hashlib
import json
import re
import threading
import time

LIVE_MAX_AGE = 2.0
ROUTE_MAX_AGE = 2.5
QUERY_INTERVAL = .25
RESTING = ('idle', 'done', 'fault')
AUTO_QUERIES = ('status', 'route2 status', 'arm ref status', 'route show 1', 'servo status', 'obs status')
COLORS = ('', '红色', '黄色', '蓝色', '绿色', '黑色', '浅蓝色')


def action_spec(action, params):
    if not isinstance(params, dict):
        raise ValueError('任务参数必须是对象。')
    expected = {'ground': {'slot'}, 'raw': {'slot', 'color'}, 'ring': {'slot', 'ring'},
                'stack': {'slot', 'color'}, 'route2': set(), 'route3': set()}
    if action not in expected or set(params) != expected[action]:
        raise ValueError('任务类型或参数不匹配。')
    for key, value in params.items():
        if type(value) is not int or not 1 <= value <= (6 if key == 'color' else 3):
            raise ValueError('槽位/环号为1～3，颜色为1～6。')
    kind = 'stackcolor' if action == 'stack' else action
    if action in ('route2', 'route3'):
        command = 'route start ' + action[-1]
        title = '路线 2 · 启停区 1' if action == 'route2' else '路线 3 · 启停区 2'
    else:
        target = '' if action == 'ground' else f" {params.get('color', params.get('ring'))}"
        command = f"route2 single {kind} {params['slot']}{target} 0 0"
        title = {'ground': '地面物料 → 托盘', 'raw': '原料转盘 → 托盘',
                 'ring': '托盘 → 环内首层', 'stack': '托盘 → 物料第二层'}[action]
    required = {'ground': {'arm_pick'}, 'raw': {'arm_raw'},
                'ring': {'arm_rough_place'}, 'stack': {'arm_temp'}}.get(action, set())
    required = required | {'arm_turn', 'arm_tray_pick', 'arm_drop', 'arm_rpm'}
    return dict(action=action, params=dict(params), command=command, title=title, required=sorted(required))


def evaluate_readiness(state, spec):
    now = state.get('server_time', time.time())
    live, prep = state.get('live'), state.get('prep')
    route2 = state.get('route2') or {}
    run, single = route2.get('state'), route2.get('single')
    scene = state.get('scene')
    checks = []

    def check(key, ok, label, remedy='refresh', scene_only=False):
        checks.append(dict(key=key, ok=bool(ok), label=label, remedy=remedy, scene_only=scene_only))

    fresh = lambda sample, age: bool(sample and 0 <= now-sample.get('at', 0) <= age)
    check('connection', state.get('connected') and state.get('mode') == 'serial', '连接实车串口', 'connect')
    check('owner', state.get('mine'), '本设备持有控制权', 'connect')
    check('live', fresh(live, LIVE_MAX_AGE), '整车状态已更新')
    check('route', fresh(run, ROUTE_MAX_AGE), '路线状态已更新')
    busy = (not live or live.get('arm') not in RESTING or live.get('chassis') not in RESTING
            or live.get('servo_busy') or not run or run.get('active') or run.get('pending')
            or run.get('mission') != 0 or (state.get('route') or {}).get('active')
            or (state.get('route') or {}).get('pending'))
    check('idle', not busy, '整车空闲、任务已重置', 'arm')
    check('fault', live and not live.get('fault'), '整车无故障', 'arm')
    check('reference', fresh(prep, LIVE_MAX_AGE) and prep.get('zero') == 'recorded', '主控零点有效，可直接沿用', 'arm')
    check('armed', live and live.get('armed'), '机械臂已解锁', 'arm')
    check('claw', run and run.get('claw_ready'), 'S1夹爪参考有效', 'arm')
    check('tray', live and len(live.get('pwm', [])) == 2 and live['pwm'][1] > 0 and not live.get('servo_busy'), 'S2输出已建立且稳定', 'arm')
    check('scene_known', scene is not None, '场景状态已读取')
    check('obstacles', scene is not None and scene.get('count') == 0, '主控未报告障碍', 'scene')
    check('scene_clear', scene and scene.get('valid') and scene.get('count') == 0 and run and run.get('scene_clear'),
          '本次作业场景已确认无障碍', 'scene', True)
    check('unlimited', run and run.get('lateral_unlimited') and run.get('forward_unlimited'), '主控支持前后与横移不限累计')
    if spec['action'] in ('route2', 'route3', 'stack'):
        check('color_top', run and run.get('top_color_supported') and
              (spec['action'] != 'stack' or fresh(single, ROUTE_MAX_AGE) and single.get('top_color_supported')),
              '主控支持按颜色选择物料顶面')
    if spec['action'] in ('route2', 'route3'):
        check('vision_mode', (state.get('route2') or {}).get('vision_mode') is not None, '工位和原料视觉模式已读回')
        if spec['action'] == 'route3' or route2.get('map_supported'):
            check('nav', route2.get('nav_profile'), '读取 A6 设备地图参数')
        else:
            check('home', run and run.get('home') == 1, '旧固件启停区设为 1', 'scene')
        check('geometry', run and run.get('geometry_ready'), '本路线的动作参数有效', 'route')
    else:
        check('single', fresh(single, ROUTE_MAX_AGE) and single.get('joint_supported'), '视觉单件接口已回报')
    if spec['action'] in ('route2', 'route3', 'stack'):
        check('stack_depth', run and run.get('stack_mm', 0) > 0, '第二层下降量有效', 'route')
    required = required_parameters(state, spec)
    values, meta = state.get('route_values', {}), (state.get('device_meta') or {}).get('route_values', {})
    check('config', all(key in values and key in meta for key in required), '本次动作参数已从设备读回', 'refresh')
    blockers = [item for item in checks if not item['ok']]
    return dict(checks=checks, blockers=blockers,
                canReview=not any(not item['scene_only'] for item in blockers), canSubmit=not blockers)


def required_parameters(state, spec):
    if spec['action'] in ('route2', 'route3'):
        return [name for name in state.get('route_parameter_names', spec['required'])
                if name.startswith('arm_') or name in ('drive_rpm', 'turn_rpm') or not (state.get('route2') or {}).get('map_supported')]
    return spec['required']


def task_context(state, spec):
    required = required_parameters(state, spec)
    nav = (state.get('route2') or {}).get('nav_profile') or {}
    return dict(action=spec['action'], params=spec['params'], generation=state.get('generation'),
                epoch=state.get('flow_epoch'), values={key: state.get('route_values', {}).get(key) for key in required},
                navigation=nav.get('values') if spec['action'] in ('route2', 'route3') else None,
                settings=state.get('settings'), arm_cal={key: {k: v for k, v in value.items() if k != 'at'}
                    for key, value in state.get('arm_cal', {}).items()},
                presets=(state.get('servo_presets') or {}).get('values'),
                vision_mode={key:value for key,value in ((state.get('route2') or {}).get('vision_mode') or {}).items() if key!='at'})


def fingerprint(state, spec):
    return hashlib.sha256(json.dumps(task_context(state, spec), sort_keys=True, separators=(',', ':')).encode()).hexdigest()


class StartupMixin:
    """Uses the Bridge lock briefly; all response waits release it."""
    def init_startup(self):
        self.flow_epoch = 0
        self.scene = None
        self.device_meta = {'sequence': 0, 'route_values': {}}
        self.action_jobs = {}
        self.active_action = None

    def invalidate_startup(self, reason):
        self.flow_epoch += 1
        job = self.active_action
        if job and job['stage'] not in ('complete', 'failed', 'canceled', 'uncertain'):
            job.update(stage='uncertain' if job['submitted'] else 'canceled',
                       message=('启动已提交，结果需核对。' if job['submitted'] else '')+reason)

    def clear_device_meta(self):
        self.scene = None
        self.device_meta = {'sequence': self.device_meta['sequence']+1, 'route_values': {}}

    def mark_device(self, key, stamp, name=None):
        self.device_meta['sequence'] += 1
        value = dict(at=stamp, revision=self.device_meta['sequence'])
        if name is None:
            self.device_meta[key] = value
        else:
            self.device_meta[key][name] = value

    def receive_startup(self, line, stamp):
        if line.startswith('ARM REF '):
            self.mark_device('reference', stamp)
        if line.startswith('tray 1='):
            self.mark_device('presets', stamp)
        match = re.fullmatch(r'@obs (\d+) ([01]) ([0-4])', line)
        if match and int(match[1]) <= 4294967295:
            self.scene = dict(sequence=int(match[1]), valid=match[2] == '1', count=int(match[3]), at=stamp, source='status')
            self.mark_device('scene', stamp)
        elif line == 'OBS NONE':
            self.scene = dict(sequence=(self.scene or {}).get('sequence', 0), valid=True, count=0, at=stamp, source='ack')
            self.mark_device('scene_ack', stamp)
        elif re.fullmatch(r'OBS OK (\d+) ([0-4])', line):
            fields = line.split()
            self.scene = dict(sequence=int(fields[2]), valid=True, count=int(fields[3]), at=stamp, source='set')
            self.mark_device('scene', stamp)
        elif line.startswith('OBS REJECT'):
            self.mark_device('scene_error', stamp)

    def preview_action(self, client, action, params):
        with self.lock:
            self.require_owner(client)
            spec = action_spec(action, params)
            state = self.snapshot(client)
            return dict(spec=spec, readiness=evaluate_readiness(state, spec), fingerprint=fingerprint(state, spec),
                        generation=self.generation, epoch=self.flow_epoch, context=task_context(state, spec))

    def start_action(self, client, payload):
        with self.lock:
            self.require_owner(client)
            if (type(payload.get('generation')) is not int or type(payload.get('epoch')) is not int or
                    payload.get('generation') != self.generation or payload.get('epoch') != self.flow_epoch):
                raise ValueError('设备连接或运行状态已变化，请重新准备。')
            request = payload.get('request_id')
            if not isinstance(request, str) or not re.fullmatch(r'[a-zA-Z0-9-]{16,80}', request):
                raise ValueError('启动请求标识无效。')
            spec = action_spec(payload.get('action'), payload.get('params'))
            signature = json.dumps([spec['command'], payload.get('fingerprint')])
            key = (client, self.generation, request)
            if key in self.action_jobs:
                job = self.action_jobs[key]
                if job['signature'] != signature:
                    raise ValueError('同一次启动请求的内容不能变化。')
                return self.public_job(job)
            if payload.get('confirmed') is not True:
                raise ValueError('请完成本次任务的现场确认。')
            if len(self.action_jobs) >= 1024:
                raise ValueError('启动请求记录已满，请停稳后重连。')
            if self.active_action and self.active_action['stage'] not in ('complete', 'failed', 'canceled', 'uncertain'):
                raise ValueError('已有待启动流程，请先等待或取消。')
            preview = self.preview_action(client, spec['action'], spec['params'])
            if preview['fingerprint'] != payload.get('fingerprint'):
                raise ValueError('任务参数已变化，请重新核对。')
            if not preview['readiness']['canReview']:
                raise ValueError('；'.join(item['label'] for item in preview['readiness']['blockers'] if not item['scene_only']))
            job = dict(id=request, client=client, generation=self.generation, epoch=self.flow_epoch, spec=spec,
                       signature=signature, fingerprint=preview['fingerprint'], stage='queued', message='等待提交',
                       submitted=False, scene_confirmed=False, created_at=time.time())
            self.action_jobs[key] = self.active_action = job
            threading.Thread(target=self.run_start_action, args=(job,), daemon=True).start()
            return self.public_job(job)

    @staticmethod
    def public_job(job):
        if not job:
            return None
        return {key: job[key] for key in ('id', 'stage', 'message', 'submitted', 'scene_confirmed', 'created_at')}

    def assert_start_job(self, job):
        if job['stage'] == 'canceled' or job['generation'] != self.generation or job['epoch'] != self.flow_epoch:
            raise ValueError('待启动流程已失效。')
        self.require_owner(job['client'])
        state = self.snapshot(job['client'])
        if job['fingerprint'] != fingerprint(state, job['spec']):
            raise ValueError('任务参数已变化，测试未启动。')
        readiness = evaluate_readiness(state, job['spec'])
        if not readiness['canReview']:
            raise ValueError('设备条件已变化：'+'；'.join(item['label'] for item in readiness['blockers'] if not item['scene_only']))
        return state, readiness

    def flow_send(self, job, command):
        while True:
            with self.lock:
                self.assert_start_job(job)
                remaining = QUERY_INTERVAL-(time.monotonic()-self.last_send)
                if remaining <= 0:
                    if command == job['spec']['command']:
                        if not evaluate_readiness(self.snapshot(job['client']), job['spec'])['canSubmit']:
                            raise ValueError('场景尚未确认，测试未启动。')
                        job['submitted'] = True  # Claim before I/O: never retry an ambiguous write.
                    self.send(job['client'], command, confirmed=True, _flow_id=job['id'])
                    return
            time.sleep(min(.03, remaining))

    def flow_wait(self, job, predicate, message):
        deadline = time.monotonic()+2.0
        while time.monotonic() < deadline:
            with self.lock:
                self.assert_start_job(job)
                if predicate():
                    return
            time.sleep(.025)
        raise ValueError(message)

    def run_start_action(self, job):
        try:
            with self.lock:
                state, readiness = self.assert_start_job(job)
                need_scene = not readiness['canSubmit']
                baseline = self.device_meta['sequence']
            if need_scene:
                with self.lock:
                    job.update(stage='scene', message='正在确认本次无障碍场景')
                self.flow_send(job, 'obs none')
                self.flow_wait(job, lambda: self.device_meta.get('scene_ack', {}).get('revision', 0) > baseline,
                               '未收到本次OBS NONE回包，测试未启动。')
                with self.lock:
                    job['scene_confirmed'] = True
                    baseline = self.device_meta['sequence']
                self.flow_send(job, 'route2 status')
                self.flow_wait(job, lambda: self.device_meta.get('route2', {}).get('revision', 0) > baseline and
                               bool(self.route2.state and self.route2.state.get('scene_clear')),
                               '场景已确认，但未读到最新路线场景状态；测试未启动。')
            with self.lock:
                self.assert_start_job(job)
                job.update(stage='submitting', message='正在提交本次启动')
            self.flow_send(job, job['spec']['command'])
            with self.lock:
                if job['stage'] not in ('complete', 'failed', 'canceled'):
                    job.update(stage='sent', message='启动指令已发送，请核对主控反馈')
        except Exception as error:
            with self.lock:
                if job['stage'] != 'canceled':
                    job.update(stage='uncertain' if job['submitted'] else 'failed',
                               message=('启动结果待核实；不自动重发。' if job['submitted'] else
                                        ('场景已确认，测试未启动。' if job['scene_confirmed'] else '测试未启动。'))+str(error))

    def cancel_start_action(self, client, request):
        with self.lock:
            self.require_owner(client)
            job = self.active_action
            if job and job['id'] == request and job['client'] == client:
                if job['submitted']:
                    self.stop('取消已提交的启动；停止请求已发送。')
                else:
                    job.update(stage='canceled', message='本次启动已取消')
            return self.public_job(job)
