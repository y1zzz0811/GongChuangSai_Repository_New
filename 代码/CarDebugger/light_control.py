"""Manual camera light. No motion/readiness/vision state is mutated here."""
import collections
import copy
import re
import threading
import time
from datetime import datetime

CAPABILITY = 'light-manual-v1'
INTERVAL = .2
ACK_TIMEOUT = 1.5


def parse_light(line):
    fields = line.split()
    if len(fields) != 12 or fields[:2] != ['@light', '1']:
        return None
    if not all(re.fullmatch(r'-?\d{1,10}', x) for x in fields[2:]):
        return None
    rev, sent, on, level, red, green, blue, busy, error, count = map(int, fields[2:])
    if not (0 <= rev <= 0xffffffff and 0 <= sent <= 0xffffffff and
            on in (0, 1) and 1 <= level <= 255 and busy in (0, 1) and
            0 <= error <= 255 and 0 <= count <= 0xffffffff):
        return None
    if not ((red, green, blue) == (-1, -1, -1) or
            all(0 <= c <= 255 for c in (red, green, blue))):
        return None
    delta = (sent - rev) & 0xffffffff
    if delta and delta < 0x80000000:
        return None
    return dict(target_rev=rev, sent_rev=sent, requested_on=bool(on), level=level,
                sent_rgb=[red, green, blue], busy=bool(busy), error=error, tx_count=count)


class LightMixin:
    def init_light(self):
        self.light_events = collections.deque(maxlen=2000)
        self.light_event_seq = 0
        self.light_epoch = 0
        self.light_timer = None
        self.light_last_send = 0
        self.light_queue = collections.OrderedDict()
        self.light_inflight = None
        self.light_sample = None
        self.light_error = ''
        self.light_desired = {}
        self.light_request_seq = 0
        self.demo_light = dict(requested_on=False, level=32, target_rev=1, tx_count=1)

    def cancel_light_requests(self):
        self.light_epoch += 1
        if self.light_timer:
            self.light_timer.cancel()
        self.light_timer = None
        self.light_queue.clear()
        self.light_inflight = None
        self.light_desired = {}

    def reset_light(self):
        self.cancel_light_requests()
        self.light_sample = None
        self.light_error = ''
        self.light_last_send = 0
        self.capabilities.discard(CAPABILITY)

    def light_event(self, action, **extra):
        self.light_event_seq += 1
        now = time.time()
        # UTC+08 fixed offset fallback avoids depending on a Windows tzdata install.
        from datetime import timezone, timedelta
        local = datetime.fromtimestamp(now, timezone(timedelta(hours=8)))
        context = self.route2.snapshot()
        decision = context.get('decision')
        single = context.get('single')
        run = context.get('state')
        self.light_events.append(dict(
            id=self.light_event_seq, run_id=f'{self.generation}:{self.light_epoch}',
            wall_time=local.isoformat(timespec='milliseconds'), monotonic_time=time.monotonic(),
            connection_generation=self.generation, mode=self.mode, action=action,
            light=copy.deepcopy(self.light_sample),
            route=context.get('route_id') if run and (run.get('active') or run.get('pending') or run.get('mission')) else None,
            phase=copy.deepcopy(decision),
            operation=run.get('operation') if run else None,
            phase_matches_operation=bool(run and decision and decision.get('operation')==run.get('operation')),
            single_kind=single.get('kind') if single else None,
            context_age_ms=round((now-run['at'])*1000) if run and 'at' in run else None,
            context_fresh=bool(run and 0 <= now-run.get('at', 0) <= 2.5),
            frame_id=self.vision.get('frame_id') if self.vision else None, **extra))

    def receive_light(self, line, stamp):
        if line == 'light capabilities=manual-v1':
            self.capabilities.add(CAPABILITY)
            return True
        if line.startswith('LIGHT ERROR:'):
            self.light_error = line
            self.light_event('device_error', detail=line)
            self.light_queue.clear()
            self.light_inflight = None
            return True
        if not line.startswith('@light '):
            return False
        data = parse_light(line)
        if data is None:
            return True  # invalid telemetry cannot become a device state
        previous = self.light_sample
        if previous:
            # Both revision fields are wrapping uint32 counters within this boot.
            for key in ('target_rev', 'sent_rev', 'tx_count'):
                delta = (data[key] - previous[key]) & 0xffffffff
                if delta >= 0x80000000:
                    return True
        self.capabilities.add(CAPABILITY)
        self.light_sample = dict(data, at=stamp)
        changed = not previous or any(data[k] != previous[k] for k in data)
        if changed:
            self.light_event('device_status', source='device', raw=line)
        pending = self.light_inflight
        newer_frame = pending and (pending.get('baseline_tx') is None or
            0 < ((data['tx_count'] - pending['baseline_tx']) & 0xffffffff) < 0x80000000)
        if pending and not data['busy'] and (data['error'] or (newer_frame and
                data[pending['field']] == pending['value'] and
                data['sent_rev'] == data['target_rev'])):
            self.light_inflight = None
            self.light_error = f"灯模块错误 {data['error']}" if data['error'] else ''
            self.light_event('failed' if data['error'] else 'frame_sent', request_id=pending['id'])
        return True

    def light_snapshot(self):
        return dict(supported=CAPABILITY in self.capabilities, sample=copy.deepcopy(self.light_sample),
                    epoch=self.light_epoch, request_seq=self.light_request_seq,
                    desired=dict(self.light_desired), error=self.light_error,
                    pending=bool(self.light_queue or self.light_inflight),
                    history_count=len(self.light_events))

    def queue_light(self, client, command):
        """Caller already holds bridge.lock and checked the controlling client."""
        if not self.connected:
            raise ValueError('尚未连接设备。')
        if command != 'light status' and CAPABILITY not in self.capabilities:
            raise ValueError('主控尚未回报补光能力，请读取补光状态或更新固件。')
        field = 'status' if command == 'light status' else 'level' if command.startswith('light level ') else 'requested_on'
        value = None if field == 'status' else int(command.split()[2]) if field == 'level' else command == 'light on'
        self.light_request_seq += 1
        request = dict(client=client, command=command, field=field, value=value,
                       id=self.light_request_seq, queued_at=time.monotonic())
        self.light_queue.pop(field, None)
        self.light_queue[field] = request
        if field != 'status':
            self.light_desired[field] = value
            self.light_event('requested', source='web', request_id=request['id'],
                             command=command, value=value, previous_value=(self.light_sample or {}).get(field))
        self.light_error = ''
        self._drain_light()

    def _schedule_light(self, delay):
        if self.light_timer:
            return
        epoch = self.light_epoch
        def service():
            with self.lock:
                if epoch != self.light_epoch:
                    return
                self.light_timer = None
                self._drain_light()
        self.light_timer = threading.Timer(max(.005, delay), service)
        self.light_timer.daemon = True
        self.light_timer.start()

    def _drain_light(self):
        now = time.monotonic()
        pending = self.light_inflight
        if pending and now - pending['sent_at'] >= ACK_TIMEOUT:
            self.light_error = '补光发送未确认，请读取设备状态；未继续重放待发设置。'
            self.light_event('unconfirmed', request_id=pending['id'])
            self.light_inflight = None
            self.light_queue.clear()
        if not self.connected:
            self.cancel_light_requests()
            return
        if self.light_inflight:
            # A readback may be requested while a control is awaiting its ACK.
            key = 'status' if 'status' in self.light_queue else None
        else:
            key = next(iter(self.light_queue), None)
        if key is not None:
            remaining = INTERVAL - (now - self.light_last_send)
            if remaining > 0:
                self._schedule_light(remaining)
                return
            request = self.light_queue.pop(key)
            if request['client'] != self.owner or now >= self.deadline:
                self.cancel_light_requests()
                return
            self.light_last_send = now
            if key != 'status':
                self.light_inflight = dict(request, sent_at=now,
                    baseline_tx=self.light_sample['tx_count'] if self.light_sample else None)
            try:
                # Same atomic serial writer; no last_send/readiness/flow mutations.
                self.write(request['command'])
                if key != 'status':
                    self.light_event('bridge_written', request_id=request['id'], command=request['command'])
            except Exception as exc:
                self.light_error = str(exc)
                self.light_inflight = None
                self.light_queue.clear()
                self.light_event('write_failed', detail=str(exc))
        if self.light_queue or self.light_inflight:
            self._schedule_light(INTERVAL)

    def demo_light_command(self, command):
        if command != 'light status':
            field = 'level' if command.startswith('light level ') else 'requested_on'
            value = int(command.split()[2]) if field == 'level' else command == 'light on'
            if self.demo_light[field] != value:
                self.demo_light['target_rev'] = (self.demo_light['target_rev'] + 1) & 0xffffffff
            self.demo_light[field] = value
            self.demo_light['tx_count'] += 1
        state = self.demo_light
        value = state['level'] if state['requested_on'] else 0
        self.receive('light capabilities=manual-v1')
        self.receive(f"@light 1 {state['target_rev']} {state['target_rev']} {int(state['requested_on'])} "
                     f"{state['level']} {value} {value} {value} 0 0 {state['tx_count']}")
