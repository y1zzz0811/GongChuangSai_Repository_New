"""Preserve non-vision deadlines; A2 explicitly removes vision/QR expiry."""
from pathlib import Path
import re

project=Path(__file__).resolve().parents[1]
baseline=project.parents[2]/'工创赛/回退备份/C6_59_串行稳定流程_20261129/F407_Competition'
checked=0
removed={'RING_TIMEOUT_MS','TOP_TIMEOUT_MS','RAW_TIMEOUT_MS','ROUTE1_QR_TIMEOUT_MS'}
for name in ['Core/Src/route2.c','Core/Src/qr_bridge.c','Core/Src/mission.c',
             'Core/Inc/arm_config.h','Core/Inc/chassis_config.h','Core/Inc/route1_config.h']:
    old=(baseline/name).read_text(encoding='utf-8'); current=(project/name).read_text(encoding='utf-8')
    timing=lambda text:dict(re.findall(r'^#define\s+(\w+_MS)\s+([^\r\n/]+)',text,re.M))
    before=timing(old); after=timing(current)
    for key,value in before.items():
        if key in removed:
            assert key not in after,key
            continue
        assert after.get(key,'').strip()==value.strip(),(name,key,value,after.get(key))
        checked+=1
qr=(project/'Core/Src/qr_bridge.c').read_text(encoding='utf-8')
assert all(name not in qr for name in ['VisionMaxAge','ring_received_at','ring_age','App_ParseU32(fields[3]',
                                      'VisionTimeout','requested_at','VisionReject("late")'])
assert 'timeout=OFF' in qr
mission=(project/'Core/Src/mission.c').read_text(encoding='utf-8')
assert 'now-budget_started>=total_limit' in mission
assert 'now-step_started>=(request_limit?request_limit:((request.op==LOAD_RAW)?23000U:14000U))' in mission
assert '!ports.ready || ports.ready()!=SERVICE_ALL' in mission
assert 'budget_started+=delta;' in mission and 'step_started+=delta;' in mission
motor=(project/'Core/Src/motor_bench.c').read_text(encoding='utf-8')
assert 'move->phase!=WAIT_QR && Due(now,move->deadline)' in motor
for name in ['Core/Src/arm_bench.c','Core/Src/motor_bench.c']:
    expressions=lambda text:[re.sub(r'\s+','',line) for line in text.splitlines()
                             if re.search(r'(?:motion|route)\.(?:deadline|check_until)\s*=',line)
                             and 'ROUTE1_QR_TIMEOUT_MS' not in line
                             and 'motion.deadline=motion.check_until+ARM_REPLY_TIMEOUT_MS' not in line]
    before=expressions((baseline/name).read_text(encoding='utf-8'))
    after=expressions((project/name).read_text(encoding='utf-8'))
    if name.endswith('arm_bench.c'):
        # A4 removes the zero-depth recorded-top check and its local recheck
        # window. Preserve the actual motion watchdog formula unchanged.
        target='motion.check_until=now+ARM_ROUTE_RECHECK_MS;'
        index=len(before)-1-before[::-1].index(target)
        before.pop(index)
    assert before==after,name
print(f'PASS {checked} non-vision timeout constants and motor deadlines preserved; vision/QR deadlines removed')
