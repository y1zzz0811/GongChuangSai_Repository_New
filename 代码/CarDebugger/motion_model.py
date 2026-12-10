"""Command-space animation model; all generated motion is explicitly predicted."""
import copy
import math

DEFAULT_SETTINGS=dict(linear_rpm=250,turn_rpm=250,arm_rpm={'5':50,'6':250,'7':150},
                      wheel_mm=80,length_mm=190,width_mm=215,s1_speed=180,s2_speed=180,
                      claw_open=500,claw_close=800)
DEFAULT_CAL={'5':dict(pulses=3200,travel=360),'6':dict(pulses=3200,travel=73),'7':dict(pulses=3200,travel=62.830)}
ROUTE_ARM_START=dict(rotate=0,down=0,rail=65,claw=1)


def work_groups(v):
    turn=lambda negative:dict(axis=0,negative=negative,amount=v['arm_turn'],claw=0)
    rough_place='arm_rough_place' if 'arm_rough_place' in v else 'arm_pick'
    lift=lambda negative,key:dict(axis=1,negative=negative,amount=v[key],claw=0)
    claw=lambda closed:dict(axis=255,negative=0,amount=0,claw=2 if closed else 1)
    grab=lambda key:[lift(1,key),claw(True),lift(0,key)]
    place=lambda key:[lift(1,key),claw(False),lift(0,key)]
    return {1:[turn(0),claw(False),*grab('arm_raw'),turn(1),*place('arm_drop')],
            2:[*grab('arm_tray_pick'),turn(0),*place(rough_place),*grab('arm_pick'),turn(1),*place('arm_drop')],
            3:[*grab('arm_tray_pick'),turn(0),*place('arm_temp'),turn(1)]}


def work_duration(action,settings,cal,route_rpm,arm):
    if action['claw']:
        pulse=settings['claw_close'] if action['claw']==2 else settings['claw_open']
        return max(.2,abs(pulse-arm['claw_us'])*270/(max(1,settings['s1_speed'])*2000))
    if not action['amount']:
        return .2
    axis=str(action['axis']+5)
    p=cal.get(axis,DEFAULT_CAL[axis]);rpm=route_rpm or settings['arm_rpm'][axis]
    return max(.1,action['amount']*p['pulses']/p['travel']*60/(max(1,rpm)*3200))


def apply_work(arm,action):
    result=dict(arm)
    if action['claw']:
        result['claw']=action['claw']
    elif action['axis']==0:
        result['rotate']+=action['amount']*(-1 if action['negative'] else 1)
    elif action['axis']==1:
        result['down']+=action['amount']*(1 if action['negative'] else -1)
    elif action['axis']==2:
        result['rail']+=action['amount']*(-1 if action['negative'] else 1)
    return result


def build_timeline(plan,values,settings=None,cal=None):
    s=copy.deepcopy(settings or DEFAULT_SETTINGS);cal=cal or DEFAULT_CAL
    arm=dict(ROUTE_ARM_START,claw_us=s['claw_open'])
    entries=[];at=0
    def add(step,kind,duration,start_arm,end_arm,**extra):
        nonlocal at
        entries.append(dict(step=step['index'],kind=kind,at=at,duration=duration,start=step['start'],end=step['end'],
                            arm_start=dict(start_arm),arm_end=dict(end_arm),description=step['description'],**extra))
        at+=duration
    for step in plan:
        if step['param']:
            turn=step['action'].startswith('turn-');rpm=values['turn_rpm' if turn else 'drive_rpm'] or s['turn_rpm' if turn else 'linear_rpm']
            speed=rpm*math.pi*s['wheel_mm']/60
            angular=rpm*s['wheel_mm']*6/(s['length_mm']+s['width_mm'])
            add(step,'rotation' if turn else 'translation',step['value']/(angular if turn else speed),arm,arm,
                rpm=rpm,speed_mm_s=0 if turn else speed,turn_deg_s=angular if turn else 0,
                heading_delta=step['value']*(1 if step['action']=='turn-right' else -1) if turn else 0)
        else:
            add(step,'wait',2 if step['action'] in ('scan','raw') else .3,arm,arm,rpm=0,speed_mm_s=0,turn_deg_s=0)
            group={'raw':1,'rough':2,'temp':3}.get(step['action'])
            for index,action in enumerate(work_groups(values).get(group,[])):
                end=apply_work(arm,action)
                end['claw_us']=s['claw_close'] if end['claw']==2 else s['claw_open']
                add(step,'arm',work_duration(action,s,cal,values['arm_rpm'],arm),arm,end,group=group,work_step=index+1,
                    action=action,rpm=values['arm_rpm'] or (s['arm_rpm'].get(str(action['axis']+5),0)),speed_mm_s=0,turn_deg_s=0)
                arm=end
    return dict(entries=entries,duration=at,settings=s)
