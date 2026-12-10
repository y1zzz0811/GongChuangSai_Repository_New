export const LIVE_MAX_AGE=2, ROUTE_MAX_AGE=2.5;
const resting=['idle','done','fault'];
export const colorNames=['','红色','黄色','蓝色','绿色','黑色','浅蓝色'];
export function actionSpec(command){
  const fields=command.trim().split(/\s+/);
  let action,params={};
  if(/^route start [23]$/.test(command))action='route'+fields[2];
  else if(fields[0]==='route2'&&fields[1]==='single'){
    action=fields[2]==='stackcolor'?'stack':fields[2];params.slot=Number(fields[3]);
    if(action==='raw'||action==='stack')params.color=Number(fields[4]);
    if(action==='ring')params.ring=Number(fields[4]);
  }else return null;
  if(!['ground','raw','ring','stack','route2','route3'].includes(action))return null;
  return {action,params,command,required:[...new Set(['arm_turn','arm_tray_pick','arm_drop','arm_rpm',
    ...({ground:['arm_pick'],raw:['arm_raw'],ring:['arm_rough_place'],stack:['arm_temp']}[action]||[])])]};
}
export function evaluateReadiness(state,spec){
  const now=state.server_time??0, live=state.live,prep=state.prep,run=state.route2?.state,single=state.route2?.single,scene=state.scene;
  const checks=[];
  const check=(key,ok,label,remedy='refresh',scene_only=false)=>checks.push({key,ok:!!ok,label,remedy,scene_only});
  const fresh=(sample,age)=>!!sample&&now-sample.at>=0&&now-sample.at<=age;
  check('connection',state.connected&&state.mode==='serial','连接实车串口','connect');
  check('owner',state.mine,'本设备持有控制权','connect');
  check('live',fresh(live,LIVE_MAX_AGE),'整车状态已更新');
  check('route',fresh(run,ROUTE_MAX_AGE),'路线状态已更新');
  const busy=!live||!resting.includes(live.arm)||!resting.includes(live.chassis)||live.servo_busy||!run||run.active||run.pending||run.mission!==0||state.route?.active||state.route?.pending;
  check('idle',!busy,'整车空闲、任务已重置','arm');
  check('fault',live&&!live.fault,'整车无故障','arm');
  check('reference',fresh(prep,LIVE_MAX_AGE)&&prep.zero==='recorded','主控零点有效，可直接沿用','arm');
  check('armed',live?.armed,'机械臂已解锁','arm');
  check('claw',run?.claw_ready,'S1夹爪参考有效','arm');
  check('tray',live?.pwm?.length===2&&live.pwm[1]>0&&!live.servo_busy,'S2输出已建立且稳定','arm');
  check('scene_known',!!scene,'场景状态已读取');
  check('obstacles',scene&&scene.count===0,'主控未报告障碍','scene');
  check('scene_clear',scene?.valid&&scene.count===0&&run?.scene_clear,'本次作业场景已确认无障碍','scene',true);
  check('unlimited',run?.lateral_unlimited&&run?.forward_unlimited,'主控支持前后与横移不限累计');
  if(['route2','route3','stack'].includes(spec.action))check('color_top',run?.top_color_supported&&(spec.action!=='stack'||fresh(single,ROUTE_MAX_AGE)&&single.top_color_supported),'主控支持按颜色选择物料顶面');
  if(['route2','route3'].includes(spec.action)){
    check('vision_mode',!!state.route2?.vision_mode,'工位和原料视觉模式已读回');
    if(spec.action==='route3'||state.route2?.map_supported)check('nav',!!state.route2?.nav_profile,'读取 A6 设备地图参数');
    else check('home',run?.home===1,'旧固件启停区设为 1','scene');
    check('geometry',run?.geometry_ready,'本路线的动作参数有效','route');
  }else check('single',fresh(single,ROUTE_MAX_AGE)&&single.joint_supported,'视觉单件接口已回报');
  if(['route2','route3','stack'].includes(spec.action))check('stack_depth',run?.stack_mm>0,'第二层下降量有效','route');
  const keys=requiredParameters(state,spec);
  check('config',keys.every(key=>key in (state.route_values||{})&&key in (state.device_meta?.route_values||{})),'本次动作参数已从设备读回');
  const blockers=checks.filter(item=>!item.ok);
  return {checks,blockers,canReview:!blockers.some(item=>!item.scene_only),canSubmit:!blockers.length};
}
function requiredParameters(state,spec){
  if(!['route2','route3'].includes(spec.action))return spec.required;
  return (state.route_parameter_names||spec.required).filter(name=>!state.route2?.map_supported ||
    name.startsWith('arm_') || ['drive_rpm','turn_rpm'].includes(name));
}
export function taskContext(state,spec){
  const keys=requiredParameters(state,spec);
  return JSON.stringify({params:spec.params,generation:state.generation,epoch:state.flow_epoch,
    navigation:spec.action.startsWith('route')?state.route2?.nav_profile?.values:undefined,
    values:Object.fromEntries(keys.map(key=>[key,state.route_values?.[key]])),settings:state.settings,
    cal:Object.fromEntries(Object.entries(state.arm_cal||{}).map(([axis,value])=>[axis,Object.fromEntries(Object.entries(value).filter(([key])=>key!=='at'))])),presets:state.servo_presets?.values,
    visionMode:state.route2?.vision_mode&&[state.route2.vision_mode.vision,state.route2.vision_mode.rawvision]});
}
export function renderPreparation(id,state,spec){
  const container=document.getElementById(id);if(!container)return;
  const result=evaluateReadiness(state,spec),missing=result.blockers;
  const key=result.checks.map(item=>Number(item.ok)).join('')+spec.action;
  if(container.dataset.checks===key)return result;
  container.dataset.checks=key;
  const wasOpen=container.querySelector('details')?.open;
  const list=document.createElement('ul');list.className='readiness-list';
  const row=item=>{
    const li=document.createElement('li'),label=document.createElement('span');
    label.textContent=(item.ok?'✓ ':'○ ')+item.label;li.append(label);li.dataset.tone=item.ok?'good':'pending';
    if(!item.ok){const button=document.createElement('button');button.type='button';
      if(item.remedy==='refresh'){button.dataset.refreshStatus='';button.textContent='读取状态';}
      else if(item.remedy==='connect'){button.dataset.openConnection='';button.textContent='连接 / 控制';}
      else{button.dataset.go=item.remedy==='arm'?'arm':'route2';button.textContent=item.remedy==='arm'?'打开机械臂调试':'打开路线工作室';}
      li.append(button);
    }return li;
  };
  [...missing,...result.checks.filter(item=>item.ok)].forEach(item=>list.append(row(item)));
  const details=document.createElement('details'),summary=document.createElement('summary');
  details.className='route-drawer';details.open=!!wasOpen;
  summary.textContent=missing.length?`出发检查 · ${missing.length} 项待处理 · ${missing[0].label}`:'出发检查 · 设备已就绪';
  details.append(summary,list);
  container.replaceChildren(details);return result;
}
