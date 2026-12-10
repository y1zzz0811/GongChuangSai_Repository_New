const $ = id => document.getElementById(id);
const groups = {1:'C 原料区',2:'D 粗加工区',3:'E 暂存区'};
const resting = ['idle','done','fault'];
const fresh = (state, sample) => sample && (state.mode==='demo' || state.server_time-sample.at<=2);
const setText = (id,value) => { const node=$(id); if(node.textContent!==value) node.textContent=value; };

export function renderRouteControls(state, transport = true) {
  const route=state.route, connected=transport&&state.connected;
  const live=connected&&fresh(state,state.live)?state.live:null;
  const prep=connected&&fresh(state,state.prep)?state.prep:null;
  const link=connected&&(!state.live||live);
  const armed=link?live?.armed??state.safety?.armed?.value:undefined;
  const fault=link?live?.fault??state.safety?.fault?.value:undefined;
  const servo=link&&!live?state.observed.servo?.text.match(/S1=(\d+) us S2=(\d+) us busy=([01])/):null;
  const pwm=live?.pwm||servo?.slice(1,3).map(Number);
  const ramp=live?.servo_busy||servo?.[3]==='1';
  const zero=prep?.zero??(link&&!state.prep&&state.zero_recorded?'recorded':undefined);
  const ready=zero==='recorded';
  const checks=[
    ['prepZero',zero==='recorded',({recorded:'已记录',sampling:'采样中',unset:'未记录'})[zero]],
    ['prepPose',ready,zero==='recorded'?'路线里程校验已关闭':undefined],
    ['prepServo',pwm?.[0]>0&&!ramp,pwm?(ramp?'渐变中':pwm[0]?`${pwm[0]} µs 已输出`:'未输出'):undefined],
    ['prepArmed',armed===true,armed===undefined?undefined:armed?'已解锁':'未解锁'],
  ];
  for(const [id,ok,label] of checks){
    setText(id,label||'待确认');
    $(id).dataset.tone=ok?'good':label?'pending':'unknown';
  }
  setText('prepSummary',state.mode==='demo'&&connected?`模拟 · ${checks.filter(row=>row[1]).length}/4 已确认`
    :link?`${checks.filter(row=>row[1]).length}/4 已确认`:connected?'设备回报过期':'等待设备回包');
  setText('prepTray',pwm?`S2 托盘 ${pwm[1]?pwm[1]+' µs 当前输出':'未输出'} · 实际槽位请现场核对。`:'S2 托盘输出待确认。');
  const canSend=link&&state.mine;
  const motionBusy=live&&(!resting.includes(live.arm)||!resting.includes(live.chassis)||live.servo_busy);
  const route2=state.route2?.state;
  const busy=route?.active||route?.pending||motionBusy||route2?.active||route2?.pending||route2?.mission===1;
  const startBlock=!link?'连接设备并等待状态回报。':!state.mine?'取到控制权后可操作。':fault?'请先排除并清除故障。'
    :route?.active?'路线运行中。':busy?'等待当前动作结束。':armed===false?'请先解锁机械臂。'
    :pwm?.[0]===0?'请先建立 S1 夹爪参考。':zero==='unset'?'请先记录机械臂零点。':'';
  $('startRoute').disabled=!!startBlock;
  $('nextRoute').disabled=!(canSend&&!fault&&route?.active&&route.phase==='wait-operator');
  setText('routeControlHint',!$('nextRoute').disabled?'摆好原料、人员撤离后，点「摆料完成」。'
    :startBlock||'核对现场条件后可启动。');
  for(const button of document.querySelectorAll('[data-prep-action]')) button.disabled=!canSend||!!busy||!!fault;
  $('checkStartPose').disabled||=!prep||zero!=='recorded';
  if($('referenceReuse'))$('referenceReuse').textContent=zero==='recorded'?'主控参考有效，本次沿用；路线不校验起点与编码器里程，姿态由现场核对。':'主控参考无效，请按实际姿态重新记录。';
  $('readPrepStatus').disabled=!canSend;
}

function actionName(action) {
  if(action.claw) return action.claw===2?'S1 闭爪':'S1 张爪';
  if(action.axis===1) return action.negative?'M6 下降':'M6 回顶部';
  if(action.axis===0) return action.negative?'M5 转回托盘':'M5 转向工位';
  return action.negative?'M7 缩回':'M7 伸出';
}

function actionTarget(action) {
  if(action.claw) return action.claw===2?'闭合输出':'张开输出';
  if(action.axis===1) return `${action.negative?action.amount:0} mm（自顶部）`;
  if(action.axis===0) return `${action.negative?0:action.amount}°`;
  return `${action.amount} mm（相对行程）`;
}

export function renderRouteAction({state, route, entry, preview, offline, now}) {
  const work=preview?null:route.work;
  const entries=route.timeline.entries;
  const activeEntry=work?entries.find(e=>e.group===work.group&&e.work_step===work.step):entry;
  const action=work?.action||(activeEntry?.kind==='arm'?activeEntry.action:null);
  const sample=state.lift;
  const sameWork=!preview&&work&&sample?.group===work.group&&sample?.step===work.step&&sample.at>=work.at;
  const stopped=!preview&&['interrupted','model-mismatch','manual-motion'].includes(route.phase);
  const current=route.plan[route.step-1];
  const waiting=route.phase==='wait-operator'||route.phase==='wait-qr';
  const live=state.live;
  const physicalPhase=!preview&&!offline&&live?.group===work?.group&&live?.work===work?.step?live?.arm:null;
  const station=groups[work?.group||activeEntry?.group];
  const title=action?`${station} · ${actionName(action)}`:preview?entry.description
    :route.phase==='wait-operator'?'C 原料区 · 等待摆料':route.phase==='wait-qr'?'B 扫码区 · 等待任务码'
    :route.phase==='done'?'路线已完成':route.phase==='rejected'?'启动未被接受'
    :stopped?'路线已停止':route.active&&current?current.description:'等待路线启动';
  const nextWork=action&&entries.find(e=>e.group===(work?.group||activeEntry.group)&&e.work_step===(work?.step||activeEntry.work_step)+1);
  const nextRoute=route.plan[preview?entry.step:route.step];
  const next=stopped||offline&&!preview||route.phase==='done'&&!preview?'—':nextWork?actionName(nextWork.action)
    :!preview&&route.phase==='wait-operator'?'原料区取料装盘':(route.active||preview)&&nextRoute?nextRoute.description:'—';
  const isFresh=sameWork&&!offline&&!stopped&&(state.mode==='demo'||now-sample.at<=2);
  let reason=preview?'按路线计划推演。':offline?'设备回报中断，显示最后一次已收到的数据。'
    :stopped?'执行已中断，请核对整车状态。':waiting?(route.phase==='wait-operator'?'等待操作员确认摆料完成。':'等待有效任务码。')
    :route.pending?'等待固件校验起始条件。':route.phase==='rejected'?'请核对出发检查和固件回报。':'';
  if(!reason&&action){
    if(physicalPhase==='check-lift') reason='回转前复核 M6 顶部位置。';
    else if(work?.axis_done||isFresh&&sample.verified&&!sample.top_check) reason='驱动已报告完成，等待推进；编码器仅供显示。';
    else if(action.claw) reason='等待 S1 输出达到目标脉宽。';
    else if(physicalPhase&&physicalPhase!=='moving'&&physicalPhase!=='idle') reason='固件正在准备本步动作。';
    else if(isFresh&&sample.top_check) reason=sample.verified?'M6 顶部已复核，可执行回转。':'M6 顶部校验未通过。';
    else if(isFresh&&sample.flags&2) reason='驱动已报告完成，等待完成状态稳定。';
    else reason='等待驱动报告完成。';
  }
  if(stopped&&sameWork&&sample.top_check&&!sample.verified) reason='M6 未通过顶部复核，回转已被拦截。';
  const fault=state.observed?.fault;
  if(stopped&&fault?.at>=route.last_at&&fault.text.includes('M6 return to recorded top not verified'))
    reason='M6 未能在时限内确认回到顶部，路线已停止。';
  setText('routeActionSource',preview?'离线推演':state.mode==='demo'?'模拟回包':offline?'回报中断':route.active||stopped?'设备步骤':'等待设备');
  setText('routeActionTitle',title);
  setText('routeActionReason',reason);
  setText('routeActionTarget',action?actionTarget(action)+(work&&!work.action?' · 名义值':''):'—');
  setText('routeActionPosition',sameWork?`${sample.position_mm.toFixed(2)} mm${isFresh?'':' · 上次采样'}`
    :!preview&&action?.axis===1?(state.prep?'等待采样':'—（需 C6.20）'):'—');
  const flags=sameWork?sample.flags:null;
  const arrival=flags===null?'—':`${flags&2?'已置位':'未置位'} · 0x${flags.toString(16).padStart(2,'0').toUpperCase()}${isFresh?'':' · 上次'}`;
  setText('routeActionArrival',arrival);
  setText('routeActionNext',next);
}
