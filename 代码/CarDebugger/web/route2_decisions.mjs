import {correctionText} from './correction_view.mjs';
const $ = id => document.getElementById(id);
const tasks = [
  ['scan','扫码并锁定任务码'],['raw','原料取料'],['rough','粗加工放齐'],['reload','粗加工取回'],['temp','暂存放料'],
];
const flow = [tasks[0],...tasks.slice(1),...tasks.slice(1),['home','确认回库']];
const stage = {
  go_qr:0,read_qr:0,go_raw:1,load_raw:1,go_rough:2,place_rough:2,
  reload_rough:3,go_temp:4,place_temp:4,go_home:9,
};
const phases = {
  prepare:['准备启动','主控正在处理启动请求。','读取路线状态确认已经进入本轮任务。'],
  trial_ack:['等待试跑确认','核对工位、托盘槽和夹爪空载。','确认后开始单件搬运。'],
  qr:['等待任务码','扫码站已到达，等待本轮有效任务码。','校验并锁定后按第一批颜色顺序取料。'],
  base_shift:['回到离站基准','先消除站内指令偏移。','停稳后请求核对位置和车头。'],
  base_ack:['确认从当前环位离站','等待现场确认车头和运输姿态。','确认后从当前位置进入下一段主路。'],
  drive:['行驶到下一工位','底盘正在执行当前路段。','等待驱动完成反馈。'],
  coarse_pick_check:['取放并行准备','按工位模式处理就绪确认。','就绪后预检将参与的驱动。'],
  coarse_pick_stage:['取放并行预检','参与的驱动正在准备动作。','预检完成后，与托盘切槽同步执行。'],
  coarse_pick_move:['工位动作并行','S2 切槽。取料或空爪观察时 M5 同时转向，换环时底盘同时平移。','参与的动作全部结束并停稳后才继续。'],
  heading:['到站航向检查','主控正在检查到站航向。','航向检查完成后继续当前路线。'],
  home_ack:['确认回库','等待现场确认已停在启停区。','确认通过后结束本轮并保留统计。'],
  align:['移动到粗定位点','当前物料已分配到托盘槽或圆环。','底盘停稳后切换指定托盘槽。'],
  first_item_check:['原料站取料前复核','主控读取 M5 和 M6 编码器。','确认 M5 在零位、M6 在工作顶点后，才切换托盘槽。'],
  wait_raw:['等待原料视觉','等待当前颜色进入抓取窗口。','收到合格观测后继续取料。'],
  tray:['等待托盘稳定','S2 正在切槽或等待稳定。','托盘稳定后准备本件取放。'],
  work:['执行取放步骤','主控按动作表执行，等待电机和舵机反馈。','动作完成后核对运输姿态及物料结果。'],
  return_check:['复核运输姿态','读取 M5 和 M6 编码器。','通过后请求确认本件实际转移结果。'],
  item_ack:['确认转移结果','等待现场核对物料位置、稳定性和空爪。','确认后更新占用与抓放计数，再派发下一件。'],
  observe_turn:['切换空爪观察姿态','机械臂正在准备观察目标。','停稳后请求指定环位的圆环或顶面。'],
  observe:['准备空爪复拍','等待观察姿态或微调稳定。','停稳后请求新观测。'],
  wait_ring:['等待空爪观测','主控等待匹配编号和目标类型的有效观测。','按前向、左向偏差决定继续或微调。'],
  shift_turn:['横移前收臂','先恢复运输姿态。','通过姿态校验后才横移。'],
  shift_move:['等待横移条件','主控核对运输姿态和无障碍场景。','横移后恢复观察姿态并复拍。'],
  restore_turn:['转回托盘侧','空爪对准已通过。','取料后应用保存的补偿放置。'],
  held_observe:['准备持料复测','夹持物料，等待观察姿态稳定。','停稳后重新观测同一目标。'],
  held_ring:['等待持料观测','放料前核对圆环或下层顶面的最新偏差。','双轴通过后允许下放。'],
  pickup_observe:['停稳后复拍','等待横移与伸缩结束。','从新画面测量本次目标。'],
  pickup_result:['等待单件定位','主控等待当前请求的视觉偏差。','合格后继续取放，超差时按偏差规划修正。'],
  pickup_rail:['执行单件修正','底盘完成横移后，M7 到达本次补偿目标。','停稳后再次拍摄。'],
  correction_wait:['执行本组视觉修正','底盘先前后、再横移；横移与M7可并行，分别核对到位。','整组完成后立即请求新帧。'],
};
export const armStepText = {
  face_station:'转向工位', open_claw:'张开夹爪', lower_pick:'下降取料', grip:'夹取',
  lift_pick:'取料后抬升', face_tray:'转回托盘', lower_place:'下降放料',
  release:'释放物料', lift_place:'放料后抬升', rail_apply:'M7 工位补偿', rail_restore:'M7 恢复名义位置',
};
export const armWaitText = {
  position:'等待位置进入容差', stabilizing:'正在连续确认到位', driver_arrival:'等待驱动到位',
  top_clearance:'等待确认M6顶部净空', start_reference:'等待起始位置回到参考范围',
};
const choiceText = {
  timeout:'观测超时，结束本轮', release:'持料复测通过，继续放料', aligned:'空爪观测通过，转回托盘取料',
  pickup:'物料顶面对准，继续抓取',
  held:'持料复测超差，拦截放料', retries:'微调次数用尽', rail_extended:'导轨未归位，禁止横移',
  minimum_shift:'横向修正小于底盘 10 mm 下限', shift_budget:'横移超出工位额度',
  station_edge:'横移会超出工位粗定位边界', shift:'准备底盘横移后复拍',
  foreaft:'先完成底盘前后补位，再执行本组横移与M7计划', rail:'M7 微调后复拍',
  parallel:'底盘横移与M7并行精调，统一复拍',
  rail_blocked:'M7 超出额度或轴动作未通过校验',
};
const colors=['','红','黄','蓝','绿','黑','浅蓝'];

export function taskRows(code) {
  if (!/^[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}$/.test(code||'')) return [];
  const [first,rough1,second,rough2]=code.split('+');
  if (new Set(first).size!==3 || [...second].sort().join('')!==[...first].sort().join('') ||
      new Set(rough1).size!==3 || new Set(rough2).size!==3) return [];
  return [first,second].flatMap((batch,index)=>[...batch].map((color,item)=>[
    `${index+1} / ${item+1}`,colors[Number(color)],item+1,
    (index?rough2:rough1)[item],`${rough1[first.indexOf(color)]} 号 · 第 ${index+1} 层`,
  ]));
}

export function initRoute2Decisions() {
  let example=false, previous='', snapshot={}, connected=false;
  const nodes=flow.map(([,label],index)=>{
    const node=document.createElement('span');
    node.textContent=index>0&&index<9?`${index<5?'一批':'二批'} · ${label}`:label;
    $('decisionFlow').append(node);
    return node;
  });
  const sample={operation:'place_temp',phase:'work',batch:2,item:2,color:5,ring:2,layer:2,step:5,arm_step:'lower_place'};
  $('decisionExample').onclick=()=>{example=!example;previous='';render();};
  function render() {
    const run=snapshot.state;
    const liveRun=connected&&(run?.active||run?.pending);
    if(liveRun) example=false;
    $('decisionExample').disabled=!!liveRun;
    $('decisionExample').textContent=example?'退出示例':'查看示例';
    const decision=example?sample:snapshot.decision;
    const code=example?'156+123+516+231':run?.code;
    const trace=example?[{choice:'shift',mm:12,ring:{ring:2,forward_mm:1,left_mm:-12}},{...sample}]:snapshot.trace||[];
    const signature=JSON.stringify([example,connected,decision,code,trace,run?.mission,run?.pending,run?.active,snapshot.prompt?.kind,snapshot.arm_wait,snapshot.arm_fault,snapshot.named_steps,snapshot.firmware,snapshot.mode,snapshot.serialConnected]);
    if(signature===previous)return;
    previous=signature;
    const base=stage[decision?.operation??run?.operation];
    const completed=run?.mission===2&&!example;
    const index=completed?10:base>0&&base<5&&decision?.batch===2?base+4:base;
    nodes.forEach((node,i)=>{
      node.dataset.status=index==null?'':i<index?'complete':i===index?'current':'';
      if(i===index)node.setAttribute('aria-current','step');else node.removeAttribute('aria-current');
    });
    const active=example||connected&&(run?.active||run?.pending||decision?.phase==='prepare');
    const detail=active?phases[decision?.phase]:null;
    const target=detail&&decision.color?` · 第 ${decision.batch} 批第 ${decision.item} 件 · ${colors[decision.color]}${decision.ring?` · ${decision.ring} 号环`:''}`:'';
    const board=snapshot.firmware?('主控 '+snapshot.firmware+' · '):'';
    $('decisionSource').textContent=example?'离线示例 · 第二批码垛下降':
      snapshot.mode==='demo'?'演示模式 · 查看示例可预览机械臂动作名称':
      !connected?board+(snapshot.serialConnected?'等待实时回报，可点击「读取路线状态」':'等待调试串口连接'):
      snapshot.named_steps?board+'路线 2 运行到取放步骤时显示动作名称':
      board+(decision?.phase==='work'?'只收到步骤编号，请核对板上是否已更新到 C6.25 或更高':'启用实车路线 2 后，等待主控回报具名动作');
    $('decisionNow').textContent=detail?detail[0]+target:run?.mission===2?'本轮已完成':run?.mission===4?'本轮已故障停止':run?.mission===3?'本轮已停止':connected&&run?.active?'等待细分决策回报':'等待路线 2';
    const prompt=snapshot.prompt;
    const wait=example?null:snapshot.arm_wait;
    const fault=example?null:snapshot.arm_fault;
    const armStep=armStepText[decision?.arm_step];
    $('decisionWhy').textContent=active&&prompt?.kind==='ready'?'等待现场确认目标及取放条件。':
      active&&wait?('M'+wait.axis+' · '+armWaitText[wait.reason]):
      fault?.text&&run?.mission===4?fault.text+(fault.wait?(' · M'+fault.wait.axis+' '+armWaitText[fault.wait.reason]):''):
      (detail?.[1]||'')+(decision?.step&&active&&decision.phase==='work'?` 已下发本件第 ${decision.step} 步。`:'');
    if(active&&detail&&armStep) $('decisionNow').textContent=armStep+target;
    $('decisionNext').textContent=active&&prompt?.kind==='ready'?'确认后进入取放或视觉定位。':detail?.[2]||'';
    $('routeCorrection').textContent=correctionText(connected?snapshot.correction:null);
    const table=$('decisionPlan');
    table.replaceChildren(...taskRows(code).map(row=>{
      const tr=document.createElement('tr');
      for(const value of row){const td=document.createElement('td');td.textContent=value;tr.append(td);}
      return tr;
    }));
    $('decisionTrace').replaceChildren(...[...trace].reverse().map(event=>{
      const li=document.createElement('li');
      const ring=event.ring&&typeof event.ring==='object'?event.ring:null;
      const time=event.at?new Date(event.at*1000).toLocaleTimeString('zh-CN',{hour12:false})+' · ':'';
      const title=event.correction?correctionText(event.correction):event.choice?choiceText[event.choice]:event.ack?`现场确认 #${event.id} · ${event.ack==='ok'?'通过':'不通过'}`:
        event.arm_fault?event.arm_fault:event.stop?`停止 · ${event.stop}`:armStepText[event.arm_step]||phases[event.phase]?.[0]||'结束当前决策';
      li.textContent=time+title+(event.mm!=null?` · ${event.mm>0?'+':''}${event.mm} mm`:'')+
        (ring?` · ${ring.ring} 号位${ring.target==='top'?'顶面':'圆环'}，前 ${ring.forward_mm.toFixed(2)} / 左 ${ring.left_mm.toFixed(2)} mm`:'');
      return li;
    }));
  }
  return (data,online)=>{snapshot=data;connected=online;render();};
}
