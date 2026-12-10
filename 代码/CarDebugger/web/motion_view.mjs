import {clamp,blendArm,feedbackProgress,sampleEntry,sampleTimeline,timeForStep} from './animation.mjs';
import {renderRouteAction} from './route_controls.mjs';
export function createMapController({makeDrawing,table,headingName,phaseNames,stations}){
  const $=s=>document.querySelector(s),mode=$('#mapMode'),slider=$('#mapStep'),play=$('#mapPlay');
  let state={},seconds=0,playing=false,lastFrame=performance.now(),receivedAt=lastFrame,transport=true,selected='A',planSignature='',timelineSignature='',lastLive=null;
  const drawing=makeDrawing($('#routeMap'),key=>{selected=key;details();});
  const diagram=armDiagram($('#armLiveDiagram'));
  function details(){const holder=$('#stationDetails');holder.replaceChildren();const h=document.createElement('h3'),p=document.createElement('p');h.textContent=selected+' / '+stations[selected].name;p.textContent=stations[selected].detail;holder.append(h,p);}
  function stopPlay(){playing=false;play.textContent='播放离线推演';}
  function followLive(){stopPlay();mode.value='live';}
  mode.onchange=()=>{stopPlay();render();};
  slider.oninput=()=>{mode.value='preview';stopPlay();const t=(state.route?.preview||state.route)?.timeline;if(t)seconds=timeForStep(t,Number(slider.value));render();};
  play.onclick=()=>{if(playing){stopPlay();return;}const t=(state.route?.preview||state.route)?.timeline;if(!t)return;mode.value='preview';if(seconds>=t.duration)seconds=0;playing=true;play.textContent='暂停推演';lastFrame=performance.now();render();};
  $('#mapReset').onclick=()=>{stopPlay();mode.value='preview';seconds=0;render();};
  $('#showRulesMap').onclick=()=>$('#rulesMapDialog').showModal();
  document.addEventListener('visibilitychange',()=>{if(document.hidden)stopPlay();});
  function liveSample(r,now){
    const arm=r.arm||{rotate:0,down:0,rail:0,claw:1},base={position:r.position,arm,entry:null,rpm:0,speed_mm_s:0,turn_deg_s:0,progress:0};
    if(['interrupted','manual-motion','model-mismatch'].includes(r.phase)&&lastLive)return {...lastLive,speed_mm_s:0,turn_deg_s:0,frozen:true};
    if(r.active&&r.phase==='moving'&&r.step>0){
      const entry=r.timeline.entries.find(e=>e.step===r.step&&['translation','rotation'].includes(e.kind));
      if(entry){
        const rpm=r.rpm||entry.rpm,ratio=rpm/entry.rpm,duration=entry.duration/ratio;
        const m=state.motion,measured=m?.step===r.step&&m.at>=r.motion_at&&m.progress_permille!=null;
        const average=measured?m.wheel_rpm_milli.reduce((a,b)=>a+b,0)/4000:0;
        const t=measured?feedbackProgress(m.progress_permille,now-m.at,average/rpm/duration)
          :state.live?0:clamp((now-r.motion_at)/duration,0,.98);
        return {...sampleEntry({...entry,arm_start:arm,arm_end:arm,rpm,speed_mm_s:entry.speed_mm_s*ratio,turn_deg_s:entry.turn_deg_s*ratio},t),measured};
      }
    }
    if(r.active&&r.work){
      const work=r.work,entry=r.timeline.entries.find(e=>e.kind==='arm'&&e.group===work.group&&e.work_step===work.step);
      if(entry){
        const action=work.action||entry.action,start=work.start||entry.arm_start,end=work.end||entry.arm_end;
        const axis=action.axis,m=state.axes,p=action.claw||!m||m.at<work.at?null:m.progress_permille[axis];
        const pwm=action.claw&&state.live?.pwm[0],{claw_open,claw_close}=r.timeline.settings;
        const t=work.axis_done?1:p!=null?feedbackProgress(p,now-m.at,(m.rpm_milli[axis]/1000)/(work.rpm||entry.rpm)/entry.duration)
          :pwm?clamp((pwm-claw_open)/(claw_close-claw_open)):state.live?0:clamp((now-work.at)/entry.duration,0,.98);
        const drawn=pwm?{...arm,claw:1+t}:blendArm(start,end,t);
        return {...base,arm:drawn,entry,progress:pwm&&action.claw===1?1-t:t,axisMeasured:p!=null,pwm:!!pwm};
      }
    }
    return base;
  }
  function render(){
    const r=state.route;if(!r?.timeline?.entries?.length)return;
    const preview=mode.value==='preview',model=preview?(r.preview||r):r,timeline=model.timeline;
    const total=model.plan.length;
    slider.max=total;
    slider.disabled=!preview;
    const now=(state.server_time||Date.now()/1000)+(performance.now()-receivedAt)/1000;
    const offline=!transport||performance.now()-receivedAt>3500||!!(state.live&&now-state.live.at>2);
    let sample=preview?sampleTimeline(timeline,seconds):offline&&lastLive?{...lastLive,frozen:true}:liveSample(r,now);
    if(!preview&&!offline&&r.position_valid&&!sample.frozen)lastLive=sample;
    let completed=preview?Math.floor(stepProgress(timeline,sample.entry,seconds)):r.completed;
    let position=sample.position,arm=sample.arm,valid=preview||r.position_valid,stale=offline;
    let source=preview?'离线连续推演':sample.measured?'编码器行程推算':r.position_valid?(state.live?'路线步骤参考':'按指令连续推算'):'起点参考 · 无定位数据';
    let phase=preview?sample.entry.description:phaseNames[r.phase]||r.phase;
    let quality=preview?'按轮径、RPM、机械臂换算及舵机调速模拟时长。':r.note+' 地图坐标和车头以赛场起点及路线为参考，打滑会引入偏差。';
    const pose=state.pose,age=pose?now-pose.at:Infinity;
    if(!preview&&pose&&state.connected&&transport&&age<=3){position={x:pose.x_mm,y:pose.y_mm,heading:pose.heading_deg};source=({'vision':'视觉位姿','fusion':'融合位姿','odometry':'里程计估计'})[pose.source]+' · 实时回包';stale=false;valid=true;quality=`位姿来源 ${pose.source}，${Math.max(0,age).toFixed(1)} 秒前。`;}
    if(!preview&&sample.frozen&&!(pose&&state.connected&&transport&&age<=3)){source='动画已冻结 · 当前位置待确认';stale=true;}
    if(!model.parameters_complete&&!pose)quality+=' 未完整读回的参数采用文档默认值。';
    if(state.mode==='demo'&&!preview&&!pose&&r.position_valid)source='模拟回包 · '+source;
    const progress=preview?stepProgress(timeline,sample.entry,seconds):r.step;
    if(preview)slider.value=progress;
    $('#mapStepLabel').textContent=preview?`${progress.toFixed(2)} / ${total} · ${seconds.toFixed(1)} / ${timeline.duration.toFixed(1)} s`:'切换到离线推演可拖动进度';
    $('#poseSource').textContent=source;$('#mapPosition').textContent=valid?`(${Math.round(position.x)}, ${Math.round(position.y)}) mm · ${headingName(position.heading)}`:'尚无实车坐标';
    const currentDetail=!preview&&sample.entry?sample.entry.kind==='arm'?` · 工位动作 ${sample.entry.work_step}`:` · ${sample.entry.description}`:'';
    $('#mapProgress').textContent=phase+` · ${Math.min(total,completed)} / ${total} 步完成`+currentDetail+
      (!preview&&sample.entry&&sample.entry.kind!=='wait'?` · ${Math.round(sample.progress*100)}%`:'');
    $('#mapQuality').textContent=quality;
    if(!$('#page-route').hidden)renderRouteAction({state,route:model,entry:sample.entry,preview,offline,now});
    const current=preview?sample.entry:!preview&&r.step&&r.phase==='moving'?r.plan[r.step-1]:null;
    drawing.update(model.plan,Math.min(total,completed),position,valid,stale,current,source,arm);
    diagram.update(arm);$('#armProgress').textContent=`M5 ${arm.rotate.toFixed(1)}° · M6 下移 ${Math.max(0,arm.down).toFixed(1)} mm · M7 ${arm.rail.toFixed(1)} mm · S1 ${arm.claw>1.5?'闭合侧':'张开侧'}（${sample.axisMeasured?'编码器相对行程':sample.pwm?'当前输出 PWM':'路线动作示意'}）`;
    $('#targetLinearSpeed').textContent=preview||r.active?sample.speed_mm_s.toFixed(1):'—';
    const motion=state.motion,fresh=!preview&&motion&&state.connected&&!offline&&now-motion.at<=2;
    $('#measuredLinearSpeed').textContent=preview?'离线推演':fresh?motion.speed_mm_s.toFixed(1):motion?'已过期':'未接入';
    $('#measuredSpeedSource').textContent=preview?'按设置参数模拟':fresh?`${motion.mode==='demo'?'模拟':'编码器差分'} · ${Math.max(0,now-motion.at).toFixed(1)} s 前`:motion?'等待新的速度反馈':'运动期间显示编码器反馈';
    $('#turnSpeed').textContent=fresh?(motion.turn_mdeg_s/1000).toFixed(1)+' 反馈':preview||r.active?sample.turn_deg_s.toFixed(1)+' 推算':'—';
    $('#wheelSpeeds').textContent=fresh?'M1–M4 编码器 RPM：'+motion.wheel_rpm_milli.map(n=>(n/1000).toFixed(1)).join(' / ')+'（轮速大小，未标定编码器正负）':'M1–M4 编码器 RPM：等待有效回包。';
    const signature=JSON.stringify(model.plan);if(signature!==planSignature){planSignature=signature;$('#routeSteps').replaceChildren(table(['步','路段','动作（车体方向）','目标中心 / mm','到站车头'],model.plan.map(p=>[p.index,p.title,p.description,`(${Math.round(p.end.x)}, ${Math.round(p.end.y)})`,headingName(p.end.heading)])));}
  }
  function tick(time){const dt=clamp((time-lastFrame)/1000,0,.1);lastFrame=time;const t=(state.route?.preview||state.route)?.timeline;if(playing&&t){seconds=Math.min(t.duration,seconds+dt*Number($('#playbackRate').value));if(seconds>=t.duration)stopPlay();}if(!$('#page-route').hidden)render();requestAnimationFrame(tick);}
  requestAnimationFrame(tick);details();
  return{update(next){if(next.route?.active&&!state.route?.active){followLive();lastLive=null;}if(!next.connected)lastLive=null;state=next;receivedAt=performance.now();transport=true;const t=(next.route?.preview||next.route)?.timeline;const signature=JSON.stringify(t);if(signature!==timelineSignature){timelineSignature=signature;if(!playing)seconds=0;}render();},followLive,setTransport(value){transport=value;render();}};
}
function stepProgress(timeline,entry,time){if(time>=timeline.duration)return timeline.entries.at(-1).step;const all=timeline.entries.filter(e=>e.step===entry.step),start=all[0].at,end=all.at(-1).at+all.at(-1).duration;return entry.step-1+clamp((time-start)/(end-start));}
function armDiagram(host){
  const ns='http://www.w3.org/2000/svg',svg=document.createElementNS(ns,'svg');svg.setAttribute('viewBox','0 0 300 170');svg.setAttribute('aria-label','机械臂动作指令示意，非实测关节位置');host.append(svg);
  const add=(tag,attrs,text)=>{const n=document.createElementNS(ns,tag);for(const[k,v]of Object.entries(attrs))n.setAttribute(k,String(v));if(text)n.textContent=text;svg.append(n);return n;};
  add('circle',{cx:70,cy:75,r:47,fill:'#e4efe4',stroke:'#aac3b0'});const rotate=add('line',{x1:70,y1:75,x2:70,y2:25,stroke:'#247e68','stroke-width':8,'stroke-linecap':'round'});
  add('text',{x:28,y:145,fill:'#6d8273','font-size':11},'M5 回转示意');add('line',{x1:190,y1:25,x2:190,y2:138,stroke:'#a0b5a0','stroke-width':5});
  const carriage=add('rect',{x:178,y:25,width:24,height:20,rx:4,fill:'#368b73'}),claw=add('path',{d:'',stroke:'#286751','stroke-width':4,fill:'none'});
  add('text',{x:168,y:155,fill:'#6d8273','font-size':11},'M6 升降 / S1 夹爪');
  return{update(arm){rotate.setAttribute('transform',`rotate(${arm.rotate} 70 75)`);const y=25+clamp(arm.down/200)*105;carriage.setAttribute('y',y);const opening=18-(clamp(arm.claw-1)*12);claw.setAttribute('d',`M190 ${y+20} L${190-opening} ${y+33} L${190-opening} ${y+42} M190 ${y+20} L${190+opening} ${y+33} L${190+opening} ${y+42}`);}};
}
