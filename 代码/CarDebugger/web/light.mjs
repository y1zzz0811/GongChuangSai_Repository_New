/* Manual light controls deliberately bypass review(), startup and motor sends. */
export function lightAccess(state) {
  if(!state.connected)return '请先连接设备';
  if(!state.mine)return '只读 · 请先取得控制权';
  if(!state.light?.supported)return '尚未确认补光能力，请读取状态或更新 A7 固件';
  return '';
}
export function levelPercent(level){return Math.round(level/255*100);}
export function validLevel(value){return /^\d{1,3}$/.test(String(value))&&Number(value)>=1&&Number(value)<=255;}

export function initLightControls({getState,api,poll,toast,download}) {
  const hosts=[...document.querySelectorAll('[data-light-host]')];
  const panels=[];
  let scope='',desired={},queue=new Map(),timer=null,inflight=false,lastSend=0,epoch=0,error='',nextProbe=0;
  for(const host of hosts){
    const compact=host.dataset.lightHost==='compact';
    host.classList.add('light-panel');if(compact)host.classList.add('light-compact');
    host.innerHTML=`<div class="light-heading"><div><strong>相机补光</strong><span class="muted small">固定白光 · 八灯同步</span></div><button type="button" class="light-switch" role="switch" aria-checked="false" aria-label="相机补光开关">关</button></div>
      <div class="light-level"><label>亮度设置<input class="light-range" type="range" min="1" max="255" step="1" value="32" aria-label="补光亮度滑条"></label><label class="light-number-label"><input class="light-number" type="number" min="1" max="255" step="1" value="32" inputmode="numeric" aria-label="补光亮度数值"><span>/ 255</span><small class="light-percent">约 13%</small></label></div>
      <div class="light-presets" aria-label="补光快捷亮度">${[32,64,128,192,255].map(n=>`<button type="button" data-light-level="${n}">${n}</button>`).join('')}<button type="button" class="light-read">读取状态</button>${compact?'':'<button type="button" class="light-export">导出调光记录</button>'}</div>
      <p class="light-state small" role="status">等待读取设备</p>${compact?'':'<p class="muted small">运行中可直接开关和调光，无需确认。关灯时可预设下次亮度；百分比是设置值比例，并非实测照度。</p>'}`;
    const p={host,switch:host.querySelector('.light-switch'),range:host.querySelector('.light-range'),number:host.querySelector('.light-number'),percent:host.querySelector('.light-percent'),status:host.querySelector('.light-state')};
    panels.push(p);
    p.switch.onclick=()=>enqueue('requested_on',!goal().requested_on);
    p.range.oninput=()=>enqueue('level',Number(p.range.value));
    p.range.onchange=()=>enqueue('level',Number(p.range.value));
    const submitNumber=()=>{
      if(!validLevel(p.number.value)){p.number.setCustomValidity('请输入 1～255 的整数');p.number.reportValidity();return;}
      p.number.setCustomValidity('');enqueue('level',Number(p.number.value));
    };
    p.number.oninput=()=>p.number.setCustomValidity('');
    p.number.onchange=submitNumber;
    p.number.onkeydown=event=>{if(event.key==='Enter'){event.preventDefault();event.stopPropagation();submitNumber();}};
    host.querySelectorAll('[data-light-level]').forEach(button=>button.onclick=()=>enqueue('level',Number(button.dataset.lightLevel)));
    host.querySelector('.light-read').onclick=()=>void read();
    const exportButton=host.querySelector('.light-export');
    if(exportButton)exportButton.onclick=async()=>{
      try{const data=await api('light-log');download(`补光对比记录_${new Date().toISOString().replace(/[:.]/g,'-')}.json`,JSON.stringify(data,null,2),'application/json');}
      catch(e){toast(e.message,true);}
    };
  }
  function goal(){
    const state=getState(),light=state.light||{},sample=light.sample;
    return {requested_on:desired.requested_on??(light.pending?light.desired?.requested_on:undefined)??sample?.requested_on??false,
            level:desired.level??(light.pending?light.desired?.level:undefined)??sample?.level??32};
  }
  function enqueue(field,value){
    const blocked=lightAccess(getState());if(blocked){toast(blocked,true);return;}
    desired[field]=value;queue.delete(field);queue.set(field,value);error='';render();service();
  }
  function schedule(delay){if(!timer)timer=setTimeout(()=>{timer=null;service();},Math.max(0,delay));}
  async function service(){
    if(inflight||!queue.size)return;
    const blocked=lightAccess(getState());if(blocked){queue.clear();return;}
    const wait=200-(performance.now()-lastSend);if(wait>0){schedule(wait);return;}
    const [field,value]=queue.entries().next().value;queue.delete(field);
    const command=field==='level'?`light level ${value}`:`light ${value?'on':'off'}`;
    const token=epoch;inflight=true;lastSend=performance.now();
    try{await api('command',{command,confirmed:false});if(token===epoch)void poll();}
    catch(e){if(token===epoch){error=e.message;queue.clear();toast(error,true);}}
    finally{if(token===epoch){inflight=false;render();service();}}
  }
  async function read(){
    const state=getState();if(!state.connected||!state.mine)return;
    if(!inflight&&!queue.size&&!state.light?.pending){desired={};error='';}
    const token=epoch;
    try{await api('command',{command:'light status',confirmed:false});if(token===epoch)void poll();}
    catch(e){if(token===epoch){error=e.message;render();}}
  }
  function render(){
    const state=getState(),light=state.light||{},sample=light.sample,g=goal(),blocked=lightAccess(state);
    const stale=sample&&(!state.connected||state.server_time-sample.at>3||state.server_time<sample.at);
    const pending=inflight||queue.size||light.pending;
    const knownGoal=!!sample||Object.hasOwn(desired,'requested_on')||(light.pending&&Object.hasOwn(light.desired||{},'requested_on'));
    const mismatch=sample&&(sample.requested_on!==g.requested_on||sample.level!==g.level);
    const unknown=!sample||stale;
    const label=sample?(sample.sent_rgb?.[0]<0?'尚无完成发送帧':sample.sent_rgb?.every(n=>n===0)?'已发送关闭帧':`已发送白光 · ${sample.sent_rgb?.[0]}`):'未知';
    for(const p of panels){
      p.switch.disabled=!!blocked;p.range.disabled=!!blocked;p.number.disabled=!!blocked;
      p.host.querySelectorAll('[data-light-level]').forEach(b=>b.disabled=!!blocked);
      p.host.querySelector('.light-read').disabled=!state.connected||!state.mine;
      p.switch.setAttribute('aria-checked',String(g.requested_on));p.switch.textContent=!sample&&!Object.hasOwn(desired,'requested_on')?'未知':g.requested_on?'开':'关';
      if(document.activeElement!==p.range)p.range.value=String(g.level);
      if(document.activeElement!==p.number)p.number.value=String(g.level);
      p.percent.textContent=`约 ${levelPercent(g.level)}%`;
      const problem=error||light.error||(sample?.error?`灯模块错误 ${sample.error}`:'');
      p.status.textContent=`${state.mode==='demo'?'演示 · ':''}目标：${knownGoal?(g.requested_on?'开':'关')+' · '+g.level+' / 255':'未知'} ｜ 设备回报：${label}${unknown?'（未知或已过期）':''}${pending||sample?.busy?' ｜ 发送中':mismatch?' ｜ 目标尚未确认':''}${problem?' ｜ '+problem:blocked?' ｜ '+blocked:''}`;
      p.status.dataset.tone=problem?'error':'normal';
    }
  }
  return {update(){
    const state=getState(),key=`${state.generation}:${state.light?.epoch}:${state.mine}:${state.connected}:${state.mode}`;
    if(key!==scope){scope=key;epoch++;queue.clear();desired={};error='';inflight=false;nextProbe=0;if(timer)clearTimeout(timer);timer=null;}
    const light=state.light||{},sample=light.sample;
    if(!inflight&&!queue.size&&!light.pending&&!light.error&&sample&&!sample.busy&&!sample.error){
      for(const field of Object.keys(desired))if(sample[field]===desired[field]||light.desired?.[field]===desired[field])delete desired[field];
    }
    if(state.connected&&state.mine&&!light.supported&&!document.hidden&&performance.now()>=nextProbe){
      nextProbe=performance.now()+3000;void read();
    }
    render();
  }};
}
