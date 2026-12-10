import {servoSetupBlock} from './presets.mjs';

const $=id=>document.getElementById(id);

export function initQuickPrep({getState,review,send,stop,toast}) {
  const dialog=$('quickServoDialog'),value=$('quickServoChoice'),check=$('quickServoUnloaded');
  let channel=1,context='',submitting=false;
  const items=[['zero','记录零点'],['s1','建立 S1 参考'],['s2','建立 S2 参考'],['unlock','解锁机械臂'],
    ['reset','重置任务'],['vision','工位视觉'],['raw','原料区视觉'],['scene','确认无障碍']];
  const bars=[...document.querySelectorAll('[data-quick-prep]')].map(host=>{
    const toolbar=document.createElement('div');toolbar.className='toolbar';
    const info=document.createElement('small');info.className='muted';
    const buttons={};
    for(const [key,label] of items){
      const button=document.createElement('button');button.type='button';button.textContent=label;
      button.dataset.prepKey=key;button.onclick=()=>void execute(key);toolbar.append(button);buttons[key]=button;
    }
    host.append(toolbar,info);return {buttons,info};
  });
  const servoShortcuts=[...document.querySelectorAll('[data-servo-reference]')];
  for(const button of servoShortcuts)button.onclick=()=>void execute(`s${button.dataset.servoReference}`);
  const identity=s=>`${s.generation}/${s.flow_epoch}/${s.owner}`;
  function blocked(state) {
    const live=state.live,run=state.route2?.state;
    return !state.connected||!state.mine||!live||live.fault||state.server_time-live.at>2||live.servo_busy||
      !['idle','done'].includes(live.arm)||!['idle','done'].includes(live.chassis)||run?.active||run?.pending||
      run?.mission===1||state.route?.active||state.route?.pending||['queued','scene','submitting'].includes(state.startup?.stage);
  }
  function setupChoices(state) {
    if(channel===1)return [[state.servo_claw?.open??500,'张开'],[state.servo_claw?.close??800,'闭合']];
    return (state.servo_presets?.values||[]).map((pulse,i)=>[pulse,`${i+1} 号槽`]);
  }
  function setupBlock(state, number) {
    return servoSetupBlock(state,number) || (number===2&&!state.servo_presets?.values?'请先读取 S2 预设。':'') ||
      (state.mode!=='demo'&&blocked(state)?'请等待当前调试操作完成。':'');
  }
  function refreshDialog() {
    if(!dialog.open)return;
    const state=getState();
    const reason=identity(state)!==context?'设备会话已变化，请重新打开。':setupBlock(state,channel);
    const selected=setupChoices(state).find(([pulse])=>String(pulse)===value.value);
    const verified=selected&&selected[1]===value.selectedOptions[0]?.dataset.slot;
    $('quickServoStatus').textContent=reason||(!verified?'当前预设已变化，请重新打开。':'');
    $('quickServoSubmit').disabled=!!reason||!verified||!check.checked||submitting;
  }
  function openSetup(number,state) {
    channel=number;context=identity(state);check.checked=false;
    $('quickServoTitle').textContent=`建立 S${channel} 空载参考`;
    value.replaceChildren(...setupChoices(state).map(([pulse,label])=>{
      const option=new Option(`${label} · ${pulse} µs`,String(pulse));option.dataset.slot=label;return option;
    }));
    dialog.showModal();refreshDialog();
  }
  async function execute(key) {
    const state=getState();
    if(key==='s1'||key==='s2'){
      const number=Number(key[1]);
      if(!setupBlock(state,number))openSetup(number,state);
      return;
    }
    if(blocked(state))return;
    if(key==='zero')return review('arm ref set');
    const mode=state.route2?.vision_mode;
    const commands={unlock:'arm on',reset:'mission reset',scene:'obs none',
      vision:`route2 vision ${mode?.vision?'off':'on'}`,raw:`route2 rawvision ${mode?.rawvision?'off':'on'}`};
    if(key==='scene'&&state.scene?.count>0)return;
    try {await send(commands[key], key==='scene');}
    catch(error){toast(error.message,true);}
  }
  $('quickServoForm').onsubmit=async event=>{
    event.preventDefault();refreshDialog();if($('quickServoSubmit').disabled)return;
    submitting=true;refreshDialog();
    try{await send(`servo setup s${channel} ${value.value} unloaded`,true);dialog.close();}
    catch(error){$('quickServoStatus').textContent=error.message;toast(error.message,true);}
    finally{submitting=false;}
  };
  value.onchange=()=>{check.checked=false;refreshDialog();};check.onchange=refreshDialog;
  $('quickServoStop').onclick=()=>void stop();
  function render() {
    const state=getState(),busy=blocked(state),live=state.live,mode=state.route2?.vision_mode;
    for(const button of servoShortcuts){
      const reason=setupBlock(state,Number(button.dataset.servoReference));
      button.disabled=!!reason;
      button.title=reason;
    }
    for(const {buttons,info} of bars) {
      for(const button of Object.values(buttons))button.disabled=!!busy;
      for(const number of [1,2]) {
        const pwm=live?.pwm?.[number-1],button=buttons[`s${number}`];
        button.textContent=pwm?`S${number} · ${pwm} µs`:`建立 S${number} 参考`;
        button.disabled=!!setupBlock(state,number);
      }
      buttons.zero.textContent=state.prep?.zero==='recorded'?'重记零点':'记录零点';
      buttons.unlock.textContent=live?.armed?'机械臂已解锁':'解锁机械臂';buttons.unlock.disabled||=!!live?.armed;
      buttons.vision.textContent=mode?.vision?'关闭工位视觉':'开启工位视觉';
      buttons.raw.textContent=mode?.rawvision?'关闭原料区视觉':'开启原料区视觉';
      buttons.vision.disabled||=!mode;buttons.raw.disabled||=!mode;
      buttons.scene.disabled||=state.scene?.count>0;
      info.textContent=state.scene?.count>0?'主控报告存在障碍，处理后从「场景与视觉配置」确认。':
        mode?.rawvision&&!mode?.vision?'RAW 已设为开启，工位视觉开启后生效。':
        state.scene?.valid?'主控已记录无障碍场景。':'请核对实际作业区与通道后确认无障碍。';
    }
    refreshDialog();
  }
  return {render,close:()=>{if(dialog.open)dialog.close();}};
}
