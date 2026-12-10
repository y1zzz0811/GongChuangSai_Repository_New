import {actionSpec,evaluateReadiness,taskContext,colorNames} from './readiness.mjs';
import {WEB_BUILD} from './presets.mjs';
const $=id=>document.getElementById(id);
const conditions={
  ground:'视野内只有一件静止目标，所选槽为空、夹爪空载；已核对TOP程序与标定、地面下降量、M5/M6/M7实际姿态和完整扫掠范围无障碍。',
  raw:'所选颜色及抓取窗口正确，所选槽为空、夹爪空载；已核对RAW程序与标定、原料取料行程、机构实际姿态和完整扫掠范围无障碍。',
  ring:'所选槽有料，指定环号正确且环内为空、夹爪空载；已核对视觉程序、下降量和完整扫掠范围无障碍。',
  stack:'所选槽有料且与下层颜色一致，下层目标已摆好、夹爪空载；已核对颜色TOP程序、下降量和完整扫掠范围无障碍。',
  route2:'已核对启停区1、起点车头、运输姿态及两批物料准备；主路与全部工位范围无障碍，已核对所选模式的视觉程序与标定或人工对准条件。',
  route3:'小车位于启停区 2，车头朝图下。已核对运输姿态、物料、通道与机构净空，本次执行实际升降与抓放，结束后回启停区 2。',
};
export function createStartupPanel({api,getState,poll,toast,stop,cancelRefresh}){
  let preview=null,spec=null,context='',committed=false,opening=0,intentionalClose=false;
  const dialog=$('actionDialog');
  function currentCommand(){
    if(!spec||spec.action.startsWith('route'))return spec?.command;
    if(['ground','raw'].includes(spec.action)){
      const kind=$('singlePickupSource').value,slot=$('singleSlot-ground').value;
      return kind==='raw'?`route2 single raw ${slot} ${$('singleRawColor').value} 0 0`:`route2 single ground ${slot} 0 0`;
    }
    return spec.action==='ring'?`route2 single ring ${$('singleSlot-ring').value} ${$('singleRing-ring').value} 0 0`:
      `route2 single stackcolor ${$('singleSlot-stack').value} ${$('singleColor-stack').value} 0 0`;
  }
  function render(){
    if(!dialog.open||!spec)return;
    const state=getState(),ready=evaluateReadiness(state,spec);
    if(!committed&&preview&&(currentCommand()!==spec.command||taskContext(state,spec)!==context)){
      $('actionCheck').checked=false;$('actionSubmit').disabled=true;
      $('actionStatus').textContent='选择或设备参数已变化，正在重新核对。';
      const command=currentCommand();preview=null;void open(command);return;
    }
    if(!ready.canReview)$('actionCheck').checked=false;
    $('actionSubmit').disabled=committed||!preview||!ready.canReview||!$('actionCheck').checked;
    $('actionCheck').disabled=committed||!ready.canReview;
    const job=state.startup;
    if(committed&&job?.id===preview?.request_id){
      $('actionStatus').textContent=job.message;
      if(['sent','complete'].includes(job.stage)){intentionalClose=true;dialog.close();toast(job.message);}
    }else if(!committed)$('actionStatus').textContent=ready.canReview?
      (ready.canSubmit?'设备条件已满足。请核对本次现场条件。':'确认后先记录无障碍场景，收到设备回报后再启动。'):
      ready.blockers.filter(item=>!item.scene_only).map(item=>item.label).join('；');
  }
  async function open(command){
    const next=actionSpec(command);if(!next)return false;
    if(getState().server_build!==WEB_BUILD){toast('请先在小车停稳后重启配套后台并刷新页面。',true);return true;}
    cancelRefresh();const turn=++opening;spec=next;preview=null;committed=false;
    $('actionTitle').textContent='准备本次任务';$('actionCheck').checked=false;$('actionSubmit').disabled=true;
    $('actionStatus').textContent='正在核对设备和当前任务';
    if(!dialog.open)dialog.showModal();
    try{
      const result=await api('action-preview',{action:next.action,params:next.params});
      if(turn!==opening||!dialog.open)return true;
      await poll();if(turn!==opening||!dialog.open)return true;
      spec={...next,...result.spec};preview={...result,request_id:crypto.randomUUID()};context=taskContext(getState(),spec);
      $('actionTitle').textContent=result.spec.title;
      const p=spec.params,values=result.context.values;
      const parts=[p.slot?`托盘槽 ${p.slot}`:`从启停区 ${spec.action==='route3'?2:1} 出发并返回`,p.color?`目标 ${colorNames[p.color]}`:p.ring?`目标环 ${p.ring}`:'',
        spec.action==='ground'?`地面取料下降 ${values.arm_pick} mm`:spec.action==='raw'?`原料取料下降 ${values.arm_raw} mm`:
        spec.action==='ring'?`首层放置下降 ${values.arm_rough_place} mm`:spec.action==='stack'?`第二层下降 ${getState().route2?.state?.stack_mm} mm`:'两批物料完整流程'];
      $('actionSummary').textContent=parts.filter(Boolean).join(' · ');
      if(spec.action.startsWith('route')){
        const state=getState(),mode=state.route2?.vision_mode;
        if(state.qr_skip)$('actionSummary').textContent+=' · 调试任务码 123+123+123+123';
        $('actionSummary').textContent+=` · 工位：${mode?.vision?'视觉定位':'人工对准'} · 原料：${mode?.vision&&mode?.rawvision?'RAW视觉':'人工对准'}`;
      }
      $('actionCondition').textContent=conditions[spec.action];$('actionCommand').textContent=spec.command;
      render();
    }catch(error){if(turn===opening){$('actionStatus').textContent=error.message;toast(error.message,true);}}
    return true;
  }
  $('actionForm').onsubmit=async event=>{
    event.preventDefault();render();if($('actionSubmit').disabled||!preview)return;
    committed=true;$('actionCheck').disabled=true;$('actionSubmit').disabled=true;$('actionStatus').textContent='正在提交本次启动';
    try{
      const job=await api('start-action',{action:spec.action,params:spec.params,request_id:preview.request_id,
        fingerprint:preview.fingerprint,generation:preview.generation,epoch:preview.epoch,confirmed:true});
      $('actionStatus').textContent=job.message;await poll();render();
    }catch(error){$('actionStatus').textContent='结果待核实，不会自动重发：'+error.message;toast('请核对主控状态；启动请求不会自动重发。',true);}
  };
  $('actionCheck').onchange=render;
  $('actionCancel').onclick=()=>dialog.close();
  $('actionStop').onclick=()=>{intentionalClose=true;dialog.close();void stop();};
  dialog.addEventListener('close',()=>{
    const old=preview;++opening;$('actionCheck').checked=false;preview=null;spec=null;
    if(committed&&!intentionalClose&&old)void api('cancel-start-action',{request_id:old.request_id}).catch(error=>toast('取消结果待核实：'+error.message,true));
    committed=false;intentionalClose=false;
  });
  return {open,render,cancel(){if(dialog.open){intentionalClose=true;dialog.close();}}};
}
