import {actionSpec,evaluateReadiness,renderPreparation} from './readiness.mjs';
import {initRoute2Decisions, armStepText, armWaitText} from './route2_decisions.mjs';
import {initSingleTests} from './single_tests.mjs';
const $ = id => document.getElementById(id);
const operations = {
  go_qr:'前往扫码区', read_qr:'等待任务码', go_raw:'前往原料区', load_raw:'原料取料装盘',
  go_rough:'前往粗加工区', place_rough:'粗加工放料', reload_rough:'粗加工取回',
  go_temp:'前往暂存区', place_temp:'暂存放料', go_home:'回库',
};
const colors=['—','红','黄','蓝','绿','黑','浅蓝'];
const instructions={
  base:'核对当前离站位置、车头方向和运输姿态。',
  home:'核对车辆已回到启停区并停稳。',
  ready:'核对当前目标及现场动作条件。',
  done:'核对本件物料实际转移结果。',
};

export function initRoute2(review,submitAck=review,stop=()=>review('!')) {
  let ackPending=null,ackIdentity=null;
  let prompt, trialPrompt;
  const renderSingles=initSingleTests(review);
  const renderDecisions=initRoute2Decisions();
  const trialButtons=document.querySelectorAll('[data-arm-trial]');
  for(const button of trialButtons){
    button.onclick=()=>review('route2 trial '+button.dataset.armTrial+' '+$('armTrialSlot').value);
  }
  async function confirm(prompt,fail) {
    if(!prompt || (!fail&&ackPending===prompt.id))return;
    const id=prompt.id;
    ackPending=id;
    $('route2Ack').disabled=$('armTrialOk').disabled=true;
    try {await submitAck(`route2 ack ${id} ${fail?'fail':'ok'}`);}
    catch(error){
      if(ackPending===id)ackPending=null;
      $('route2AckHint').textContent=error.message;
      if(fail)await stop();
    }
  }
  $('armTrialOk').onclick=()=>void confirm(trialPrompt,false);
  $('armTrialFail').onclick=()=>void confirm(trialPrompt,true);
  $('route2Ack').onclick=()=>void confirm(prompt,false);
  $('route2Fail').onclick=()=>void confirm(prompt,true);
  return (state, transport=true)=>{
    const data=state.route2||{};
    const run=data.state;
    const fresh=transport&&state.connected&&run&&(state.mode==='demo'||state.server_time-run.at<=2.5);
    const decisionData=(data.trial||data.trial_result)?{...data,state:{...run,active:false,pending:false},decision:null,trace:[],prompt:null}:data;
    renderDecisions({...decisionData,firmware:state.firmware,mode:state.mode,serialConnected:transport&&state.connected},!!fresh&&state.mode!=='demo');
    const currentPrompt=fresh&&run.active&&data.prompt&&data.prompt.id===run.request&&state.server_time-data.prompt.at<30?data.prompt:null;
    prompt=data.trial?null:currentPrompt;
    trialPrompt=data.trial?currentPrompt:null;
    if(currentPrompt?.id!==ackIdentity){
      ackIdentity=currentPrompt?.id;ackPending=null;
      $('route2AckHint').textContent='';
    }
    const live=transport&&state.connected&&state.live&&
      (state.mode==='demo'||state.server_time-state.live.at<=2)?state.live:null;
    const available=transport?state:{...state,connected:false};
    renderSingles(available,transport);
    const spec3=actionSpec('route start 3');
    const readiness=renderPreparation('preparation-route2',available,actionSpec('route start 2'));
    const route3Ready=evaluateReadiness(available,spec3);
    const checklistBlock=readiness.canReview?'':readiness.blockers.find(item=>!item.scene_only)?.label||'';
    $('route2Phase').textContent=fresh?(run.pending?(data.trial?'正在校验起始位':'正在启动'):
      data.trial?'机械臂单件试跑中':run.active?'联调运行中':['任务空闲','其他任务运行中','任务完成','任务已停止','任务故障'][run.mission])
      :run?'状态已过期':'等待固件状态';
    $('route2Operation').textContent=fresh&&run.active&&!data.trial?operations[run.operation]||'等待阶段回报':'—';
    $('route2Code').textContent=run?.code||'—';
    $('route2Counts').textContent=run?`${run.grabs} / ${run.places}`:'—';
    $('route3Mode').textContent=fresh&&(run.active||run.pending)&&!data.trial?
      `当前路线 ${data.route_id} · 启停区 ${run.home}`:
      '路线 2 使用启停区 1，路线 3 使用启停区 2，两条路线执行实际升降与抓放。';
    $('route2VisionMode').textContent=run?(run.vision?'空圆环与物料顶面定位':'人工对准'):'—';
    $('route2RawMode').textContent=data.vision_mode?(data.vision_mode.rawvision&&data.vision_mode.vision?'RAW已开启':'人工对准；RAW未启用'):'等待读回原料视觉模式';
    const nav=data.navigation;
    const profile=data.nav_profile;
    const trim=profile?.rough_trim_mm||0;
    const offset=1200-(profile?.values[3]??1200);
    const center=offset?` → ${offset>0?'左':'右'}移${Math.abs(offset)} mm` : '';
    $('route2Navigation').textContent=!nav?'读取路线2状态后显示设备行程':profile?.version>=2?
      `前进${nav.raw_exit_mm} mm${center} → 右转90° → 纵向轮型直行${nav.raw_forward_mm} mm${trim?`（补偿 +${trim} mm，驱动${nav.raw_forward_mm+trim} mm）`:''} → 右转90° → 后退${nav.rough_approach_mm} mm`:
      `前进${nav.raw_exit_mm} + ${nav.raw_forward_mm} mm → 右转${nav.turn_deg}° → 后退${nav.rough_approach_mm} mm`;
    $('route2Exit').textContent=nav?(nav.rough_exit_mm?`前进${nav.rough_exit_mm} mm回到横移车道`:'离站直接横移')+
      `；名义D停点y=${nav.rough_y} mm`:'等待读回粗加工离站行程';
    $('route2Preparation').textContent=fresh?
      `启停区 ${run.home} · ${run.scene_clear?'无障碍已确认':'场景未确认或存在障碍'} · 第二层升降 ${run.stack_mm?`${run.stack_mm} mm`:'行程无效'} · ${run.lateral_unlimited&&run.forward_unlimited?'前后与横移不限累计 · M7 ±'+run.limits[2]+' mm':'D/E/M7额度 '+run.limits.join(' / ')+' mm'}`
      :'等待读取场景、第二层下降量和微调额度。';
    const block=!transport||!state.connected?'连接调试串口。':state.mode==='demo'?'演示模式可查看布局。':
      !fresh?'读取路线状态，或使用配套固件。':!run.lateral_unlimited||!run.forward_unlimited||!run.top_color_supported?'请烧录C6.66并读取路线状态，启用按颜色选择顶面。':!state.mine?'取得控制权后可操作。':checklistBlock;
    const trialBlock=!fresh||state.mode==='demo'?'连接实车并读取路线状态。':
      data.trial==null?'板上固件未回报试跑功能，请使用 C6.26。':!state.mine?'先取得控制权。':
      data.trial?'单件试跑中。':run.active||run.pending||state.route?.active||state.route?.pending?'等待当前路线结束。':
      run.mission!==0?'先核对物料并重置任务。':live?.fault?'先排除并清除故障。':
      !live?.armed||!live.pwm.every(Boolean)||live.servo_busy?'准备机械臂解锁及 S1/S2 输出。':
      state.prep?.zero!=='recorded'?'先在 158 mm 工作顶点记录参考。':'';
    for(const button of trialButtons) button.disabled=!!trialBlock;
    $('armTrialHint').textContent=trialBlock||'选择槽位和动作，随后在下方确认开始及结果。';
    const armAction=armStepText[data.decision?.arm_step];
    $('armTrialState').textContent=trialPrompt?.kind==='ready'?'确认开始试跑':
      trialPrompt?.kind==='done'?'确认本次取放结果':
      !fresh?'等待设备回报':data.trial?(run.pending?'正在校验起始位':armAction||'执行单件搬运'):
      data.trial_result==='done'?'单件试跑已完成':data.trial_result==='stopped'?'单件试跑已停止':'等待选择动作';
    const wait=data.arm_wait;
    $('armTrialDetail').textContent=trialPrompt?.kind==='ready'?`确认 #${trialPrompt.id} · ${trialPrompt.slot} 号槽。核对工位、物料及机械臂扫掠范围后开始。`:
      trialPrompt?.kind==='done'?`确认 #${trialPrompt.id} · 核对物料是否已正确取放、夹爪是否空载。`:
      fresh&&data.trial&&wait?`M${wait.axis} · ${armWaitText[wait.reason]}`:
      data.trial_result==='stopped'?data.arm_fault?.text||'请查看调试日志和实车状态。':'';
    $('armTrialOk').disabled=$('armTrialFail').disabled=!trialPrompt||!state.mine||!!live?.fault;
    $('armTrialOk').disabled||=!!ackPending;
    $('route2Start').disabled=!!block;
    $('route3Start').disabled=!route3Ready.canReview;
    $('route3Start').title=route3Ready.canReview?'从启停区 2 出发并返回':route3Ready.blockers.find(item=>!item.scene_only)?.label||'';
    $('route2Hint').textContent=block||'现场核对起点和运输姿态后可启动。';
    if(data.message&&(!run?.active||data.message.at>=run.at)){
      const msg=data.message.text;
      $('route2Hint').textContent=msg.startsWith('ROUTE2 confirm timeout')?'当前工位确认超时，主控已停止。':
        msg.startsWith('ROUTE2 confirm failed')?'本次工位结果不符，主控已停止。':
        msg==='MISSION: operation execution timeout.'?'当前任务步骤执行超时。':
        msg==='MISSION: total execution timeout.'?'整条路线执行超时。':msg;
    }
    $('route2PromptTitle').textContent=prompt?`确认 #${prompt.id} · ${operations[prompt.operation]}`:
      fresh&&run.request?`等待读取确认 #${run.request}`:'等待工位确认';
    const item=prompt?.color?
      `第 ${prompt.batch} 批 · 第 ${prompt.item} 件 · ${colors[prompt.color]}色 · 槽 ${prompt.slot}${prompt.ring?` · 环 ${prompt.ring} · 第 ${prompt.layer} 层`:''}。 `:'';
    const topReady=prompt?.kind==='ready'&&(prompt.operation==='reload_rough'||
      (prompt.operation==='place_temp'&&prompt.layer===2));
    $('route2PromptDetail').textContent=prompt?item+(topReady?
      (run.vision?'核对指定环位的物料颜色及作业条件，随后测量顶面。':'核对指定环位的物料颜色、顶面与夹爪对准。'):
      instructions[prompt.kind]):
      fresh&&run.request?'点击「读取路线状态」恢复当前确认详情。':'收到固件请求后显示确认号、工位和物料。';
    $('route2Fail').disabled=!prompt||!state.mine||!!live?.fault;
    $('route2Ack').disabled=$('route2Fail').disabled||!!ackPending;
    for(const button of document.querySelectorAll('.route2-config button, #route2Forms button')){
      button.disabled=!fresh||state.mode==='demo'||!state.mine||!!run.active||!!run.pending||run.mission===1||!!state.route?.active||!!state.route?.pending;
    }
    const ring=data.ring;
    $('ringNumber').textContent=ring?(ring.target==='raw'?`原料转盘 · ${colors[ring.ring]}色`:ring.target==='pickup'?'联调物料顶面':
      `${ring.ring} 号 · ${ring.target==='top'?'物料顶面':'地面圆环'}`):'—';
    $('ringForward').textContent=ring?`${ring.forward_mm.toFixed(2)} mm`:'—';
    $('ringLeft').textContent=ring?`${ring.left_mm.toFixed(2)} mm`:'—';
    $('ringAge').textContent=ring?`最近一次回报 · ${Math.max(0,state.server_time-ring.at).toFixed(1)} 秒前`:'等待路线 2 视觉回报';
  };
}
