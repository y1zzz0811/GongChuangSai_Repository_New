import {actionSpec,evaluateReadiness,renderPreparation} from './readiness.mjs';
import {armStepText,armWaitText} from './route2_decisions.mjs';
import {correctionText} from './correction_view.mjs';
const $=id=>document.getElementById(id);
const kinds=['ground','ring','stack'];
const names={ground:'地面物料 → 托盘',raw:'原料转盘 → 托盘',ring:'托盘 → 环内首层',stack:'托盘 → 物料第二层'};
const colors=['','红色','黄色','蓝色','绿色','黑色','浅蓝色'];
const phases={
  align:'选择托盘槽',tray:'等待托盘和夹爪稳定',observe_turn:'空爪转向目标',
  pickup_observe:'停稳后请求新画面',pickup_result:'等待视觉偏差',pickup_rail:'执行横移与伸缩修正',
  pickup_coarse:'底盘粗调后停稳复拍',
  correction_wait:'执行本组修正并统一停稳',
  observe:'空爪复拍',wait_ring:'等待目标对准结果',restore_turn:'恢复伸缩并转向托盘',
  held_observe:'持料到位后复拍',held_ring:'核对持料后的目标偏差',
  wait_raw:'等待目标颜色转入抓取窗口并停稳', raw_adjust:'调整转盘抓取位置',
  return_check:'核对 M5/M6 返回位置',
};

export function initSingleTests(review) {
  const pickupSource=$('singlePickupSource');
  const command=kind=>{
    const slot=$('singleSlot-'+kind).value;
    if(kind==='ground')return pickupSource.value==='raw'?`route2 single raw ${slot} ${$('singleRawColor').value} 0 0`:`route2 single ground ${slot} 0 0`;
    return kind==='stack'?`route2 single stackcolor ${slot} ${$('singleColor-stack').value} 0 0`:`route2 single ring ${slot} ${$('singleRing-ring').value} 0 0`;
  };
  pickupSource.onchange=()=>{
    const raw=pickupSource.value==='raw';$('singleRawOptions').hidden=!raw;
    $('singlePickupHelp').textContent=raw?'按所选颜色定位原料；本次抓取窗口和标定将在启动面板集中核对。':'视野内放一件静止地面物料，所选槽留空。使用TOP定位。';
  };
  for(const kind of kinds)$('singleStart-'+kind).onclick=()=>review(command(kind));
  function render(state,transport=true){
    if(!transport)state={...state,connected:false};
    const data=state.route2||{},run=data.state,single=data.single,connected=state.connected&&state.mode==='serial';
    $('singleFirmware').textContent=`网页配套 ${state.target_firmware||'未知'} · 主控 ${state.firmware||'启动版本尚未收到'} · ${single?.top_color_supported?'颜色TOP已回报':'颜色TOP待读取'}`;
    renderPreparation('preparation-single',state,actionSpec(command('ground')));
    for(const kind of kinds){
      const result=evaluateReadiness(state,actionSpec(command(kind)));
      $('singleStart-'+kind).disabled=!result.canReview;
      $('singleStart-'+kind).textContent='准备并开始';
      $('singleHint-'+kind).textContent=result.blockers.find(item=>['unlimited','color_top','stack_depth'].includes(item.key))?.label||'';
      $('singleSummary-'+kind).textContent=result.canReview?'可开始':'待准备';
    }
    const value=key=>state.route_values?.[key]??'待读取';
    $('singleDepths').textContent=`设备下降量：地面 ${value('arm_pick')} / 原料 ${value('arm_raw')} / 托盘取料 ${value('arm_tray_pick')} / 首层 ${value('arm_rough_place')} mm · 第二层 ${run?.stack_mm??'待读取'} mm`;
    const active=run&&data.trial&&single&&single.kind!=='none';
    const decision=data.decision;
    $('singleCorrection').textContent=correctionText(connected?data.correction:null);
    $('singleState').textContent=!run?'等待实时设备回报':active?`${names[single.kind]} · ${run.pending?'准备中':
      armStepText[decision?.arm_step]||phases[decision?.phase]||'执行中'}`:
      single?.kind&&single.kind!=='none'&&data.trial_result==='done'?'单件流程已完成，请核对实物结果':
      single?.kind&&single.kind!=='none'&&data.trial_result==='stopped'?'单件流程已停止':'等待选择测试';
    const ring=data.ring;
    $('singleOffsets').textContent=ring?`最近观测 · 前后 ${ring.forward_mm.toFixed(2)} mm · 左右 ${ring.left_mm.toFixed(2)} mm`:'等待本次视觉观测';
    const target=single?.kind==='raw'||(single?.kind==='stack'&&single.color)?` · 目标 ${colors[single.color]}`:
      single?.kind==='ground'?'':` · ${single?.ring} 号目标`;
    const fore=single?.joint_supported&&single.kind!=='none'?
      ` · 已前后补位 ${single.forward_used} mm${single.forward_unlimited?'（不限累计）':` / ${single.forward_budget} mm`}`:'';
    $('singleBudgetUsed').textContent=single?.kind&&single.kind!=='none'?
      `托盘槽 ${single.slot}${target} · 已横移 ${single.used} mm${single.lateral_unlimited?'（不限累计）':` / ${single.budget} mm`}${fore}`:'';
    const fault=data.arm_fault?.text||data.message?.text;
    $('singleDetail').textContent=active&&data.arm_wait?
      `M${data.arm_wait.axis} · ${armWaitText[data.arm_wait.reason]}`:
      data.trial_result==='stopped'?fault||'请查看诊断日志中的首条故障。':
      active?'前后、左右容差均为 ±5 mm（含端点）。'+
        (single.kind==='raw'?'等待所选颜色的稳定目标并对准。':
          single.kind==='ground'?'复拍合格后下降抓取。':'空爪粗调和精调完成后取料，沿用定位补偿下降放置，不再持料复拍。'):'';
  }
  return render;
}
