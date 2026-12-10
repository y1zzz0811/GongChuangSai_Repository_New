import {buildGeometry, navDefaults, navError, navFields, moveLabels, nominalWarning, workZones, islands} from './route_geometry.mjs';
import {taskRows} from './route2_decisions.mjs';

const $=id=>document.getElementById(id);
const svgNs='http://www.w3.org/2000/svg';
function svg(tag, attrs={}, contents='') {
  const node=document.createElementNS(svgNs,tag);
  for(const [key,value] of Object.entries(attrs)) node.setAttribute(key,value);
  if(contents)node.textContent=contents;
  return node;
}
function html(tag,contents='') {
  const node=document.createElement(tag);node.textContent=contents;return node;
}
const coords=([x,y,heading])=>`(${x}, ${y}) mm · 车头 ${heading}°`;
const stepTitle=s=>`${s.label||moveLabels[s.action]} ${s.value}${s.action.startsWith('turn')?'°':' mm'}`;
const angleLabel=h=>({0:'右',90:'下',180:'左',270:'上'})[h]||`${h}°`;

export function initRouteEditor({getState,getCatalog,editParameter,applyParameter,send,download,review,toast}) {
  const map=$('editableRouteMap'), routeSelect=$('mapRoute'), batchSelect=$('mapBatch');
  const fields=$('mapSelectedFields'), stepsList=$('mapLegSteps');
  let route=2,batch=1,selection={leg:0,step:null},draftNav=null,lastKey='',pending=null,result='';

  const deviceNav=()=>getState().route2?.nav_profile;
  const nav=()=>draftNav||deviceNav()?.values||navDefaults;
  const routeValues=()=>Object.fromEntries(getCatalog().map(p=>[p.name,Number($('rp-'+p.name)?.value??p.default)]));
  const navVersion=()=>deviceNav()?.version??(getState().connected&&getState().mode==='serial'?3:6);
  const geometry=()=>buildGeometry(route,batch,nav(),routeValues(),navVersion());
  function validateNav(values) {
    const {rough_trim_mm,scan_raw_trim_mm}=deviceNav()||{};
    return navError(values,navVersion(),rough_trim_mm,scan_raw_trim_mm);
  }
  const same=(a,b)=>a?.length===b?.length&&a?.every((value,i)=>value===b[i]);
  function serialIdle() {
    const state=getState(),run=state.route2?.state,live=state.live;
    return state.connected&&state.mine&&state.mode==='serial'&&live&&!live.fault&&!live.servo_busy&&
      state.server_time-live.at<=2&&['idle','done'].includes(live.arm)&&['idle','done'].includes(live.chassis)&&
      !run?.active&&!run?.pending&&run?.mission!==1&&!state.route?.active&&!state.route?.pending &&
      !['queued','scene','submitting'].includes(state.startup?.stage);
  }
  function select(choice) { selection=choice;render(true); }
  function switchRoute(id) {
    route=id;batch=1;selection={leg:0,step:null};routeSelect.value=String(id);batchSelect.value='1';
    $('routeEditor').dataset.editRoute=String(id);batchSelect.disabled=id===1;render(true);
  }
  routeSelect.onchange=()=>switchRoute(Number(routeSelect.value));
  batchSelect.onchange=()=>{batch=Number(batchSelect.value);select({leg:0,step:null});};

  function draw(model) {
    map.replaceChildren();
    map.append(svg('rect',{width:2400,height:2400,class:'map-ground'}));
    for (const [kind,zones] of [['island',islands],['work',workZones],['home',[[2100,0,2400,300],[2100,2100,2400,2400]]]]) {
      for(const [x1,y1,x2,y2] of zones) map.append(svg('rect',{x:x1,y:y1,width:x2-x1,height:y2-y1,class:'map-'+kind}));
    }
    for(const [i,pos] of [1050,1200,1350].entries()) {
      for(const [x,y] of [[75,pos],[pos,2325]]) {
        map.append(svg('circle',{cx:x,cy:y,r:38,class:'map-ring'}),
          svg('text',{x,y:y+18,'text-anchor':'middle',class:'map-ring-label'},String(3-i)));
      }
    }
    const defs=svg('defs'),arrow=svg('marker',{id:'mapMoveArrow',viewBox:'0 0 10 10',refX:8,refY:5,markerWidth:4,markerHeight:4,orient:'auto'});
    arrow.append(svg('path',{d:'M 0 0 L 10 5 L 0 10 Z',fill:'context-stroke'}));defs.append(arrow);map.append(defs);
    const state=getState(),device=route===1 ? null : deviceNav();
    const deviceValues=state.route_values||{};
    const hasDevice=route===1 ? getCatalog().length&&getCatalog().filter(p=>!p.name.startsWith('arm_')).every(p=>p.name in deviceValues) : !!device;
    const deviceModel=hasDevice ? buildGeometry(route,batch,device?.values||navDefaults,deviceValues,navVersion()) : null;
    const draft= !deviceModel || (route===1 ? JSON.stringify(deviceModel.legs)!==JSON.stringify(model.legs) : !same(nav(),device.values));
    const run=state.route2?.state;
    const op={read_qr:'go_qr',load_raw:'go_raw',place_rough:'go_rough',reload_rough:'go_rough',place_temp:'go_temp'}[run?.operation]||run?.operation;
    const actualRoute=run?.active&&!state.route2?.trial ? state.route2.route_id : null;
    const actualBatch=run?.grabs>=6&&run?.places>=6&&!(run.grabs===6&&run.operation==='place_temp') ? 2 : 1;
    function layer(geometry, interactive, dashed) {
      geometry.legs.forEach((leg,legIndex)=>leg.steps.forEach((step,stepIndex)=>{
        const [x1,y1]=step.start,[x2,y2]=step.end;
        const selected=interactive&&selection.leg===legIndex&&(selection.step==null||selection.step===stepIndex);
        const active=route===actualRoute&&batch===actualBatch&&op===leg.op;
        const classes=['edited-leg',dashed?'map-draft':'map-device',selected?'map-selected':'',active?'map-current':'',nominalWarning(step)?'map-warning':''].join(' ');
        const turn=step.action.startsWith('turn');
        const shape=turn?svg('circle',{cx:x1,cy:y1,r:25,class:classes}):
          svg('line',{x1,y1,x2,y2,class:classes,'marker-end':'url(#mapMoveArrow)'});
        map.append(shape);
        if(!interactive)return;
        const hit=turn?svg('circle',{cx:x1,cy:y1,r:54,class:'map-hit-turn'}):svg('line',{x1,y1,x2,y2,class:'map-hit'});
        hit.append(svg('title',{},`${leg.title} · ${stepTitle(step)}`));hit.onclick=()=>select({leg:legIndex,step:stepIndex});map.append(hit);
      }));
    }
    if (draft && deviceModel) layer(deviceModel,false,false);
    layer(model,true,draft);
    model.stations.forEach((station,index)=>{
      const [x,y,h]=station.pose;
      const dot=svg('circle',{cx:x,cy:y,r:34,class:selection.station===index?'map-station selected':'map-station'});
      dot.onclick=()=>select({station:index});dot.append(svg('title',{},`${station.label} · ${coords(station.pose)}`));map.append(dot);
      const right=x>1900;
      const label=svg('text',{x:x+(right?-44:44),y:y-26,'text-anchor':right?'end':'start',class:'map-label'},`${station.label} ${angleLabel(h)}`);
      label.onclick=dot.onclick;map.append(label);
    });
    const source=draft ? (deviceModel?'实线 · 设备回读　 虚线 · 草稿':'虚线 · 网页方案，尚无设备回读') : '实线 · 设备参数推算';
    const distances=[source];
    if (device?.scan_raw_trim_mm) {
      const [rightX,,,rawX]=device.values, lateral=rightX-rawX;
      distances.push(`扫码到原料右移名义 ${lateral} mm，下发 ${lateral+device.scan_raw_trim_mm} mm`);
    }
    if (device?.rough_trim_mm) {
      const main=device.values[5];
      distances.push(`粗加工主段名义 ${main} mm，下发 ${main+device.rough_trim_mm} mm`);
    }
    $('mapGeometrySource').textContent=distances.join(' · ');
    const warningNames=[...new Set(model.legs.filter(leg=>leg.steps.some(nominalWarning)).map(leg=>leg.title))];
    $('mapWarning').textContent=warningNames.length?`名义 300 mm 车体扫掠提示 · ${warningNames.join('、')}`:'所示路段未标出名义扫掠重叠';
    $('mapActiveRoute').textContent=actualRoute?`正在运行路线 ${actualRoute} · 第 ${actualBatch} 批`:
      state.route?.active?'正在运行路线 1':'名义坐标 · 左上原点';
  }

  function updateActions() {
    const device=deviceNav(),values=nav();
    const error=validateNav(values),diff=navFields.filter((_,i)=>values[i]!==device?.values[i]);
    $('mapNavTools').hidden=route===1;
    $('mapApply').disabled=!!error||!device||!serialIdle()||!diff.length||!!pending;
    $('mapNavReset').disabled=!device||!serialIdle()||!!pending;
    const shared=navFields.slice(0,11).some((_,i)=>values[i]!==device?.values[i]);
    const affected=shared?[2,3]:[...(values[11]!==device?.values[11]||values[13]!==device?.values[13]?[2]:[]),
      ...(values[12]!==device?.values[12]||values[14]!==device?.values[14]?[3]:[])];
    $('mapChanges').textContent=result||error||(device?(diff.length?
      (serialIdle()?`${diff.length} 项待应用 · 影响路线 ${affected.join('、')}`:'草稿已保留。设备空闲、无故障并读到最新状态后可应用。')
      :'草稿与设备一致'):'先读取设备地图，再编辑并应用到 RAM。');
    $('mapChangeList').textContent=device&&diff.length?diff.map(([key,label])=>{
      const i=navFields.findIndex(([id])=>id===key);return `${label} ${device.values[i]} → ${values[i]} mm`;
    }).join('，'):'';
    fields.querySelectorAll('[data-map-apply-nav]').forEach(button=>{button.disabled=$('mapApply').disabled;});
    fields.querySelectorAll('[data-map-apply-parameter]').forEach(button=>{button.disabled=!serialIdle()&&!getState().mode?.includes('demo');});
  }

  function field(key) {
    const index=navFields.findIndex(([id])=>id===key),parameter=getCatalog().find(p=>p.name===key);
    if (index===-1&&!parameter)return null;
    const box=html('div'),label=html('label',index<0?`${parameter.label} / ${parameter.unit}`:`${navFields[index][1]} / mm`);
    const input=html('input');input.type='number';input.min=index<0?parameter.min:1;input.max=index<0?parameter.max:3000;
    input.step=index<0?parameter.step:1;input.required=true;
    input.value=index<0?routeValues()[key]:nav()[index];label.append(input);box.append(label);
    const known=index<0?getState().route_values?.[key]:deviceNav()?.values[index];
    box.append(html('small',known===undefined?'设备尚未读回':`设备 ${known}`));
    input.oninput=()=>{
      if(!input.checkValidity())return;
      if(index<0)editParameter(key,Number(input.value));
      else {draftNav=[...nav()];draftNav[index]=Number(input.value);}
      result='';const model=geometry();draw(model);renderSteps(model);updateActions();
    };
    if(index<0) {
      const button=html('button','应用此参数');button.type='button';button.dataset.mapApplyParameter='';
      button.onclick=()=>{if(input.reportValidity())applyParameter(key,Number(input.value));};box.append(button);
    } else {
      const button=html('button','发送地图草稿');button.type='button';button.dataset.mapApplyNav='';
      button.onclick=()=>{if(input.reportValidity())applyNavigation();};box.append(button);
    }
    return box;
  }

  function renderSteps(model) {
    const leg=model.legs[selection.leg];
    stepsList.replaceChildren();
    if(!leg)return;
    const live=getState();
    const values=routeValues();
    for(const [index,step] of leg.steps.entries()) {
      const turn=step.action.startsWith('turn');
      const speed=values[turn?'turn_rpm':'drive_rpm']||live.settings?.[turn?'turn_rpm':'linear_rpm'];
      const li=html('li'),button=html('button',`${stepTitle(step)} · ${speed?speed+' RPM':'继承模块速度'}`);
      button.type='button';button.classList.toggle('active',selection.step===index);button.onclick=()=>select({leg:selection.leg,step:index});
      li.append(button,html('small',`${coords(step.start)} → ${coords(step.end)}`));
      const alert=nominalWarning(step);if(alert)li.append(html('small',alert));stepsList.append(li);
    }
  }

  function render(force=false) {
    const state=getState(),device=deviceNav();
    if(pending&&state.generation!==pending.generation) {
      pending=null;result='连接已变化，请重新读取当前设备地图。';
    }
    const reject=state.route2?.nav_error;
    if(pending&&reject?.at>pending.since) {
      pending=null;
      result=reject.text.includes('busy/fault')?'主控拒绝写入：设备忙或有故障。草稿已保留。'
        :'主控拒绝写入：存在无效的联动距离。草稿已保留。';
    }
    if(pending&&device&&device.at>(pending.at??0)&&same(pending.values,device.values)) {
      draftNav=null;pending=null;result='设备已读回与草稿一致的长度。参数已写入 RAM。';
    }
    const current=state.route2?.state;
    const key=JSON.stringify([route,batch,selection,nav(),device?.values,device?.version,device?.rough_trim_mm,device?.scan_raw_trim_mm,routeValues(),state.route_values,
      state.route2?.route_id,current?.active,current?.operation,current?.grabs,current?.places,current?.code,state.route?.active,
      state.route2?.vision_mode?.vision,state.route2?.vision_mode?.rawvision,state.generation]);
    if(!force&&key===lastKey){updateActions();return;}
    lastKey=key;
    const updated=geometry();draw(updated);
    $('mapLegButtons').replaceChildren(...updated.legs.map((leg,i)=>{
      const button=html('button',leg.title);button.type='button';button.classList.toggle('active',selection.leg===i);
      button.onclick=()=>select({leg:i,step:null});return button;
    }));
    const point=updated.stations[selection.station],leg=updated.legs[selection.leg];
    const visionMode=state.route2?.vision_mode;
    const visionLabel=point?.key==='C'?visionMode?.vision&&visionMode?.rawvision?'RAW 视觉':'原料模式按主控回读':
      ['D','E'].includes(point?.key)?visionMode?.vision?'工位视觉':'工位模式按主控回读':'';
    $('mapSelectedTitle').textContent=point?`${point.label} · ${coords(point.pose)}${visionLabel?' · '+visionLabel:''}`:leg?.title||'选择地图路段';
    const rows=taskRows(current?.code).filter(row=>row[0].startsWith(`${batch} /`));
    $('mapWorkAssignments').textContent=route!==1&&['D','E'].includes(point?.key)?(rows.length?
      rows.map(row=>`${row[1]} · ${point.key==='D'?row[3]+' 号环':row[4]}`).join('　'):'扫码后显示本批颜色和环号。'):'';
    const homeX=route===2?'home1X':'home2X';
    const tempDelta=Math.abs(nav()[9]-nav()[7]);
    const tempWaypoint=navVersion()<5||(tempDelta>0&&tempDelta<10)?['tempTurnX']:[];
    const pointFields={A:[homeX],B:['rightX','scanY'],C:['rawX','rawY'],D:['roughMain','lowerY'],
      E:[...tempWaypoint,'tempX','tempY'],H:[homeX,route===2?'return1Y':'return2Y']};
    const omittedRoughExit=navVersion()>=6&&leg?.op==='go_temp'&&selection.step==null?['lowerY']:[];
    const keys=point?[...(route===1?[]:pointFields[point.key]),...point.fields]:
      leg?(selection.step==null?[...leg.steps.flatMap(step=>step.fields),...omittedRoughExit]:(leg.steps[selection.step]?.fields||[])):[];
    const controls=[...new Set(keys)].map(field).filter(Boolean);
    if(force||!fields.contains(document.activeElement))fields.replaceChildren(...controls);
    renderSteps(updated);updateActions();
  }

  async function writeNavigation(command, values) {
    if(!serialIdle()||pending)return;
    const state=getState();
    const ticket={at:deviceNav()?.at,since:state.server_time,values,generation:state.generation};
    pending=ticket;result='等待主控回报整组地图参数…';updateActions();
    try {
      try { await send(command); }
      catch(error) {
        if(!error.message.includes('发送过快'))throw error;
        await new Promise(resolve=>setTimeout(resolve,250));
        if(pending!==ticket||!serialIdle()||getState().generation!==ticket.generation)throw error;
        await send(command);
      }
    } catch(error) {
      if(pending===ticket){pending=null;result=error.message;updateActions();}
      return;
    }
    setTimeout(()=>{
      if(pending!==ticket)return;
      pending=null;
      result=deviceNav()?.at>ticket.at
        ?'设备读回与草稿不一致。草稿已保留，可核对差值后重试。'
        :'尚未收到设备地图回包。草稿已保留，请读取设备地图。';
      render(true);
    },3500);
  }
  function applyNavigation(){
    const values=[...nav()];
    if(!validateNav(values))void writeNavigation(`route nav set ${values.join(' ')}`,values);
  }
  $('mapApply').onclick=applyNavigation;
  $('mapNavReset').onclick=()=>review('route nav reset');
  $('mapDraftReset').onclick=()=>{draftNav=null;result='';render(true);};
  $('mapNavRead').onclick=()=>void send('route nav').catch(error=>toast(error.message,true));
  $('mapNavExport').onclick=()=>download('routes-2-3-map.json',JSON.stringify({schema:'car-route-map/v1',values:nav()},null,2),'application/json');
  $('mapNavMacros').onclick=()=>download('route_nav_draft.h',`/* Replace ROUTE_NAV_DEFAULTS in route_config.h. */\n#define ROUTE_NAV_DEFAULTS {${nav().map(n=>n+'U').join(', ')}}\n`);
  $('mapNavImport').onclick=()=>$('mapNavFile').click();
  $('mapNavFile').onchange=async()=>{
    const input=$('mapNavFile');
    try {
      const file=input.files[0];if(!file)return;if(file.size>2000)throw new Error('地图草稿文件过大。');
      const profile=JSON.parse(await file.text());const error=profile.schema==='car-route-map/v1'?validateNav(profile.values):'请选择路线地图草稿。';
      if(error)throw new Error(error);draftNav=[...profile.values];result='已载入草稿。';render(true);
    }catch(error){toast(error.message,true);}finally{input.value='';}
  };
  return {render,switchRoute};
}
