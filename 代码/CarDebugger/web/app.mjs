import {createStatusRefresher} from './status_refresh.mjs';
import {createStartupPanel} from './startup.mjs';
import {initMap} from './map.mjs';
import {initVision} from './vision.mjs';
import {initPresets,backgroundTelemetry,visibleLogEvents,serviceWarning,WEB_BUILD} from './presets.mjs';
import {initVehicleStatus} from './vehicle_status.mjs';
import {renderRouteControls} from './route_controls.mjs';
import {initRoute2} from './route2.mjs';
import {initRouteEditor} from './route_editor.mjs';
import {initQuickPrep} from './quick_prep.mjs';
import {initLightControls} from './light.mjs';
import {initGyroControls} from './gyro.mjs';
const $ = (selector, root = document) => root.querySelector(selector);
const $$ = (selector, root = document) => [...root.querySelectorAll(selector)];
const el = (tag, text, cls) => { const node = document.createElement(tag); if (text !== undefined) node.textContent = text; if (cls) node.className = cls; return node; };
// New identity per page instance, including duplicated tabs and reloads.
const client = Array.from(crypto.getRandomValues(new Uint8Array(16)), n => n.toString(16).padStart(2, '0')).join('');
let state = { connected: false, mode: 'disconnected', mine: false, owner: '', observed: {}, route_values: {} };
let catalog = [], cursor = 0, records = [], loggedIn = false, pollBusy = false, heartbeatBusy = false, pending = '', toastTimer, routeCapture = null;
const dirty = new Set();
let routeEditor;
let history;
try { history = JSON.parse(localStorage.getItem('car-history') || '[]'); if (!Array.isArray(history)) history = []; history = history.filter(x => typeof x === 'string').slice(0, 30); } catch { history = []; }

function toast(text, error = false) { const node = $('#toast'); node.textContent = text; node.classList.toggle('error-toast', error); node.hidden = false; clearTimeout(toastTimer); toastTimer = setTimeout(() => node.hidden = true, error ? 6500 : 3500); }
async function api(path, data) {
  const response = await fetch('/api/' + path, { method: data ? 'POST' : 'GET', credentials: 'same-origin', headers: data ? { 'Content-Type': 'application/json' } : {}, body: data ? JSON.stringify({ ...data, client }) : undefined, signal: AbortSignal.timeout(3500) });
  const result = await response.json();
  if (!response.ok) { if (response.status === 401) { loggedIn = false; if (!$('#loginDialog').open) $('#loginDialog').showModal(); } throw new Error(result.error || '请求失败'); }
  return result;
}
function download(name, text, mime = 'text/plain') { const url = URL.createObjectURL(new Blob([text], { type: mime + ';charset=utf-8' })); const anchor = el('a'); anchor.href = url; anchor.download = name; anchor.click(); setTimeout(() => URL.revokeObjectURL(url), 1000); }
const fileDate = () => new Date().toISOString().replace(/[:.]/g, '-');
const pageInfo = {
  overview: ['调试总览', '查看设备状态，进入常用调试项目。'],
  chassis: ['底盘控制', '定距平移、原地转向与标定。所有方向均以当前车头为准。'],
  arm: ['机械臂与舵机', '三轴相对行程、夹爪与托盘，在动作前核对当前位置。'],
  route: ['路线工作室', '读取参数，逐项验证，保留一份可追溯的调试方案。'],
  route2: ['路线工作室', '双批任务、现场编号确认与取放定位。'],
  vision: ['视觉与定位', '运行视觉单件测试，查看地面圆环和物料顶面偏差。'],
  console: ['指令与记录', '保留固件终端的完整入口，查看原始通信证据。'],
};
function page(name) {
  if (!pageInfo[name]) name = 'overview';
  document.body.dataset.page=name;
  $$('.page').forEach(n => n.hidden = n.id !== 'page-' + name);
  $$('nav button').forEach(n => n.classList.toggle('active', n.dataset.page === (name==='route2'?'route':name)));
  const vehicle=$('#vehicleStatus');
  if (name==='route') $('#routeVehicleDetails').append(vehicle);
  else $('#vehicleStatusHome').after(vehicle);
  if (name==='route'||name==='route2') {
    $(name==='route'?'#routeEditorHome1':'#routeEditorHome23').append($('#routeEditor'));
    const active=state.route2?.state?.active&&!state.route2.trial?state.route2.route_id:2;
    routeEditor?.switchRoute(name==='route'?1:active);
  }
  vehicle.hidden = ['overview','vision','console','route2'].includes(name);
  $('#armReferenceShortcuts').hidden=name!=='arm';
  $('#diagnosticsDrawer').open=!['overview','route','route2'].includes(name);
  $('#pageTitle').textContent = pageInfo[name][0];
  $('#pageDescription').textContent = pageInfo[name][1];
  window.scrollTo(0,0);
}
$$('[data-page]').forEach(n => n.onclick = () => { location.hash = n.dataset.page; });
$$('[data-go]').forEach(n => n.onclick = () => { location.hash = n.dataset.go; });
addEventListener('hashchange', () => page(location.hash.slice(1)));
page(location.hash.slice(1));
$$('[data-close]').forEach(n => n.onclick = () => $('#' + n.dataset.close).close());

const readOnly = /^(help|status|(?:chassis|arm|servo) (?:status|help)|(?:route2|obs|imu) status|heading (?:status|check)|route(?: show(?: \d+)?| status| nav)?|arm (?:config show|cal show|speed show|preset show|ref (?:status|check)|convert .+)|mission status|qr (?:status|skip status)|chassis geometry)$/;
const directButtons = /^(arm on|mission reset|route2 (?:raw)?vision (?:on|off))$/;
const directSpeedForms = /^(?:arm speed (?:[567]|all)|chassis speed (?:linear|turn)|servo speed s[12]) \d+$/;
function review(command) {
  command = command.trim().replace(/ +/g, ' ').toLowerCase();
  if (/^(?:!|stop|stopall|route stop|arm off|arm stop|chassis stop|servo stop)$/.test(command)) return stop();
  if (!state.mine) return toast('请先取得控制权。', true);
  if (!state.connected) return toast('请先连接演示设备或实车串口。', true);
  if (/^light (?:status|on|off|level \d+)$/.test(command)) {
    void awaitLightCommand(command);
    return;
  }
  if (/^heading mode (?:off|monitor|correct)$/.test(command)) return send(command);
  if (readOnly.test(command)) return send(command);
  if(/^route start [23]$/.test(command))routeEditor.switchRoute(Number(command.at(-1)));
  if(/^route2 single (?:ground|raw|ring|stackcolor) |^route start [23]$/.test(command)){void startupPanel.open(command);return;}
  statusRefresher.cancel('已进入手动设备操作，取消未发送的查询。');
  pending = command;
  $('#commandPreview').textContent = command;
  $('#conditionCheck').checked = false;
  const setup = command.startsWith('servo setup '), route = /^route start /.test(command), next = command === 'route next';
  const fault = command === 'clearfault', address = command.startsWith('arm addr ');
  const reference = command === 'arm ref set';
  const pickup = command.startsWith('route2 pickup ');
  const single = command.startsWith('route2 single ');
  const trial = pickup || single || command.startsWith('route2 trial ');
  const route2Ack=command.startsWith('route2 ack '), limits=command.startsWith('route2 limits '), clearScene=command==='obs none';
  const headingMeasure = command.startsWith('heading measure ');
  const headingTest = headingMeasure || command.startsWith('heading test ');
  const headingPilot = command==='heading pilot on', pickupParallel = command==='route2 pickparallel on';
  const condition = setup || route || next || fault || address || reference || route2Ack || limits || clearScene || trial || headingTest || headingPilot || pickupParallel || command === 'start';
  $('#confirmCondition').hidden = !condition;
  $('#conditionText').textContent = setup ? '已卸下舵盘或断开连杆，确认舵机空载，知道 setup 会立即输出脉宽。' : route ? '起点及车头已核对，机械臂初始姿态为 M5 0° / M6 0 mm / M7 实物已向前伸出 65 mm，托盘槽位、S1 参考、解锁和场地已确认。' : next ? '已收到原料区摆料提示，物料摆好且人员撤离；本次只推进一次。' : fault ? '已收到两组停止应答并确认停稳，故障原因已排除；清除后不会续跑。' : address ? '当前总线仅连接一台驱动器，已核对地址操作。' : reference ? '已确认三轴静止，M5 朝托盘、M6 在 158 mm 工作顶点、M7 在最内侧零点。' : '已核对完整比赛任务的全部服务和运动条件。';
  $('#commandWarning').textContent = setup ? '首次定位不受调速限制。装回机构前，查询 servo status 并确认 busy=0。' : command.startsWith('arm cal ') ? '只修改脉冲/行程换算或安装方向映射，不移动、不建立零点；会清空计划并锁定机械臂。RAM 修改在复位后恢复。' : command.startsWith('route set ') || /speed|cal |geometry|route reset/.test(command) ? '此修改只作用于本次运行的 RAM。复位恢复编译默认值。' : '确认方向、数值和剩余行程。发送后查看固件回包，等待当前动作结束再继续。';
  const pulse=command.match(/^arm move ([567]) ([01]) (\d+)(?: |$)/);
  if(pulse&&state.arm_cal?.[pulse[1]]){const a=axisMeta[pulse[1]],cal=state.arm_cal[pulse[1]],direction=Number(pulse[2])===cal.positive_dir?a.labels[0]:a.labels[1];$('#commandWarning').textContent=`M${pulse[1]}：${direction}，${pulse[3]} 脉冲。已依据设备读回的方向映射生成上方指令；请确认剩余行程。`;}
  if(command.startsWith('servo preset s2 '))$('#commandWarning').textContent='只更新 S2 三状态的 RAM 预设，不立即转动。之后执行槽位按钮才运动；复位恢复编译默认值。';
  if(reference)$('#commandWarning').textContent='读取并记录三轴编码器零点，不发送运动。记录后再单独准备 M7 的 65 mm 初始位。';
  if(command==='imu zero')$('#commandWarning').textContent='将停稳时的车头方向记为主控航向基准。请先将车头对准标线。';
  if(command==='route start 1'&&state.qr_skip)$('#commandWarning').textContent='本轮在扫码点使用主控调试码，然后继续原料摆料与抓放流程。';
  if(command==='route start 2')$('#conditionText').textContent='已核对现场起点、车头朝向、整车外廓和出发检查清单。';
  if(command==='route reset'||command==='route nav reset')$('#commandWarning').textContent='恢复对应的固件默认参数。可从设备重新读取并核对。';
  if(trial)$('#conditionText').textContent='已人工摆好车辆和物料，确认所选槽位、夹爪空载、机械臂运输姿态及扫掠范围。';
  if(pickup)$('#conditionText').textContent='已确认空槽、单件物料、标定姿态、取料高度及完整扫掠净空。前后与横移不限累计，仍由主控检查单段前后、M7行程及到位、停止条件。';
  if(single)$('#commandWarning').textContent='前后与横移不限累计；按主控规则检查单段前后、M7行程及到位、停止条件。';
  if(route2Ack)$('#conditionText').textContent=command.endsWith(' ok')?'我已按当前确认号核对现场目标或物料结果。':'当前结果不符，确认停止本轮任务。';
  if(limits)$('#conditionText').textContent='已核对M7行程限制与机构实际净空；前后和横移累计字段仅保留协议占位。';
  if(clearScene)$('#conditionText').textContent='已现场核对本轮固定主路和工位通道无障碍。';
  if(pickupParallel){
    $('#conditionText').textContent='已在指导老师陪同下核对粗加工横移范围、空爪回转和各槽位间隙。';
    $('#commandWarning').textContent='路线 2/3 取料前或需要空爪视觉时，M5 回转与托盘切槽并行。需要换环时，底盘也参与。';
  }
  if(headingTest){
    $('#conditionText').textContent='已确认夹爪空载、机构收好，人员已离开车体扫掠范围。';
    $('#commandWarning').textContent=headingMeasure?'小车会按填写的角度转动一次，主控将回报实际转角。可随时点「停止全部」。':
      '小车会朝相对主控基准的目标角微转。可随时点「停止全部」。';
  }
  if(headingPilot){
    $('#conditionText').textContent='已核对路线 2/3 粗加工进站前的车体、载物和机构扫掠净空。';
    $('#commandWarning').textContent='校正模式下，允许主控在该点按偏差原地补角。此权限在主控重启后关闭。';
  }
  $('#confirmSend').disabled = condition;
  $('#commandDialog').showModal();
}
$('#conditionCheck').onchange = () => $('#confirmSend').disabled = !$('#confirmCondition').hidden && !$('#conditionCheck').checked;
$('#confirmForm').onsubmit = async event => { event.preventDefault(); if (!$('#confirmCondition').hidden && !$('#conditionCheck').checked) return; const cmd = pending; $('#commandDialog').close(); await send(cmd, true); };
async function send(command, confirmed = false) {
  try {
    if (command === 'route export') routeCapture = { lines: [], since: cursor, mode: state.mode };
    await api('command', { command, confirmed });
    if (/^route start /.test(command)) mapView.followLive();
    history = [command, ...history.filter(c => c !== command)].slice(0, 30);
    localStorage.setItem('car-history', JSON.stringify(history)); renderHistory();
    toast(command === 'route export' ? '已请求设备导出。收到完整宏后将下载。' : '请求已发送，请核对固件回包。');
    await poll();
  } catch (error) { if (command === 'route export') routeCapture = null; toast(error.message, true); }
}
async function awaitLightCommand(command) {
  try { await api('command',{command,confirmed:false});await poll(); }
  catch(error) { toast(error.message,true); }
}
async function stop() {
  statusRefresher.cancel('已请求停止，剩余查询取消。');startupPanel.cancel();
  quickPrep.close();
  if ($('#commandDialog').open) $('#commandDialog').close();
  try { await api('stop', {}); toast(state.connected ? '已请求全车停止，请核对两组停止应答和实车。' : '当前无设备连接，停止请求无法送达小车。', !state.connected); await poll(); }
  catch (error) { toast('停止请求未确认送达：' + error.message + '。请立即检查实车。', true); }
}
$('#stopButton').onclick = stop;
addEventListener('keydown', event => { if (event.key === '!' && !event.repeat) { event.preventDefault(); stop(); } });
document.addEventListener('click', event => {
  if(event.target.closest('[data-scroll-map]'))return $('#routeEditor').scrollIntoView({block:'start'});
  if(event.target.closest('[data-refresh-status]'))return void statusRefresher.refresh();
  if(event.target.closest('[data-open-connection]'))return void beginConnect(false);
  const navigation=event.target.closest('.preparation-panel [data-go]');if(navigation){location.hash=navigation.dataset.go;return;}
  const node=event.target.closest('[data-command]');
  if(node&&directButtons.test(node.dataset.command))return void sendPrepared(node.dataset.command).catch(error=>toast(error.message,true));
  if(node)return review(node.dataset.command);
});

function inputValue(id) { const input = $('#' + id); if (!input.reportValidity()) throw new Error('请检查输入数值。'); return input.value; }
function guarded(action) { try { action(); } catch (error) { toast(error.message, true); } }
async function sendPrepared(command, confirmed=false) {
  statusRefresher.cancel();
  await api('command',{command,confirmed});
  await poll();
  toast('已发送，设备回报会更新当前状态。');
}
function applyParameter(key,value) {
  void sendPrepared(`route set ${key} ${value}`).catch(error=>toast(error.message,true));
}
$$('[data-drive]').forEach(n => n.onclick = () => guarded(() => review(`chassis ${n.dataset.drive} ${inputValue('driveDistance')}`)));
$$('[data-turn]').forEach(n => n.onclick = () => guarded(() => review(`chassis turn ${n.dataset.turn} ${inputValue('turnAngle')}`)));
function field(label, value, min, max, step = 1) { return { label, value, min, max, step }; }
function selectField(label, options) { return { label, options }; }
function form(container, fields, label, compose) {
  const f = el('form', undefined, 'command-form'), inputs = [];
  fields.forEach(spec => { const holder = el('label', spec.label), input = el(spec.options ? 'select' : 'input'); if (spec.options) spec.options.forEach(([value, text]) => { const option = el('option', text); option.value = value; input.append(option); }); else { input.type = 'number'; input.required = true; input.value = spec.value; input.min = spec.min; input.max = spec.max; input.step = spec.step; } holder.append(input); f.append(holder); inputs.push(input); });
  const button = el('button', label); button.type = 'submit'; f.append(button);
  f.onsubmit = event => { event.preventDefault(); if (f.reportValidity()) {const command=compose(...inputs.map(n => n.value));
    if(command?.startsWith('route set ')){const [, , key,value]=command.split(' ');applyParameter(key,value);}
    else if(directSpeedForms.test(command))void sendPrepared(command).catch(error=>toast(error.message,true));
    else if(command)review(command);} };
  (typeof container === 'string' ? $(container) : container).append(f);
  return {form:f,inputs};
}
form('#chassisForms', [field('正方形边长 / mm', 100, 10, 3000)], '跑正方形', x => `chassis square ${x}`);
const speedForms={},speedDirty=new Set();
for(const [name,label]of [['drive_rpm','路线平移 / RPM'],['turn_rpm','路线转向 / RPM'],['arm_rpm','路线机械臂 / RPM']]){const f=form('#preRunSpeedForms',[field(label,0,0,500)],'设置',v=>`route set ${name} ${v}`);f.inputs[0].oninput=()=>speedDirty.add(name);speedForms[name]=f;}
form('#chassisSettings', [selectField('速度类型', [['linear','平移'],['turn','转向']]),field('速度 / RPM',250,1,500)], '设置', (kind,v) => `chassis speed ${kind} ${v}`);
form('#chassisSettings', [selectField('标定类型', [['straight','直行'],['turn','转向']]),field('比例 / ‰',1000,100,5000)], '设置', (kind,v) => `chassis cal ${kind} ${v}`);
form('#chassisSettings', [field('轴距 L / mm',190,10,3000),field('轮距 W / mm',215,10,3000)], '设置尺寸', (l,w) => `chassis geometry ${l} ${w}`);
form('#chassisSettings', [selectField('单轮地址', [[1,'M1'],[2,'M2'],[3,'M3'],[4,'M4']])], '选中电机', id => `chassis id ${id}`);
$('#chassisSettings').append(Object.assign(el('button','查询已选电机位置'), { onclick: () => review('chassis readpos') }));
[
  {id:5,name:'底座回转',axis:'rotate',unit:'°',max:180,value:3.6,dirs:[['cw','cw · 顺时针'],['ccw','ccw · 逆时针']]},
  {id:6,name:'升降',axis:'lift',unit:'mm',max:200,value:1.5,dirs:[['up','up · 上升'],['down','down · 下降']]},
  {id:7,name:'导轨',axis:'rail',unit:'mm',max:100,value:1,dirs:[['forward','forward · 伸出'],['backward','backward · 缩回']]},
].forEach(spec => {
  const card = el('article',undefined,'card axis-card'); card.append(el('span','M'+spec.id,'axis-number'),el('h2',spec.name),el('p',`单次上限 ${spec.max} ${spec.unit} · 当前位置起算`,'muted'));
  form(card,[selectField('方向',spec.dirs),field('行程 / '+spec.unit,spec.value,.001,spec.max,.001)],'执行',(dir,n)=>`arm ${spec.axis} ${dir} ${n}`);
  form(card,[field('速度 / RPM',spec.id===5?50:spec.id===6?250:150,1,500)],'设置',n=>`arm speed ${spec.id} ${n}`);
  const read = el('button','查询轴位置'); read.onclick = () => review(`arm read ${spec.id} pos`); card.append(read); $('#axisCards').append(card);
});
for (const channel of ['s1','s2']) {
  form('#'+channel+'Forms',[field('速度 / °每秒',180,1,360)],'设置速度',v=>`servo speed ${channel} ${v}`);
  form('#'+channel+'Forms',[field('脉宽 / µs',channel==='s1'?650:1700,500,channel==='s1'?850:2500)],'试测脉宽',v=>`servo pulse ${channel} ${v}`);
  const reference=form('#servoReferenceForms',[channel==='s1'?selectField('S1 空载参考',[[800,'关 · 800 µs'],[500,'开 · 500 µs']]):selectField('S2 空载参考（设备已生效槽位）',[])],'建立舵机参考',v=>v?`servo setup ${channel} ${v} unloaded`:null);
  if(channel==='s1'){
    reference.inputs[0].id='s1ReferencePulse';
    reference.form.querySelector('button').id='s1SetupButton';
  }
  if(channel==='s2'){
    reference.inputs[0].id='s2ReferencePulse';
    reference.inputs[0].disabled=true;
    const button=reference.form.querySelector('button');
    button.id='s2SetupButton';
    button.disabled=true;
  }
}
const axisMeta={
  '5':{positive:'cw',negative:'ccw',labels:['cw · 顺时针','ccw · 逆时针'],defaultDir:0,pulses:3200,travel:360,unit:'°'},
  '6':{positive:'up',negative:'down',labels:['up · 上升','down · 下降'],defaultDir:0,pulses:3200,travel:73,unit:'mm'},
  '7':{positive:'forward',negative:'backward',labels:['forward · 伸出','backward · 缩回'],defaultDir:1,pulses:3200,travel:62.830,unit:'mm'},
};
const scaleForm=form('#calibrationForms',[selectField('换算轴',[[6,'M6 · 升降'],[5,'M5 · 回转'],[7,'M7 · 导轨']]),field('实测脉冲数',3200,1,1000000000),field('对应实测行程 / mm',73,0.001,1000000,.001)],'设置换算比例',(id,p,u)=>`arm cal set ${id} ${p} ${u}`);
scaleForm.inputs[0].onchange=()=>{const id=scaleForm.inputs[0].value,a=axisMeta[id],live=state.arm_cal?.[id];scaleForm.inputs[1].value=live?.pulses??a.pulses;scaleForm.inputs[2].value=live?.travel??a.travel;scaleForm.inputs[2].parentNode.firstChild.textContent='对应实测行程 / '+a.unit;};
function semanticForm(container,pulse){
  let controls;
  controls=form(container,[selectField(pulse?'脉冲轴':'安装方向轴',[[6,'M6 · 升降'],[5,'M5 · 回转'],[7,'M7 · 导轨']]),selectField(pulse?'运动方向':'驱动方向位 0 对应动作',[['up','up · 上升'],['down','down · 下降']]),...(pulse?[field('脉冲',80,1,10000000)]:[])],pulse?'按方向发脉冲':'更新安装方向',(id,direction,pulses)=>{
    const a=axisMeta[id];
    if(pulse){const cal=state.arm_cal?.[id];if(!cal){toast('请先读取设备换算与方向，脉冲调试需要设备实际方向映射。',true);return null;}const dir=cal.positive_dir^(direction===a.positive?0:1);return `arm move ${id} ${dir} ${pulses}`;}
    return `arm cal dir ${id} ${direction===a.positive?0:1}`;
  });
  const refresh=()=>{const id=controls.inputs[0].value,a=axisMeta[id],select=controls.inputs[1];select.replaceChildren();[a.positive,a.negative].forEach((dir,i)=>{const option=el('option',a.labels[i]);option.value=dir;select.append(option);});const live=state.arm_cal?.[id];select.value=pulse?a.positive:(live?.positive_dir??a.defaultDir)===0?a.positive:a.negative;};
  controls.inputs[0].onchange=refresh;refresh();return controls;
}
semanticForm('#directionMappingForm',false);
semanticForm('#advancedForms',true);
$('#advancedForms').prepend(Object.assign(el('button','读取设备换算与方向'),{onclick:()=>review('arm cal show')}));
form('#advancedForms',[selectField('查询轴',[[6,'M6'],[5,'M5'],[7,'M7']]),selectField('类型',[['pos','位置'],['state','状态'],['config','配置']])],'查询',(id,t)=>`arm read ${id} ${t}`);
form('#advancedForms',[selectField('任务回库区',[[1,'启停区 1'],[2,'启停区 2']])],'设置',v=>`mission home ${v}`);

async function loginDone() {
  catalog = (await api('catalog')).route;
  renderParameters(); loggedIn = true;
  if ($('#loginDialog').open) $('#loginDialog').close();
  await poll();
}
$('#loginForm').onsubmit = async event => { event.preventDefault(); try { await api('login', { token: $('#accessCode').value.trim() }); $('#accessCode').value = ''; $('#loginError').textContent = ''; await loginDone(); } catch (error) { $('#loginError').textContent = error.message; } };
$('#claimButton').onclick = async () => { try { await api(state.mine ? 'release' : 'claim', {}); await poll(); } catch (error) { toast(error.message,true); } };
let claimedForConnection=false;
async function beginConnect(settings=false){
  try{
    if(state.connected){
      if(!state.mine){await api('claim',{});await poll();return;}
      if(settings){toast('先断开当前设备，再更换串口或模式。');return;}
      statusRefresher.cancel();await api('disconnect',{});await poll();return;
    }
    if(!state.mine){await api('claim',{});claimedForConnection=true;await poll();}
    $('#connectionMode').value='serial';$('#serialOptions').hidden=false;
    const remembered=await ports();
    if(remembered&&!settings){await connectSession();return;}
    $('#connectionDialog').showModal();
  }catch(error){await releaseUnusedClaim();toast(error.message,true);}
}
async function releaseUnusedClaim(){
  if(claimedForConnection&&!state.connected){claimedForConnection=false;try{await api('release',{});await poll();}catch{}}
}
async function ports(){
  const result=await api('ports'),select=$('#portSelect'),preferred=localStorage.getItem('car-port');
  select.replaceChildren();const placeholder=el('option','请选择当前小车串口');placeholder.value='';select.append(placeholder);
  for(const port of result.ports){const option=el('option',port.device+' · '+port.label);option.value=port.device;select.append(option);}
  const remembered=result.ports.some(port=>port.device===preferred);select.value=remembered?preferred:'';
  $('#portHint').textContent=!result.installed?'未安装pyserial，请按README安装。':!result.ports.length?'未发现串口，插入设备后刷新。':remembered?'已预选上次串口；连接后只自动读取状态。':'首次连接请选择串口，不会自动连接其他设备。';
  return remembered;
}
async function connectSession(){
  try{
    const mode=$('#connectionMode').value,port=$('#portSelect').value;
    if(mode==='serial'&&!port)throw new Error('请先选择当前小车的电脑串口。');
    await api('connect',{mode,port});claimedForConnection=false;
    if(mode==='serial')localStorage.setItem('car-port',port);
    $('#connectionDialog').close();await poll();toast('已连接，正在自动读取设备状态。');
  }catch(error){await releaseUnusedClaim();toast(error.message,true);}
}
$('#connectButton').onclick=()=>beginConnect(false);
$('#connectionSettings').onclick=()=>beginConnect(true);
$('#refreshPorts').onclick=()=>ports().catch(error=>toast(error.message,true));
$('#connectionMode').onchange=()=>$('#serialOptions').hidden=$('#connectionMode').value!=='serial';
$('#doConnect').onclick=connectSession;
$('#connectionDialog').addEventListener('close',()=>{void releaseUnusedClaim();});

function renderParameters() {
  $('#routeParameters').className='parameter-sections';
  $('#routeParameters').replaceChildren();
  const tabs=el('div',undefined,'parameter-tabs');tabs.setAttribute('role','tablist');tabs.setAttribute('aria-label','命名参数分组');$('#routeParameters').append(tabs);
  const groups={},sections={};for(const[key,title,count]of [['chassis','底盘路线动作',19],['arm','机械臂工位动作',8]]){const section=el('section',undefined,'parameter-section'),heading=el('h3',title+' · '+count+' 项'),grid=el('div',undefined,'parameter-grid');grid.id=key==='arm'?'routeArmParameters':'routeChassisParameters';section.append(heading,grid);$('#routeParameters').append(section);groups[key]=grid;sections[key]=section;}
  for(const[key,title]of [['all','全部 · 27'],['chassis','底盘路线 · 19'],['arm','机械臂动作 · 8']]){const button=el('button',title);button.setAttribute('role','tab');button.setAttribute('aria-selected',String(key==='all'));button.onclick=()=>{for(const[k,section]of Object.entries(sections))section.hidden=key!=='all'&&k!==key;for(const b of tabs.children)b.setAttribute('aria-selected',String(b===button));};tabs.append(button);}
  catalog.forEach(p => {
    const card = el('div',undefined,'parameter'), label = el('label',p.label+' / '+p.unit), input = el('input');
    input.id = 'rp-'+p.name; label.htmlFor = input.id; input.type='number'; input.min=p.min; input.max=p.max; input.step=p.step; input.value=p.default; input.required=true;
    input.oninput=()=>{ dirty.add(p.name); updateParameter(p);routeEditor?.render(); };
    const row = el('form',undefined,'form-row'), apply=el('button','发送'); apply.type='submit';
    row.append(input,apply); row.onsubmit=e=>{e.preventDefault(); if(row.reportValidity()) applyParameter(p.name,input.value);};
    const observed = el('small','设备：尚未读取 · 草稿为文档默认'); observed.id='rv-'+p.name;
    if(!p.name.startsWith('arm_')&&!p.name.endsWith('_rpm'))card.classList.add('route1-only');
    card.append(label,el('code',p.name),row,observed); groups[p.name.startsWith('arm_')?'arm':'chassis'].append(card);
  });
}
function updateParameter(p) {
  const node = $('#rv-'+p.name), input = $('#rp-'+p.name); if(!node) return;
  const value = state.route_values[p.name];
  if(value !== undefined) { if(!dirty.has(p.name)) input.value=value; const different=Number(input.value)!==value; node.textContent=`设备回包：${value} ${p.unit}${different?' · 草稿待发送':''}`; node.classList.toggle('dirty',different); }
  else { node.textContent=dirty.has(p.name)?'草稿已修改 · 尚无设备值':'设备：尚未读取 · 文档默认'; node.classList.toggle('dirty',dirty.has(p.name)); }
}
function draft() { const values={}; catalog.forEach(p=>{const input=$('#rp-'+p.name); if(!input.reportValidity()) throw new Error('参数超出范围：'+p.label); values[p.name]=Number(input.value);}); if(values.arm_tray_pick<=values.arm_drop) throw new Error('托盘取料 h2 应大于放料 h1，请先核对。'); return values; }
$('#exportProfile').onclick=()=>guarded(()=>download('route1-draft-'+fileDate()+'.json',JSON.stringify({schema:'car-debug-route/v1',firmware:'C6.61',source:'browser-draft',mode:state.mode,exported_at:new Date().toISOString(),values:draft()},null,2),'application/json'));
$('#exportMacros').onclick=()=>guarded(()=>{const values=draft(); download('route_config_DRAFT_'+fileDate()+'.h','/* BROWSER DRAFT: verify each value against route show 1 / route export.\n   Replace matching RP_ definitions only; this is NOT a complete header.\n   Not written to firmware. */\n'+catalog.map(p=>`#define RP_${p.name.toUpperCase()} ${Math.round(values[p.name]*p.scale)}U`).join('\n')+'\n');});
$('#importProfile').onclick=()=>$('#profileFile').click();
$('#profileFile').onchange=async()=>{
  try {const file=$('#profileFile').files[0];if(!file)return;if(file.size>20000)throw new Error('参数文件过大。');const profile=JSON.parse(await file.text());if(profile.schema!=='car-debug-route/v1'||!['C6.16','C6.33','C6.34','C6.35','C6.36','C6.37','C6.38','C6.39','C6.40','C6.41','C6.42','C6.43','C6.44','C6.45','C6.46','C6.47','C6.48','C6.49','C6.50','C6.51','C6.52','C6.53','C6.54','C6.55','C6.56','C6.57','C6.58','C6.59','C6.60','C6.61'].includes(profile.firmware)||!profile.values||Array.isArray(profile.values))throw new Error('请选择工作台导出的路线参数方案文件。');
    if(profile.firmware==='C6.16'&&profile.values.arm_rough_place===undefined)profile.values.arm_rough_place=profile.values.arm_pick;
    const keys=Object.keys(profile.values);if(keys.length!==catalog.length||keys.some(k=>!catalog.some(p=>p.name===k)))throw new Error('参数项目缺失或存在未知参数。');
    for(const p of catalog){const v=profile.values[p.name];if(typeof v!=='number'||!Number.isFinite(v)||v<p.min||v>p.max||Math.abs(v/p.step-Math.round(v/p.step))>1e-6)throw new Error('数值无效：'+p.name);}
    if(profile.values.arm_tray_pick<=profile.values.arm_drop)throw new Error('托盘取料 h2 应大于放料 h1。');
    catalog.forEach(p=>{$('#rp-'+p.name).value=profile.values[p.name];dirty.add(p.name);updateParameter(p);});routeEditor?.render();toast('已导入网页草稿，尚未向小车发送任何参数。');
  }catch(error){toast('导入失败：'+error.message,true);}finally{$('#profileFile').value='';}
};
const qrSkipButtons=$$('[data-qr-skip]'), pickParallelButton=$('#route2PickParallel');
let qrSkipPending=false;
function renderQrSkip(){
  const enabled=state.qr_skip===true, known=typeof state.qr_skip==='boolean';
  const live=state.live, run=state.route2?.state;
  const busy=state.route?.pending||state.route?.active||run?.pending||run?.active||
    ['queued','scene','submitting'].includes(state.startup?.stage)||
    (live&&(live.fault||live.servo_busy||[live.chassis,live.arm].some(phase=>!['idle','done'].includes(phase))));
  for(const button of qrSkipButtons){
    button.setAttribute('aria-pressed',String(enabled));
    button.textContent=known?`跳过扫码：${enabled?'开':'关'}`:'跳过扫码：等待读取';
    button.title='三条路线共用。开启后仍到扫码点，并由主控提供调试任务码。';
    button.disabled=!state.mine||!state.connected||!known||qrSkipPending||busy;
  }
  const parallel=state.route2?.pick_parallel;
  pickParallelButton.textContent=`取放并行：${parallel==null?'等待读取':parallel?'开':'关'}`;
  pickParallelButton.setAttribute('aria-pressed',String(parallel===true));
  pickParallelButton.disabled=!state.mine||!state.connected||parallel==null||busy;
}
for(const button of qrSkipButtons)button.onclick=async()=>{
  qrSkipPending=true;renderQrSkip();
  statusRefresher.cancel('正在更新扫码模式，取消未发送的状态查询。');
  try{await send(state.qr_skip?'qr skip off':'qr skip on');}
  finally{qrSkipPending=false;renderQrSkip();}
};
pickParallelButton.onclick=()=>state.route2?.pick_parallel?void send('route2 pickparallel off'):review('route2 pickparallel on');
$('#startRoute').onclick=()=>review('route start 1');$('#nextRoute').onclick=()=>review('route next');
form('#route2Forms',[field('M7 修正范围 / mm',20,0,20)],
  '设置M7范围',m7=>`route2 limits 0 0 ${m7} 0`);
$('#rawForm').onsubmit=event=>{event.preventDefault();review($('#rawCommand').value);};
for(const command of ['chassis help','arm help','servo help','arm config show','arm config export','arm cal show','arm speed show','arm preset show','route export','mission reset']) {const b=el('button',command);b.onclick=()=>{$('#rawCommand').value=command;$('#rawCommand').focus();};$('#commandChips').append(b);}
function renderHistory(){$('#historyList').replaceChildren();history.forEach(command=>{const b=el('button',command);b.onclick=()=>{$('#rawCommand').value=command;$('#rawCommand').focus();};$('#historyList').append(b);});}renderHistory();

function addLogs(events){
  events=events.filter(item=>!backgroundTelemetry(item));
  if(!events.length)return;
  for(const item of events){records.push(item);if(routeCapture&&item.id>routeCapture.since&&item.kind==='rx'&&/^#define RP_\w+ \d+U$/.test(item.text)){routeCapture.lines.push(item.text);if(item.text.startsWith('#define RP_ARM_RPM ')&&[26,27].includes(routeCapture.lines.length)){download(`route_config_${routeCapture.mode==='demo'?'DEMO':'DEVICE'}_${fileDate()}.h`,`/* ${routeCapture.mode.toUpperCase()} response from route export. Replace matching definitions only. */\n`+routeCapture.lines.join('\n')+'\n');routeCapture=null;toast('已下载设备宏回包，请核对后替换同名宏。');}}}
  records=records.slice(-4000);renderLogs();
}
function renderLogs(){const filter=$('#logFilter').value,box=$('#logs');box.replaceChildren();for(const item of visibleLogEvents(records,filter)){const line=el('div',undefined,'log-line '+item.kind);const time=el('time',new Date(item.time*1000).toLocaleTimeString('zh-CN',{hour12:false}));line.append(time,el('span',item.kind.toUpperCase(),'kind'),el('span',item.text));box.append(line);}$('#logCount').textContent=visibleLogEvents(records,filter).length+' 条';if($('#autoScroll').checked)box.scrollTop=box.scrollHeight;}
$('#logFilter').onchange=renderLogs;$('#clearLog').onclick=()=>{records=[];renderLogs();};
$('#downloadLog').onclick=()=>download('car-debug-'+state.mode+'-'+fileDate()+'.log',
  `# CarDebugger · 配套固件 ${state.target_firmware||'未知'} · 主控启动版本 ${state.firmware||'未收到'} · ${state.mode}\n`+
  records.map(e=>`${new Date(e.time*1000).toISOString()} [${e.kind.toUpperCase()}] ${e.text}`).join('\n'));
function renderState(){
  const warning=serviceWarning(state.server_build);
  $('#serviceVersionNotice').hidden=!warning;
  $('#serviceVersionNotice').textContent=warning;
  $('#connectionText').textContent=state.connected?state.mode==='demo'?'演示设备已连接':state.port+' 已连接':'设备未连接';$('#liveDot').classList.toggle('on',state.connected);$('#modeTag').textContent=state.mode==='demo'?'模拟回包':state.mode==='serial'?'实车串口':'离线';
  $('#ownerText').textContent=state.mine?'本设备正在控制':state.owner?'另一设备正在控制':'尚未取得控制权';$('#claimButton').textContent=state.mine?'释放控制权':'取得控制权';$('#claimButton').disabled=!!state.owner&&!state.mine;$('#connectButton').textContent=state.connected?(state.mine?'断开设备':'使用当前连接'):(localStorage.getItem('car-port')?'连接 '+localStorage.getItem('car-port'):'连接小车');
  $('#globalNotice').textContent=state.mode==='demo'?'演示模式：所有回包均为模拟；部分指令只记录，不执行。界面演示不能代替固件测试和实车验收。':state.mode==='serial'?'实车已连接。单设备持有控制权；心跳超过 8 秒将尝试发送停止请求。请保留现场停止手段。':'当前未连接设备。可连接演示设备预览，或连接电脑上的串口进行实车调试。';
  vehicleStatus(state);
  route2View(state);
  renderRouteControls(state);renderQrSkip();
  const ack1=state.observed.stop_chassis,ack2=state.observed.stop_arm;$('#stopAck').textContent=ack1&&ack2?'两组停止应答已收到；仍需现场确认停稳。':ack1||ack2?'已收到一组停止应答，仍在等待另一组。':'等待两组电机停止应答后，仍需现场确认停稳。';
  catalog.forEach(updateParameter);
  renderArmCalibration();
  statusRefresher.update();startupPanel.render();
  const scope=state.connected&&state.mine?String(state.generation):null;
  if(scope!==autoReadScope){autoReadScope=scope;if(scope&&state.server_build===WEB_BUILD)void statusRefresher.refresh();}
  mapView.update(state);visionView.update(state);lightView.update();gyroView.update();
  presetView.update(state);quickPrep.render();routeEditor.render();
  const s=state.settings; if(s)$('#speedSettingsSource').textContent=`路线速度：平移 ${state.route_values.drive_rpm??'未读'} / 转向 ${state.route_values.turn_rpm??'未读'} / 机械臂 ${state.route_values.arm_rpm??'未读'} RPM。模块继承值：平移 ${s.linear_rpm} / 转向 ${s.turn_rpm}，M5/M6/M7 ${Object.values(s.arm_rpm).join('/')} RPM。${state.settings_known?.length?'已读项目采用设备回包，其他采用默认值。':'模块尚未读取，显示文档默认。'}`;
  for(const[name,f]of Object.entries(speedForms)){if(!speedDirty.has(name)&&state.route_values[name]!==undefined)f.inputs[0].value=state.route_values[name];f.form.querySelector('button').disabled=!!state.route?.active;}
}
let calibrationSignature='';
function renderArmCalibration(){
  const signature=JSON.stringify(state.arm_cal||{});if(signature===calibrationSignature)return;calibrationSignature=signature;
  const table=el('table'),head=el('thead'),row=el('tr');['轴','换算比例','语义方向 ↔ 驱动方向位','来源'].forEach(v=>row.append(el('th',v)));head.append(row);table.append(head);const body=el('tbody');
  for(const[id,a]of Object.entries(axisMeta)){const live=state.arm_cal?.[id],dir=live?.positive_dir??a.defaultDir,r=el('tr');["M"+id,`${live?.pulses??a.pulses} 脉冲 / ${live?.travel??a.travel} ${a.unit}`,`${a.positive} ↔ ${dir}；${a.negative} ↔ ${1-dir}`,live?(state.mode==='demo'?'演示设备回包':'设备当前回包'):'文档默认 · 尚未读取'].forEach(v=>r.append(el('td',v)));body.append(r);}table.append(body);$('#armCalibrationTable').replaceChildren(table);
}
const mapView=initMap(),visionView=initVision(),presetView=initPresets({review,toast,download});
const lightView=initLightControls({getState:()=>state,api,poll,toast,download});
const vehicleStatus=initVehicleStatus();
let autoReadScope=null;
const statusRefresher=createStatusRefresher({getState:()=>state,send:command=>api('command',{command}),
  report:progress=>{for(const id of ['singleRefreshStatus','route2RefreshStatus']){const node=document.getElementById(id);if(node)node.textContent=progress.message;}}});
const gyroView=initGyroControls({getState:()=>state,api,poll,review,isRefreshing:()=>statusRefresher.running});
const startupPanel=createStartupPanel({api,getState:()=>state,poll,toast,stop,cancelRefresh:()=>statusRefresher.cancel('准备本次启动，取消未发送查询。')});
const route2View=initRoute2(review,async command=>{await api('command',{command,confirmed:true});await poll();},stop);
const quickPrep=initQuickPrep({getState:()=>state,review,send:sendPrepared,stop,toast});
routeEditor=initRouteEditor({getState:()=>state,getCatalog:()=>catalog,
  editParameter:(key,value)=>{const parameter=catalog.find(p=>p.name===key);$('#rp-'+key).value=value;dirty.add(key);updateParameter(parameter);},
  applyParameter,send:sendPrepared,download,review,toast});
routeEditor.switchRoute(document.body.dataset.page==='route2'?2:1);
async function poll(){
  if(!loggedIn||pollBusy)return;pollBusy=true;
  try{state=await api(`state?client=${encodeURIComponent(client)}&since=${cursor}`);cursor=state.cursor;if(state.truncated)toast('记录缓存已截断，部分历史日志不可用。',true);if(state.events.length)addLogs(state.events);renderState();$('#transportText').textContent='本地服务在线 · '+new Date().toLocaleTimeString('zh-CN',{hour12:false});document.body.classList.remove('service-offline');}
  catch(error){document.body.classList.add('service-offline');$('#transportText').textContent='本地服务失联；请检查实车，无法保证停止请求送达';state.mine=false;renderQrSkip();lightView.update();gyroView.update(false);statusRefresher.cancel('后台连接中断，读取取消。');startupPanel.render();quickPrep.render();routeEditor.render();$('#ownerText').textContent='连接中断';vehicleStatus(state,false);route2View(state,false);renderRouteControls(state,false);mapView.setTransport(false);}
  finally{pollBusy=false;}
}
setInterval(poll,350);
setInterval(async()=>{if(!loggedIn||!state.mine||heartbeatBusy)return;heartbeatBusy=true;try{await api('heartbeat',{});}catch(error){state.mine=false;lightView.update();toast('控制心跳中断：'+error.message,true);}finally{heartbeatBusy=false;}},2000);
addEventListener('pagehide',()=>{if(state.mine){const payload=new Blob([JSON.stringify({client})],{type:'application/json'});navigator.sendBeacon('/api/release',payload);}});
try{await loginDone();}catch(error){if(!$('#loginDialog').open)$('#loginDialog').showModal();}
