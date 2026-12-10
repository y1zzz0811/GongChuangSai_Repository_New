const DEFAULT_PRESETS = [1050, 1650, 2320];
export const WEB_BUILD = '2026-12-10-C6.67-A23';
export function backgroundTelemetry(event) {
  if (event.kind === 'tx') return String(event.text).trim() === 'imu status';
  return event.kind === 'rx' && /^@(?:state|prep|axes|motion|lift|r2mode|r2trial|r2single|r2state|r2nav|r2decision|r2choice|r2align|armwait)(?:\s|$)/
    .test(String(event.text).trim().replace(/^(?:>\s*)+/, ''));
}
export function visibleLogEvents(events, kind='all') {
  return events.filter(event=>!backgroundTelemetry(event)&&(kind==='all'||event.kind===kind));
}
export function serviceWarning(build) {
  return build === WEB_BUILD ? '' : '本地服务尚未加载网页更新。请在小车停稳后关闭旧服务，再重新启动工作台；刷新网页不能代替重启服务。';
}
export function servoSetupBlock(state, channel) {
  if (!state.connected || !state.mine) return '请先连接设备并取得控制权。';
  const live = state.live;
  const demoServo = state.mode==='demo' && state.observed?.servo?.text.match(/S1=(\d+) us S2=(\d+) us busy=([01])/);
  if ((!live && !demoServo) || (live && state.mode !== 'demo' && state.server_time - live.at > 2)) return '请先读取最新设备状态。';
  if (live?.fault || state.mode==='demo' && state.safety?.fault?.value) return '请先排除设备故障。';
  if (live?.pwm?.[channel - 1] || demoServo && Number(demoServo[channel])) return `S${channel} 已建立输出参考，正常操作请使用开合、槽位或脉宽指令。`;
  if (demoServo?.[3]==='1' || live && (live.servo_busy || !['idle','done'].includes(live.arm) || !['idle','done'].includes(live.chassis)) ||
      state.route?.active || state.route?.pending || state.route2?.state?.active || state.route2?.state?.pending ||
      state.route2?.state?.mission === 1) return '请等待当前动作或任务结束。';
  return '';
}
const $ = id => document.getElementById(id);

export function initPresets({review,toast,download}) {
  let state = {};
  let dirty = false;
  let referenceKey = '';
  const inputs = DEFAULT_PRESETS.map((value, i) => {
    const card = document.createElement('div');
    const label = document.createElement('label');
    label.textContent = '状态 ' + (i + 1);
    const input = Object.assign(document.createElement('input'), {
      type: 'number', min: 500, max: 2500, step: 1, value,
      required: true, id: 's2Preset' + (i + 1),
    });
    input.oninput = () => { dirty = true; };
    label.append(input);
    const button = document.createElement('button');
    button.textContent = '试测此脉宽';
    button.onclick = () => { if (input.reportValidity()) review('servo pulse s2 ' + input.value); };
    card.append(label, button);
    $('s2PresetInputs').append(card);
    return input;
  });

  const save = $('saveS2Presets');
  $('useDefaultS2Presets').onclick = () => {
    dirty = true;
    inputs.forEach((input, i) => { input.value = DEFAULT_PRESETS[i]; });
  };
  save.onclick = () => {
    if (!inputs.every(input => input.reportValidity())) return;
    const values = inputs.map(input => Number(input.value));
    if (!(values[0] < values[1] && values[1] < values[2])) {
      return toast('三状态脉宽需递增，请核对顺序。',true);
    }
    review('servo preset s2 ' + values.join(' '));
  };
  $('downloadS2Presets').onclick = () => {
    const values = state.servo_presets?.values;
    if (!values) return toast('请先读取设备预设。',true);
    const macros = values.map((value, i) => '#define SERVO_TRAY_' + (i + 1) + '_US ' + value + 'U');
    const header = '/* Replace matching definitions in servo_config.h. RAM readback; ' + state.mode + ' */';
    download('servo_tray_' + (state.mode === 'demo' ? 'DEMO' : 'DEVICE') + '.h',
      [header, ...macros, ''].join('\n'));
  };

  function renderReference(values) {
    const select = $('s2ReferencePulse');
    const key = values?.join('/') || '';
    if (key !== referenceKey) {
      referenceKey = key;
      const slot = Math.max(0, select.selectedIndex);
      const options = (values || []).map((value, i) =>
        new Option('槽位 ' + (i + 1) + ' · ' + value + ' µs', value));
      select.replaceChildren(...options);
      if (options.length) select.selectedIndex = slot;
    }
    select.disabled = !values;
    const reason=servoSetupBlock(state,2);
    $('s2SetupButton').disabled = !values || !!reason;
    $('s2SetupButton').title=reason;
    const referenceSource = $('s2ReferenceSource');
    if (!values) {
      referenceSource.textContent = 'S2 等待设备预设。请点击「读取设备预设」。';
    } else if (key !== DEFAULT_PRESETS.join('/')) {
      referenceSource.textContent = '设备生效值是 ' + values.join(' / ') +
        ' µs，新固件默认值是 ' + DEFAULT_PRESETS.join(' / ') +
        ' µs。要用新值，先在上方点「填入新默认值」，再写入 RAM。';
    } else {
      referenceSource.textContent = '已读取设备生效值 ' + values.join(' / ') + ' µs。';
    }
  }

  return {update(next) {
    state = next;
    const values = state.connected ? state.servo_presets?.values : undefined;
    const capability = state.capabilities?.includes('preset-s2-v1');
    if (values && inputs.every((input, i) => Number(input.value) === values[i])) dirty = false;
    if (values && !dirty) inputs.forEach((input, i) => { input.value = values[i]; });
    DEFAULT_PRESETS.forEach((value, i) => {
      $('s2State' + (i + 1)).textContent = (values?.[i] ?? value) + ' µs' + (values ? ' · 设备' : ' · 默认');
    });
    save.disabled = !capability || !state.mine || state.route?.active;
    save.textContent = capability ? '写入三状态到 RAM' : '写入三状态 · 等待设备能力';
    $('s2PresetSource').textContent = values ? '设备预设 ' + values.join(' / ') + ' µs。' +
      (dirty ? '输入框内的草稿待写入。' : '') : '设备预设尚未读取。';
    renderReference(values);
    const block=servoSetupBlock(state,1);
    $('s1SetupButton').disabled=!!block;
    $('s1SetupButton').title=block;
    const claw=state.servo_claw;
    const selector=$('s1ReferencePulse');
    if(claw && selector.dataset.presets!==`${claw.open}/${claw.close}`){
      selector.replaceChildren(new Option(`关 · ${claw.close} µs`,claw.close),new Option(`开 · ${claw.open} µs`,claw.open));
      selector.dataset.presets=`${claw.open}/${claw.close}`;
    }
    selector.disabled=!!block;
  }};
}
