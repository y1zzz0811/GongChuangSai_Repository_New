const $ = id => document.getElementById(id);
const phases = {
  idle: '空闲', done: '已完成', moving: '运动中', pause: '到位缓冲', fault: '故障', stopping: '停止确认中',
  'preflight-stop': '起步检查', config: '核对驱动', options: '核对配置', enable: '使能',
  baseline: '读取起始位置', preload: '下发目标', trigger: '等待同步', 'wait-state': '运动中', 'wait-position': '运动中',
  'wait-qr': '等待扫码', 'wait-operator': '等待摆料', 'wait-work': '工位作业', address: '地址维护', heading: '航向检查',
  reference: '读取机械臂参考', 'check-lift': '校验 M6 顶部',
};

function motorCards(id, labels) {
  return labels.map(label => {
    const card = document.createElement('div'), name = document.createElement('span');
    const value = document.createElement('strong'), unit = document.createElement('small');
    name.textContent = label;
    unit.textContent = 'RPM';
    card.append(name, value, unit);
    $(id).append(card);
    return value;
  });
}

export function initVehicleStatus() {
  const wheels = motorCards('wheelRpmCards', ['M1','M2','M3','M4']);
  const axes = motorCards('armRpmCards', ['M5 回转','M6 升降','M7 导轨']);
  function pill(id, text, tone) {
    $(id).textContent = text;
    $(id).dataset.tone = tone;
  }
  return function update(state, transport = true) {
    const connected = transport && state.connected;
    const now = state.server_time;
    const fresh = sample => connected && sample && now - sample.at <= 2;
    const live = fresh(state.live) ? state.live : null;
    const reading = key => {
      const value = state.safety?.[key];
      return connected && value && (!state.live || fresh(value)) ? value.value : undefined;
    };
    const armed = reading('armed'), fault = reading('fault');
    const clear = connected ? state.clear_result : null;
    const cleared = clear?.outcome === 'cleared' && (state.observed.fault?.at ?? 0) <= clear.at;
    pill('armedState', armed === undefined ? '未知' : armed ? '已解锁' : '未解锁', armed ? 'armed' : 'neutral');
    pill('faultState', fault === undefined ? '未知' : fault ? '故障已锁存' : cleared ? '故障已清除' : '无锁存故障',
      fault === undefined ? 'neutral' : fault ? 'fault' : 'good');
    $('clearResult').textContent = clear?.outcome === 'cleared' ? '最近一次清除已确认。需要时重新建立舵机参考和解锁。'
      : clear?.outcome === 'rejected' ? '清除未成功。请核对两组停止应答、停稳状态和故障原因。'
      : clear?.outcome === 'pending' ? (now - clear.at > 2 ? '未收到清除确认，请核对当前状态。' : '等待固件确认清除…') : '';
    document.querySelectorAll('[data-live-action]').forEach(button => button.disabled = !connected || !state.mine);
    $('statusSource').textContent = !connected ? '设备离线 · 等待连接' : state.mode === 'demo' ? '演示设备 · 模拟回包'
      : live ? '主控实时回报 · 约每 0.3 秒' : state.live ? '实时回报已过期' : '等待实时回报 · 旧固件可用「查询整车状态」';
    const observedPhase = key => connected && !state.live ? state.observed[key]?.text.match(/state=(\S+)/)?.[1] : undefined;
    $('chassisState').textContent = phases[live?.chassis || observedPhase('chassis')] || '—';
    $('armState').textContent = phases[live?.arm || observedPhase('arm')] || '—';
    const wheelData = fresh(state.motion) ? state.motion.wheel_rpm_milli : null;
    const axisData = fresh(state.axes) ? state.axes.rpm_milli : null;
    for (const [cards, data] of [[wheels,wheelData],[axes,axisData]]) {
      cards.forEach((card,i) => card.textContent = data?.[i] == null ? '—' : (data[i] / 1000).toFixed(1));
    }
    $('chassisTime').textContent = wheelData ? '编码器测速 · 转速大小' : '等待轮速 · 仅在运动期间采样';
    $('armTime').textContent = axisData ? '编码器测速 · 未参与或未采样的轴显示 —' : '等待轴速 · 需 C6.18，运动期间采样';
    const servo = connected && !state.live ? state.observed.servo?.text.match(/S1=(\d+) us S2=(\d+) us busy=([01])/) : null;
    const pwm = live?.pwm || servo?.slice(1,3).map(Number);
    pill('overviewFault', fault === undefined ? '等待回包' : fault ? '故障已锁存' : '无锁存故障',
      fault === undefined ? 'neutral' : fault ? 'fault' : 'good');
    $('overviewArm').textContent = armed === undefined ? '等待回包' : armed ? '已解锁' : '未解锁';
    for (const channel of [1,2]) {
      const pulse=pwm?.[channel-1];
      $(`overviewS${channel}`).textContent = pulse == null ? '等待回包' : pulse ? `${pulse} µs` : '未输出';
    }
    $('servoState').textContent = pwm ? pwm.map((v,i)=>'S'+(i+1)+' '+(v ? v+' µs' : '未输出')).join('　') : '等待回包';
    $('servoTime').textContent = pwm && (live?.servo_busy || servo?.[3]==='1') ? 'PWM 渐变中' : '脉宽为当前输出';
    const known = connected ? state.settings_known : [], settings = state.settings, targets = [];
    if (known.includes('chassis')) targets.push(`底盘平移 ${settings.linear_rpm} / 转向 ${settings.turn_rpm} RPM`);
    if (known.includes('arm')) targets.push(`机械臂默认 ${[5,6,7].map(axis=>settings.arm_rpm[axis]).join(' / ')} RPM`);
    if (known.includes('servo')) targets.push(`S1 / S2 ${settings.s1_speed} / ${settings.s2_speed} °/s`);
    $('vehicleSpeedSettings').textContent = targets.join('　·　') || '点击「查询整车状态」读取';
    const detail = connected && state.observed.fault;
    $('faultDetail').hidden = !detail || fault !== true;
    $('faultDetail').textContent = detail?.text || '';
    $('overviewFaultDetail').hidden = !detail || fault !== true;
    $('overviewFaultDetail').textContent = detail?.text || '';
  };
}
