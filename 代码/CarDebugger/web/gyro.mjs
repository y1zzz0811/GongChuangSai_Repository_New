const QUERY_INTERVAL_MS = 1000;
const FALLBACK_AGE_MS = 550;
const MODE_TEXT = {off:'航向已停用', monitor:'观测模式', correct:'校正模式'};
const RATE_HZ = {1:0.2,2:0.5,3:1,4:2,5:5,6:10,7:20,8:50,9:100,11:200};
const POINT_RESULT = {
  observed:'已观测', pilot_off:'补角未启用', within_trigger:'偏差小，已继续',
  imu_unavailable:'缺少新鲜读数', no_reference:'基准缺失或失效', unstable:'样本未稳定',
  angle_limit:'偏差超过 5°', unconfirmed:'两次读数未确认偏差', accepted:'已受理补角',
  triggered:'正在补角', wheels_arrived:'等待底盘原有停稳', resampled:'已复测',
  passed:'补角达标', budget:'补角时间额度用完', angle_budget:'补角角度额度用完',
  trim_cancelled:'已取消未触发的补角', reverse_response:'实测转向相反', no_progress:'残差未明显减小',
  angle_jump:'实测转角异常', scene_or_pose:'暂不适合补角', trim_unavailable:'底盘未受理补角',
  resolution:'低于可执行角度', fault:'驱动故障', stopped:'已停止',
};
const ACQUISITION = {read:'I²C 读失败',timeout:'接收超时',late_reply:'回调超时',
  busy:'I²C 总线忙',start:'I²C 启动失败',yaw_jump:'航向数据跳变'};
const RECOVERY = {scl_low:'SCL 拉低',sda_low:'SDA 拉低',clearing:'正在释放总线',
  init_failed:'I²C 初始化失败',deinit_failed:'I²C 复位失败'};

export function formatAngle(milli, unit='°') {
  if (!Number.isFinite(milli)) return '—';
  const degrees = milli/1000;
  return (Math.abs(degrees)<0.005?'0.00':degrees.toFixed(2))+unit;
}

function samplingEnabled(gyro) {
  return gyro?.enabled ?? (!!gyro?.mode && gyro.mode!=='off');
}

export function shouldReadGyro(gyro) {
  if (!gyro?.mode) return true;
  return samplingEnabled(gyro) && (!gyro.sample || gyro.sample.age_ms>=FALLBACK_AGE_MS);
}

const ZERO_BLOCK = {
  off:'请先开启陀螺仪。',
  no_sample:'没有新鲜角度，请检查 I²C 连接和采集错误。',
  config:'校正模式需要模块回读六轴、100 Hz。',
  warmup:'正在预热。保持车身静止，连续采样约 10 秒后再设基准。',
  unstable:'静止检测未通过。将车头对准标线并等底盘停稳。',
};

export function relativeAngle(yaw, reference) {
  return ((yaw-reference+180000)%360000+360000)%360000-180000;
}

export function recordTurn(record, samples) {
  for (const sample of samples) {
    if (sample.at<=record.at) continue;
    if (sample.at-record.at>1.4) record.gap=true;
    record.at=sample.at;
    record.change=relativeAngle(sample.yaw_mdeg,record.start);
    if (Math.abs(record.change)>Math.abs(record.peak)) record.peak=record.change;
  }
}

export function initGyroControls({getState, api, poll, review, isRefreshing}) {
  const panel=document.getElementById('gyroPanel');
  const find=selector=>panel.querySelector(selector);
  const modeSelect=find('#gyroMode'),readButton=find('[data-gyro-read]');
  const toggleButton=find('[data-gyro-toggle]'),pilotButton=find('[data-gyro-pilot]');
  const routePanel=find('#gyroRoute'),approachStatus=find('#gyroApproach');
  const targetAngle=find('#gyroTarget'),measuredAngle=find('#gyroMeasured'),angleError=find('#gyroError');
  const testForm=find('#gyroTestForm'),testAngle=find('#gyroTestAngle'),testStatus=find('#gyroTestStatus');
  const testLabel=find('#gyroTestLabel');
  const testButton=testForm.querySelector('[type="submit"]');
  const zeroButton=find('[data-gyro-zero]'),checkButton=find('[data-gyro-check]');
  const startButton=find('[data-gyro-start]'),endButton=find('[data-gyro-end]');
  const heading=find('#gyroAngle'),rate=find('#gyroRate'),status=find('#gyroStatus'),detail=find('#gyroSample');
  const algorithm=find('#gyroAlgorithm'),output=find('#gyroOutputRate'),reference=find('#gyroReference');
  const relative=find('#gyroRelative'),notice=find('#gyroNotice'),turnInfo=find('#gyroTurnInfo');
  const turnStart=find('#gyroTurnStart'),turnPeak=find('#gyroTurnPeak'),turnEnd=find('#gyroTurnEnd');
  let scope, observedMode, pending, reading, turn, detected=false, lastRead=-Infinity;
  let feedback='', failed=false, reread=false, online=true;

  function measure(state) {
    return online && state.connected && samplingEnabled(state.gyro)?state.gyro?.sample:null;
  }

  function busy(state) {
    const live=state.live, gyro=state.gyro;
    return gyro?.phase==='trim' || gyro?.phase==='sample' || gyro?.test?.stage==='pending' || state.route?.active ||
      state.route2?.state?.active || state.route2?.state?.pending ||
      (live && (live.fault || live.servo_busy ||
        [live.chassis,live.arm].some(phase=>phase && !['idle','done'].includes(phase))));
  }

  function report(text='', error=false) {
    feedback=text;
    failed=error;
  }

  function render() {
    const state=getState(),gyro=online&&state.connected?state.gyro:null, sample=measure(state);
    const mode=gyro?.mode, enabled=samplingEnabled(gyro), independent=typeof gyro?.enabled==='boolean';
    const inMotion=busy(state);
    const canSend=online&&state.connected&&state.mine;
    const cooling=gyro?.command_cooldown;
    modeSelect.disabled=!canSend||!mode||pending!=null||reading!=null||inMotion||cooling;
    modeSelect.value=mode||'';
    const testing=gyro?.test?.stage==='pending';
    toggleButton.hidden=!independent;
    toggleButton.disabled=!canSend||pending!=null||reading!=null||cooling;
    toggleButton.textContent=enabled?'停止采集':'开启采集';
    routePanel.hidden=!independent;
    pilotButton.disabled=!canSend||pending!=null||inMotion||cooling||(!gyro?.pilot&&mode!=='correct');
    pilotButton.textContent=gyro?.pilot?'关闭粗加工进站补角':'启用粗加工进站补角';
    const approach=gyro?.approach, angles=gyro?.live??approach;
    targetAngle.textContent=formatAngle(angles?.target);
    measuredAngle.textContent=formatAngle(angles?.measured);
    angleError.textContent=formatAngle(angles?.error);
    const elapsed=(approach?.iteration??0)>0&&Number.isFinite(approach?.ms)?` · ${approach.ms} ms`:'';
    approachStatus.textContent=approach?`路线 ${approach.route} 上次进站 · ${POINT_RESULT[approach.event]||'已记录'}${elapsed}`:
      gyro?.pilot?'已启用，等待进站前检查。':'进站补角关闭。';
    readButton.disabled=!canSend||reading!=null||pending!=null||testing;
    zeroButton.disabled=!canSend||!enabled||!sample||pending!=null||reading!=null||inMotion||cooling;
    checkButton.disabled=!canSend||!enabled||pending!=null||reading!=null||testing||cooling;
    heading.textContent=formatAngle(sample?.yaw_mdeg);
    rate.textContent=formatAngle(sample?.rate_mdps,'°/s');
    const diagnostics=gyro?.diagnostics;
    detail.textContent=sample?[ `样本年龄 ${sample.age_ms} ms`, `采集错误 ${sample.errors} 次`,
      Number.isFinite(diagnostics?.first_ms)?`首个样本 ${diagnostics.first_ms} ms`:''].filter(Boolean).join(' · '):
      enabled?[ACQUISITION[diagnostics?.last_error],RECOVERY[diagnostics?.recovery],
        diagnostics?.errors?`采集错误 ${diagnostics.errors} 次`:''].filter(Boolean).join(' · '):'';
    const alg=sample?.alg;
    algorithm.textContent=alg===0?'九轴（磁场参考）':alg===1?'六轴（相对航向）':'—';
    algorithm.dataset.tone=alg===0?'warn':'normal';
    const rateCode=sample?.rate_code;
    output.textContent=RATE_HZ[rateCode]?`${RATE_HZ[rateCode]} Hz`:rateCode==null?'—':`代码 ${rateCode}`;
    reference.textContent=gyro?.zero_valid?(gyro.prepared?'已记录':'当前会话有效'):gyro?.zero_valid===false?'未记录／已失效':'—';
    relative.textContent=formatAngle(gyro?.relative?.angle_mdeg);
    const message=!online?'后台连接中断':
      !state.connected?'连接主控后读取陀螺仪':
      !mode?(detected?'等候主控回报':'待查询主控陀螺仪状态'):
      enabled?(sample?'实时采样':'等待新鲜的 IMU 读数'):'采样已停止';
    const controls=canSend?(inMotion?'整车空闲后可切换或设基准':''):(online&&state.connected?'只读 · 请先取得控制权':'');
    const text=[state.connected&&online&&state.mode==='demo'?'演示':null,MODE_TEXT[mode],message,controls]
      .filter(Boolean).join(' · ');
    if(status.textContent!==text)status.textContent=text;
    const configHint=alg===0?'当前回读为九轴模式。比赛场地请使用已验证的六轴配置。':
      enabled?(ZERO_BLOCK[gyro?.zero_state]||''):'';
    const hint=feedback||configHint;
    if(notice.textContent!==hint)notice.textContent=hint;
    notice.dataset.tone=failed||(!feedback&&alg===0)?'error':'normal';

    const test=gyro?.test;
    const block=gyro?.test_block;
    testButton.disabled=!canSend||inMotion||pending!=null||reading!=null||cooling||block!=='';
    testLabel.textContent=independent?'指令角（°，左负右正）':'目标角（°，左负右正）';
    testAngle.min=independent?'-2':'-5';
    testAngle.max=independent?'2':'5';
    const result=test&&({
      pending:'等待主控返回测试结果…',
      passed:`测试完成 · 残差 ${formatAngle(test.error_mdeg)}`,
      measured:`指令 ${formatAngle(test.target_mdeg)} · 实转 ${formatAngle(test.moved_mdeg)} · 残差 ${formatAngle(test.error_mdeg)}`,
      skipped:`测试结束 · ${POINT_RESULT[test.reason]||'请检查主控回包'}`,
      stopped:'测试已停止。',
      fault:'测试因主控故障结束，请查看日志。',
      blocked:'主控未启动测试，请核对校正模式、IMU 读数和整车状态，详情见日志。',
      uncertain:'未收到最终结果，请确认实车已停稳。',
    })[test.stage];
    const testMessage=[result,(!testing&&(block||(!gyro?'连接主控后可测试。':'')))||null].filter(Boolean).join(' ');
    if(testStatus.textContent!==testMessage)testStatus.textContent=testMessage;

    startButton.disabled=!sample||inMotion;
    endButton.disabled=!sample||inMotion||!turn||turn.done;
    turnStart.textContent=formatAngle(turn?.start);
    turnPeak.textContent=formatAngle(turn?.peak);
    turnEnd.textContent=formatAngle(turn?.change);
    turnInfo.textContent=!turn?'在标线处记录起点，转动后等车停稳再记录终点。':
      turn.gap?'本次采样有间断，峰值可能漏记。':
      turn.done?'已记录终点。可重新记录起点复测。':'正在记录。转向后待车停稳，再记录终点。';
  }

  async function read(manual=false) {
    const state=getState();
    if (!online||!state.connected||!state.mine||reading||pending||state.gyro?.test?.stage==='pending') return;
    if (!manual&&(isRefreshing()||performance.now()-lastRead<QUERY_INTERVAL_MS)) return;
    const token={};
    reading=token;
    lastRead=performance.now();
    detected=true;
    if (manual) report();
    render();
    try {
      await api('command',{command:'imu status'});
      if (reading===token) void poll();
    } catch(e) {
      if (reading!==token) return;
      if (manual) report(e.message,true);
      else if (e.message.includes('发送过快')) detected=!!getState().gyro?.mode;
    } finally {
      if (reading===token) {reading=null;render();}
    }
  }

  async function send(command,target=null,field='mode') {
    const request={command,target,field,revision:getState().gyro?.revision??0,acceptedAt:null};
    pending=request;
    report(target!==null?'等待主控确认设置…':command==='heading check'?'正在检查航向…':command==='imu zero'?'等待主控记录基准…':'');
    render();
    try {
      await api('command',{command});
      if (pending===request) {
        request.acceptedAt=performance.now();
        void poll();
      }
    } catch(e) {
      if (pending===request) {pending=null;report(e.message,true);}
    } finally {
      render();
    }
  }

  readButton.onclick=()=>void read(true);
  toggleButton.onclick=()=>{
    if (toggleButton.disabled) return;
    const target=!samplingEnabled(getState().gyro);
    void send(target?'imu on':'imu off',target,'enabled');
  };
  pilotButton.onclick=()=>{
    if (pilotButton.disabled) return;
    if (getState().gyro?.pilot) void send('heading pilot off',false,'pilot');
    else review('heading pilot on');
  };
  modeSelect.onchange=()=>{
    if (modeSelect.disabled||!modeSelect.value) return;
    const target=modeSelect.value;
    void send(`heading mode ${target}`,target);
  };
  testForm.onsubmit=event=>{
    event.preventDefault();
    if (testButton.disabled||!testAngle.reportValidity()) return;
    const angle=Number(testAngle.value), single=typeof getState().gyro?.enabled==='boolean';
    if (single&&Math.abs(angle)<0.1) {
      report('单次指令角绝对值需在 0.1° 到 2° 之间。',true);
      render();
      return;
    }
    review(`heading ${single?'measure':'test'} ${angle.toFixed(3)}`);
  };
  zeroButton.onclick=()=>{if(!zeroButton.disabled)void send('imu zero');};
  checkButton.onclick=()=>{if(!checkButton.disabled)void send('heading check');};
  startButton.onclick=()=>{
    const sample=measure(getState());
    if (startButton.disabled||!sample) return;
    turn={start:sample.yaw_mdeg,at:sample.at,peak:0,change:0,gap:false,done:false};
    render();
  };
  endButton.onclick=()=>{
    const state=getState(),sample=measure(state);
    if (endButton.disabled||!sample) return;
    recordTurn(turn,[...(state.gyro?.recent??[]),sample]);
    turn.done=true;
    render();
  };

  function updateRequest(state) {
    if (!pending) return;
    const gyro=state.gyro;
    const {target,field,command,revision,acceptedAt}=pending;
    const elapsed=acceptedAt===null?0:performance.now()-acceptedAt;
    if (target!==null&&gyro?.[field]===target&&gyro.revision>revision) {
      report();
      pending=null;
    } else if ((gyro?.rejected_revision??0)>revision) {
      report('主控拒绝操作，请等整车停稳并排除故障后重试。',true);
      pending=null;
    } else if (command==='imu zero'&&(gyro?.zero_reply?.revision??0)>revision) {
      const zero=gyro.zero_reply;
      if (zero.ok) report(`主控基准已记录，Z 轴零偏 ${formatAngle(zero.bias_mdps,'°/s')}。`);
      else report(ZERO_BLOCK[zero.reason]||'设基准未通过。请确认读数新鲜、车身停稳。',true);
      pending=null;
    } else if (command==='heading check'&&(gyro?.relative?.revision??0)>revision) {
      report('已更新主控检查角。');
      pending=null;
    } else if (command==='heading check'&&elapsed>650&&(gyro?.status_revision??0)>revision) {
      report(!gyro.zero_valid?
        '主控没有待用基准。停稳后先设基准；电机转角测试请用下方的转角对照。':
        '主控未返回相对角。请等车停稳并确认有新鲜读数后再试。',true);
      pending=null;
    } else if (elapsed>2500) {
      report('未收到主控确认。',true);
      reread=target!==null;
      pending=null;
    }
  }

  return {update(available=true) {
    online=available;
    const state=getState(),gyro=state.gyro;
    const key=`${available}:${state.connected}:${state.mine}:${state.generation}`;
    if (key!==scope||(observedMode&&!gyro?.mode)) {
      scope=key;
      pending=reading=turn=null;
      detected=reread=false;
      lastRead=-Infinity;
      report();
    }
    observedMode=gyro?.mode;
    if (turn&&!turn.done) {
      if (!samplingEnabled(gyro)) turn=null;
      else recordTurn(turn,gyro?.recent??[]);
    }
    updateRequest(state);
    render();
    if (!available||document.hidden||panel.closest('.page')?.hidden) return;
    if (reread) {
      if (!reading&&!isRefreshing()&&performance.now()-lastRead>=QUERY_INTERVAL_MS) {
        reread=false;
        void read(true);
      }
    } else if (shouldReadGyro(gyro)||(['warmup','unstable','config'].includes(gyro?.zero_state)&&gyro?.enabled==null)) void read();
  }};
}
