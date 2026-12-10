export const QUERY_INTERVAL_MS=250;
export const AUTO_QUERIES=Object.freeze(['status','route2 status','arm ref status','route show 1','servo status','obs status']);
const terminal=new Set(['idle','done','fault']);
export function createStatusRefresher({getState,send,wait=ms=>new Promise(resolve=>setTimeout(resolve,ms)),clock=()=>Date.now(),report=()=>{}}){
  let active=null,epoch=0,lastSend=0;
  const context=s=>JSON.stringify([s.generation,s.flow_epoch,s.connected,s.mine]);
  const busy=s=>s.live&&(!terminal.has(s.live.arm)||!terminal.has(s.live.chassis)||s.live.servo_busy)||s.route2?.state?.active||s.route2?.state?.pending||s.route?.active||s.route?.pending;
  const revision=(s,key)=>s.device_meta?.[key]?.revision||0;
  const complete=(command,s,baseline)=>{
    const meta=s.device_meta||{};
    if(command==='status')return revision(s,'live')>baseline&&revision(s,'prep')>baseline;
    if(command==='route2 status')return revision(s,'route2')>baseline&&revision(s,'single')>baseline;
    if(command==='arm ref status')return revision(s,'reference')>baseline;
    if(command==='route show 1')return s.route_parameter_names?.length&&s.route_parameter_names.every(key=>(meta.route_values?.[key]?.revision||0)>baseline);
    if(command==='servo status')return revision(s,'presets')>baseline;
    return revision(s,'scene')>baseline;
  };
  function cancel(reason='读取已取消'){epoch++;report({stage:'canceled',message:reason});}
  function refresh(){
    if(active)return active;
    const initial=getState();if(!initial.connected||!initial.mine||busy(initial)){report({stage:'blocked',message:'连接并取得控制权，等待当前动作结束后再刷新。'});return Promise.resolve(false);}
    const mine=epoch,signature=context(initial),startedRevision=initial.device_meta?.sequence||0;
    const valid=()=>{const s=getState();if(mine!==epoch||context(s)!==signature||busy(s))throw new Error('设备状态已变化，停止后续读取。');return s;};
    const work=async()=>{
      try{
        for(const command of AUTO_QUERIES){
          let state=valid();
          // status already prints live servo presets; never repeat that read.
          if(command==='servo status'&&revision(state,'presets')>startedRevision)continue;
          const remaining=QUERY_INTERVAL_MS-(clock()-lastSend);if(remaining>0)await wait(remaining);
          state=valid();const baseline=state.device_meta?.sequence||0;
          report({stage:'reading',message:'正在读取设备状态',command});
          try{await send(command);}catch(error){
            if(!/发送过快/.test(error.message))throw error;
            await wait(QUERY_INTERVAL_MS);valid();await send(command);
          }
          lastSend=clock();const deadline=clock()+2000;
          while(!complete(command,valid(),baseline)&&clock()<deadline)await wait(50);
          if(!complete(command,valid(),baseline))throw new Error(`读取超时：${command} 的必要回包未齐。`);
        }
        report({stage:'complete',message:'设备状态已同步，按缺项准备后可开始。'});return true;
      }catch(error){report({stage:mine===epoch?'failed':'canceled',message:error.message});return false;}
    };
    active=work().finally(()=>{active=null;});return active;
  }
  return {refresh,cancel,get running(){return !!active;},update(){if(active){const s=getState();if(!s.connected||!s.mine||busy(s))cancel();}}};
}
