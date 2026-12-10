export function correctionText(value) {
  if (!value) return '等待本轮修正回报';
  const actions=[];
  if(value.side) actions.push(`底盘${value.side>0?'右移':'左移'} ${Math.abs(value.side)} mm`);
  if(value.fore) actions.push(`底盘${value.fore>0?'前进':'后退'} ${Math.abs(value.fore)} mm`);
  if(value.rail) actions.push(`M7${value.rail>0?'伸出':'缩回'} ${Math.abs(value.rail)} mm`);
  const wait=value.pending===3?'底盘和M7':value.pending===1?'底盘':value.pending===2?'M7':'';
  const stages={preparing:'等待两侧预检汇合',moving:wait?`等待${wait}到位`:'运动结束',
    settling:'统一停稳后复拍',done:'本组修正完成',stopped:'本组已取消，请核对停止回报'};
  const mode=value.mode==='parallel'?'并行精调':value.mode==='coarse'?'前后粗补位':'单轴精调';
  return `第 ${value.round}/4 轮 · ${mode} · ${actions.join(' + ')} · `+
    `${value.rpm?`底盘 ${value.rpm} RPM · `:''}${value.rail?'M7 150 RPM · ':''}`+
    `${stages[value.state]||'等待状态'} · ${value.elapsed_ms} ms`;
}
