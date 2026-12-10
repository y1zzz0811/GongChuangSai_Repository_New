export const clamp=(v,lo=0,hi=1)=>Math.max(lo,Math.min(hi,v));
export function mix(a,b,t){return a+(b-a)*t;}
export function feedbackProgress(permille,age,rate){
  return clamp(permille/1000+clamp(age,0,.35)*Math.max(0,rate),0,.98);
}
export function blendArm(a,b,t){const value={};for(const key of ['rotate','down','rail','claw','claw_us'])value[key]=mix(a?.[key]??0,b?.[key]??a?.[key]??0,t);return value;}
export function sampleEntry(entry,progress){
  const t=clamp(progress),a=entry.start,b=entry.end;
  return {position:{x:mix(a.x,b.x,t),y:mix(a.y,b.y,t),heading:entry.kind==='rotation'?a.heading+entry.heading_delta*t:a.heading},
    arm:blendArm(entry.arm_start,entry.arm_end,t),entry,progress:t,
    speed_mm_s:entry.kind==='translation'?entry.speed_mm_s:0,turn_deg_s:entry.kind==='rotation'?entry.turn_deg_s:0,rpm:entry.rpm||0};
}
export function sampleTimeline(timeline,seconds){
  const time=clamp(seconds,0,timeline.duration),entries=timeline.entries;
  let entry=entries.find(e=>time<e.at+e.duration)||entries[entries.length-1];
  return sampleEntry(entry,(time-entry.at)/entry.duration);
}
export function timeForStep(timeline,step){
  if(step<=0)return 0;if(step>=timeline.entries.at(-1).step)return timeline.duration;
  const whole=Math.floor(step),fraction=step-whole,entries=timeline.entries.filter(e=>e.step===whole+1);
  if(!entries.length)return timeline.duration;
  const start=entries[0].at,end=entries.at(-1).at+entries.at(-1).duration;
  return start+(end-start)*fraction;
}
