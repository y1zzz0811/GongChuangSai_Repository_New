const colors={red:'红色',yellow:'黄色',blue:'蓝色',green:'绿色',black:'黑色',cyan:'浅蓝',unknown:'未知'};
const fills={red:'#c4554d',yellow:'#d4b33c',blue:'#547fb1',green:'#4f9875',black:'#35434b',cyan:'#70c1cb',unknown:'#89978f'};
const shapes={cylinder:'圆柱',cube:'方形体',triangle:'三角形',sphere:'球体',cone:'锥体',unknown:'未知'};
const make=(tag,text,cls)=>{const n=document.createElement(tag);if(text!==undefined)n.textContent=text;if(cls)n.className=cls;return n;};
const sample={frame_id:42,latency_ms:36,task_code:'156+123+516+231',offset_mm:[4.2,-1.8],detections:[{color:'red',shape:'cylinder',confidence:.96,bbox:[.12,.32,.18,.35]},{color:'black',shape:'cylinder',confidence:.93,bbox:[.42,.29,.18,.36]},{color:'cyan',shape:'cylinder',confidence:.91,bbox:[.72,.33,.17,.33]}]};

export function initVision(){
  let state={},demo=false;
  document.querySelector('#visionSample').onclick=()=>{demo=true;render();};
  document.querySelector('#visionLive').onclick=()=>{demo=false;render();};
  function render(){
    const frame=demo?sample:state.vision,age=frame&&!demo?Math.max(0,(state.server_time||Date.now()/1000)-frame.at):0;
    const stale=!demo&&frame&&(!state.connected||age>3);
    document.querySelector('#visionConnection').textContent=demo?'演示结果':frame?stale?'数据已过期':'接收中':'未接入';
    document.querySelector('#visionAge').textContent=demo?'仅网页样例 · 没有相机帧':frame?`帧 ${frame.frame_id} · 延迟 ${frame.latency_ms} ms · ${age.toFixed(1)} 秒前`:'等待 @vision 帧；当前固件未输出';
    document.querySelector('#visionCode').textContent=frame?.task_code||'—';
    document.querySelector('#visionCount').textContent=frame?frame.detections.length+(stale?'（旧帧）':''):'—';
    const p=state.pose,poseStale=p&&(!state.connected||state.server_time-p.at>3);
    document.querySelector('#visionPoseStatus').textContent=p?poseStale?'数据已过期':'接收中':'未接入';
    document.querySelector('#visionPoseSource').textContent=p?`${p.source} · (${p.x_mm}, ${p.y_mm}) mm`:'等待完成地图坐标标定与数据接入';
    document.querySelector('#visionOffset').textContent=frame?.offset_mm?`${frame.offset_mm[0]} / ${frame.offset_mm[1]} mm${demo?' · 演示':stale?' · 旧帧':''}`:'未接入';
    const task=frame?.task_code||'',ok=/^[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}$/.test(task);
    document.querySelector('#visionCodeDetail').textContent=ok?`任务码拆分：第一批颜色 ${task.split('+')[0]} → 工位 ${task.split('+')[1]}；第二批颜色 ${task.split('+')[2]} → 工位 ${task.split('+')[3]}。颜色编号 1红 / 2黄 / 3蓝 / 4绿 / 5黑 / 6浅蓝。此处显示不表示固件已采用。`:task?'任务码格式尚未核对。':'任务码等待视觉数据；也可单独查询主控 qr status。';
    const canvas=document.querySelector('#visionCanvas');canvas.replaceChildren();
    const svg=document.createElementNS('http://www.w3.org/2000/svg','svg');svg.setAttribute('viewBox','0 0 640 400');svg.setAttribute('aria-label',demo?'演示目标框，无真实图像':'相机图像尚未接入');
    const append=(tag,attrs,text)=>{const n=document.createElementNS(svg.namespaceURI,tag);for(const[k,v]of Object.entries(attrs))n.setAttribute(k,String(v));if(text)n.textContent=text;svg.append(n);};
    append('rect',{x:0,y:0,width:640,height:400,fill:'#eaf0e9'});
    for(let x=0;x<=640;x+=40)append('line',{x1:x,y1:0,x2:x,y2:400,stroke:'#dae3d7','stroke-width':1});
    for(let y=0;y<=400;y+=40)append('line',{x1:0,y1:y,x2:640,y2:y,stroke:'#dae3d7','stroke-width':1});
    append('text',{x:320,y:62,'text-anchor':'middle',fill:'#6a8171','font-size':16},demo?'演示目标框 · 无相机画面':frame?'识别结果投影 · 图像流待接入':'相机尚未接入');
    append('text',{x:320,y:370,'text-anchor':'middle',fill:'#6a8171','font-size':13},stale?'旧帧保留，不用于动作':demo?'仅展示界面，不参与运动控制':'等待真实图像与经过标定的识别结果');
    for(const d of frame?.detections||[]){const[x,y,w,h]=d.bbox;append('rect',{x:x*640,y:y*400,width:w*640,height:h*400,fill:'none',stroke:fills[d.color],'stroke-width':3,'stroke-dasharray':stale?'8 6':'none'});append('text',{x:x*640,y:y*400-10,fill:fills[d.color],'font-size':14},`${colors[d.color]} ${(d.confidence*100).toFixed(0)}%`);}
    canvas.append(svg);
    const holder=document.querySelector('#visionDetections');holder.replaceChildren();
    if(!frame){holder.append(make('p','尚无识别结果。连接视觉模块后显示颜色、形状、置信度及归一化目标框。','muted'));}
    else {const table=make('table'),head=make('thead'),tr=make('tr');for(const h of ['目标','颜色 / 形状','置信度'])tr.append(make('th',h));head.append(tr);table.append(head);const body=make('tbody');frame.detections.forEach((d,i)=>{const row=make('tr');for(const v of [i+1,colors[d.color]+' / '+shapes[d.shape],(d.confidence*100).toFixed(1)+'%'])row.append(make('td',v));body.append(row);});table.append(body);holder.append(table);}
  }
  render();return {update(next){state=next;render();}};
}
