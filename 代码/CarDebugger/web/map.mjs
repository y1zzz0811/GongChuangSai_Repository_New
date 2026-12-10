import {createMapController} from './motion_view.mjs';
const NS='http://www.w3.org/2000/svg';
const stages=['to_scan','to_raw','to_rough','to_temp','to_home'];
const colors=['#26749a','#8b6fa8','#b17b32','#337f6e','#536ca4'];
const phaseNames={'unknown':'等待路线回包','awaiting-start':'等待固件接受启动','preflight-stop':'起步检查','config':'核对驱动','options':'核对配置','enable':'使能','baseline':'读取本段起始位置','preload':'下发本段目标','trigger':'同步启动','moving':'本段运动中','arrived':'本段编码器已确认到位','wait-qr':'等待任务码','wait-operator':'原料区等待摆料','wait-work':'工位动作进行中','done':'路线结束','interrupted':'停止后位置待确认','rejected':'启动被拒绝','model-mismatch':'路线模型不一致','manual-motion':'原路线推算已失效','idle':'固件当前空闲'};
const stations={
  A:{x:2250,y:150,name:'启停区 1',detail:'起点中心 (2250,150)，车头向下。返回同一点时车头向上；下一轮前需恢复朝下。'},
  B:{x:2125,y:1350,name:'扫码停站',detail:'相机移至车尾后，共用扫码点向车头方向移动150 mm。停稳等待完整任务码，实际视野按现场核对。'},
  C:{x:1200,y:315,name:'原料停站',detail:'等待人工摆放单件物料，人员撤离后发一次 route next。M6 默认下降74 mm取料，回到158 mm工作顶点后放入托盘。'},
  D:{x:1200,y:2025,name:'粗加工停站',detail:'右转180°后车头向上。地面放料和抓取默认均下降140 mm，托盘取料下降30 mm。离站后退25 mm，回到y=2050的横移车道。'},
  E:{x:385,y:1200,name:'暂存停站',detail:'右转90°后车头向右。自动从托盘取料并放到暂存固定点；首层默认下降140 mm。'},
};
function svgNode(tag,attrs={},text){const n=document.createElementNS(NS,tag);for(const [k,v] of Object.entries(attrs))n.setAttribute(k,String(v));if(text!==undefined)n.textContent=text;return n;}
function child(parent,tag,attrs,text){const n=svgNode(tag,attrs,text);parent.append(n);return n;}
function table(headers,rows){const t=document.createElement('table');const head=document.createElement('thead'),tr=document.createElement('tr');for(const value of headers){const th=document.createElement('th');th.textContent=value;tr.append(th);}head.append(tr);t.append(head);const body=document.createElement('tbody');for(const row of rows){const r=document.createElement('tr');for(const value of row){const cell=document.createElement('td');cell.textContent=value;r.append(cell);}body.append(r);}t.append(body);return t;}
const headingName=h=>{const n=((h%360)+360)%360;return ({0:'向右',90:'向下',180:'向左',270:'向上'})[n]||n.toFixed(1)+'°';};

export function initMap(){return createMapController({makeDrawing,table,headingName,phaseNames,stations});}

function makeDrawing(host,onStation){
  const svg=svgNode('svg',{viewBox:'-320 -420 3090 3210',role:'img','aria-label':'完整初赛赛场，2400毫米正方形，含规则设施与路线1车体中心轨迹'});
  host.append(svg);
  child(svg,'rect',{x:0,y:0,width:2400,height:2400,fill:'#e2e5e7',stroke:'#8c9b9e','stroke-width':8});
  for(const x of [550,1400])for(const y of [550,1400]){child(svg,'rect',{x,y,width:450,height:450,fill:'#fff6cc',stroke:'#d8ce9e','stroke-width':5});}
  child(svg,'text',{x:775,y:795,'text-anchor':'middle',class:'field-small'},'450 × 450');
  child(svg,'text',{x:1625,y:795,'text-anchor':'middle',class:'field-small'},'非行驶区');
  for(const y of [0,2100]){child(svg,'rect',{x:2100,y,width:300,height:300,fill:'#9fbee9',stroke:'#7ca6d9','stroke-width':4});child(svg,'text',{x:2250,y:y+160,'text-anchor':'middle',class:'field-label'},y===0?'启停 1':'启停 2');}
  child(svg,'rect',{x:0,y:910,width:150,height:580,fill:'#fff',stroke:'#c0cbd0','stroke-width':3});
  child(svg,'rect',{x:910,y:2250,width:580,height:150,fill:'#fff',stroke:'#c0cbd0','stroke-width':3});
  for(const y of [1050,1200,1350]){child(svg,'circle',{cx:75,cy:y,r:42,fill:'none',stroke:'#6d7d81','stroke-width':8});child(svg,'circle',{cx:75,cy:y,r:27,fill:'none',stroke:'#a1b0b1','stroke-width':4});}
  for(const x of [1050,1200,1350]){child(svg,'circle',{cx:x,cy:2325,r:42,fill:'none',stroke:'#6d7d81','stroke-width':8});child(svg,'circle',{cx:x,cy:2325,r:27,fill:'none',stroke:'#a1b0b1','stroke-width':4});}
  child(svg,'circle',{cx:1200,cy:-70,r:150,fill:'#fff',stroke:'#8a9d9b','stroke-width':6});
  for(const [x,y] of [[1200,-170],[1113,-20],[1287,-20]])child(svg,'circle',{cx:x,cy:y,r:25,fill:'#dbe8df',stroke:'#9cb3a8','stroke-width':3});
  child(svg,'rect',{x:2390,y:1090,width:20,height:220,fill:'#253e46'});
  child(svg,'text',{x:2460,y:1190,class:'field-label'},'扫码板');
  child(svg,'text',{x:2460,y:1250,class:'field-small'},'位置随机');
  child(svg,'text',{x:1200,y:-270,'text-anchor':'middle',class:'field-label'},'原料转盘 · 位置随机');
  child(svg,'text',{x:-90,y:1200,transform:'rotate(-90 -90 1200)','text-anchor':'middle',class:'field-label'},'暂存区 580 × 150');
  child(svg,'text',{x:1200,y:2500,'text-anchor':'middle',class:'field-label'},'粗加工区 580 × 150');
  child(svg,'path',{d:'M1000 1100 L1000 1150 M1400 1100 L1400 1150 M1000 1125 L1400 1125',stroke:'#8c9ca0','stroke-width':4,fill:'none'});
  child(svg,'text',{x:1200,y:1090,'text-anchor':'middle',class:'field-small'},'中间车道 400 mm');
  child(svg,'path',{d:'M0 2560 L0 2660 M2400 2560 L2400 2660 M0 2630 L2400 2630',stroke:'#7f9495','stroke-width':5,fill:'none'});
  child(svg,'text',{x:1200,y:2730,'text-anchor':'middle',class:'field-label'},'2400 mm');
  child(svg,'text',{x:50,y:-80,class:'field-small'},'(0,0) · x → / y ↓');
  const paths=child(svg,'g',{}),active=child(svg,'g',{});
  for(const [key,station] of Object.entries(stations)){
    const g=child(svg,'g',{tabindex:0,role:'button','aria-label':key+' '+station.name,class:'map-station'});
    child(g,'circle',{cx:station.x,cy:station.y,r:48,fill:'#fff',stroke:'#426d69','stroke-width':9});
    child(g,'text',{x:station.x,y:station.y+18,'text-anchor':'middle',class:'station-letter'},key);
    g.onclick=()=>onStation(key);g.onkeydown=e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();onStation(key);}};
  }
  const car=child(svg,'g',{});
  child(car,'rect',{x:-150,y:-150,width:300,height:300,rx:45,fill:'#174c45',stroke:'#fff','stroke-width':12,class:'car-body'});
  for(const [x,y] of [[-175,-115],[-175,45],[140,-115],[140,45]])child(car,'rect',{x,y,width:35,height:70,rx:10,fill:'#71a99c'});
  child(car,'path',{d:'M100 0 L-35 -65 L-35 65 Z',fill:'#d2ede0'});
  const armStick=child(car,'line',{x1:0,y1:0,x2:-220,y2:0,stroke:'#dab66d','stroke-width':22,'stroke-linecap':'round'});
  const source=child(svg,'text',{x:1200,y:-350,'text-anchor':'middle',class:'field-source'});
  let pathKey='';
  return {update(plan,completed,position,valid,stale,current,label,arm={rotate:0}){
    const nextKey=JSON.stringify(plan)+completed;
    if(nextKey!==pathKey){pathKey=nextKey;
    paths.replaceChildren();active.replaceChildren();
    for(const step of plan){if(!step.param||step.action.startsWith('turn-'))continue;const attrs={x1:step.start.x,y1:step.start.y,x2:step.end.x,y2:step.end.y};const color=step.index<=completed?'#17826f':colors[stages.indexOf(step.segment)];child(paths,'line',{...attrs,stroke:'#fff','stroke-width':23,'stroke-linecap':'round'});child(paths,'line',{...attrs,stroke:color,'stroke-width':step.index<=completed?15:10,'stroke-linecap':'round','stroke-dasharray':step.index<=completed?'none':'24 14'});}
    }
    active.replaceChildren();
    if(current){child(active,'circle',{cx:current.end.x,cy:current.end.y,r:95,fill:'none',stroke:'#b87a23','stroke-width':8,'stroke-dasharray':'20 12'});}
    armStick.setAttribute('transform',`rotate(${arm.rotate||0})`);
    car.setAttribute('transform',`translate(${position.x} ${position.y}) rotate(${position.heading})`);
    car.setAttribute('opacity',valid?(stale?.4:1):.25);car.classList.toggle('stale-pose',stale);
    source.textContent=label;source.setAttribute('fill',stale?'#9d784e':'#47756a');
  }};
}
