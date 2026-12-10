export const navFields = [
  ['rightX','右侧车道 X',2125], ['scanY','扫码点 Y',1350], ['topY','上侧车道 Y',315],
  ['rawX','原料工位 X',1200], ['rawY','原料工位 Y',250], ['roughMain','原料离站主段',1680],
  ['lowerY','下侧车道 Y',2060], ['leftX','左侧车道 X',320], ['tempTurnX','暂存过渡 X',385],
  ['tempX','暂存工位 X',320], ['tempY','暂存工位 Y',1200], ['home1X','启停区 1 停车 X',2250],
  ['home2X','启停区 2 停车 X',2250], ['return1Y','路线 2 回库横移 Y',315], ['return2Y','路线 3 回库横移 Y',2070],
];
export const navDefaults = navFields.map(([, , value]) => value);
export const moveLabels = {forward:'前进',backward:'后退',left:'左移',right:'右移',
  'turn-left':'左转','turn-right':'右转'};
const routeOne = [
  ['出发 → 扫码','go_qr','B', [['right','center'],['forward','scan_go']]],
  ['扫码 → 原料','go_raw','C',[['backward','scan_back'],['right','raw_shift']]],
  ['原料 → 粗加工','go_rough','D',[['forward','rough_go'],['turn-right','rough_turn']]],
  ['粗加工 → 暂存','go_temp','E',[['backward','rough_exit'],['left','temp_shift'],['forward','temp_go'],['right','temp_offset'],['turn-right','temp_turn']]],
  ['暂存 → 回库','go_home','H',[['turn-left','home_turn'],['left','home_offset'],['forward','home_go'],['right','home_cross'],['forward','home_entry'],['right','home_shift']]],
];
const routeOneLongitudinal = [
  routeOne[0],
  ['扫码 → 原料','go_raw','C',[['turn-left','temp_turn'],['left','scan_back'],['turn-right','temp_turn'],['right','raw_shift']]],
  ['原料 → 粗加工','go_rough','D',[['turn-right','temp_turn'],['left','rough_go'],['turn-right','temp_turn']]],
  ['粗加工 → 暂存','go_temp','E',[['backward','rough_exit'],['left','temp_shift'],['turn-right','temp_turn'],['left','temp_go'],['forward','temp_offset']]],
  ['暂存 → 回库','go_home','H',[['backward','home_offset'],['left','home_go'],['turn-left','home_turn'],['right','home_cross'],['forward','home_entry'],['right','home_shift']]],
];
const stationNames = {A:'出发',B:'扫码',C:'原料',D:'粗加工',E:'暂存',H:'回库'};
const workParams = {C:['arm_raw','arm_drop'],D:['arm_rough_place','arm_pick'],E:['arm_temp','arm_tray_pick']};
function missionLegs(route, values, batch, version) {
  const [right, scan, top, rawX, rawY, main, lower, left, tempTurn, tempX, tempY, home1X, home2X, return1, return2] = values;
  const pad = top - rawY, rough = top + main + pad, approach = tempTurn - tempX;
  const startX = route===2 ? home1X : home2X, startY = route===2 ? 150 : 2250;
  const homeX = route===2 ? 'home1X' : 'home2X', returnY = route===2 ? 'return1Y' : 'return2Y';
  const returnLane = route===2 ? return1 : return2, along = route===2 ? 'forward' : 'backward';
  const center = version>=2 ? 1200 : rawX;
  const centerMove = center===rawX ? [] : [[center>rawX?'left':'right',Math.abs(center-rawX),['rawX']]];
  const mainSteps = version>=2 ? [...centerMove,['turn-right',90],['left',main,['roughMain']],['turn-right',90]] :
    [['forward',main,['roughMain']],['turn-right',180]];
  const longitudinal = version>=4;
  const tempRun = [lower-tempY,['lowerY','tempY']];
  const tempOffset = [tempTurn-left,['tempTurnX','leftX']];
  const rawRun = [tempY-top,['tempY','topY']];
  const returnRun = [route===2?tempY-returnLane:returnLane-tempY,[returnY,'tempY']];
  const approachTemp=['backward',approach,['tempTurnX','tempX']];
  const leaveTemp=['forward',approach,['tempTurnX','tempX']];
  const arriveFromLane=[['forward',...tempOffset],approachTemp];
  const leaveForLane=[leaveTemp,['backward',...tempOffset]];
  const directTemp=(distance,fallback)=>distance===0?[]:Math.abs(distance)<10?fallback:
    [[distance>0?'forward':'backward',Math.abs(distance),['leftX','tempX']]];
  const arrival=version>=5?directTemp(tempX-left,arriveFromLane):arriveFromLane;
  const departure=version>=5?directTemp(left-tempX,leaveForLane):leaveForLane;
  const roughExit=version>=6&&rough===lower?[]:[['forward',rough-lower,['roughMain','topY','rawY','lowerY']]];
  const common = [
    ['原料 → 粗加工','go_rough','D', [['forward',pad,['topY','rawY']],...mainSteps,['backward',pad,['topY','rawY']]]],
    ['粗加工 → 暂存','go_temp','E', [...roughExit,
      ['left',center-left,version>=2?['leftX']:['rawX','leftX']],
      ...(longitudinal ? [['turn-right',90],['left',...tempRun],...arrival]
        : [['forward',...tempRun],['right',...tempOffset],['turn-right',90],approachTemp])]],
  ];
  return {start: batch===2 ? [tempX,tempY,0] : [startX,startY,90], legs:batch===2 ? [
    ['暂存 → 原料','go_raw','C', [
      ...(longitudinal ? [...departure,['left',...rawRun],['turn-right',90]]
        : [leaveTemp,['turn-right',90],['right',...tempOffset],['backward',...rawRun]]),
      ['left',rawX-left,['rawX','leftX']],['backward',pad,['topY','rawY']]]], ...common,
    ['暂存 → 回库','go_home','H', [
      ...(longitudinal ? [...departure,[route===2?'left':'right',...returnRun],['turn-left',90]]
        : [leaveTemp,['turn-left',90],['left',...tempOffset],[along,...returnRun]]),
      ['right',right-left,['rightX','leftX']],[along,route===2?returnLane-startY:startY-returnLane,[returnY]],
      ['right',startX-right,[homeX,'rightX']]]],
  ] : [
    ['出发 → 扫码','go_qr','B', [['right',startX-right,[homeX,'rightX']], [along,route===2?scan-startY:startY-scan,['scanY']]]],
    ['扫码 → 原料','go_raw','C', [
      ...(longitudinal ? [['turn-left',90],['left',scan-top,['scanY','topY']],['turn-right',90]]
        : [['backward',scan-top,['scanY','topY']]]),
      ['right',right-rawX,['rightX','rawX']],['backward',pad,['topY','rawY']]]],
    ...common,
  ]};
}

export function navError(values, version=6, trim=0, scanTrim=0) {
  if (!Array.isArray(values) || values.length!==navFields.length || values.some(n=>!Number.isInteger(n)||n<1||n>3000))
    return '地图参数须为 1～3000 的整数。';
  for (const route of [2,3]) for (const batch of [1,2]) {
    const leg = missionLegs(route,values,batch,version).legs.find(([, , , steps])=>steps.some(([move,value])=>
      !move.startsWith('turn') && (value<10 || value>3000)));
    if (leg) return `路线 ${route}「${leg[0]}」存在不可执行的直行或横移。有效距离为 10～3000 mm。`;
  }
  if (values[5]+trim>3000) return '粗加工主段与补偿之和须在 3000 mm 以内。';
  if (values[0]-values[3]+scanTrim>3000) return '扫码至原料的右移距离与补偿之和须在 3000 mm 以内。';
  return '';
}

function moved([x,y,heading], action, value) {
  if (action.startsWith('turn')) return [x,y,(heading+(action==='turn-right'?value:-value)+360)%360];
  const radians=(heading+{forward:0,backward:180,left:-90,right:90}[action])*Math.PI/180;
  const round=n=>Math.round(n*1000)/1000;
  return [round(x+Math.cos(radians)*value),round(y+Math.sin(radians)*value),heading];
}

export function buildGeometry(route, batch, nav, values, version=6) {
  const routeOnePlan=version>=4 && values.rough_turn===180 && values.temp_turn===90 && values.home_turn===90
    ? routeOneLongitudinal : routeOne;
  const source = route===1 ? {start:[2250,150,90],legs:routeOnePlan.map(([title,op,to,steps])=>
    [title,op,to,steps.map(([action,key])=>[action,values[key]??0,[key]])])} : missionLegs(route,nav,batch,version);
  let pose = source.start;
  const stations = [{key:batch===2&&route!==1?'E':'A',pose}];
  const legs = source.legs.map(([title,op,to,actions])=>{
    const steps = actions.map(([action,value,fields=[]])=>{
      const start = pose;
      pose = moved(pose,action,value);
      const label=(action==='left'||action==='right') && value>=500 &&
        (version>=4 || version>=2&&route!==1&&op==='go_rough'&&fields.includes('roughMain'))
        ? '纵向轮型直行' : undefined;
      return {start,end:pose,action,value,fields,label};
    });
    stations.push({key:to,pose});
    return {title,op,to,steps};
  });
  return {legs,stations:stations.map(({key,pose})=>({key,pose,label:stationNames[key],fields:workParams[key]||[]}))};
}

export const workZones = [[0,910,150,1490],[910,2250,1490,2400],[1050,0,1350,80]];
export const islands = [[550,550,1000,1000],[1400,550,1850,1000],[550,1400,1000,1850],[1400,1400,1850,1850]];
export function nominalWarning(step) {
  const {start,end}=step;
  const radius=step.action.startsWith('turn')||start[2]%90!==0 ? Math.hypot(150,150) : 150;
  const box=[Math.min(start[0],end[0])-radius,Math.min(start[1],end[1])-radius,
    Math.max(start[0],end[0])+radius,Math.max(start[1],end[1])+radius];
  if (box[0]<0 || box[1]<0 || box[2]>2400 || box[3]>2400) return '名义扫掠可能越过场地外边缘';
  if ([...workZones,...islands].some(([x1,y1,x2,y2])=>box[0]<x2&&box[1]<y2&&box[2]>x1&&box[3]>y1))
    return '名义扫掠可能与颜色区重叠';
  return '';
}
