#include "route_library.h"
#include "route_config.h"
#include "chassis_config.h"
#include "arm_config.h"
#include "arm_units.h"
#include "app_console.h"
#include <string.h>
#define PARAMS(X) \
 X(CENTER,center,0,10,3000) X(SCAN_GO,scan_go,0,10,3000) \
 X(SCAN_BACK,scan_back,0,10,3000) X(RAW_SHIFT,raw_shift,0,10,3000) \
 X(ROUGH_GO,rough_go,0,10,3000) X(ROUGH_TURN,rough_turn,1,1,360) \
 X(ROUGH_EXIT,rough_exit,0,10,3000) X(TEMP_SHIFT,temp_shift,0,10,3000) \
 X(TEMP_GO,temp_go,0,10,3000) X(TEMP_OFFSET,temp_offset,0,10,3000) \
 X(TEMP_TURN,temp_turn,1,1,360) X(HOME_TURN,home_turn,1,1,360) \
 X(HOME_OFFSET,home_offset,0,10,3000) X(HOME_GO,home_go,0,10,3000) \
 X(HOME_CROSS,home_cross,0,10,3000) X(HOME_ENTRY,home_entry,0,10,3000) \
 X(HOME_SHIFT,home_shift,0,10,3000) \
 X(DRIVE_RPM,drive_rpm,2,0,CHASSIS_MAX_RPM) X(TURN_RPM,turn_rpm,2,0,CHASSIS_MAX_RPM) \
 X(ARM_TURN,arm_turn,3,1,ARM_M5_MAX_TRAVEL_MILLI) \
 X(ARM_RAW,arm_raw,4,1,ARM_M6_MAX_TRAVEL_MILLI) \
 X(ARM_PICK,arm_pick,4,1,ARM_M6_MAX_TRAVEL_MILLI) \
 X(ARM_ROUGH_PLACE,arm_rough_place,4,1,ARM_M6_MAX_TRAVEL_MILLI) \
 X(ARM_TEMP,arm_temp,4,1,ARM_M6_MAX_TRAVEL_MILLI) \
 X(ARM_DROP,arm_drop,4,0,ARM_M6_MAX_TRAVEL_MILLI) \
 X(ARM_TRAY_PICK,arm_tray_pick,4,1,ARM_M6_MAX_TRAVEL_MILLI) \
 X(ARM_RPM,arm_rpm,2,0,ARM_M5_MAX_RPM)
#define ENUM(k,n,u,lo,hi) P_##k,
enum { PARAMS(ENUM) P_COUNT };
#undef ENUM
#define META(k,n,u,lo,hi) {#n,"RP_" #k,RP_##k,lo,hi,u},
static const struct { const char *name,*macro; uint32_t initial,min,max; uint8_t unit; } params[]={PARAMS(META)};
#undef META
static uint32_t values[P_COUNT];
enum { NAV_RIGHT_X, NAV_SCAN_Y, NAV_TOP_Y, NAV_RAW_X, NAV_RAW_Y, NAV_ROUGH_MAIN,
       NAV_LOWER_Y, NAV_LEFT_X, NAV_TEMP_TURN_X, NAV_TEMP_X, NAV_TEMP_Y,
       NAV_HOME1_X, NAV_HOME2_X, NAV_RETURN1_Y, NAV_RETURN2_Y, NAV_COUNT };
static const uint16_t nav_defaults[NAV_COUNT]=ROUTE_NAV_DEFAULTS;
static uint16_t nav[NAV_COUNT];
#define HOME2_Y 2250
_Static_assert(P_COUNT<255,"Too many named route parameters");
/* EDITABLE LIBRARIES. One level of route -> segment references; no recursive
 * calls, heap or script parser. All actions use named parameters above. */
typedef struct { uint8_t action,param,speed,group,flags; } Entry;
#define MOVE(a,p,s) {R_##a,P_##p,P_##s,0,0}
#define EVENT(a,g) {R_##a,R_NO_PARAM,R_NO_PARAM,g,0}
enum { RAW_LOAD=1,ROUGH_TRANSFER,TEMP_UNLOAD };
static const Entry to_scan[]={MOVE(RIGHT,CENTER,DRIVE_RPM),
  {R_FORWARD,P_SCAN_GO,P_DRIVE_RPM,0,R_CLEAR_QR},EVENT(SCAN,0)};
static const Entry to_raw[]={MOVE(BACKWARD,SCAN_BACK,DRIVE_RPM),MOVE(RIGHT,RAW_SHIFT,DRIVE_RPM),EVENT(RAW,RAW_LOAD)};
static const Entry to_rough[]={MOVE(FORWARD,ROUGH_GO,DRIVE_RPM),MOVE(TURN_RIGHT,ROUGH_TURN,TURN_RPM),EVENT(WORK,ROUGH_TRANSFER)};
static const Entry to_temp[]={MOVE(BACKWARD,ROUGH_EXIT,DRIVE_RPM),MOVE(LEFT,TEMP_SHIFT,DRIVE_RPM),
  MOVE(FORWARD,TEMP_GO,DRIVE_RPM),MOVE(RIGHT,TEMP_OFFSET,DRIVE_RPM),MOVE(TURN_RIGHT,TEMP_TURN,TURN_RPM),EVENT(TEMP,TEMP_UNLOAD)};
static const Entry to_home[]={MOVE(TURN_LEFT,HOME_TURN,TURN_RPM),MOVE(LEFT,HOME_OFFSET,DRIVE_RPM),
  MOVE(FORWARD,HOME_GO,DRIVE_RPM),MOVE(RIGHT,HOME_CROSS,DRIVE_RPM),
  MOVE(FORWARD,HOME_ENTRY,DRIVE_RPM),MOVE(RIGHT,HOME_SHIFT,DRIVE_RPM)};
/* C5.2 LEFT/RIGHT select the longitudinal wheel pattern. Station poses
 * stay identical to the original tables, including the QR approach. */
static const Entry to_raw_longitudinal[]={MOVE(TURN_LEFT,TEMP_TURN,TURN_RPM),
  MOVE(LEFT,SCAN_BACK,DRIVE_RPM),MOVE(TURN_RIGHT,TEMP_TURN,TURN_RPM),
  MOVE(RIGHT,RAW_SHIFT,DRIVE_RPM),EVENT(RAW,RAW_LOAD)};
static const Entry to_rough_longitudinal[]={MOVE(TURN_RIGHT,TEMP_TURN,TURN_RPM),
  MOVE(LEFT,ROUGH_GO,DRIVE_RPM),MOVE(TURN_RIGHT,TEMP_TURN,TURN_RPM),EVENT(WORK,ROUGH_TRANSFER)};
static const Entry to_temp_longitudinal[]={MOVE(BACKWARD,ROUGH_EXIT,DRIVE_RPM),MOVE(LEFT,TEMP_SHIFT,DRIVE_RPM),
  MOVE(TURN_RIGHT,TEMP_TURN,TURN_RPM),MOVE(LEFT,TEMP_GO,DRIVE_RPM),MOVE(FORWARD,TEMP_OFFSET,DRIVE_RPM),EVENT(TEMP,TEMP_UNLOAD)};
static const Entry to_home_longitudinal[]={MOVE(BACKWARD,HOME_OFFSET,DRIVE_RPM),MOVE(LEFT,HOME_GO,DRIVE_RPM),
  MOVE(TURN_LEFT,HOME_TURN,TURN_RPM),MOVE(RIGHT,HOME_CROSS,DRIVE_RPM),
  MOVE(FORWARD,HOME_ENTRY,DRIVE_RPM),MOVE(RIGHT,HOME_SHIFT,DRIVE_RPM)};
#define ARRAY(a) a,(uint8_t)(sizeof(a)/sizeof((a)[0]))
#ifdef ROUTE_LIBRARY_TEST
static const Entry bad_nav[]={{R_FORWARD,P_ARM_TURN,P_DRIVE_RPM,0,0}},bad_work[]={EVENT(WORK,99)};
#endif
/* Pose labels are contracts, not measured localization. */
enum { START_DOWN,SCAN_DOWN,RAW_DOWN,ROUGH_UP,TEMP_RIGHT,HOME_UP };
static const char *const poses[]={"start/down","scan/down","raw/down","rough/up","temp/right","home/up"};
static const struct { const Entry *steps; uint8_t count; const char *name; uint8_t from,to; } segments[]={
  {ARRAY(to_scan),"to_scan",START_DOWN,SCAN_DOWN},{ARRAY(to_raw),"to_raw",SCAN_DOWN,RAW_DOWN},{ARRAY(to_rough),"to_rough",RAW_DOWN,ROUGH_UP},
  {ARRAY(to_temp),"to_temp",ROUGH_UP,TEMP_RIGHT},{ARRAY(to_home),"to_home",TEMP_RIGHT,HOME_UP}
#ifdef ROUTE_LIBRARY_TEST
  ,{ARRAY(bad_nav),"bad_nav",START_DOWN,HOME_UP},{ARRAY(bad_work),"bad_work",START_DOWN,HOME_UP}
#endif
};
static const Entry *SegmentSteps(uint8_t id,uint8_t segment,uint8_t *count) {
  static const struct { const Entry *steps; uint8_t count; } longitudinal[]={
    {ARRAY(to_scan)},{ARRAY(to_raw_longitudinal)},{ARRAY(to_rough_longitudinal)},
    {ARRAY(to_temp_longitudinal)},{ARRAY(to_home_longitudinal)}
  };
  if (id==1U && segment<sizeof(longitudinal)/sizeof(longitudinal[0]) &&
      values[P_ROUGH_TURN]==180U && values[P_TEMP_TURN]==90U && values[P_HOME_TURN]==90U) {
    *count=longitudinal[segment].count;
    return longitudinal[segment].steps;
  }
  *count=segments[segment].count;
  return segments[segment].steps;
}
/* Add a path by adding its segment list and directory row. No executor change.
 * Segment contracts are measured start/end poses; sharing does NOT prove fit. */
#ifdef ROUTE_LIBRARY_TEST
/* Synthetic host fixtures, never registered in production firmware. */
static const uint8_t path2[]={0},bad_path[]={255},bad_nav_path[]={5},bad_work_path[]={6},bad_join_path[]={2,0};
#endif
static const uint8_t path1[]={0,1,2,3,4};
static const struct { const uint8_t *segments; uint8_t count,id; const char *name; } paths[]={
  {ARRAY(path1),1,"route1"}
#ifdef ROUTE_LIBRARY_TEST
  ,{ARRAY(path2),7,"fixture_scan_only"},{ARRAY(bad_path),3,"fixture_bad_segment"},
  {ARRAY(bad_nav_path),4,"fixture_bad_nav"},{ARRAY(bad_work_path),5,"fixture_bad_work"},{ARRAY(bad_join_path),6,"fixture_bad_join"}
#endif
};
typedef struct { uint8_t axis,negative,claw,param,speed; TransferStep step; } WorkEntry;
#define TURN(ccw) {0,ccw,0,P_ARM_TURN,P_ARM_RPM,(ccw)?FACE_TRAY:FACE_STATION}
#define LIFT(down,p,step) {1,down,0,P_##p,P_ARM_RPM,step}
#define CLAW(state,step) {255,0,state,R_NO_PARAM,R_NO_PARAM,step}
#define GRAB(p) LIFT(1,p,LOWER_PICK),CLAW(2,GRIP),LIFT(0,p,LIFT_PICK)
#define PLACE(p) LIFT(1,p,LOWER_PLACE),CLAW(1,RELEASE),LIFT(0,p,LIFT_PLACE)
/* Begin and end each group at transport height, facing the fixed tray slot.
 * GRAB starts with the claw open; PLACE releases before lifting. */
static const WorkEntry raw_load[]={
  TURN(0),CLAW(1,OPEN_CLAW),GRAB(ARM_RAW),TURN(1),PLACE(ARM_DROP)};
static const WorkEntry rough_transfer[]={
  GRAB(ARM_TRAY_PICK),TURN(0),PLACE(ARM_ROUGH_PLACE),GRAB(ARM_PICK),TURN(1),PLACE(ARM_DROP)};
static const WorkEntry temp_unload[]={
  GRAB(ARM_TRAY_PICK),TURN(0),PLACE(ARM_TEMP),TURN(1)};
static const struct { const WorkEntry *steps; uint8_t count,id; const char *name; } groups[]={
  {ARRAY(raw_load),RAW_LOAD,"raw_load"},
  {ARRAY(rough_transfer),ROUGH_TRANSFER,"rough_transfer"},
  {ARRAY(temp_unload),TEMP_UNLOAD,"temp_unload"}};
#define N(a) (sizeof(a)/sizeof((a)[0]))
static const char *const units[]={"mm","deg","rpm(0=inherit)","deg","mm"};
static const char *const actions[]={"forward","backward","left","right","turn-left","turn-right","scan","raw-wait","rough","temp"};
static uint8_t PathIndex(uint8_t id) { unsigned i; for(i=0;i<N(paths);++i) if(paths[i].id==id) return (uint8_t)i; return 255; }
static uint8_t GroupIndex(uint8_t id) { unsigned i; for(i=0;i<N(groups);++i) if(groups[i].id==id) return (uint8_t)i; return 255; }
static void ResetParameters(void) {
  for(unsigned i=0;i<P_COUNT;++i) values[i]=params[i].initial;
}
void RouteLibrary_Init(void) {
  ResetParameters();
  memcpy(nav,nav_defaults,sizeof(nav));
}
uint8_t RouteLibrary_Count(uint8_t id) {
  unsigned total=0,i; uint8_t p=PathIndex(id); if(p==255) return 0;
  for(i=0;i<paths[p].count;++i) {
    uint8_t s=paths[p].segments[i],count;
    if(s>=N(segments)) return 0;
    (void)SegmentSteps(id,s,&count);
    total+=count;
  }
  return total && total<=255U?(uint8_t)total:0;
}
uint8_t RouteLibrary_Step(uint8_t id,uint8_t index,RouteStep *out) {
  unsigned i; uint8_t p=PathIndex(id); if(p==255 || !out) return 0;
  for(i=0;i<paths[p].count;++i) {
    uint8_t s=paths[p].segments[i],count;
    if(s>=N(segments)) return 0;
    const Entry *steps=SegmentSteps(id,s,&count);
    if(index>=count) { index-=count; continue; }
    const Entry *e=&steps[index];
    if(e->action>R_TEMP || (e->param!=255 && e->param>=P_COUNT) || (e->speed!=255 && e->speed>=P_COUNT)) return 0;
    if(e->action<=R_TURN_RIGHT && (e->param==255 || params[e->param].unit!=(e->action<R_TURN_LEFT?0:1))) return 0;
    if(e->speed!=255 && params[e->speed].unit!=2) return 0;
    out->value=e->param==255?0:(uint16_t)values[e->param]; out->rpm=e->speed==255?0:(uint16_t)values[e->speed];
    out->action=e->action; out->group=e->group; out->flags=e->flags; return 1;
  } return 0;
}
uint8_t RouteLibrary_WorkCount(uint8_t id) { uint8_t g=GroupIndex(id); return g==255?0:groups[g].count; }
uint8_t RouteLibrary_Work(uint8_t id,uint8_t index,RouteWorkStep *out) {
  uint8_t g=GroupIndex(id); const WorkEntry *e;
  if(!out || g==255 || index>=groups[g].count) return 0;
  e=&groups[g].steps[index];
  if((e->param!=255 && e->param>=P_COUNT) || (e->speed!=255 && e->speed>=P_COUNT)) return 0;
  if(e->axis!=255 && (e->axis>2 || e->param==255 || params[e->param].unit!=(e->axis==0?3:4))) return 0;
  if(e->speed!=255 && params[e->speed].unit!=2) return 0;
  out->amount=e->param==255?0:values[e->param]; out->rpm=e->speed==255?0:(uint16_t)values[e->speed];
  out->axis=e->axis; out->negative=e->negative; out->claw=e->claw; return 1;
}
/* Coordinates join the fixed mission topology by construction. Validate signed
 * lengths before committing RAM, independently of the map's scoring overlay. */
typedef struct { int value; uint8_t action,flags; } NavStep;
static const struct { RouteStation from,to; } nav_legs[]={
  {ROUTE_START,ROUTE_SCAN},{ROUTE_START2,ROUTE_SCAN},{ROUTE_SCAN,ROUTE_RAW},
  {ROUTE_RAW,ROUTE_ROUGH},{ROUTE_ROUGH,ROUTE_TEMP},{ROUTE_TEMP,ROUTE_RAW},
  {ROUTE_TEMP,ROUTE_HOME},{ROUTE_TEMP,ROUTE_HOME2}
};
#define NAV(a,v) {v,R_##a,0U}
#define STEPS(...) do { const NavStep steps[]={__VA_ARGS__}; memcpy(out,steps,sizeof(steps)); return N(steps); } while(0)
/* At E the body is already facing right. Replace the out-and-back via
 * the old turn point with the signed net move along X. Keep the two moves
 * for edited maps whose nonzero net distance is below the 10 mm minimum. */
static uint8_t TempApproach(const uint16_t *p,uint8_t leaving,NavStep *out) {
  const int from=leaving?p[NAV_TEMP_X]:p[NAV_LEFT_X];
  const int to=leaving?p[NAV_LEFT_X]:p[NAV_TEMP_X];
  const int distance=to-from;
  if (!distance) return 0U;
  if (distance>=10 || distance<=-10) {
    *out=distance>0?(NavStep)NAV(FORWARD,distance):(NavStep)NAV(BACKWARD,-distance);
    return 1U;
  }
  const int waypoint=p[NAV_TEMP_TURN_X];
  STEPS(NAV(FORWARD,waypoint-from),NAV(BACKWARD,waypoint-to));
}
/* Offset is in the departure vehicle frame. Rejoin the next calibrated
 * course waypoint by extending or shortening its approach translations. */
static uint8_t BuildLeg(const uint16_t *p, RouteStation from, RouteStation to,
                       int right_mm,int forward_mm,NavStep *out) {
  const int right=p[NAV_RIGHT_X],scan=p[NAV_SCAN_Y],top=p[NAV_TOP_Y];
  const int pad=top-p[NAV_RAW_Y],rough=top+p[NAV_ROUGH_MAIN]+pad,lower=p[NAV_LOWER_Y];
  const int center_offset=(int)ROUTE1_CENTER_X-p[NAV_RAW_X]+right_mm;
  const int left=p[NAV_LEFT_X],temp_y=p[NAV_TEMP_Y];
  const int home1=p[NAV_HOME1_X],home2=p[NAV_HOME2_X];
  const int return1=p[NAV_RETURN1_Y],return2=p[NAV_RETURN2_Y];
  if (from==ROUTE_START && to==ROUTE_SCAN) STEPS(NAV(RIGHT,home1-right),{scan-(int)ROUTE1_START_Y,R_FORWARD,R_CLEAR_QR});
  if (from==ROUTE_START2 && to==ROUTE_SCAN) STEPS(NAV(RIGHT,home2-right),{HOME2_Y-scan,R_BACKWARD,R_CLEAR_QR});
  if (from==ROUTE_SCAN && to==ROUTE_RAW) STEPS(NAV(TURN_LEFT,90),NAV(LEFT,scan-top),NAV(TURN_RIGHT,90),
    NAV(RIGHT,right-p[NAV_RAW_X]),NAV(BACKWARD,pad));
  if (from==ROUTE_RAW && to==ROUTE_ROUGH) {
    /* The C5.2 LEFT action drives the legacy longitudinal wheel pattern.
       After a right turn from the raw station it follows the central lane. */
    const NavStep run[]={NAV(TURN_RIGHT,90),NAV(LEFT,p[NAV_ROUGH_MAIN]),
      {90,R_TURN_RIGHT,R_HEADING_ROUGH_APPROACH},NAV(BACKWARD,pad)};
    unsigned n=0U;
    int exit_mm=pad-forward_mm;
    if (exit_mm) out[n++]=exit_mm<0 && forward_mm && pad>0?
      (NavStep)NAV(BACKWARD,-exit_mm):(NavStep)NAV(FORWARD,exit_mm);
    if (center_offset) out[n++]=center_offset>0?(NavStep)NAV(LEFT,center_offset):(NavStep)NAV(RIGHT,-center_offset);
    memcpy(out+n,run,sizeof(run));
    return (uint8_t)(n+N(run));
  }
  if (from==ROUTE_ROUGH && to==ROUTE_TEMP) {
    int lane_y=rough==lower?lower-forward_mm:lower;
    const NavStep lane[]={NAV(LEFT,(int)ROUTE1_CENTER_X+right_mm-left),NAV(TURN_RIGHT,90),NAV(LEFT,lane_y-temp_y)};
    unsigned n=0U;
    int exit_mm=rough-lane_y-forward_mm;
    if (exit_mm) out[n++]=exit_mm<0 && forward_mm && rough>=lower?
      (NavStep)NAV(BACKWARD,-exit_mm):(NavStep)NAV(FORWARD,exit_mm);
    memcpy(out+n,lane,sizeof(lane));
    n+=N(lane);
    return (uint8_t)(n+TempApproach(p,0U,out+n));
  }
  if (from==ROUTE_TEMP) {
    int local_x=left,local_y=temp_y+right_mm;
    uint8_t n=0U;
    if (left==p[NAV_TEMP_X]) local_x+=forward_mm;
    else if (forward_mm) {
      int join=left-p[NAV_TEMP_X]-forward_mm;
      if (join) out[n++]=join>0?(NavStep)NAV(FORWARD,join):(NavStep)NAV(BACKWARD,-join);
    } else n=TempApproach(p,1U,out);
    out+=n;
    if (to==ROUTE_RAW) {
      const NavStep lane[]={NAV(LEFT,local_y-top),NAV(TURN_RIGHT,90),NAV(LEFT,p[NAV_RAW_X]-local_x),NAV(BACKWARD,pad)};
      memcpy(out,lane,sizeof(lane));
      return (uint8_t)(n+N(lane));
    }
    if (to==ROUTE_HOME || to==ROUTE_HOME2) {
      uint8_t second=to==ROUTE_HOME2;
      const NavStep lane[]={
        {second?return2-local_y:local_y-return1,second?R_RIGHT:R_LEFT,0U},
        NAV(TURN_LEFT,90),NAV(RIGHT,right-local_x),
        {second?HOME2_Y-return2:return1-(int)ROUTE1_START_Y,second?R_BACKWARD:R_FORWARD,0U},
        NAV(RIGHT,(second?home2:home1)-right)};
      memcpy(out,lane,sizeof(lane));
      return (uint8_t)(n+N(lane));
    }
  }
  return 0U;
}
#undef STEPS
#undef NAV
static uint8_t ValidNavStep(const NavStep *s,int minimum) {
  return s->action<R_TURN_LEFT ? s->value>=minimum && s->value<=3000 : s->value>=1 && s->value<=360;
}
static uint8_t ValidNav(const uint16_t *p) {
  NavStep steps[ROUTE_LEG_MAX_STEPS];
  if ((int)p[NAV_RIGHT_X]-p[NAV_RAW_X]<10) return 0U;
  for(unsigned leg=0;leg<N(nav_legs);++leg) {
    uint8_t n=BuildLeg(p,nav_legs[leg].from,nav_legs[leg].to,0,0,steps);
    if (!n) return 0U;
    for(unsigned i=0;i<n;++i) if(!ValidNavStep(&steps[i],10)) return 0U;
  }
  return 1U;
}
uint8_t RouteLibrary_PlanLeg(RouteStation from,RouteStation to,int16_t right_mm,int16_t forward_mm,
                             RouteStep out[ROUTE_LEG_MAX_STEPS]) {
  NavStep steps[ROUTE_LEG_MAX_STEPS];
  uint8_t count=BuildLeg(nav,from,to,right_mm,forward_mm,steps);
  int minimum=right_mm || forward_mm?1:10;
  for (uint8_t i=0U;i<count;++i) {
    const NavStep *s=&steps[i];
    if (!ValidNavStep(s,minimum)) return 0U;
    out[i]=(RouteStep){(uint16_t)s->value,(uint16_t)values[s->action<R_TURN_LEFT?P_DRIVE_RPM:P_TURN_RPM],s->action,0U,s->flags};
  }
  return count;
}
uint8_t RouteLibrary_LegCount(RouteStation from,RouteStation to) {
  NavStep steps[ROUTE_LEG_MAX_STEPS];
  return BuildLeg(nav,from,to,0,0,steps);
}
uint8_t RouteLibrary_LegStep(RouteStation from,RouteStation to,uint8_t index,RouteStep *out) {
  RouteStep steps[ROUTE_LEG_MAX_STEPS];
  if (!out || index>=RouteLibrary_PlanLeg(from,to,0,0,steps)) return 0U;
  *out=steps[index];
  return 1U;
}
uint8_t RouteLibrary_Route2Ready(void) {
  return values[P_ARM_TRAY_PICK]>values[P_ARM_DROP] && ValidNav(nav);
}
void RouteLibrary_ReportNavigation(void) {
  unsigned pad=nav[NAV_TOP_Y]-nav[NAV_RAW_Y], turn=nav[NAV_TOP_Y]+nav[NAV_ROUGH_MAIN], rough=turn+pad;
  App_Log("@r2nav %u %u 180 %u %u %u %u %u %u\r\n",pad,(unsigned)nav[NAV_ROUGH_MAIN],pad,
    rough-nav[NAV_LOWER_Y],(unsigned)nav[NAV_RAW_Y],turn,rough,(unsigned)nav[NAV_LOWER_Y]);
  App_Print("@navcfg 6");
  for (unsigned i=0;i<NAV_COUNT;++i) App_Log(" %u",(unsigned)nav[i]);
  App_Print(" 0 0\r\n");
}
uint32_t RouteLibrary_StackDepth(void) {
  const uint32_t part_height=60000U; /* 60 mm in thousandths of a millimetre. */
  return values[P_ARM_TEMP]>part_height?values[P_ARM_TEMP]-part_height:0U;
}
TransferStep RouteLibrary_Transfer(RouteStation station,uint8_t loading,uint32_t depth,
                              uint8_t index,RouteWorkStep *out) {
  const WorkEntry *e;
  if (loading) {
    if (station!=ROUTE_RAW && station!=ROUTE_ROUGH) return WORK_NONE;
    if (index>=N(raw_load)) return index==N(raw_load)?WORK_COMPLETE:WORK_NONE;
    e=&raw_load[index];
  } else {
    if (station!=ROUTE_ROUGH && station!=ROUTE_TEMP) return WORK_NONE;
    if (index>=N(temp_unload)) return index==N(temp_unload)?WORK_COMPLETE:WORK_NONE;
    e=&temp_unload[index];
  }
  if (!out) return e->step;
  uint32_t amount=e->param==R_NO_PARAM?0U:values[e->param];
  if(e->param==P_ARM_RAW && station==ROUTE_ROUGH) amount=values[P_ARM_PICK];
  if(e->param==P_ARM_TEMP) amount=depth?depth:values[station==ROUTE_ROUGH?P_ARM_ROUGH_PLACE:P_ARM_TEMP];
  *out=(RouteWorkStep){amount,e->speed==R_NO_PARAM?0U:(uint16_t)values[e->speed],
                      e->axis,e->negative,e->claw};
  return e->step;
}
uint8_t RouteLibrary_Validate(uint8_t id) {
  unsigned i,j; RouteStep s; RouteWorkStep w; uint8_t count=RouteLibrary_Count(id);
  if(!count) return 0;
  { uint8_t p=PathIndex(id),previous=255;
    for(i=0;i<paths[p].count;++i) {
      uint8_t k=paths[p].segments[i];
      if(k>=N(segments) || segments[k].from>=N(poses) || segments[k].to>=N(poses) ||
          (previous!=255 && previous!=segments[k].from)) return 0;
      previous=segments[k].to;
    }
  }
  for(i=0;i<P_COUNT;++i) if(values[i]<params[i].min || values[i]>params[i].max) return 0;
  for(i=0;i<count;++i) {
    if(!RouteLibrary_Step(id,(uint8_t)i,&s) || s.flags>R_CLEAR_QR) return 0;
    if(s.action<=R_TURN_RIGHT) {
      if(s.value<(s.action<R_TURN_LEFT?10U:1U) || s.value>(s.action<R_TURN_LEFT?3000U:360U) || s.rpm>CHASSIS_MAX_RPM || s.group) return 0;
    } else if(s.flags || s.rpm || s.value || (s.action==R_SCAN && s.group)) return 0;
    if(!s.group && s.action!=R_WORK) continue;
    if(!RouteLibrary_WorkCount(s.group)) return 0;
    for(j=0;j<RouteLibrary_WorkCount(s.group);++j) {
      static const uint32_t caps[]={ARM_M5_MAX_TRAVEL_MILLI,ARM_M6_MAX_TRAVEL_MILLI,ARM_M7_MAX_TRAVEL_MILLI};
      static const uint16_t speeds[]={ARM_M5_MAX_RPM,ARM_M6_MAX_RPM,ARM_M7_MAX_RPM};
      if(!RouteLibrary_Work(s.group,(uint8_t)j,&w) || w.claw>2 || w.negative>1) return 0;
      if(w.axis==255) { if(!w.claw || w.amount || w.rpm) return 0; }
      else if(w.axis>2 || (!w.amount && w.axis!=1U) || w.amount>caps[w.axis] || w.rpm>speeds[w.axis]) return 0;
    }
  } return 1;
}
static void PrintValue(unsigned i) {
  if(params[i].unit>=3) App_Log("%lu.%03lu",(unsigned long)(values[i]/1000U),(unsigned long)(values[i]%1000U));
  else App_Log("%lu",(unsigned long)values[i]);
}
static void Show(uint8_t id) {
  unsigned i,j; uint8_t p=PathIndex(id); RouteStep s;
  if(p==255 || !RouteLibrary_Validate(id)) { App_Print("Invalid path/config.\r\n"); return; }
  App_Log("route %u %s; %u steps; shared RAM parameters:\r\n",id,paths[p].name,RouteLibrary_Count(id));
  for(i=0;i<P_COUNT;++i) { App_Log("%s=",params[i].name); PrintValue(i); App_Log(" %s\r\n",units[params[i].unit]); }
  for(i=0;i<paths[p].count;++i) {
    uint8_t k=paths[p].segments[i]; App_Log("segment %u %s [%s -> %s]\r\n",k,segments[k].name,poses[segments[k].from],poses[segments[k].to]);
  }
  for(i=0;i<RouteLibrary_Count(id);++i) {
    (void)RouteLibrary_Step(id,(uint8_t)i,&s);
    App_Log("%u %s value=%u rpm=%u%s\r\n",i+1,actions[s.action],s.value,s.rpm,s.flags?" clear-QR":"");
    if(s.group) {
      uint8_t g=GroupIndex(s.group); App_Log(" group %u %s\r\n",s.group,groups[g].name);
      for(j=0;j<groups[g].count;++j) {
        RouteWorkStep w; (void)RouteLibrary_Work(s.group,(uint8_t)j,&w);
        static const char *const axis[]={"rotate","lift","rail"},*const pos[]={"cw","up","forward"},*const neg[]={"ccw","down","backward"};
        if(w.axis!=255) App_Log("  %u %s %s %lu.%03lu %s rpm=%u",j+1,axis[w.axis],w.negative?neg[w.axis]:pos[w.axis],
          (unsigned long)(w.amount/1000U),(unsigned long)(w.amount%1000U),w.axis?"mm":"deg",w.rpm);
        else App_Log("  %u",j+1);
        if(w.claw) App_Log(" + claw %s",w.claw==2?"close":"open");
        App_Print("\r\n");
      }
    }
  }
  App_Print("Preview only; RPM 0 inherits current module settings. Poses/clearance require calibration.\r\n");
}
void RouteLibrary_Command(const char *command) {
  char line[96],*op,*a,*b,*extra; uint32_t v; unsigned i;
  if(!command || strlen(command)>=sizeof(line)) goto invalid;
  if(!strcmp(command,"nav")) { RouteLibrary_ReportNavigation(); return; }
  if(!strcmp(command,"nav reset")) {
    memcpy(nav,nav_defaults,sizeof(nav)); RouteLibrary_ReportNavigation(); return;
  }
  if(!strncmp(command,"nav set ",8U)) {
    uint16_t candidate[NAV_COUNT];
    strcpy(line,command+8U);
    for(i=0;i<NAV_COUNT;++i) {
      char *field=strtok(i?NULL:line," ");
      if(!App_ParseU32(field,1U,3000U,&v)) break;
      candidate[i]=(uint16_t)v;
    }
    if(i!=NAV_COUNT || strtok(NULL," ") || !ValidNav(candidate)) {
      App_Print("NAV REJECT: invalid value or leg length.\r\n"); return;
    }
    memcpy(nav,candidate,sizeof(nav));
    RouteLibrary_ReportNavigation();
    App_Print("NAV OK: map parameters applied to RAM.\r\n");
    return;
  }
  memcpy(line,command,strlen(command)+1); op=strtok(line," "); a=strtok(NULL," "); b=strtok(NULL," "); extra=strtok(NULL," ");
  if(!op) {
    for(i=0;i<N(paths);++i) App_Log("route %u %s (%u steps)\r\n",paths[i].id,paths[i].name,RouteLibrary_Count(paths[i].id));
    return;
  }
  if(!strcmp(op,"show") && !b && (!a || App_ParseU32(a,1,255,&v))) { Show(a?(uint8_t)v:1U); return; }
  if(!strcmp(op,"export") && !a) {
    App_Print("/* Replace matching RP_ definitions in route_config.h; arm units are 0.001mm/deg. */\r\n");
    for(i=0;i<P_COUNT;++i) App_Log("#define %s %luU\r\n",params[i].macro,(unsigned long)values[i]);
    return;
  }
  if(!strcmp(op,"reset") && !a) { ResetParameters(); App_Print("Route defaults restored.\r\n"); return; }
  if(!strcmp(op,"set") && a && b && !extra) {
    for(i=0;i<P_COUNT;++i) if(!strcmp(a,params[i].name)) {
      if(params[i].unit>=3) { if(!ArmUnits_ParseMilli(b,&v)) goto invalid; }
      else if(!App_ParseU32(b,params[i].min,params[i].max,&v)) goto invalid;
      if(v<params[i].min || v>params[i].max) goto invalid;
      values[i]=v; App_Log("RAM %s=",a); PrintValue(i); App_Log(" %s\r\n",units[params[i].unit]); return;
    }
  }
invalid: App_Print("route [show [ID]|set NAME VALUE|reset|export|nav [set VALUES|reset]|start ID|next|status|stop]\r\n");
}
