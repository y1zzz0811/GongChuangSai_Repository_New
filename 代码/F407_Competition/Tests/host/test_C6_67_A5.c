#include "route_config.h"
#define C6_67_A4_NO_MAIN
#include "test_C6_67_A4.c"
static unsigned occurrences(const char *source,const char *needle) {
  unsigned n=0;const char *p=source;while((p=strstr(p,needle))){++n;p+=strlen(needle);}return n;
}
static void navigation_tables(void) {
  reset();RouteStep step;
  const unsigned value[]={65,90,1680,90,65};
  const unsigned action[]={R_FORWARD,R_TURN_RIGHT,R_LEFT,R_TURN_RIGHT,R_BACKWARD};
  assert(RouteLibrary_LegCount(ROUTE_RAW,ROUTE_ROUGH)==5U);
  for(unsigned i=0;i<5U;++i){assert(RouteLibrary_LegStep(ROUTE_RAW,ROUTE_ROUGH,i,&step));assert(step.value==value[i] && step.action==action[i]);}
  assert(RouteLibrary_LegStep(ROUTE_SCAN,ROUTE_RAW,3U,&step) && step.action==R_RIGHT && step.value==925U);
  assert(RouteLibrary_LegCount(ROUTE_ROUGH,ROUTE_TEMP)==3U);
  assert(RouteLibrary_LegCount(ROUTE_TEMP,ROUTE_RAW)==4U);
  assert(RouteLibrary_LegCount(ROUTE_TEMP,ROUTE_HOME)==5U && RouteLibrary_LegCount(ROUTE_TEMP,ROUTE_HOME2)==5U);
  assert(RouteLibrary_LegStep(ROUTE_ROUGH,ROUTE_TEMP,0U,&step) && step.action==R_LEFT && step.value==880U);
  assert(RouteLibrary_LegStep(ROUTE_ROUGH,ROUTE_TEMP,2U,&step) && step.action==R_LEFT && step.value==860U);
  assert(RouteLibrary_LegStep(ROUTE_TEMP,ROUTE_RAW,2U,&step) && step.action==R_LEFT && step.value==880U);
  assert(RouteLibrary_LegStep(ROUTE_TEMP,ROUTE_HOME2,2U,&step) && step.action==R_RIGHT && step.value==1805U);
  assert(ROUTE2_ROUGH_TURN_Y==1995U && ROUTE2_ROUGH_Y==2060U && ROUTE2_LOWER_Y==2060U && ROUTE3_RETURN_Y==2070U);
  cmd("route2 status");assert(strstr(output,"@r2nav 65 1680 180 65 0 250 1995 2060 2060"));
  assert(strstr(output,"@navcfg 6 2125 1350 315 1200 250 1680 2060 320 385 320 1200 2250 2250 315 2070 0 0"));
  puts("PASS A16 long strokes absorb the rough exit and temporary approaches without moving the work poses");
}
static void two_batch_navigation(unsigned route) {
  formal_feedback(route,1U);
  assert(occurrences(output,"STEP 4/5: right 925 mm")==1U);
  assert(occurrences(output,"STEP 2/5: turn-right 90 deg")==2U);
  assert(occurrences(output,"STEP 3/5: left 1680 mm")==2U);
  assert(occurrences(output,"STEP 4/5: turn-right 90 deg")==2U);
  assert(strstr(output,"STEP 1/3: left 730 mm") && strstr(output,"STEP 1/3: left 1030 mm"));
  assert(strstr(output,"STEP 1/5: forward 57 mm"));
  assert(strstr(output,"STEP 1/4: left 735 mm"));
  assert(!strstr(output," base_shift "));
  assert(occurrences(output,"STEP 3/3: left 860 mm")==2U);
  assert(strstr(output,"STEP 3/4: left 880 mm") && strstr(output,"STEP 3/5: right 1805 mm"));
  assert(strstr(output,"STEP 3/5: left 1680 mm pulses=21390 rpm=250"));
  assert(strstr(output,"STEP 2/5: turn-right 90 deg pulses=4050 rpm=250"));
  assert(moves[6]>0U);
  if(route==3U) {
    assert(strstr(output,"STEP 2/2: backward 900 mm"));
    assert(strstr(output,"STEP 1/5: right 1020 mm"));
    assert(strstr(output,"STEP 4/5: backward 180 mm"));
    MissionSnapshot snapshot; Mission_GetSnapshot(&snapshot);
    assert(snapshot.home==2U);
  }
  printf("PASS A16 route%u both batches command 1680mm at 250RPM, then leave D by long lateral travel; full transfer completion\n",route);
}
static void edit_navigation(void) {
  reset(); RouteStep step;
  cmd("route set center 130");assert(RouteLibrary_Route2Ready());
  cmd("route nav set 2125 1200 315 1200 250 1810 2070 350 385 320 1200 2250 2250 315 2080");
  assert(strstr(output,"@navcfg 6 2125 1200 315 1200 250 1810 2070 350 385 320 1200 2250 2250 315 2080 0 0"));
  assert(RouteLibrary_LegStep(ROUTE_RAW,ROUTE_ROUGH,2,&step) && step.value==1810);
  assert(RouteLibrary_LegStep(ROUTE_ROUGH,ROUTE_TEMP,0,&step) && step.value==120);
  assert(RouteLibrary_LegStep(ROUTE_TEMP,ROUTE_HOME2,1,&step) && step.value==880);
  assert(RouteLibrary_LegStep(ROUTE_TEMP,ROUTE_HOME,1,&step) && step.value==885);
  cmd("route nav");
  assert(occurrences(output,"@navcfg 6 2125 1200 315 1200 250 1810 2070 350 385 320 1200 2250 2250 315 2080 0 0")==2U);
  cmd("route nav set 2125 1200 315 1200 250 1200 2070 350 385 320 1200 2250 2250 315 2080");
  assert(strstr(output,"NAV REJECT"));
  assert(RouteLibrary_LegStep(ROUTE_RAW,ROUTE_ROUGH,2,&step) && step.value==1810);
  cmd("route nav set 2125 1350 315 1200 250 1680 2050 350 385 350 1200 2250 2250 315 2070");
  assert(RouteLibrary_LegCount(ROUTE_ROUGH,ROUTE_TEMP)==4U && RouteLibrary_LegCount(ROUTE_TEMP,ROUTE_RAW)==4U);
  cmd("route nav set 2125 1350 315 1200 250 1680 2050 350 385 345 1200 2250 2250 315 2070");
  assert(RouteLibrary_LegCount(ROUTE_ROUGH,ROUTE_TEMP)==6U);
  assert(RouteLibrary_LegStep(ROUTE_ROUGH,ROUTE_TEMP,4,&step) && step.action==R_FORWARD && step.value==35U);
  assert(RouteLibrary_LegStep(ROUTE_ROUGH,ROUTE_TEMP,5,&step) && step.action==R_BACKWARD && step.value==40U);
  cmd("route nav set 2125 1350 315 1200 250 1680 2050 350 385 365 1200 2250 2250 315 2070");
  assert(RouteLibrary_LegStep(ROUTE_ROUGH,ROUTE_TEMP,4,&step) && step.action==R_FORWARD && step.value==15U);
  assert(RouteLibrary_LegStep(ROUTE_TEMP,ROUTE_RAW,0,&step) && step.action==R_BACKWARD && step.value==15U);
  cmd("route nav reset");
  assert(RouteLibrary_LegStep(ROUTE_RAW,ROUTE_ROUGH,2,&step) && step.value==1680);
  puts("PASS navigation RAM: grouped validation, linked D exit, independent route3 return, defaults restore");
}
#ifndef C6_67_A5_NO_MAIN
int main(int argc,char **argv) {
  if(argc==2 && !strcmp(argv[1],"--route3")) {
    two_batch_navigation(3U); edit_navigation(); return 0;
  }
  run_C6_67_A4_regression();navigation_tables();two_batch_navigation(2U);two_batch_navigation(3U);edit_navigation();return 0;
}
#endif
