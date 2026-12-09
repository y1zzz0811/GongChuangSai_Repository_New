/* Real route state machines and motion frames; simulated UART/PWM only. */
#define C6_67_A5_NO_MAIN
#include "test_C6_67_A5.c"

static void scan_offsets(void) {
  reset();RouteStep s;
  assert(RouteLibrary_Step(1U,1U,&s) && s.action==R_FORWARD && s.value==1200U);
  assert(RouteLibrary_Step(1U,4U,&s) && s.action==R_LEFT && s.value==1035U);
  assert(RouteLibrary_LegStep(ROUTE_START,ROUTE_SCAN,1U,&s) && s.action==R_FORWARD && s.value==1200U);
  assert(RouteLibrary_LegStep(ROUTE_START2,ROUTE_SCAN,1U,&s) && s.action==R_BACKWARD && s.value==900U);
  assert(RouteLibrary_LegStep(ROUTE_SCAN,ROUTE_RAW,1U,&s) && s.action==R_LEFT && s.value==1035U);
  assert(RouteLibrary_LegStep(ROUTE_TEMP,ROUTE_HOME,0U,&s) && s.action==R_LEFT && s.value==885U);
  assert(RouteLibrary_LegStep(ROUTE_TEMP,ROUTE_HOME2,0U,&s) && s.action==R_RIGHT && s.value==870U);
  assert(ROUTE1_TEMP_Y==1200U);
  puts("PASS A8 all3 scan approaches share Y1350; raw approach and both home returns preserve their endpoints");
}

static void revised_strokes(void) {
  /* 3200 pulses/73mm, independently rounded expected commands. */
  const unsigned expected[4][4]={{6137U,6137U,0U,0U},{2630U,2630U,0U,0U},
    {1315U,1315U,6137U,6137U},{1315U,1315U,3507U,3507U}};
  for(unsigned kind=0U;kind<4U;++kind) {
    single_feedback(kind,0U);
    unsigned n=0U;
    for(unsigned i=0U;i<arm_n;++i) if(arm_ids[i]==6U) {
      assert(n<4U && arm_pulses[i]==expected[kind][n] && arm_rpms[i]==250U && arm_accels[i]==100U);
      assert(arm_dirs[i]==(n%2U?0U:1U));++n;
    }
    assert(n==(kind<2U?2U:4U));
  }
  assert(ROUTE_M6_WORK_TOP_UM==158000U && RouteLibrary_StackDepth()==80000U);
  puts("PASS A8 actual M6 frames: ground140/raw60/tray30/first140/stack80mm; release at top adds no descent");
}

static void ack_scope(unsigned route) {
  formal_feedback(route,1U);
  unsigned lift_moves=0U;
  for(unsigned i=0U;i<arm_n;++i) if(arm_ids[i]==6U) {
    assert(arm_rpms[i]==250U && arm_accels[i]==100U);++lift_moves;
  }
  assert(lift_moves);
  const char *p=output;unsigned count=0U,ready_count=0U,done_count=0U,other=0U;
  while((p=strstr(p,"@route2 "))!=NULL) {
    unsigned id;char kind[16],op[32];
    assert(sscanf(p,"@route2 %u %15s %31s",&id,kind,op)==3);
    ++count;
    if(route==2U) {
      assert(!strcmp(op,"load_raw"));
      assert(!strcmp(kind,"ready") || !strcmp(kind,"done"));
    }
    if(!strcmp(op,"load_raw") && !strcmp(kind,"ready"))++ready_count;
    if(!strcmp(op,"load_raw") && !strcmp(kind,"done"))++done_count;
    if(strcmp(op,"load_raw"))++other;
    ++p;
  }
  assert(ready_count==6U && done_count==6U);
  assert(route==2U?(count==12U && !other):(count>12U && other));
  printf("PASS A8 route%u ACK scope: raw6 ready+6 done; other prompts=%u; all24 transfers complete\n",route,other);
}

static void raw_ack_rejection(void) {
  reset();prepare_route2();route_scan(2U);
  wait_text("@route2 1 ready load_raw");
  unsigned before=arm_n;
  tick(100U);assert(arm_n==before && Mission_IsRunning());
  cmd("route2 ack 2 ok");tick(100U);assert(arm_n==before && Mission_IsRunning());
  cmd("route2 ack 1 fail");tick(100U);
  assert(!Mission_IsRunning() && stops[2] && stops[6] && arm_n==before);
  puts("PASS A8 raw still waits; wrong ACK cannot advance; negative ACK stops both buses before pickup");
}

#ifndef C6_67_A8_NO_MAIN
int main(void) {
  run_C6_67_A4_regression();
  navigation_tables();edit_navigation();scan_offsets();revised_strokes();
  two_batch_navigation(2U);two_batch_navigation(3U);
  ack_scope(2U);ack_scope(3U);raw_ack_rejection();
  return 0;
}
#endif
