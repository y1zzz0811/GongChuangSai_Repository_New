#include <stdint.h>
#include <string.h>
#include "mission.h"
#include "motor_bench.h"
#include "arm_bench.h"
static unsigned display_page,result_pages,premature_results,task_pages;
static void observe_hmi(const uint8_t *data,uint16_t size) {
  for(unsigned j=0U;j<size;++j) {
    if(j+10U<=size && !memcmp(data+j,"page page0",10U)) { display_page=0U;++task_pages; }
    if(j+10U<=size && !memcmp(data+j,"page page1",10U)) {
      display_page=1U;++result_pages;
      if(Mission_IsRunning() || MotorBench_IsBusy() || ArmBench_IsBusy()) ++premature_results;
    }
  }
}
#define HMI_TX_OBSERVER observe_hmi
#define C6_67_A8_NO_MAIN
#include "test_C6_67_A8.c"

static void capture_reset(void) {
  display_page=9U;result_pages=premature_results=task_pages=0U;
}
static void full_display_route(unsigned route) {
  capture_reset();ack_scope(route);tick(4U);
  assert(Mission_GetState()==MISSION_DONE && display_page==1U);
  assert(result_pages==1U && task_pages && !premature_results);
  unsigned before=result_pages;tick(1000U);assert(result_pages==before);
  cmd("mission reset");cmd("hmi task");tick(1U);assert(display_page==0U);
  cmd("hmi result");tick(1U);assert(display_page==1U);
  cmd(route==3U?"route start 3":"route start 2");tick(2U);
  assert(Mission_IsRunning() && display_page==0U);
  cmd("!");settle();
  printf("PASS A9 route%u: full return switches once; next run restores QR page; motion ACK scope retained\n",route);
}
static void route1_display(void) {
  capture_reset();reset();prepare_route2();raw_station();
  assert(!result_pages && display_page==0U);
  cmd("route1 next");
  for(unsigned i=0;i<200000U && MotorBench_IsBusy();++i)tick(1U);
  settle();
  assert(!MotorBench_HasFault() && display_page==1U && result_pages==1U && !premature_results);
  puts("PASS A9 route1: station work and final return complete before switching results");
}
static void stop_display(void) {
  capture_reset();reset();prepare_route2();route_scan(2U);
  wait_text("@route2 1 ready load_raw");
  cmd("hmi result");tick(1U);
  assert(strstr(output,"Busy: HMI preview locked") && !result_pages);
  cmd("!");settle();assert(!result_pages && display_page==0U);
  puts("PASS A9 stop/preview: busy preview rejected and canceled run keeps QR page");
}
static void leg_display(void) {
  capture_reset();reset();
  assert(MotorBench_StartLeg(ROUTE_START,ROUTE_SCAN));settle();
  assert(!result_pages);
  cmd("chassis forward 100");settle();assert(!result_pages);
  puts("PASS A9 standalone leg/move: ordinary motion completion is not full-course completion");
}
static void console_recovers(void) {
  reset();
  pc_rx_failures=2U;
  HAL_UART_ErrorCallback(&pc);
  tick(5U);
  assert(stops[2] && stops[6] && !pc.rx);
  tick(125U);
  assert(pc.rx && !pc_rx_failures);
  cmd("imu status"); cmd("light status");
  assert(strstr(output,"@imu ") && strstr(output,"light capabilities=manual-v1"));
  assert(!triggers[2] && !triggers[6]);
  puts("PASS console: RX re-arms after two failures and responds to IMU/light queries without reset");
}
static void qr_skip_routes(void) {
  const char *const starts[]={"route start 1","route start 2","route start 3"};
  for (unsigned route=0U;route<3U;++route) {
    reset(); prepare_route2(); cmd("qr skip status");
    assert(strstr(output,"@qrskip 0"));
    cmd("qr skip on");
    assert(strstr(output,"@qrskip 1") && !triggers[2]);
    cmd(starts[route]); wait_text("STEP 2/");
    assert(!strstr(output,"QR skipped:"));
    cmd("qr skip off");
    assert(strstr(output,"Busy/fault: QR skip unchanged."));
    wait_text(route==0U?"ROUTE1 raw:":"@route2 1 ready load_raw");
    assert(occurrences(output,"QR skipped: debug task 123+123+123+123")==1U);
    scan_route(); /* A later real frame must not replace the debug task. */
    char code[16];
    assert(QrBridge_GetCode(code,NULL,NULL) && !strcmp(code,"123+123+123+123"));
    if (route) {
      MissionSnapshot snapshot; Mission_GetSnapshot(&snapshot);
      assert(!strcmp(snapshot.task_code,code));
    }
    cmd("!"); settle();
  }
  reset(); prepare_route2(); cmd("qr skip on"); cmd("qr skip off");
  cmd(starts[0]); wait_text("ROUTE1: check QR");
  assert(!strstr(output,"QR skipped:") && triggers[2]==2U);
  scan_route(); wait_text("ROUTE1 raw:");
  puts("PASS optional QR skip for all three routes; busy writes rejected, reboot and off restore real QR");
}
/* mode: full completion, driver preflight failure, active stop. */
static void pickup_overlap(unsigned route,unsigned visual,unsigned mode) {
  reset(); prepare_route2();
  cmd("route2 status"); assert(strstr(output,"@r2pickparallel 1"));
  if (visual) cmd("route2 vision on");
  route_scan((uint8_t)route);
  unsigned check=0U,staged=0U,overlap=0U,base_before=0U,arm_before=0U,arm_frames_before=0U;
  unsigned placing=0U,place_overlap=0U,place_lift=0U;
  size_t cursor=0U;
  for (unsigned t=0U;t<220000U && Mission_IsRunning();++t) {
    tick(1U);
    if (!placing && strstr(output,"@r2decision place_rough coarse_pick_check")) {
      placing=1U;
      place_lift=moves[6];
      audit_chassis_duration=400U; audit_arm_duration=380U;
    }
    if (!place_overlap && placing && models[1].moving && Servo_IsBusy()) {
      assert(models[5].moving==visual && moves[6]==place_lift && !pi_request[0]);
      place_overlap=1U;
    }
    if (!check && strstr(output,"@r2decision reload_rough coarse_pick_check")) {
      check=1U;
      base_before=triggers[2]; arm_before=moves[6];
      audit_chassis_duration=400U; audit_arm_duration=380U;
      arm_frames_before=sent[6];
    }
    if (check && !staged && strstr(output,"@r2decision reload_rough coarse_pick_stage")) {
      staged=1U;
      if (!visual) assert(sent[6]==arm_frames_before); /* No separate pose query before preflight. */
      if (mode==1U) drop_id=5U;
    }
    if (!overlap && staged && models[1].moving && models[5].moving && Servo_IsBusy()) {
      overlap=1U;
      assert(moves[6]==arm_before && !models[7].moving && !pi_request[0]);
      if (mode==2U) cmd("!");
    }
    const char *event=strstr(output+cursor,"@route2 ");
    if (event) {
      unsigned id; char command[40];
      assert(sscanf(event,"@route2 %u",&id)==1);
      cursor=(size_t)(strchr(event,'\n')-output+1);
      snprintf(command,sizeof(command),"route2 ack %u ok",id);cmd(command);
    }
    if (pi_request[0]) {
      unsigned id,target;
      assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      assert(!MotorBench_IsBusy() && !ArmBench_IsBusy() && !Servo_IsBusy());
      uint8_t top=(uint8_t)(strstr(pi_request,",TOP")!=NULL);
      pi_request[0]=0; vision_reply(id,target,0,0,0U,0U,top);
    }
  }
  settle();
  assert(check && place_overlap);
  if (!mode) {
    MissionSnapshot snapshot; Mission_GetSnapshot(&snapshot);
    assert(staged && overlap && snapshot.state==MISSION_DONE && snapshot.grabs==12U && snapshot.places==12U);
  } else {
    assert(moves[6]==arm_before && stops[2] && stops[6] && !Servo_OutputUs(1U));
    assert(Mission_GetState()==(mode==2U?MISSION_STOPPED:MISSION_FAULT));
    if (mode==1U) assert(!overlap && triggers[2]==base_before);
    else assert(overlap);
  }
  printf("PASS A18 route%u vision=%u mode=%u: default placement and pickup overlap, descent join and stop\n",route,visual,mode);
}
/* The first raw slot can already be selected. Check the second pickup, which
 * must physically switch the tray while facing the same station. */
static void raw_tray_and_turn(uint8_t parallel) {
  reset(); prepare_route2();
  if (!parallel) cmd("route2 pickparallel off");
  route_scan(2U);
  wait_text("@route2 1 ready load_raw");
  unsigned lower=moves[6];
  cmd("route2 ack 1 ok");
  for (unsigned t=0U;t<5000U && Servo_OutputUs(0U)!=CLAW_CLOSE;++t) tick(1U);
  assert(Servo_OutputUs(0U)==CLAW_CLOSE && moves[6]==lower+1U);
  unsigned claw_closed_at=now;
  for (unsigned t=0U;t<1000U && moves[6]==lower+1U;++t) tick(1U);
  assert(moves[6]==lower+2U && now-claw_closed_at>=300U);
  wait_text("@route2 2 done load_raw");
  unsigned base_before=triggers[2],lift_before=moves[6],turn_before=moves[5];
  audit_arm_duration=440U;
  cmd("route2 ack 2 ok");
  uint8_t overlap=0U;
  for (unsigned t=0U;t<12000U && !strstr(output,"@route2 3 ready load_raw");++t) {
    tick(1U);
    if (models[5].moving && Servo_IsBusy()) overlap=1U;
    assert(triggers[2]==base_before && moves[6]==lift_before);
  }
  assert(overlap==parallel && moves[5]==turn_before+1U);
  assert(strstr(output,"@route2 3 ready load_raw") && !Servo_IsBusy() && !ArmBench_IsBusy());
  assert(Servo_OutputSettled(1U,300U));
  if (!parallel) assert(now-last_motion_end<300U); /* S1 already open after the turn. */
  const char *timing=strstr(output,"ARM M6 timing down:");
  unsigned preflight,arrival,settle_time;
  assert(timing && sscanf(timing,"ARM M6 timing down: preflight=%u arrival_sample=%u settle_join=%u",
                          &preflight,&arrival,&settle_time)==3);
  assert(preflight>0U && arrival>=25U && arrival<100U && settle_time<200U);
  assert(strstr(output,"ARM M6 timing up:"));
  cmd("!"); settle();
  printf("PASS A19 raw pickup parallel=%u: M5/S2 overlap matches mode; M6 timing and ready ACK verified\n",parallel);
}
static void early_lift_feedback(unsigned missed_sample) {
  reset(); prepare_route2();
  audit_lift_duration=400U;
  lift_arrival_drop_at=missed_sample;
  assert(ArmBench_RouteAction(1U,1U,60000U,0U));
  for (unsigned t=0U;t<1000U && !models[6].moving;++t) tick(1U);
  assert(models[6].moving);
  unsigned lift_start=models[6].started,frames_at_start=sent[6];
  for (unsigned t=0U;t<100U && sent[6]==frames_at_start;++t) tick(1U);
  unsigned first_feedback=now-lift_start;
  assert(sent[6]>frames_at_start && first_feedback>=25U && first_feedback<40U);
  assert(models[6].moving && ArmBench_IsBusy());
  while (models[6].moving) tick(1U);
  unsigned stopped_at=now;
  assert(ArmBench_IsBusy());
  settle();
  assert(!ArmBench_HasFault() && !moves[5]);
  assert(lift_arrival_samples==missed_sample+5U);
  if (!missed_sample) assert(now-stopped_at<200U);
  printf("PASS A21 M6 first query at %u ms, exactly five continuous samples (reset at sample %u)\n",
         first_feedback,missed_sample);
}
static void aligned_navigation(void) {
  reset();
  RouteStep plan[ROUTE_LEG_MAX_STEPS];
  assert(RouteLibrary_PlanLeg(ROUTE_ROUGH,ROUTE_TEMP,150,10,plan)==3U);
  assert(plan[0].action==R_LEFT && plan[0].value==1030U);
  assert(plan[1].action==R_TURN_RIGHT && plan[1].value==90U);
  assert(plan[2].action==R_LEFT && plan[2].value==850U);
  assert(RouteLibrary_PlanLeg(ROUTE_TEMP,ROUTE_RAW,-150,10,plan)==4U);
  assert(plan[0].action==R_LEFT && plan[0].value==735U);
  assert(plan[2].action==R_LEFT && plan[2].value==870U);
  assert(RouteLibrary_PlanLeg(ROUTE_TEMP,ROUTE_HOME,-150,-10,plan)==5U);
  assert(plan[0].action==R_LEFT && plan[0].value==735U);
  assert(plan[2].action==R_RIGHT && plan[2].value==1815U);
  assert(RouteLibrary_PlanLeg(ROUTE_TEMP,ROUTE_HOME2,150,10,plan)==5U);
  assert(plan[0].action==R_RIGHT && plan[0].value==720U);
  assert(plan[2].action==R_RIGHT && plan[2].value==1795U);
  puts("PASS A18 planned departures fold ring and retained forward offsets into long legs");
}
int main(void) {
  run_C6_67_A4_regression();
  navigation_tables();aligned_navigation();edit_navigation();scan_offsets();revised_strokes();
  two_batch_navigation(2U);two_batch_navigation(3U);
  ack_scope(2U);ack_scope(3U);raw_ack_rejection();
  full_display_route(2U);full_display_route(3U);route1_display();stop_display();leg_display();
  console_recovers(); qr_skip_routes();
  raw_tray_and_turn(1U); raw_tray_and_turn(0U); early_lift_feedback(0U); early_lift_feedback(4U);
  pickup_overlap(2U,0U,0U); pickup_overlap(3U,1U,0U);
  pickup_overlap(2U,0U,1U); pickup_overlap(3U,1U,2U);
  for (unsigned route=1U; route<=3U; ++route) {
    reset(); prepare_route2();
    cmd("chassis speed linear 215");
    cmd("heading mode correct");
    cmd("heading pilot on");
    char command[]="route start 1";
    command[12]=(char)('0'+route);
    cmd(command);
    wait_text("CHASSIS RUN 1/");
    assert(triggers[2]==1U && MotorBench_IsBusy() && !MotorBench_HasFault());
    assert(!strstr(output,"HEADING BLOCKED"));
    cmd("!"); settle();
  }
  puts("PASS all routes start in correct mode with absent IMU and nondefault chassis parameters");
  return 0;
}
