/* Production motion and mission state machines with simulated UART and I2C. */
#include "heading.h"
#include "heading_config.h"
#include "imu.h"
#include "imu_hal_stub.h"
#include "route_scene.h"

static void SimulateTurn(void);
static void SimulateYaw(void);
static void ObserveDisplay(const uint8_t *data,uint16_t size);
#define CHASSIS_TRIGGER_OBSERVER SimulateTurn
#define COMPETITION_TICK_OBSERVER SimulateYaw
#define HMI_TX_OBSERVER ObserveDisplay
#define C6_67_A8_NO_MAIN
#include "test_C6_67_A8.c"

static int trim_response;
static unsigned trim_triggers, display_results, route_turns, trim_pulses, arm_ready_count;
static uint32_t rotation_at, rotation_duration;
static int32_t yaw_before, rotation, second_turn_bias;

static void ObserveDisplay(const uint8_t *data,uint16_t size) {
  for (unsigned i=0; i+10U<=size; ++i)
    if (!memcmp(data+i,"page page1",10U)) ++display_results;
}

static void SimulateTurn(void) {
  for (unsigned i=2U; i<=4U; ++i)
    if (models[i].dir!=models[1].dir) return;
  int32_t amount=(int32_t)models[1].pulses*1000/45;
  rotation=models[1].dir?-amount:amount;
  if (models[1].rpm<=HEADING_FAST_RPM) {
    rotation=rotation*trim_response/100;
    ++trim_triggers;
    trim_pulses+=models[1].pulses;
  } else if (++route_turns==2U) rotation+=second_turn_bias;
  yaw_before=imu_test_yaw_mdeg;
  rotation_at=now;
  rotation_duration=audit_chassis_duration?audit_chassis_duration:20U;
}

static void SimulateYaw(void) {
  if (!rotation_duration) return;
  uint32_t elapsed=now-rotation_at;
  if (elapsed>=rotation_duration) {
    imu_test_yaw_mdeg=yaw_before+rotation;
    imu_test_rate_mdps=0;
    rotation_duration=0U;
  } else {
    imu_test_yaw_mdeg=yaw_before+(int32_t)((int64_t)rotation*elapsed/rotation_duration);
    imu_test_rate_mdps=rotation*1000/(int32_t)rotation_duration;
  }
  if (imu_test_yaw_mdeg>=180000) imu_test_yaw_mdeg-=360000;
  if (imu_test_yaw_mdeg< -180000) imu_test_yaw_mdeg+=360000;
}

static void Fixture(const char *mode,int32_t initial_yaw) {
  rotation_duration=0U;
  reset();
  ImuTest_Reset();
  trim_triggers=trim_pulses=route_turns=display_results=arm_ready_count=0U;
  second_turn_bias=0;
  trim_response=100;
  imu_test_yaw_mdeg=initial_yaw;
  prepare_route2();
  cmd("telemetry off");
  cmd(mode);
  Imu_Init(&imu_test_bus,1U);
  tick(90U);
}

static void Capture(void) {
  char *after=output+used;
  cmd("imu zero");
  assert(strstr(after,"IMU ZERO yaw_mdeg="));
}

static void WaitForHeading(void) {
  for (unsigned i=0; i<7000U && Heading_IsBusy(); ++i) tick(1U);
  assert(!Heading_IsBusy());
}

static void FullGainAndCalibration(void) {
  Fixture("heading mode correct",179000);
  cmd("obs set 1 1 1200 1200 150");
  assert(!RouteScene_IsClear());
  Capture();
  cmd("heading test 1.800");
  WaitForHeading();
  assert(trim_triggers==1U && trim_pulses==81U);
  assert(strstr(output,"\"event\":\"passed\"") && imu_test_yaw_mdeg< -179000);

  Fixture("heading mode correct",0);
  RouteScene_Init();
  assert(!RouteScene_IsClear());
  trim_response=60;
  cmd("heading measure -2.000");
  WaitForHeading();
  assert(trim_triggers==1U && trim_pulses==90U && !MotorBench_HasFault());
  assert(strstr(output,"\"event\":\"measured\"") && strstr(output,"\"moved\":-119"));
  puts("PASS standalone target and single-shot tests with blocked and unknown route scenes");
}

static void FourCorrections(void) {
  Fixture("heading mode correct",0);
  Capture();
  trim_response=30;
  cmd("heading test 1.800");
  WaitForHeading();
  assert(trim_triggers==4U && !MotorBench_HasFault());
  assert(strstr(output,"\"iteration\":4,") && strstr(output,"\"event\":\"passed\""));
  assert(trim_pulses<=270U);
  puts("PASS no three-correction cap, bounded cumulative angle");
}

static void ActualFaultAndReverse(void) {
  Fixture("heading mode correct",0);
  Capture();
  audit_chassis_duration=3000U;
  cmd("heading test 2.000");
  WaitForHeading();
  assert(triggers[2]==1U && MotorBench_HasFault() && stops[2] && stops[6]);
  assert(strstr(output,"step timeout"));

  Fixture("heading mode correct",0);
  Capture();
  trim_response=-100;
  cmd("heading test -2.000");
  WaitForHeading();
  assert(triggers[2]==1U && !MotorBench_HasFault() && !stops[2] && !stops[6]);
  assert(strstr(output,"\"event\":\"reverse_response\""));
  puts("PASS actuator timeout stops both buses, suspect IMU response only ends correction");
}

static void ColdRetryAndIndependence(void) {
  Fixture("heading mode off",0);
  assert(imu_test_reads);
  cmd("imu off");
  unsigned reads=imu_test_reads;
  tick(150U);
  assert(reads==imu_test_reads);
  imu_test_busy=1U;
  cmd("imu on");
  tick(180U);
  ImuSample sample;
  assert(!Imu_GetSample(&sample));
  cmd("imu status");
  assert(strstr(output,"\"last_error\":\"busy\""));
  imu_test_busy=0U;
  imu_test_missing=1U;
  tick(700U);
  assert(!Imu_GetSample(&sample));
  imu_test_missing=0U;
  imu_test_bad_config=1U;
  tick(1000U);
  assert(Imu_GetSample(&sample) && !Imu_ConfigReady());
  Capture();
  cmd("heading mode correct");
  cmd("heading check");
  assert(strstr(output,"HEADING relative_mdeg=0"));
  puts("PASS independent switch, BUSY recovery, backoff and heading check without matching config");
}

static unsigned StartApproach(uint8_t capture,uint8_t allow,uint8_t mode_correct,int32_t bias) {
  Fixture(mode_correct?"heading mode correct":"heading mode monitor",179000);
  if (allow) cmd("heading pilot on");
  cmd("chassis speed linear 215");
  cmd("route set rough_go 1750");
  if (capture) Capture();
  audit_chassis_duration=380U;
  second_turn_bias=bias;
  Heading_StartRun(2U);
  assert(MotorBench_StartLegFrom(ROUTE_RAW,ROUTE_ROUGH,-35,25,1U));
  return now;
}

static void ApproachDecision(void) {
  unsigned start=StartApproach(1U,0U,1U,1800);
  settle();
  unsigned base=now-start, base_triggers=triggers[2];
  assert(!trim_triggers && MotorBench_LegCompleted() && strstr(output,"\"event\":\"pilot_off\""));

  start=StartApproach(0U,1U,1U,1800);
  settle();
  assert(now-start==base && triggers[2]==base_triggers && !trim_triggers);
  assert(MotorBench_LegCompleted() && strstr(output,"\"event\":\"no_reference\""));

  start=StartApproach(1U,1U,1U,500);
  settle();
  assert(now-start==base && !trim_triggers && strstr(output,"\"event\":\"within_trigger\""));

  StartApproach(1U,1U,1U,5500);
  settle();
  assert(!trim_triggers && MotorBench_LegCompleted() && strstr(output,"\"event\":\"angle_limit\""));

  StartApproach(1U,1U,1U,1800);
  settle();
  assert(trim_triggers==1U && triggers[2]==base_triggers+1U && MotorBench_LegCompleted());
  assert(trim_pulses==81U || trim_pulses==80U);
  const char *point=strstr(output,"\"point\":\"approach\"");
  assert(point && strstr(point,"\"target\":-180000") && strstr(point,"\"event\":\"passed\""));
  assert(strstr(strstr(point,"\"event\":\"passed\""),"backward 65 mm"));
  puts("PASS marked rough approach only, one full-gain trim, RAM tuning accepted, no added ticks on skips");
}

static void ImuLossAroundSync(void) {
  StartApproach(1U,1U,1U,1800);
  wait_text("\"event\":\"accepted\"");
  for (unsigned i=0; i<1000U && models[1].rpm>HEADING_FAST_RPM; ++i) tick(1U);
  assert(models[1].rpm<=HEADING_FAST_RPM && !trim_triggers && Heading_IsBusy());
  cmd("imu off");
  settle();
  assert(!trim_triggers && MotorBench_LegCompleted() && !MotorBench_HasFault());
  assert(!stops[2] && !stops[6] && strstr(output,"\"event\":\"trim_cancelled\""));

  StartApproach(1U,1U,1U,1800);
  wait_text("\"event\":\"triggered\"");
  assert(trim_triggers==1U && Heading_IsBusy());
  imu_test_missing=1U;
  settle();
  assert(trim_triggers==1U && MotorBench_LegCompleted() && !MotorBench_HasFault());
  assert(!stops[2] && !stops[6] && strstr(output,"\"event\":\"imu_unavailable\""));

  StartApproach(1U,1U,1U,1800);
  wait_text("\"event\":\"accepted\"");
  imu_test_delayed=1U;
  cmd("!");
  ImuTest_Complete();
  settle();
  assert(!trim_triggers && !MotorBench_LegCompleted() && stops[2] && stops[6]);
  puts("PASS loss before/after sync and operator stop do not leave latent route or trim motion");
}

static void FullRoute(uint8_t route,uint8_t absent) {
  Fixture("heading mode correct",0);
  audit_chassis_duration=220U;
  if (!absent) Capture();
  else imu_test_missing=1U;
  cmd("heading pilot on");
  if (route==3U) { cmd("qr skip on"); cmd("route start 3"); }
  else route_scan(route);
  size_t next_log=0;
  unsigned last_id=0;
  for (unsigned t=0; t<200000U && Mission_IsRunning(); ++t) {
    tick(1U);
    const char *event=strstr(output+next_log,"@route2 ");
    if (event) {
      char command[40];
      unsigned id;
      assert(sscanf(event,"@route2 %u",&id)==1 && id>last_id);
      last_id=id;
      next_log=(size_t)(event-output)+1U;
      if (strstr(event," ready load_raw")) ++arm_ready_count;
      snprintf(command,sizeof(command),"route2 ack %u ok",id);
      cmd(command);
    }
  }
  tick(12U);
  MissionSnapshot snapshot;
  Mission_GetSnapshot(&snapshot);
  assert(snapshot.state==MISSION_DONE && snapshot.grabs==12U && snapshot.places==12U);
  assert(!trim_triggers && display_results==1U && arm_ready_count);
  assert(strstr(output,route==2U?"\"station\":\"home\"":"\"station\":\"home2\""));
  assert(route==2U?last_id==12U:last_id>12U);
  printf("PASS route %u full work, ACK and HMI with healthy or absent IMU\n",route);
}

int main(void) {
  (void)scan_offsets; (void)revised_strokes; (void)ack_scope; (void)raw_ack_rejection;
  (void)run_C6_67_A4_regression; (void)navigation_tables; (void)edit_navigation; (void)two_batch_navigation;
  FullGainAndCalibration();
  FourCorrections();
  ActualFaultAndReverse();
  ColdRetryAndIndependence();
  ApproachDecision();
  ImuLossAroundSync();
  FullRoute(2U,1U);
  FullRoute(3U,0U);
  return 0;
}
