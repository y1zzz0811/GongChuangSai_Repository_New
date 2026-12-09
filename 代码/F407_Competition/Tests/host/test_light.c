/* Reuse the actual UART/motion simulator, with a separately named old main. */
#define C6_67_A4_NO_MAIN
#include "test_C6_67_A4.c"
#include "light_ws2812.h"
extern int light_test_init_fail,light_test_start_fail;
extern unsigned light_test_starts,light_test_stops;
extern const uint32_t *light_test_buffer;
extern uint16_t light_test_count;

static LightStatus light_status(void) { LightStatus s; Light_GetStatus(&s);return s; }
static void finish_light(void) { Light_OnTransferComplete();Light_Poll(); }
static void frame_and_latest(void) {
  reset();Light_Poll();
  assert(light_status().requested_on==0U && light_status().sent_r==-1);
  assert(light_test_count==704U);
  for(unsigned i=0;i<256U;++i)assert(light_test_buffer[i]==0U);
  for(unsigned i=448U;i<704U;++i)assert(light_test_buffer[i]==0U);
  for(unsigned i=256U;i<448U;++i)assert(light_test_buffer[i]==27U);
  finish_light();assert(light_status().sent_r==0 && !light_status().busy);
  Competition_Command("light on");Light_Poll();
  uint32_t snapshot[704];memcpy(snapshot,light_test_buffer,sizeof(snapshot));
  unsigned before=light_test_starts;
  Competition_Command("light level 128");Competition_Command("light off");Competition_Command("light level 64");Competition_Command("light on");
  assert(memcmp(snapshot,light_test_buffer,sizeof(snapshot))==0); /* in-flight array immutable */
  assert(light_test_starts==before);
  finish_light();assert(light_status().sent_r==32 && light_status().busy);
  assert(light_test_starts==before+1U);
  assert(light_test_buffer[256U]==27U && light_test_buffer[257U]==72U); /* 64 MSB first */
  finish_light();assert(light_status().sent_r==64 && !light_status().busy);
  Competition_Command("light off");Light_Poll();finish_light();
  Competition_Command("light level 200");Light_Poll();finish_light();
  assert(!light_status().requested_on && light_status().level==200U && light_status().sent_r==0);
  uint32_t rev=light_status().target_rev,tx=light_status().tx_count;
  Competition_Command("light on extra");Competition_Command("light level 0");Competition_Command("light level 256");Competition_Command("light level 1.5");
  assert(light_status().target_rev==rev);
  Competition_Command("light off");Light_Poll();finish_light();
  assert(light_status().tx_count==tx+1U); /* same value still permits explicit resend */
  puts("PASS light frames:8x24bit,320us head/tail,MSB pulse widths,immutable DMA and latest goal; off preserves level; strict commands and resend");
}
static void failure_isolation(void) {
  reset();light_test_init_fail=1;Light_Poll();
  assert(light_status().error==1U && light_status().busy);
  now+=50U;Light_Poll();
  assert(light_status().error==1U && !light_status().busy);
  assert(!ArmBench_HasFault() && !MotorBench_HasFault());
  light_test_init_fail=0;cmd("light on");Light_Poll();finish_light();assert(light_status().sent_r==32);
  cmd("light off");Light_Poll();Light_OnTransferError();Light_Poll();
  assert(light_status().error==3U && light_status().busy && !ArmBench_HasFault());
  now+=50U;Light_Poll();finish_light();
  assert(!light_status().error && !light_status().busy && light_status().sent_r==0);
  cmd("light on");Light_Poll();now+=21U;Light_Poll();
  assert(light_status().error==4U && !ArmBench_HasFault());
  light_test_start_fail=1;cmd("light off");Light_Poll();assert(light_status().error==2U);
  light_test_start_fail=0;cmd("light on");Light_Poll();finish_light();assert(!light_status().error);
  puts("PASS light failures: bounded retry after DMA error, persistent failures isolated, next command recovers");
}
static void active_single(unsigned kind) {
  const char *const commands[]={"route2 single ground 2 0 0","route2 single raw 2 3 0 0",
    "route2 single ring 2 2 0 0","route2 single stackcolor 2 6 0 0"};
  reset();prepare_route2();cmd(commands[kind]);
  for(unsigned t=0;t<20000U && !pi_request[0];++t)tick(1U);
  assert(pi_request[0] && Route2_IsWaitingForVision());
  char original[sizeof(pi_request)];memcpy(original,pi_request,sizeof(pi_request));
  unsigned arm_before=arm_n,base_before=triggers[2];
  cmd("light level 128");cmd("light on");Light_Poll();finish_light();
  assert(Route2_IsActive() && Route2_IsWaitingForVision());
  assert(!memcmp(original,pi_request,sizeof(pi_request)) && arm_before==arm_n && base_before==triggers[2]);
  cmd("light off");Light_Poll();finish_light();assert(!light_status().requested_on);
  cmd("light on");Light_Poll();finish_light();
  cmd("!");assert(light_status().requested_on); /* task stop must not own the light */
  cmd("light off");Light_Poll();finish_light();assert(!light_status().requested_on);
  printf("PASS light independence during single%u: unchanged VQ/movement/wait, immediate controls; task stop preserves light\n",kind);
}
static void active_formal(unsigned route) {
  reset();Light_Poll();finish_light();prepare_route2();
  cmd("route2 vision on");cmd("route2 rawvision on");route_scan((uint8_t)route);
  unsigned cursor=0U,replies=0U;
  for(unsigned t=0;t<500000U && Mission_IsRunning();++t) {
    tick(1U);const char *event=strstr(output+cursor,"@route2 ");
    if(event) {
      unsigned id;char text[48];assert(sscanf(event,"@route2 %u",&id)==1);
      cursor=(unsigned)(strchr(event,'\n')-output+1U);
      snprintf(text,sizeof(text),"route2 ack %u ok",id);cmd(text);
    }
    if(pi_request[0]) {
      unsigned id,target;assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      char original[sizeof(pi_request)];memcpy(original,pi_request,sizeof(pi_request));
      unsigned arm_before=arm_n,base_before=triggers[2];
      Competition_Command(replies%2U?"light level 128":"light level 64");
      Competition_Command(replies%2U?"light on":"light off");Light_Poll();finish_light();
      assert(!memcmp(original,pi_request,sizeof(pi_request)));
      assert(arm_n==arm_before && triggers[2]==base_before && Mission_IsRunning());
      pi_request[0]=0;vision_reply(id,target,0,0,0U,0U,(uint8_t)type);++replies;
    }
  }
  MissionSnapshot snapshot;Mission_GetSnapshot(&snapshot);
  assert(snapshot.state==MISSION_DONE && snapshot.grabs==12U && snapshot.places==12U && replies==24U);
  assert(light_status().requested_on && light_status().level==128U && !strstr(output,"STOP:"));
  printf("PASS light route%u: toggled+adjusted at all24 visual requests; both batches complete; task completion retains manual light\n",route);
}
int main(void) {
  (void)run_C6_67_A4_regression;
  frame_and_latest();failure_isolation();
  for(unsigned kind=0;kind<4U;++kind)active_single(kind);
  active_formal(2U);active_formal(3U);
  return 0;
}
