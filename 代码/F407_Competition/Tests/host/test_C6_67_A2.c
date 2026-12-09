#define C6_67_NO_MAIN
#include "test_C6_67.c"

static void long_wait_single(unsigned kind,unsigned stop_after) {
  const char *const commands[]={"route2 single ground 2 0 0","route2 single raw 2 3 0 0",
    "route2 single ring 2 2 0 0","route2 single stackcolor 2 6 0 0"};
  reset();prepare_route2();cmd(commands[kind]);
  for(unsigned t=0;t<20000U && !pi_request[0];++t) tick(1U);
  assert(pi_request[0] && Route2_IsWaitingForVision());
  unsigned id,target;assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
  unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
  pi_request[0]=0;unsigned before=arm_n,base_before=triggers[2];
  now+=2400000U;tick(1U); /* Beyond9s/12s/90s,120s/480s and30minutes. */
  assert(Route2_IsActive() && Route2_IsWaitingForVision() && !ArmBench_HasFault());
  assert(arm_n==before && triggers[2]==base_before && !strstr(output,"arm trial timeout"));
  if(stop_after) {
    cmd("!");settle();vision_reply(id,target,0,0,0U,0U,(uint8_t)type);tick(10U);
    assert(!Route2_IsActive() && !Route2_IsPending() && arm_n==before && stops[2] && stops[6]);
  } else {
    vision_reply(id+1U,target,0,0,0U,0U,(uint8_t)type);tick(8U);
    assert(Route2_IsWaitingForVision() && arm_n==before);
    vision_reply(id,target,0,0,0U,0U,(uint8_t)type);
    for(unsigned t=0;t<30000U && Route2_IsActive();++t)tick(1U);
    assert(strstr(output,"ROUTE2 ARM TRIAL DONE") && !strstr(output,"STOP:"));
  }
  printf("PASS A2 single%u waits40minutes stationary; %s\n",kind,stop_after?"stop cancels and late reply cannot resume":"wrongID rejected, correct reply completes");
}

static void long_wait_formal(unsigned route) {
  reset();prepare_route2();cmd("route2 vision on");cmd("route2 rawvision on");
  cmd(route==3U?"route start 3":"route start 2");
  for(unsigned t=0;t<20000U && !Route2_IsWaitingForVision();++t)tick(1U);
  assert(Route2_IsWaitingForVision() && Mission_IsRunning()); /* READ_QR */
  now+=2400000U;tick(1U);assert(Mission_IsRunning());
  const char frame[]="QR,156+123+516+231\n";
  feed(&pi,(const uint8_t *)frame,sizeof(frame)-1U);tick(8U);
  unsigned cursor=0U,replies=0U;
  for(unsigned t=0;t<500000U && Mission_IsRunning();++t) {
    tick(1U);const char *event=strstr(output+cursor,"@route2 ");
    if(event) {
      unsigned id;char text[48];assert(sscanf(event,"@route2 %u",&id)==1);
      cursor=(unsigned)(strchr(event,'\n')-output+1);
      snprintf(text,sizeof(text),"route2 ack %u ok",id);cmd(text);
    }
    if(pi_request[0]) {
      unsigned id,target;assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      pi_request[0]=0;unsigned before=arm_n,base_before=triggers[2];
      now+=2400000U;tick(1U);
      assert(Mission_IsRunning() && Route2_IsWaitingForVision());
      assert(arm_n==before && triggers[2]==base_before);
      vision_reply(id,target,0,0,0U,0U,(uint8_t)type);++replies;
    }
  }
  MissionSnapshot snapshot;Mission_GetSnapshot(&snapshot);
  assert(snapshot.state==MISSION_DONE && snapshot.grabs==12U && snapshot.places==12U && replies==24U);
  assert(snapshot.elapsed_ms>2400000U*24U && !strstr(output,"STOP:"));
  printf("PASS A2 route%u completes24transfers after40minute QR and every vision wait; wall elapsed preserved\n",route);
}

static void budget_and_health(void) {
  reset();connect_ports(1U);assert(Mission_StartCommissioning(1000U,800U));Mission_Poll();
  now+=100U;Mission_SetVisionWaiting(1U);now+=2400000U;Mission_Poll();
  assert(Mission_IsRunning());MissionSnapshot s;Mission_GetSnapshot(&s);assert(s.elapsed_ms==2400100U);
  Mission_SetVisionWaiting(0U);now+=699U;Mission_Poll();assert(Mission_IsRunning());
  now+=1U;Mission_Poll();assert(Mission_GetState()==MISSION_FAULT); /* Existing800ms active budget. */
  reset();connect_ports(1U);assert(Mission_StartCommissioning(1000U,1000U));Mission_Poll();
  Mission_SetVisionWaiting(1U);ready_mask=0U;now+=2400000U;Mission_Poll();
  assert(Mission_GetState()==MISSION_FAULT && cancels==1U);
  reset();now=UINT32_MAX-50U;connect_ports(1U);assert(Mission_StartCommissioning(1000U,800U));Mission_Poll();
  Mission_SetVisionWaiting(1U);now+=2400000U;Mission_Poll();assert(Mission_IsRunning());
  Mission_SetVisionWaiting(0U);now+=800U;Mission_Poll();assert(Mission_GetState()==MISSION_FAULT);
  puts("PASS A2 active budgets resume without reset; readiness failures and tick rollover remain effective");
}

static void run_C6_67_A2_regression(void) {
  run_C6_67_regression();
  for(unsigned k=0;k<4U;++k){long_wait_single(k,0U);long_wait_single(k,1U);}
  long_wait_formal(2U);long_wait_formal(3U);budget_and_health();
}
#ifndef C6_67_A2_NO_MAIN
int main(void) {run_C6_67_A2_regression();return 0;}
#endif
