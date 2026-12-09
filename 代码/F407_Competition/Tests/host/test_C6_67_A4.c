#define C6_67_A2_NO_MAIN
#include "test_C6_67_A2.c"

static void corrupt_encoder_feedback(unsigned flat) {
  for(unsigned i=1U;i<8U;++i) audit_encoder_bias[i]=(int64_t)(i*17777U)*(i%2U?1:-1);
  audit_encoder_flat=flat;
}
static void assert_no_route_odometry_error(void) {
  assert(!strstr(output,"route arm start does not match reference"));
  assert(!strstr(output,"M6 not at recorded top"));
  assert(!strstr(output,"M6 descent conflicts") && !strstr(output,"M6 lost restore clearance"));
  assert(!strstr(output,"return direction or travel not verified"));
}
static void single_feedback(unsigned kind,unsigned flat) {
  const char *const cmds[]={"route2 single ground 2 0 0","route2 single raw 2 5 0 0",
    "route2 single ring 2 3 0 0","route2 single stackcolor 2 5 0 0"};
  reset();prepare_route2();corrupt_encoder_feedback(flat);cmd(cmds[kind]);unsigned requests=0U;
  for(unsigned t=0U;t<90000U && (Route2_IsActive()||Route2_IsPending());++t) {
    if(pi_request[0]) {
      unsigned id,target;assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      pi_request[0]=0;++requests;
      vision_reply(id,target,requests==1U?-8998:0,requests==1U?-3917:0,0U,0U,(uint8_t)type);
    }
    tick(1U);
  }
  assert(requests==2U && strstr(output,"ROUTE2 ARM TRIAL DONE") && !strstr(output,"STOP:"));
  assert(strstr(output,"fore=0 right=0 M7-target=8 mm"));
  assert_no_route_odometry_error();
  printf("PASS A4 single%u encoder-flat=%u: screenshot8mm M7 correction and full transfer without odometry rejection\n",kind,flat);
}
static void formal_feedback(unsigned route,unsigned flat) {
  reset();prepare_route2();corrupt_encoder_feedback(flat);
  cmd("route2 vision on");cmd("route2 rawvision on");route_scan((uint8_t)route);
  unsigned cursor=0U,raw=0U,ring=0U,replies=0U;
  for(unsigned t=0U;t<600000U && Mission_IsRunning();++t) {
    tick(1U);const char *e=strstr(output+cursor,"@route2 ");
    if(e) {unsigned id;char command[48];assert(sscanf(e,"@route2 %u",&id)==1);
      cursor=(unsigned)(strchr(e,'\n')-output+1);snprintf(command,sizeof(command),"route2 ack %u ok",id);cmd(command);}
    if(pi_request[0]) {
      unsigned id,target;assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      int fwd=0,left=0;
      if(type==2U && !raw){raw=1U;fwd=-8998;left=-3917;}
      if(type==0U && target==3U && !ring){ring=1U;fwd=-79390;left=46271;}
      pi_request[0]=0;vision_reply(id,target,fwd,left,0U,0U,(uint8_t)type);++replies;
    }
  }
  MissionSnapshot s;Mission_GetSnapshot(&s);
  assert(s.state==MISSION_DONE && s.grabs==12U && s.places==12U && replies==26U);
  assert(raw && ring && !strstr(output,"STOP:"));assert_no_route_odometry_error();
  printf("PASS A4 route%u encoder-flat=%u: all7axes biased; 8mm M7 +69mm chassis correction;24transfers finish\n",route,flat);
}
static void retained_driver_fault(unsigned fault) {
  reset();prepare_route2();corrupt_encoder_feedback(1U);cmd("route2 single raw 2 5 0 0");
  for(unsigned t=0U;t<20000U && !pi_request[0];++t)tick(1U);
  unsigned id,target;assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);pi_request[0]=0;
  vision_reply(id,target,-8998,-3917,0U,0U,2U);
  if(fault==0U)drop_id=7U;else if(fault==1U)stall_id=7U;
  for(unsigned t=0U;t<20000U && Route2_IsActive();++t) {
    tick(1U);
    if(fault==2U && models[7].moving){cmd("!");break;}
  }
  settle();assert(!Route2_IsActive() && stops[2] && stops[6]);
  if(fault!=2U) assert(ArmBench_HasFault());
  assert_no_route_odometry_error();
  printf("PASS A4 fault%u: communication/stall/stop still halts both buses with frozen encoders\n",fault);
}
static void run_C6_67_A4_regression(void) {
  run_C6_67_A2_regression();
  for(unsigned k=0;k<4U;++k)for(unsigned flat=0;flat<2U;++flat)single_feedback(k,flat);
  for(unsigned route=2;route<=3U;++route)for(unsigned flat=0;flat<2U;++flat)formal_feedback(route,flat);
  for(unsigned fault=0;fault<3U;++fault)retained_driver_fault(fault);
}
#ifndef C6_67_A4_NO_MAIN
int main(void) {run_C6_67_A4_regression();return 0;}
#endif
