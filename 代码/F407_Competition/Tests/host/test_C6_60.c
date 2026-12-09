#define C6_59_NO_MAIN
#include "test_C6_59.c"

static void verify_parallel(unsigned kind,unsigned slow,unsigned omit_forward) {
  unsigned requests=0U;
  const char *const names[]={"ground","raw","ring","stack"};
  char text[80];
  reset(); prepare_route2();
  audit_arm_duration=slow==1U?1200U:40U;
  audit_chassis_duration=slow==2U?1200U:40U;
  int64_t origin=models[7].pos;
  snprintf(text,sizeof(text),kind==0U?"route2 single ground 2 100%s":
           kind==1U?"route2 single raw 2 3 100%s":
           kind==2U?"route2 single ring 2 3 100%s":"route2 single stack 2 3 100%s",
           omit_forward?"":" 0");
  cmd(text);
  for(unsigned t=0U;t<90000U && !strstr(output,"ROUTE2 ARM TRIAL DONE");++t) {
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      assert(type==(kind==1U?2U:kind==2U?0U:1U));
      assert(!pi_during_motion && !moves[6]);
      assert(!MotorBench_IsBusy() && !ArmBench_IsBusy());
      if(requests) assert(last_pi_at-last_feedback_idle_at<8U);
      pi_request[0]=0; ++requests;
      vision_reply(id,target,requests==1U?10000:0,requests==1U?12000:0,0U,0U,(uint8_t)type);
    }
    tick(1);
  }
  assert(strstr(output,"ROUTE2 ARM TRIAL DONE") && requests==2U);
  assert(overlap_ticks && first_arm_start==first_chassis_start);
  assert(strstr(output,"@r2align 1 parallel preparing -12 0 -10 30 3"));
  assert(strstr(output,"@r2align 1 parallel done -12 0 -10 30 0"));
  if(slow) {
    char wait[96]; snprintf(wait,sizeof(wait),"@r2align 1 parallel moving -12 0 -10 30 %u",slow==1U?2U:1U);
    assert(strstr(output,wait));
  }
  assert(verify_frames()==(kind<2U?2U:4U));
  assert(!models[6].pos && llabs(models[7].pos-origin)<=1);
  for(unsigned i=1U;i<=4U;++i) assert(models[i].rpm==30U);
  printf("PASS %s slow=%u omitted-FWD=%u: same-tick start, actual overlap, two images, both-complete barrier, correct restore\n",names[kind],slow,omit_forward);
}

static void verify_coarse_raw(void) {
  reset(); prepare_route2(); unsigned requests=0U;
  cmd("route2 single raw 2 3 100 30");
  for(unsigned t=0U;t<90000U && !strstr(output,"ROUTE2 ARM TRIAL DONE");++t) {
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2 && target==3U);
      ++requests;
      if(requests==2U) { assert(strstr(pi_request,",RAW,17,0")); assert(!moves[7]); }
      if(requests==3U) assert(strstr(pi_request,",RAW,27,12"));
      assert(!pi_during_motion && !moves[6]);
      pi_request[0]=0;
      vision_reply(id,target,requests==1U?27000:requests==2U?10000:0,requests<=2U?12000:0,0U,0U,2U);
    }
    tick(1);
  }
  assert(requests==3U && strstr(output,"ROUTE2 ARM TRIAL DONE"));
  assert(strstr(output,"@r2align 1 coarse moving 0 17 0 30 1"));
  assert(strstr(output,"@r2align 2 parallel preparing -12 0 -10 30 3"));
  assert(triggers[2]==4U && verify_frames()==2U);
  puts("PASS coarse fore/aft remains separate; existing RAW DF/DL carries combined net movement; both chassis axes restore");
}

static void verify_stop_and_fault(unsigned fault) {
  reset(); prepare_route2(); cmd("route2 single ground 2 100 0");
  wait_text("VISION request");
  unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2); pi_request[0]=0;
  if(fault==1U) drop_id=7U;
  if(fault==2U) models[6].pos=1000;
  if(fault==3U) { audit_arm_duration=10000U; audit_chassis_duration=10000U; }
  vision_reply(id,target,10000,12000,0U,0U,1U);
  if(!fault) {
    for(unsigned t=0U;t<3000U && !MotorBench_TrimPrepared();++t) tick(1);
    assert(MotorBench_TrimPrepared() && !triggers[2] && !moves[7]);
    cmd("!");
  } else if(fault==3U) {
    for(unsigned t=0U;t<3000U && !overlap_ticks;++t) tick(1);
    assert(overlap_ticks); cmd("!");
  } else {
    for(unsigned t=0U;t<4000U && !stops[2];++t) tick(1);
  }
  tick(1000);
  assert(stops[2] && stops[6] && !Route2_IsActive() && !Route2_IsPending());
  assert(!models[1].moving && !models[7].moving && !pi_request[0] && !moves[6]);
  if(fault!=3U) assert(!triggers[2] && !moves[7]);
  puts("PASS prepare/moving cancel or failed M7 preflight/top gate stops both buses, no descent or late observation");
}

static void verify_tiers_and_rounds(void) {
  assert(MotorBench_TrimSpeed(1)==20U && MotorBench_TrimSpeed(-10)==20U);
  assert(MotorBench_TrimSpeed(11)==30U && MotorBench_TrimSpeed(-100)==30U);
  for(unsigned failure=0U;failure<2U;++failure) {
    reset(); prepare_route2(); unsigned requests=0U;
    cmd("route2 single ground 2 100 0");
    for(unsigned t=0U;t<90000U && (Route2_IsPending() || Route2_IsActive());++t) {
      if(pi_request[0]) {
        unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
        pi_request[0]=0; ++requests;
        int error=requests<=4U || failure?(requests%2U?6000:-6000):0;
        vision_reply(id,target,error,error,0U,0U,1U);
      }
      tick(1);
    }
    assert(requests==5U && strstr(output,"@r2align 4 parallel"));
    for(unsigned i=1U;i<=4U;++i) assert(models[i].rpm==20U);
    if(failure) assert(strstr(output,"alignment did not converge") && !moves[6]);
    else assert(strstr(output,"ROUTE2 ARM TRIAL DONE"));
  }
  puts("PASS inclusive 10mm speed tier and four grouped rounds; fifth out-of-tolerance result stops before descent");
}

static void run_parallel_regression(void) {
  verify_rail_apis();
  for(unsigned k=0U;k<4U;++k) { verify_parallel(k,0U,0U); verify_single(k,-1); }
  verify_parallel(2U,1U,1U); verify_parallel(3U,2U,1U);
  verify_coarse_raw();
  for(unsigned fault=0U;fault<4U;++fault) verify_stop_and_fault(fault);
  verify_tiers_and_rounds();
  verify_formal(0U); verify_formal(1U);
}
#ifndef C6_60_NO_MAIN
int main(void) { run_parallel_regression(); return 0; }
#endif
