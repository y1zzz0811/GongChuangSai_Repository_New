/* Test real motion-frame speed/acceleration with simulated hardware only. */
#define main previous_regression_main
#include "test_competition.c"
#undef main

/* Observe production task telemetry independently of manual ACK prompts. */
static void read_current_task(char *operation,unsigned *batch,unsigned *item,
                              unsigned *color,unsigned *ring) {
  Route2_ReportDecision(1U);
  const char *last=NULL,*next=output;
  while((next=strstr(next,"@r2decision "))!=NULL) {last=next;++next;}
  char phase_name[32];unsigned b,i,c,r;
  assert(last && sscanf(last,"@r2decision %31s %31s %u %u %u %u",
    operation,phase_name,&b,&i,&c,&r)==6);
  if(batch)*batch=b;
  if(item)*item=i;
  if(color)*color=c;
  if(ring)*ring=r;
}

static unsigned verify_frames(void) {
  unsigned count=0U;
  for(unsigned i=0U;i<arm_n;++i) {
    if(arm_ids[i]==7U) {
      assert(arm_rpms[i]==150U && arm_accels[i]==50U);
      ++count;
    } else {
      assert(arm_accels[i]==(arm_ids[i]==5U?10U:100U));
      assert(arm_rpms[i]==(arm_ids[i]==5U?50U:ARM_M6_DEFAULT_RPM));
    }
  }
  return count;
}

static void verify_rail_apis(void) {
  reset(); prepare_route2(); cmd("arm speed 7 20");
  assert(ArmBench_RouteRail(65,75)); settle();
  assert(ArmBench_RouteRail(75,65)); settle();
  assert(verify_frames()==2U);
  reset(); prepare_route2(); cmd("arm speed 7 20");
  ArmBench_ResetPickupRail();
  assert(ArmBench_PickupRail(0,-10)); settle();
  assert(ArmBench_PickupRail(-10,0)); settle();
  assert(verify_frames()==2U);
  puts("PASS both visual M7 APIs send 150RPM/acceleration50 in both directions despite RAM speed=20");
}

static void verify_single(unsigned kind,int sign) {
  const char *const names[]={"ground","raw","ring","stack"};
  unsigned requests=0U;
  char text[64];
  reset(); prepare_route2(); cmd("arm speed 7 20");
  int64_t origin=models[7].pos;
  snprintf(text,sizeof(text),kind==0U?"route2 single ground 2 30 30":
           kind==1U?"route2 single raw 2 3 30 30":
           kind==2U?"route2 single ring 2 3 30 30":"route2 single stack 2 3 30 30");
  cmd(text);
  for(unsigned t=0U;t<90000U && !strstr(output,"ROUTE2 ARM TRIAL DONE");++t) {
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      assert(type==(kind==1U?2U:kind==2U?0U:1U));
      assert(!moves[6]); /* no held-object observation */
      pi_request[0]=0; ++requests;
      vision_reply(id,target,requests==1U?sign*10000:0,
                   requests==1U?6000:0,0U,0U,(uint8_t)type);
    }
    tick(1);
  }
  assert(strstr(output,"ROUTE2 ARM TRIAL DONE") && requests==2U);
  assert(verify_frames()==(kind<2U?2U:4U));
  assert(llabs(models[7].pos-origin)<=1 && !models[6].pos);
  printf("PASS %s sign=%d: correction/application/restore all 150RPM/50, fresh replies and return verified\n",names[kind],sign);
}

static void verify_formal(unsigned no_lift) {
  reset(); prepare_route2(); cmd("arm speed 7 20");
  cmd("route2 vision on"); cmd("route2 rawvision on");
  route_scan(no_lift?3U:2U);
  unsigned cursor=0U,requests=0U,items=0U,corrected=0U,batch=0U;
  char operation[32]="";
  for(unsigned t=0U;t<400000U && Mission_IsRunning();++t) {
    tick(1);
    const char *event=strstr(output+cursor,"@route2 ");
    if(event) {
      unsigned id; char kind[16],text[40];
      assert(sscanf(event,"@route2 %u %15s %31s %u",&id,kind,operation,&batch)==4);
      if(!strcmp(kind,"done")) ++items;
      cursor=(unsigned)(strchr(event,'\n')-output+1);
      snprintf(text,sizeof(text),"route2 ack %u ok",id); cmd(text);
    }
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      read_current_task(operation,&batch,NULL,NULL,NULL);
      unsigned bit=type==2U?1U:type==0U?2U:
        !strcmp(operation,"reload_rough")?4U:batch==2U?8U:0U;
      int forward=bit && !(corrected&bit)?10000:0;
      if(forward) corrected|=bit;
      pi_request[0]=0; ++requests;
      vision_reply(id,target,forward,0,0U,0U,(uint8_t)type);
    }
  }
  MissionSnapshot task; Mission_GetSnapshot(&task);
  if(task.state!=MISSION_DONE) fprintf(stderr,"%s\n",output+(used>5000?used-5000:0));
  assert(task.state==MISSION_DONE && task.grabs==12U && task.places==12U &&
         items==(no_lift?24U:6U) && corrected==15U && requests==28U);
  assert(task.grabs==12U && task.places==12U && verify_frames()>0U);
  assert(moves[6]>0U);
  printf("PASS route%u: two batches, RAW/RING/reload TOP/stack TOP corrections, all M7 frames 150RPM/50\n",no_lift?3U:2U);
}

#ifndef C6_59_NO_MAIN
int main(void) {
  verify_rail_apis();
  for(unsigned kind=0U;kind<4U;++kind) {
    verify_single(kind,1);
    verify_single(kind,-1);
  }
  verify_formal(0U);
  verify_formal(1U);
  return 0;
}
#endif
