#define C6_64_NO_MAIN
#include "test_C6_64.c"

static void verify_unlimited_single(unsigned kind,unsigned repeated,int sign) {
  const char *const commands[]={"route2 single ground 2 0 0","route2 single raw 2 3 0 80",
    "route2 single ring 2 2 0 80","route2 single stack 2 2 0 0"};
  reset(); prepare_route2(); unsigned requests=0U,segments=0U,last=0U,total=0U;
  int64_t origin=models[7].pos;
  cmd(commands[kind]);
  for(unsigned t=0U;t<120000U && (Route2_IsActive() || Route2_IsPending());++t) {
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      pi_request[0]=0; ++requests;
      assert(!pi_during_motion);
      if(requests>1U) assert(last_pi_at-last_feedback_idle_at<8U);
      assert(!MotorBench_IsBusy() && !ArmBench_IsBusy());
      int forward=0,left=0;
      if(repeated) { if(requests<=4U) forward=sign*450000; }
      else {
        const int f[]={-60699,-39707,-17825,0}; const int l[]={1762,-38769,-19111,0};
        assert(requests<=4U); forward=f[requests-1U]; left=l[requests-1U];
      }
      vision_reply(id,target,forward,left,0U,0U,(uint8_t)type);
      if(repeated && requests==5U) {
        cmd("route2 status");
        assert(strstr(output," 0 1790 1 1")); /* no uint8 wrap */
      }
    }
    tick(1U);
    if(triggers[2]!=last) {
      last=triggers[2]; ++segments;
      assert(models[1].pulses<=1019U); /* every fore/aft command<=80mm; this case also has short lateral legs */
      total+=models[1].pulses;
    }
  }
  if(!strstr(output,"ROUTE2 ARM TRIAL DONE")) fprintf(stderr,"%s\n",output+(used>5000U?used-5000U:0));
  assert(strstr(output,"ROUTE2 ARM TRIAL DONE") && !strstr(output,"budget insufficient"));
  assert(requests==(repeated?5U:4U) && !models[5].pos && !models[6].pos && llabs(models[7].pos-origin)<=1);
  if(repeated) assert(segments>40U && total>40000U);
  else assert(strstr(output,"fore=-17 right=19 M7-target=10") && strstr(output,"forward 80 mm") && strstr(output,"forward 26 mm"));
  printf("PASS unlimited single kind=%u repeated=%u sign=%d: reported failure passed, re-observe after completion,80mm segments and full return; counters beyond255\n",kind,repeated,sign);
}

static void verify_formal_unlimited(unsigned no_lift) {
  reset(); prepare_route2(); cmd("route2 vision on"); cmd("route2 rawvision on"); route_scan(no_lift?3U:2U);
  unsigned cursor=0U,raw_item=0U,batch=0U,requests=0U,raw_images=0U,raw_done=0U,all_done=0U;
  unsigned baseline=0U,aligned=0U; int64_t aligned_position[5]={0}; char op[32]="";
  for(unsigned t=0U;t<500000U && Mission_IsRunning();++t) {
    tick(1U);
    const char *event=strstr(output+cursor,"@route2 ");
    if(event) {
      unsigned id,item;char kind[16],text[48];
      assert(sscanf(event,"@route2 %u %15s %31s %u %u",&id,kind,op,&batch,&item)==5);
      cursor=(unsigned)(strchr(event,'\n')-output+1);
      if(!strcmp(op,"load_raw")) {
        if(!strcmp(kind,"ready")) {raw_item=item;requests=0U;}
        if(!strcmp(kind,"done")) {
          ++raw_done;
          if(item==1U) assert(triggers[2]==baseline+2U);
          if(item==2U) assert(triggers[2]==baseline+3U);
          if(item==3U) {
            assert(triggers[2]==baseline+3U);
            for(unsigned i=1U;i<=4U;++i) assert(models[i].pos==aligned_position[i]);
          }
          assert(llabs(models[7].pos+67809)<=1 && !models[6].pos && !models[5].pos);
        }
      }
      if(!strcmp(kind,"done")) ++all_done;
      snprintf(text,sizeof(text),"route2 ack %u ok",id);cmd(text);
    }
    if(pi_request[0]) {
      unsigned id,target;assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      int fwd=0,left=0;
      if(type==2U) {
        ++requests;++raw_images;
        if(raw_item==1U && requests==1U) {
          assert(!strstr(pi_request,",RAW,")); baseline=triggers[2];
          fwd=90000;left=150000;
        } else if(raw_item==2U && requests==1U) {
          assert(strstr(pi_request,",RAW,90,150")); assert(triggers[2]==baseline+2U);
          fwd=30000;
        } else if(raw_item==2U) {
          assert(strstr(pi_request,",RAW,120,150")); aligned=triggers[2];
        } else if(raw_item==3U) {
          assert(strstr(pi_request,",RAW,120,150") && triggers[2]==aligned);
          for(unsigned i=1U;i<=4U;++i) aligned_position[i]=models[i].pos;
        }
      }
      pi_request[0]=0;vision_reply(id,target,fwd,left,0U,0U,(uint8_t)type);
    }
  }
  MissionSnapshot task;Mission_GetSnapshot(&task);
  if(task.state!=MISSION_DONE) fprintf(stderr,"%s\n",output+(used>5000U?used-5000U:0));
  assert(task.state==MISSION_DONE && task.grabs==12U && task.places==12U && all_done==(no_lift?24U:6U));
  assert(raw_done==6U && raw_images==10U && !strstr(output,"budget insufficient"));
  assert(moves[6]>0U && strstr(output,"departure right=0 forward=-10 mm"));
  printf("PASS formal route%u: RAW retains lateral and longitudinal correction through all three items and departs from aligned pose; two batches and24 transfers\n",no_lift?3U:2U);
}

static void verify_segment_cancel(unsigned after) {
  reset();prepare_route2();audit_chassis_duration=400U;
  cmd("route2 single ground 2 0 0");wait_text("VISION request");
  unsigned id,target;assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);pi_request[0]=0;
  vision_reply(id,target,450000,12000,0U,0U,1U);
  for(unsigned t=0U;t<10000U;++t) {
    tick(1U);if(triggers[2]==after && models[1].moving) {cmd("!");break;}
  }
  tick(1200U);assert(!Route2_IsActive() && !Route2_IsPending() && !moves[7] && !moves[6]);
  assert(triggers[2]==after && !pi_request[0] && stops[2] && stops[6]);
  printf("PASS stop after fore/aft segment%u cancels remaining segments, lateral and M7\n",after);
}

static void verify_formal_boundary_removed(unsigned route,const char *operation,int fwd) {
  reset();prepare_route2();cmd("route2 vision on");cmd("route2 rawvision on");route_scan((uint8_t)route);
  unsigned cursor=0U,injected=0U,replies=0U;char op[32]="";
  for(unsigned t=0U;t<500000U && Mission_IsRunning();++t) {
    tick(1U);const char *event=strstr(output+cursor,"@route2 ");
    if(event) {
      unsigned id;char kind[16],cmdline[40];
      assert(sscanf(event,"@route2 %u %15s %31s",&id,kind,op)==3);
      cursor=(unsigned)(strchr(event,'\n')-output+1);
      snprintf(cmdline,sizeof(cmdline),"route2 ack %u ok",id);cmd(cmdline);
    }
    if(pi_request[0]) {
      unsigned id,target;assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      pi_request[0]=0;
      read_current_task(op,NULL,NULL,NULL,NULL);
      if(!injected && !strcmp(op,operation) && (!strcmp(op,"load_raw") || target==3U)) {
        assert(type==(!strcmp(operation,"load_raw")?2U:0U));
        vision_reply(id,target,fwd,46271,0U,0U,(uint8_t)type);injected=1U;
      } else vision_reply(id,target,0,0,0U,0U,(uint8_t)type);
      ++replies;
    }
  }
  MissionSnapshot s;Mission_GetSnapshot(&s);
  assert(injected && s.state==MISSION_DONE && s.grabs==12U && s.places==12U && replies==25U);
  assert(!strstr(output,"work-zone boundary") && !strstr(output,"STOP:"));
  if(fwd==-79390) {
    assert(strstr(output,"fore=-69 right=-46 M7-target=10 mm"));
    assert(strstr(output,"@r2choice foreaft -69"));
  } else {
    assert(fwd==-500000 && strstr(output,"fore=-490 right=-46 M7-target=10 mm"));
    assert(strstr(output,"@r2choice foreaft -80") && strstr(output,"@r2choice foreaft -10"));
  }
  printf("PASS A3 route%u %s fwd=%d/left=46271: boundary removed, correction/restoration and24transfers complete\n",route,operation,fwd);
}

static void run_C6_65_regression(void) {
  run_C6_63_regression();
  for(unsigned kind=0U;kind<4U;++kind) for(int sign=-1;sign<=1;sign+=2) verify_planned_group(kind,sign);
  for(unsigned fault=0U;fault<5U;++fault) verify_queued_cancel(fault);
  verify_batch_reuse(0U,0U);verify_batch_reuse(1U,0U);
  for(unsigned kind=0U;kind<4U;++kind) verify_unlimited_single(kind,0U,1);
  verify_unlimited_single(0U,1U,1);verify_unlimited_single(1U,1U,-1);
  verify_formal_unlimited(0U);verify_formal_unlimited(1U);
  verify_segment_cancel(1U);verify_segment_cancel(2U);
  for(unsigned route=2U;route<=3U;++route) {
    verify_formal_boundary_removed(route,"load_raw",-79390);
    verify_formal_boundary_removed(route,"place_rough",-79390);
    verify_formal_boundary_removed(route,"place_temp",-79390);
  }
  verify_formal_boundary_removed(2U,"load_raw",-500000);
}
#ifndef C6_65_NO_MAIN
int main(void) { run_C6_65_regression(); return 0; }
#endif
