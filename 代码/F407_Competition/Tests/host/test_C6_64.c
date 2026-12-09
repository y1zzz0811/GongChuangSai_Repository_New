/* Full production modules, fake UART/encoders only. No hardware connection. */
#define C6_63_NO_MAIN
#include "test_C6_63.c"

static void verify_planned_group(unsigned kind,int sign) {
  const char *const commands[]={"route2 single ground 2 0 80","route2 single raw 2 3 0 80",
    "route2 single ring 2 3 0 80","route2 single stack 2 3 0 80"};
  reset(); prepare_route2(); audit_chassis_duration=500U; audit_arm_duration=300U;
  unsigned requests=0U,segments=0U,previous_triggers=0U,fore_end=0U;
  int64_t origin=models[7].pos;
  cmd(commands[kind]);
  for(unsigned t=0U;t<90000U && (Route2_IsActive() || Route2_IsPending());++t) {
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      pi_request[0]=0; ++requests;
      assert(!pi_during_motion && !models[6].pos && !MotorBench_IsBusy() && !ArmBench_IsBusy());
      if(requests==2U) assert(last_pi_at-last_feedback_idle_at<8U);
      if(requests==2U) {
        assert(segments==2U && moves[7]==1U && overlap_ticks);
        assert(strstr(output,sign<0?"fore=-39 right=20 M7-target=10":"fore=39 right=-20 M7-target=-10"));
      }
      vision_reply(id,target,requests==1U?sign*49382:0,requests==1U?sign*20888:0,0U,0U,(uint8_t)type);
    }
    tick(1U);
    if(triggers[2]!=previous_triggers) {
      previous_triggers=triggers[2]; ++segments;
      if(segments==1U) assert(!moves[7] && models[1].pulses==497U);
      if(segments==2U) {
        assert(fore_end && now>fore_end && models[1].pulses==255U);
        assert(!models[6].moving);
      }
    }
    if(segments==1U && !models[1].moving && !fore_end) fore_end=now;
    if(segments==1U) assert(!moves[7]);
  }
  assert(requests==2U && strstr(output,"ROUTE2 ARM TRIAL DONE"));
  assert(!models[6].pos && llabs(models[7].pos-origin)<=1 && verify_frames()==(kind<2U?2U:4U));
  printf("PASS planned kind=%u sign=%d: one frozen plan, fore/aft then lateral, lateral/M7 overlap, final image after both axes complete\n",kind,sign);
}

static void verify_queued_cancel(unsigned fault) {
  reset(); prepare_route2(); audit_chassis_duration=700U;
  cmd("route2 single ground 2 0 80"); wait_text("VISION request");
  unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2); pi_request[0]=0;
  vision_reply(id,target,-49000,-20000,0U,0U,1U);
  if(fault==1U) drop_id=2U;
  for(unsigned t=0U;t<5000U && !stops[2];++t) {
    tick(1U);
    if(!fault && models[1].moving) { cmd("!"); break; }
    if(fault==2U && triggers[2]==1U && !models[1].moving) { cmd("!"); break; }
    if(fault==3U && triggers[2]==1U && !models[1].moving) drop_id=7U;
    if(fault==4U && triggers[2]==1U && !models[1].moving) {cmd("stopall");break;}
  }
  tick(1200U);
  assert(!Route2_IsActive() && !Route2_IsPending() && !moves[7] && !moves[6]);
  assert(triggers[2]<=1U && !pi_request[0] && stops[2] && stops[6]);
  unsigned before=triggers[2]; tick(1500U); assert(triggers[2]==before && !moves[7]);
  printf("PASS queued group cancel/fault=%u: no later lateral/M7 command or observation\n",fault);
}

static void verify_batch_reuse(unsigned no_lift,unsigned exhausted) {
  reset(); prepare_route2(); cmd("route2 vision on"); cmd("route2 rawvision on");
  route_scan(no_lift?3U:2U);
  unsigned cursor=0U,raw_item=0U,batch=0U,requests=0U,raw_images=0U,raw_done=0U,all_done=0U;
  unsigned before_correction=0U,aligned_triggers=0U;
  int64_t aligned[5]={0};
  char operation[32]="";
  for(unsigned t=0U;t<500000U && Mission_IsRunning();++t) {
    tick(1U);
    const char *event=strstr(output+cursor,"@route2 ");
    if(event) {
      unsigned id,item; char kind[16],text[48];
      assert(sscanf(event,"@route2 %u %15s %31s %u %u",&id,kind,operation,&batch,&item)==5);
      cursor=(unsigned)(strchr(event,'\n')-output+1);
      if(!strcmp(operation,"load_raw")) {
        if(!strcmp(kind,"ready")) { raw_item=item; requests=0U; }
        if(!strcmp(kind,"done")) {
          ++raw_done;
          assert(triggers[2]==aligned_triggers);
          for(unsigned i=1U;i<=4U;++i) assert(models[i].pos==aligned[i]);
          assert(llabs(models[7].pos+67809)<=1 && !models[6].pos && !models[5].pos);
        }
      }
      if(!strcmp(kind,"done")) ++all_done;
      snprintf(text,sizeof(text),"route2 ack %u ok",id); cmd(text);
    }
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      if(type==2U) {
        ++requests; ++raw_images;
        if(raw_item==1U && requests==1U) {
          assert(!strstr(pi_request,",RAW,"));
          before_correction=triggers[2];
        } else {
          if(raw_item==1U) {
            aligned_triggers=triggers[2]; assert(aligned_triggers==before_correction+2U);
            for(unsigned i=1U;i<=4U;++i) aligned[i]=models[i].pos;
          } else {
            assert(triggers[2]==aligned_triggers);
            for(unsigned i=1U;i<=4U;++i) assert(models[i].pos==aligned[i]);
            assert(strstr(pi_request,exhausted?",RAW,90,12":",RAW,-30,12"));
          }
          assert(llabs(models[7].pos-(-67809+(exhausted?10424:-10424)))<=22);
        }
      }
      pi_request[0]=0;
      int forward=type==2U && raw_item==1U && requests==1U?(exhausted?90000:-30000):
        type==2U && raw_item==2U && exhausted?30000:0;
      int left=type==2U && raw_item==1U && requests==1U?12000:0;
      vision_reply(id,target,forward,left,0U,0U,(uint8_t)type);
    }
  }
  if(exhausted) {
    assert(Mission_GetState()==MISSION_FAULT && raw_done==1U && raw_images==3U);
    assert(strstr(output,"forward chassis budget insufficient") && triggers[2]==aligned_triggers);
    assert(!Route2_IsActive());
    puts("PASS RAW visit budget spans items: next item cannot silently reset exhausted80mm allowance");
  } else {
    if(Mission_GetState()!=MISSION_DONE) fprintf(stderr,"%s\n",output+(used>6000U?used-6000U:0));
    MissionSnapshot task; Mission_GetSnapshot(&task);
    assert(task.state==MISSION_DONE && task.grabs==12U && task.places==12U && all_done==(no_lift?24U:6U));
    assert(raw_done==6U && raw_images==8U);
    assert(moves[6]>0U);
    printf("PASS route%u two batches: first RAW aligns; next two retain chassis/reapply M7 with new colour frames; depart from the aligned pose; correct tray and24 transfers\n",no_lift?3U:2U);
  }
}

#ifndef C6_64_NO_MAIN
int main(void) {
  run_C6_63_regression();
  for(unsigned kind=0U;kind<4U;++kind) for(int sign=-1;sign<=1;sign+=2) verify_planned_group(kind,sign);
  for(unsigned fault=0U;fault<5U;++fault) verify_queued_cancel(fault);
  verify_batch_reuse(0U,0U); verify_batch_reuse(1U,0U); verify_batch_reuse(0U,1U);
  reset(); Servo_Command("status");
  assert(strstr(output,"tray 1=1050 2=1650 3=2320 us"));
  puts("PASS calibrated tray power-up defaults1050/1650/2320us");
  return 0;
}

#endif
