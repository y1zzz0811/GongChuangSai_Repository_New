#define C6_60_NO_MAIN
#include "test_C6_60.c"

static void verify_wide_single(unsigned kind) {
  unsigned requests=0U;
  reset(); prepare_route2();
  const char *commands[]={"route2 single ground 2 0 80","route2 single raw 2 3 0 80",
    "route2 single ring 2 3 0 80","route2 single stack 2 3 0 80"};
  cmd(commands[kind]);
  for(unsigned t=0U;t<90000U && !strstr(output,"ROUTE2 ARM TRIAL DONE");++t) {
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      ++requests;
      if(kind==1U && requests==3U) assert(strstr(pi_request,",RAW,0,1000"));
      assert(!moves[6] && !pi_during_motion);
      pi_request[0]=0;
      vision_reply(id,target,0,requests<=2U?(kind==1U?500000:70000):0,0U,0U,(uint8_t)type);
    }
    tick(1);
  }
  assert(requests==3U && strstr(output,"ROUTE2 ARM TRIAL DONE"));
  assert(!strstr(output,"chassis travel budget exceeded") && !moves[7]);
  assert(triggers[2]==(kind==1U?3U:2U));
  cmd("route2 status");
  if(!strstr(output,kind==1U?" 0 1000 3 80 0 1":" 0 140 0 80 0 1")) fprintf(stderr,"%s\n",output+(used>1700?used-1700:0));
  assert(strstr(output,kind==1U?" 0 1000 3 80 0 1":" 0 140 0 80 0 1"));
  printf("PASS single kind=%u: cumulative lateral %u mm, legacy quota0 ignored, metadata unlimited, restore preserved\n",kind,kind==1U?1000U:140U);
}

static void verify_forward(unsigned max_case) {
  reset(); prepare_route2(); unsigned requests=0U;
  cmd("route2 single ground 2 0 80");
  for(unsigned t=0U;t<90000U && !strstr(output,"ROUTE2 ARM TRIAL DONE");++t) {
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      pi_request[0]=0; ++requests;
      vision_reply(id,target,requests==1U?(max_case?-90000:-24100):requests==2U?-10000:0,
                   !max_case && requests<=2U?-79250:0,0U,0U,1U);
    }
    tick(1);
  }
  assert(requests==3U && strstr(output,"ROUTE2 ARM TRIAL DONE"));
  assert(strstr(output,max_case?"@r2choice foreaft -80":"@r2choice foreaft -14"));
  assert(!strstr(output,"forward chassis budget insufficient"));
  assert(triggers[2]==(max_case?2U:3U));
  puts("PASS reported -24.1/-79.25mm geometry and full 80mm fore/aft correction with original return rules");
}

static void verify_top_timeout(void) {
  reset(); prepare_route2(); cmd("route2 single ground 2 0 80");
  wait_text("VISION request"); unsigned requested=last_pi_at;
  pi_request[0]=0; feed(&pi,(const uint8_t *)"abcde",5U);
  while(now-requested<8999U) tick(1);
  assert(Route2_IsActive() && !strstr(output,"VISION timeout"));
  tick(1);
  assert(strstr(output,"VISION timeout") && strstr(output,"RXbytes=5 VR=0"));
  assert(strstr(output,"PICKUP TEST vision timeout") && !strstr(output,"arm trial timeout"));
  puts("PASS user log reproduced: TOP single-request timeout remains exactly9000ms, distinct from120s trial limit");
}

static void verify_raw_total_selection(unsigned extended) {
  reset(); prepare_route2(); unsigned requests=0U;
  cmd(extended?"route2 single raw 2 3 0 80":"route2 single raw 2 3");
  unsigned started=now;
  while(now-started<122000U && (Route2_IsPending() || Route2_IsActive())) {
    if(pi_request[0] && now-last_pi_at>=80000U) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      pi_request[0]=0; ++requests;
      vision_reply(id,target,6000,0,0U,0U,2U);
    }
    tick(1);
  }
  assert(requests==1U);
  if(extended) { assert(Route2_IsActive() && !strstr(output,"arm trial timeout")); cmd("!"); }
  else assert(!Route2_IsActive() && strstr(output,"arm trial timeout"));
  puts("PASS C6.59 RAW timeout selection: no optional movement fields120s, extended form480s");
}

static void verify_formal_lateral(void) {
  reset(); prepare_route2(); cmd("route2 vision on"); route_scan(2U);
  unsigned cursor=0U,requests=0U,items=0U,wide=0U;
  for(unsigned t=0U;t<400000U && Mission_IsRunning();++t) {
    tick(1);
    const char *event=strstr(output+cursor,"@route2 ");
    if(event) {
      unsigned id; char action[16],operation[32],text[40];
      assert(sscanf(event,"@route2 %u %15s %31s",&id,action,operation)==3);
      if(!strcmp(action,"done")) ++items;
      cursor=(unsigned)(strchr(event,'\n')-output+1);
      snprintf(text,sizeof(text),"route2 ack %u ok",id); cmd(text);
    }
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned top=(strstr(pi_request,",TOP")!=NULL);
      pi_request[0]=0; ++requests;
      int side=!top && !wide?-300000:0;
      if(side) wide=1U;
      vision_reply(id,target,0,side,0U,0U,(uint8_t)top);
    }
  }
  MissionSnapshot task; Mission_GetSnapshot(&task);
  if(task.state!=MISSION_DONE) fprintf(stderr,"%s\n",output+(used>5000?used-5000:0));
  assert(task.state==MISSION_DONE && items==24U && requests==19U && wide);
  assert(!strstr(output,"work-zone boundary"));
  puts("PASS route2 accepts lateral correction beyond old station corridor and restores before subsequent items/legs");
}

int main(void) {
  run_parallel_regression();
  for(unsigned kind=0U;kind<4U;++kind) verify_wide_single(kind);
  verify_forward(0U); verify_forward(1U);
  verify_top_timeout(); verify_raw_total_selection(0U); verify_raw_total_selection(1U);
  verify_formal_lateral();
  return 0;
}
