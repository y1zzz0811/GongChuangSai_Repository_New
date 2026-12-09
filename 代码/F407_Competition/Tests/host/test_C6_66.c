#define C6_65_NO_MAIN
#include "test_C6_65.c"

static void inject_top(unsigned id,unsigned tag,unsigned color) {
  char body[80]; unsigned crc=0U;
  int n=snprintf(body,sizeof(body),"VR,%u,%u,10,0,0,0,TOP",id,tag);
  if(color) n+=snprintf(body+n,sizeof(body)-(size_t)n,",%u",color);
  for(int i=0;i<n;++i) {
    crc^=(unsigned char)body[i];
    for(unsigned j=0;j<8U;++j) crc=((crc<<1)^((crc&128U)?7U:0U))&255U;
  }
  snprintf(body+n,sizeof(body)-(size_t)n,",%02X\n",crc);
  feed(&pi,(const uint8_t *)body,strlen(body)); tick(10U);
}

static void color_stack(unsigned color) {
  reset(); prepare_route2(); char command[64];
  snprintf(command,sizeof(command),"route2 single stackcolor 3 %u 0 0",color); cmd(command);
  unsigned requests=0U;
  for(unsigned t=0;t<90000U && (Route2_IsActive() || Route2_IsPending());++t) {
    if(pi_request[0]) {
      unsigned id,tag,selected;
      assert(sscanf(pi_request,"VQ,%u,%u,TOP,%u",&id,&tag,&selected)==3);
      assert(tag==1U && selected==color); pi_request[0]=0; ++requests;
      if(requests==1U) {
        unsigned before=moves[6];
        inject_top(id,tag,0U); inject_top(id,tag,color%6U+1U); inject_top(id+1U,tag,color);
        assert(Route2_IsActive() && moves[6]==before && !pi_request[0]);
      }
      vision_reply(id,tag,requests==1U?10000:0,0,0U,0U,1U);
    }
    tick(1U);
  }
  assert(strstr(output,"ROUTE2 ARM TRIAL DONE") && requests==2U && !models[6].pos && !models[5].pos);
  cmd("route2 status"); char expected[64];
  snprintf(expected,sizeof(expected),"@r2single stack 3 1 0 0 %u 0 0 1 1 1",color);
  assert(strstr(output,expected));
  printf("PASS color stack %u: rejects uncolored/wrong/stale replies; aligns, picks and stacks from slot3\n",color);
}

static void formal_color_age(unsigned route,unsigned age) {
  reset(); prepare_route2(); cmd("route2 vision on"); cmd("route2 rawvision on"); route_scan((uint8_t)route);
  unsigned cursor=0U,top_count=0U; unsigned batch=0U,item=0U,color=0U,ring=0U;
  char op[32]="";
  const unsigned colors[2][3]={{1,5,6},{5,1,6}};
  for(unsigned t=0;t<500000U && Mission_IsRunning();++t) {
    tick(1U); const char *event=strstr(output+cursor,"@route2 ");
    if(event) {
      unsigned id; char kind[16],text[48];
      assert(sscanf(event,"@route2 %u %15s %31s %u %u %u %u",&id,kind,op,&batch,&item,&color,&ring)==7);
      cursor=(unsigned)(strchr(event,'\n')-output+1);
      snprintf(text,sizeof(text),"route2 ack %u ok",id);cmd(text);
    }
    if(pi_request[0]) {
      unsigned id,target,selected;
      assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      if(type==1U) {
        /* Task metadata no longer comes from manual prompts in route2.
         * Read the current production decision report instead. */
        read_current_task(op,&batch,&item,&color,&ring);
        assert(sscanf(pi_request,"VQ,%u,%u,TOP,%u",&id,&target,&selected)==3);
        assert(batch>=1U && batch<=2U && item>=1U && item<=3U);
        assert(selected==color && color==colors[batch-1U][item-1U] && target==ring);
        assert(!strcmp(op,"reload_rough") || (!strcmp(op,"place_temp") && batch==2U));
        ++top_count;
      }
      pi_request[0]=0; vision_reply(id,target,0,0,age,0U,(uint8_t)type);
    }
  }
  MissionSnapshot snapshot; Mission_GetSnapshot(&snapshot);
  assert(snapshot.state==MISSION_DONE && snapshot.grabs==12U && snapshot.places==12U && top_count==9U);
  printf("PASS route%u: all9 TOP requests match task color and ring across24 transfers/two batches\n",route);
}

static void run_C6_66_regression(void) {
  run_C6_65_regression();
  for(unsigned color=1U;color<=6U;++color) color_stack(color);
  formal_color_age(2U,0U); formal_color_age(3U,0U);
  reset(); prepare_route2(); cmd("route2 single stackcolor 2 0 0 0"); assert(!Route2_IsPending());
  cmd("route2 single stackcolor 2 7 0 0"); assert(!Route2_IsPending());
  puts("PASS invalid stack color cannot start motion");
}
#ifndef C6_66_NO_MAIN
int main(void) { run_C6_66_regression(); return 0; }
#endif
