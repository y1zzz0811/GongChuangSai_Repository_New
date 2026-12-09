#define C6_66_NO_MAIN
#include "test_C6_66.c"

static void single_pi_age(unsigned kind) {
  const char *const commands[]={"route2 single ground 2 0 0","route2 single raw 2 3 0 0",
    "route2 single ring 2 2 0 0","route2 single stackcolor 2 6 0 0"};
  reset();prepare_route2();cmd(commands[kind]);unsigned requests=0U;
  for(unsigned t=0U;t<120000U && (Route2_IsActive() || Route2_IsPending());++t) {
    if(pi_request[0]) {
      unsigned id,target;assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      pi_request[0]=0;++requests;
      vision_reply(id,target,requests==1U?10000:0,0,4294967295U,0U,(uint8_t)type);
    }
    tick(1U);
  }
  assert(strstr(output,"ROUTE2 ARM TRIAL DONE") && requests==2U);
  assert(!strstr(output,"VISION rejected") && !strstr(output,"expired"));
  assert(!models[5].pos && !models[6].pos);
  printf("PASS single kind=%u completes correction and transfer with AGE=UINT32_MAX\n",kind);
}

static void run_C6_67_regression(void) {
  run_C6_66_regression();
  for(unsigned kind=0U;kind<4U;++kind)single_pi_age(kind);
  formal_color_age(2U,4294967295U);formal_color_age(3U,4294967295U);
}
#ifndef C6_67_NO_MAIN
int main(void) { run_C6_67_regression(); return 0; }
#endif
