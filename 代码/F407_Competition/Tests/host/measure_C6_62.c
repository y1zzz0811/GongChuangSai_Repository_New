/* Same deterministic motion model for current code and a speed-only C6.61
 * control. Times measure software waits, not physical robot performance. */
#define main previous_regression_main
#include "test_competition.c"
#undef main

int main(void) {
  const char *const commands[]={"route2 single ground 2 0 80","route2 single raw 2 3 0 80",
    "route2 single ring 2 3 0 80","route2 single stack 2 3 0 80"};
  for(unsigned kind=0U;kind<4U;++kind) {
    reset(); prepare_route2(); tick(500U);
    unsigned requests=0U,started=now;
    cmd(commands[kind]);
    for(unsigned t=0U;t<60000U && (Route2_IsActive() || Route2_IsPending());++t) {
      if(pi_request[0]) {
        unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
        unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
        pi_request[0]=0; ++requests;
        vision_reply(id,target,0,0,0U,0U,(uint8_t)type);
      }
      tick(1U);
    }
    assert(strstr(output,"ROUTE2 ARM TRIAL DONE") && requests==1U && !moves[7]);
    unsigned signature=0U;
    for(unsigned i=0U;i<arm_n;++i)
      signature=signature*31U+arm_ids[i]*17U+arm_dirs[i]*7U+arm_rpms[i]+arm_pulses[i];
    printf("METRIC %u %u %u %u %u\n",kind,now-started,requests,arm_n,signature);
  }
  return 0;
}
