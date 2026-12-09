/* Gradual encoder feedback validates actual10mm release, not a time delay. */
#define C6_59_NO_MAIN
#include "test_C6_59.c"

static void prepare_overlap_feedback(unsigned relative,int sign,unsigned depth,unsigned reversed) {
  reset(); prepare_route2();
  audit_lift_reversed=reversed;
  if(relative) { ArmBench_ResetPickupRail(); assert(ArmBench_PickupRail(0,(int16_t)(sign*10))); }
  else assert(ArmBench_RouteRail(65,(int16_t)(65+sign*10)));
  settle();
  assert(ArmBench_RouteAction(1U,1U,depth,0U)); settle();
  audit_progressive_lift=1U; audit_lift_duration=1500U; audit_rail_duration=250U;
}
static void prepare_overlap(unsigned relative,int sign,unsigned depth) {
  prepare_overlap_feedback(relative,sign,depth,0U);
}

static void verify_direct(unsigned relative,int sign,unsigned slow_rail) {
  prepare_overlap(relative,sign,70000U);
  if(slow_rail) audit_rail_duration=2200U;
  unsigned previous_moves=moves[7];
  assert(ArmBench_LiftRestore(70000U,0U,(int16_t)(sign*10),(uint8_t)relative));
  unsigned started=now,turns=moves[5],both_ended=0U;
  while(ArmBench_IsBusy() && now-started<10000U) {
    tick(1U);
    if(moves[7]==previous_moves) assert(!lift_rail_starts);
    if(models[6].moving || models[7].moving) assert(ArmBench_IsBusy());
    if(lift_rail_starts && !models[6].moving && !models[7].moving && !both_ended) both_ended=now;
  }
  assert(!ArmBench_HasFault() && !ArmBench_IsBusy());
  assert(lift_rail_starts==1U && lift_rail_overlap_ticks>0U);
  assert(lift_rail_start_rise*73000>=10000LL*65536);
  assert(!models[6].pos && llabs(models[7].pos+67809)<=1 && moves[5]==turns);
  assert(both_ended && now-both_ended>=200U);
  assert(strstr(output,"M6 and M7 driver arrivals confirmed"));
  assert(verify_frames()>=2U);
  printf("PASS direct relative=%u sign=%d slow-rail=%u: measured10mm gate, real overlap, both endpoints, no M5\n",relative,sign,slow_rail);
}

static void verify_gate_boundary(void) {
  for(unsigned reversed=0U;reversed<2U;++reversed) {
    prepare_overlap_feedback(1U,1,70000U,reversed);
    unsigned before=moves[7];
    assert(ArmBench_LiftRestore(70000U,0U,10,1U));
    while(!models[6].moving) tick(1U);
    audit_freeze_lift=1U;
    int64_t threshold=(10000LL*65536+72999)/73000;
    int64_t up=reversed?-1:1;
    models[6].pos=models[6].start_pos+up*(threshold-1);
    tick(180U); assert(moves[7]==before && !lift_rail_starts);
    models[6].pos=models[6].start_pos+up*threshold;
    for(unsigned t=0U;t<150U && !lift_rail_starts;++t) tick(1U);
    assert(lift_rail_starts==1U && lift_rail_start_rise==threshold);
    audit_freeze_lift=0U;
    settle();
    assert(!ArmBench_HasFault() && !models[6].pos && llabs(models[7].pos+67809)<=1);
  }
  puts("PASS exact clearance boundary: one encoder count below10mm blocked, rounded-up threshold releases; both encoder polarities");
}

static void verify_already_restored(void) {
  prepare_overlap(1U,1,70000U);
  /* Simulate a rail already at its saved origin; M6 must still finish. */
  models[7].pos=-67809;
  unsigned before=moves[7];
  assert(ArmBench_LiftRestore(70000U,0U,10,1U));
  settle();
  assert(!ArmBench_HasFault() && !models[6].pos && moves[7]==before+1U && lift_rail_starts);
  puts("PASS route rail uses the commanded return stroke without inferring completion from encoder origin");
}

static void verify_failure(unsigned fault) {
  prepare_overlap(1U,1,70000U);
  unsigned previous_moves=moves[7],turns=moves[5];
  assert(ArmBench_LiftRestore(70000U,0U,10,1U));
  if(fault==0U) drop_id=7U; /* M7 preflight must finish before M6 starts. */
  for(unsigned t=0U;t<16000U && !stops[6];++t) {
    tick(1U);
    if(fault==1U && models[6].moving && !lift_rail_starts) { cmd("!"); break; }
    if(fault==2U && lift_rail_starts) { cmd("!"); break; }
    if(fault==3U && models[6].moving) audit_freeze_lift=1U;
    if(fault==4U && lift_rail_starts) {
      models[6].pos=models[6].start_pos+4489; audit_freeze_lift=1U;
      /* This fixture's upward direction is positive;4489 counts is ~5mm. */
    }
    if(fault==5U && lift_rail_starts) drop_id=7U;
    if(fault==6U && lift_rail_starts) stall_id=6U;
  }
  tick(1000U);
  assert(stops[6] && stops[2] && !models[6].moving && !models[7].moving);
  assert(moves[5]==turns);
  if(fault==0U || fault==1U || fault==3U) assert(moves[7]==previous_moves);
  if(fault==4U) assert(!strstr(output,"M6 lost restore clearance") && strstr(output,"movement timeout"));
  unsigned after=moves[7]; tick(1000U); assert(moves[7]==after);
  printf("PASS overlap fault=%u: both buses stopped, no premature/late rail or M5\n",fault);
}

static void verify_four_routes(unsigned kind,int sign) {
  const char *const commands[]={"route2 single ground 2 0 80","route2 single raw 2 3 0 80",
    "route2 single ring 2 3 0 80","route2 single stack 2 3 0 80"};
  reset(); prepare_route2();
  audit_progressive_lift=1U; audit_lift_duration=1500U; audit_rail_duration=250U;
  unsigned requests=0U,seen=0U; int64_t rail_origin=models[7].pos;
  cmd(commands[kind]);
  for(unsigned t=0U;t<90000U && (Route2_IsActive() || Route2_IsPending());++t) {
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
      pi_request[0]=0; ++requests;
      assert(requests<=2U && !pi_during_motion);
      vision_reply(id,target,requests==1U?sign*10000:0,0,0U,0U,(uint8_t)type);
    }
    tick(1U);
    while(seen<arm_n) {
      if(arm_ids[seen]==5U) assert(!models[6].moving && !models[7].moving && !models[6].pos);
      ++seen;
    }
  }
  if(!strstr(output,"ROUTE2 ARM TRIAL DONE") || requests!=2U)
    fprintf(stderr,"kind=%u sign=%d requests=%u\n%s\n",kind,sign,requests,output+(used>4000U?used-4000U:0));
  assert(strstr(output,"ROUTE2 ARM TRIAL DONE") && requests==2U);
  assert(lift_rail_starts==1U && lift_rail_overlap_ticks && lift_rail_start_rise*73000>=10000LL*65536);
  assert(!models[6].pos && llabs(models[7].pos-rail_origin)<=1);
  assert(moves[5]==(kind<2U?2U:4U) && verify_frames()==(kind<2U?2U:4U));
  printf("PASS single kind=%u sign=%d: one overlapped restore after10mm, original observations/strokes/turns/return\n",kind,sign);
}

static void verify_short_and_zero(void) {
  prepare_overlap(1U,1,8000U);
  unsigned sent_before=sent[6];
  assert(!ArmBench_LiftRestore(8000U,0U,10,1U));
  assert(!ArmBench_LiftRestore(10000U,0U,10,1U));
  assert(!ArmBench_LiftRestore(70000U,0U,0,1U));
  assert(sent[6]==sent_before && !ArmBench_IsBusy());
  puts("PASS short lift and zero offset reject coordinator without motor writes; routes retain serial fallback");

  reset(); prepare_route2(); cmd("route set arm_raw 8");
  audit_progressive_lift=1U; audit_lift_duration=500U; audit_rail_duration=200U;
  unsigned requests=0U;
  cmd("route2 single raw 2 3 0 80");
  for(unsigned t=0U;t<60000U && (Route2_IsActive() || Route2_IsPending());++t) {
    if(pi_request[0]) {
      unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
      pi_request[0]=0; ++requests;
      vision_reply(id,target,requests==1U?10000:0,0,0U,0U,2U);
    }
    tick(1U);
  }
  assert(strstr(output,"ROUTE2 ARM TRIAL DONE") && requests==2U && !lift_rail_starts);
  assert(!strstr(output,"ARM overlap:") && !models[6].pos);
  puts("PASS actual8mm RAW route uses original serial return and completes");
}

int run_C6_63_regression(void) {
  verify_rail_apis();
  for(unsigned relative=0U;relative<2U;++relative)
    for(int sign=-1;sign<=1;sign+=2) {
      verify_direct(relative,sign,0U); verify_direct(relative,sign,1U);
    }
  for(unsigned fault=0U;fault<7U;++fault) verify_failure(fault);
  for(unsigned kind=0U;kind<4U;++kind) {
    verify_four_routes(kind,-1); verify_four_routes(kind,1);
    verify_single(kind,-1);
  }
  verify_short_and_zero();
  verify_gate_boundary(); verify_already_restored();
  verify_formal(0U); verify_formal(1U);
  return 0;
}

#ifndef C6_63_NO_MAIN
int main(void) { return run_C6_63_regression(); }
#endif
