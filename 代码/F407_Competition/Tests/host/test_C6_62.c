/* C6.62 no-op waits, new speeds and unchanged single-item operation contract.
 * Uses simulated UART and PWM only; never opens hardware. */
#define C6_60_NO_MAIN
#include "test_C6_60.c"

static void verify_output_age(void) {
  reset();
  assert(!Servo_OutputSettled(0U,0U) && !Servo_OutputSettled(1U,0U));
  assert(!Servo_OutputSettled(2U,0U));
  setup_servos(500U,1600U);
  assert(!Servo_OutputSettled(0U,300U));
  tick(300U);
  assert(Servo_OutputSettled(0U,300U) && Servo_OutputSettled(1U,300U));
  assert(Servo_Claw(0U) && Servo_Tray(2U));
  assert(Servo_OutputSettled(0U,300U) && Servo_OutputSettled(1U,300U));
  assert(Servo_Claw(1U));
  tick(200U);
  assert(Servo_IsBusy() && !Servo_OutputSettled(0U,0U));
  settle_servo();
  assert(Servo_OutputUs(0U)==800U && !Servo_OutputSettled(0U,300U));
  tick(299U);
  assert(Servo_Claw(1U) && !Servo_OutputSettled(0U,300U));
  tick(1U);
  assert(Servo_OutputSettled(0U,300U));
  /* Independent channels: moving S2 cannot erase S1's completed hold. */
  assert(Servo_Tray(3U) && Servo_OutputSettled(0U,300U));
  assert(!Servo_OutputSettled(1U,0U));
  settle_servo(); tick(299U); assert(!Servo_OutputSettled(1U,300U));
  tick(1U); assert(Servo_OutputSettled(1U,300U));
  Servo_Stop(); tick(500U);
  assert(!Servo_OutputSettled(0U,0U) && !Servo_OutputSettled(1U,0U));
  assert(!Servo_Claw(0U) && !Servo_Tray(2U));
  puts("PASS output age: fresh setup/ramp/recent arrival wait; aged duplicate does not restart; per-channel age; stop invalidates");

  reset(); now=UINT32_MAX-100U; Servo_Stop();
  Servo_Command("setup s1 500 unloaded");
  Servo_Command("setup s2 1600 unloaded");
  tick(299U);
  assert(!Servo_OutputSettled(1U,300U));
  tick(1U); assert(Servo_OutputSettled(1U,300U));
  puts("PASS output age across uint32 tick rollover");
}

static void verify_new_speeds(void) {
  reset(); setup_servos(500U,950U);
  cmd("servo status");
  assert(strstr(output,"s1 target=500 us speed=180 deg/s"));
  assert(strstr(output,"s2 target=950 us speed=180 deg/s"));
  unsigned started=now;
  assert(Servo_Claw(1U)); settle_servo();
  assert(now-started>=220U && now-started<=240U && Servo_OutputUs(0U)==800U);
  started=now;
  assert(Servo_Tray(3U)); settle_servo();
  assert(now-started>=920U && now-started<=940U && Servo_OutputUs(1U)==2200U);
  puts("PASS S1/S2 default180deg/s: nominal PWM ramps, exact endpoints, no catch-up changes");
}

static void verify_operation_matrix(void) {
  const char *const names[]={"ground","raw","ring","stack"};
  for(unsigned kind=0U;kind<4U;++kind) {
    for(unsigned slot=1U;slot<=3U;++slot) {
      for(unsigned closed=0U;closed<2U;++closed) {
        reset(); prepare_route2();
        if(closed) { assert(Servo_Claw(1U)); settle_servo(); }
        tick(300U);
        char command[80];
        if(kind==0U) snprintf(command,sizeof(command),"route2 single ground %u 0 80",slot);
        else if(kind==1U) snprintf(command,sizeof(command),"route2 single raw %u 3 0 80",slot);
        else snprintf(command,sizeof(command),"route2 single %s %u 3 0 80",names[kind],slot);
        unsigned requests=0U,seen=0U,last_claw=Servo_OutputUs(0U),last_tray=Servo_OutputUs(1U);
        unsigned claw_at=now-300U,tray_at=now-300U,turn_end=0U;
        uint8_t turning=0U;
        cmd(command);
        for(unsigned t=0U;t<60000U && (Route2_IsActive() || Route2_IsPending());++t) {
          if(pi_request[0]) {
            unsigned id,target; assert(sscanf(pi_request,"VQ,%u,%u",&id,&target)==2);
            unsigned type=strstr(pi_request,",RAW")?2U:strstr(pi_request,",TOP")?1U:0U;
            assert(type==(kind==1U?2U:kind==2U?0U:1U));
            assert(!moves[6] && !pi_during_motion);
            pi_request[0]=0; ++requests;
            vision_reply(id,target,0,0,0U,0U,(uint8_t)type);
          }
          tick(1U);
          if(turning && !models[5].moving) turn_end=now;
          turning=models[5].moving;
          if(Servo_OutputUs(0U)!=last_claw) { last_claw=Servo_OutputUs(0U); claw_at=now; }
          if(Servo_OutputUs(1U)!=last_tray) { last_tray=Servo_OutputUs(1U); tray_at=now; }
          while(seen<arm_n) {
            /* Every following arm motion retains the completed 300ms servo hold. */
            assert(now-claw_at>=300U && now-tray_at>=300U);
            if(arm_ids[seen]==5U) assert(!models[6].pos);
            if(arm_ids[seen]==6U && arm_dirs[seen]==1U && turn_end)
              assert(now-turn_end>=300U);
            ++seen;
          }
        }
        assert(strstr(output,"ROUTE2 ARM TRIAL DONE") && requests==1U);
        assert(!strstr(output,"@route2 ") && !triggers[2] && !moves[7]);
        assert(moves[5]==(kind<2U?2U:4U) && moves[6]==(kind<2U?2U:4U));
        assert(!models[5].pos && !models[6].pos);
        assert(Servo_OutputUs(1U)==(slot==1U?950U:slot==2U?1600U:2200U));
        assert(verify_frames()==0U);
        for(unsigned i=0U;i<arm_n;++i) {
          assert(arm_rpms[i]==(arm_ids[i]==5U?50U:ARM_M6_DEFAULT_RPM));
          assert(arm_accels[i]==(arm_ids[i]==5U?10U:100U));
        }
      }
    }
  }
  puts("PASS24 single-item cases: four kinds x three slots x open/closed start; unchanged commands/turns/strokes/confirmations; servo holds and post-M5 buffer preserved");
}

int main(void) {
  verify_output_age(); verify_new_speeds(); verify_operation_matrix();
  run_parallel_regression();
  return 0;
}
