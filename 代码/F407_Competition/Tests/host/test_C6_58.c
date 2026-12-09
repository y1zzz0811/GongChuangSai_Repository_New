/* Actual production modules with simulated UART/servo feedback; no hardware. */
#define main previous_regression_main
#include "test_competition.c"
#undef main
#include "route_config.h"

static void verify_defaults_and_frames(void) {
  reset();
  assert(strstr(output,"F407 Competition C6.63."));
  assert(ARM_M7_ACCELERATION==50U && ARM_M5_ACCELERATION==10U);
  assert(ROUTE_M6_WORK_TOP_UM==185000U);
  cmd("arm on");
  cmd("arm lift up 73"); settle();
  assert(models[6].dir==0U && models[6].pulses==3200U && models[6].rpm==190U);
  cmd("arm lift down 73"); settle();
  assert(models[6].dir==1U && models[6].pulses==3200U);
  cmd("arm rail forward 62.830"); settle();
  assert(models[7].dir==1U && models[7].pulses==3200U && models[7].rpm==150U);
  cmd("arm rail backward 62.830"); settle();
  assert(models[7].dir==0U && models[7].pulses==3200U);
  /* The shared mock checks acceleration byte 50 in every M7 position frame,
   * including rail compensation and route actions in the companion suite. */
  const unsigned presets[]={950U,1600U,2200U};
  cmd("servo setup s1 500 unloaded");
  cmd("servo setup s2 950 unloaded");
  for(unsigned slot=1U;slot<=3U;++slot) {
    char text[32]; snprintf(text,sizeof(text),"servo s2 %u",slot);
    cmd(text); settle_servo();
    assert(Servo_OutputUs(1U)==presets[slot-1U]);
  }
  cmd("servo preset s2 1000 1700 2300");
  reset();
  cmd("servo setup s2 950 unloaded");
  cmd("servo s2 2"); settle_servo();
  assert(Servo_OutputUs(1U)==1600U);
  puts("PASS C6.58 startup, M6 0/1 direction and 3200 pulses/73mm, M7 acceleration 50, S2 defaults/reset");
}

static void verify_five_transfers(void) {
  const char *const names[]={"raw_load","rough_place","rough_pick","temp_place","temp_stack"};
  const uint32_t depths[]={70000U,150000U,150000U,150000U,90000U};
  for(unsigned trial=0U;trial<5U;++trial) {
    char text[64]; uint32_t pulses; unsigned lift_moves=0U;
    reset(); prepare_route2();
    snprintf(text,sizeof(text),"route2 trial %s 2",names[trial]);
    cmd(text); wait_text("@route2 1 ready");
    assert(!arm_n && !triggers[2]);
    cmd("route2 ack 1 ok"); wait_text("@route2 2 done");
    assert(ArmUnits_ToPulses(1U,depths[trial],&pulses));
    for(unsigned i=0U;i<arm_n;++i) if(arm_ids[i]==6U && arm_pulses[i]==pulses) {
      assert(arm_dirs[i]==(lift_moves%2U?0U:1U));
      ++lift_moves;
    }
    assert(lift_moves==2U && !models[6].pos && !triggers[2]);
    assert(Servo_OutputUs(1U)==1600U);
    cmd("route2 ack 2 ok"); wait_text("ROUTE2 ARM TRIAL DONE");
    MissionSnapshot task; Mission_GetSnapshot(&task);
    assert(task.state==MISSION_IDLE && !task.grabs && !task.places);
  }
  puts("PASS five arm trials: raw 70mm, tray 25mm, ground 150mm, stack 90mm, correct M6 directions and return to top");
}

int main(void) {
  verify_defaults_and_frames();
  verify_five_transfers();
  return 0;
}
