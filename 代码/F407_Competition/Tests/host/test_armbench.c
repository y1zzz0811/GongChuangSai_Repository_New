#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "app_console.h"
#include "competition.h"
#include "../../Core/Src/arm_bench.c"
typedef struct {
  int enabled,pending,moving;
  uint8_t direction;
  uint32_t pulses,rpm,end;
  int64_t pos;
} Model;
static Model models[256];
static UART_HandleTypeDef pc={1,NULL},driver={6,NULL};
static uint32_t clock_ms;
static int sent,triggers,broadcast_stops,drop,reject_load,bad_config,stale,wrong_distance,stall,noise;
static int fail_trigger,fail_stop;
static int address_test,actual_id,saved_id,address_writes,address_multi,address_badreply;
static int address_reject,address_new_ack,address_lost_ack,address_noapply;
static char console_log[100000];
static size_t log_size;
uint32_t HAL_GetTick(void) { return clock_ms; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n) {
  assert(n==1U); u->rx=p; return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u) { u->rx=NULL; return HAL_OK; }
static void feed(UART_HandleTypeDef *u,const uint8_t *data,size_t size) {
  while (size--) { assert(u->rx); *u->rx=*data++; HAL_UART_RxCpltCallback(u); }
}
static void reply(const uint8_t *data,size_t size) {
  if (noise) { uint8_t junk[]={1,0xFD,2,0x6B,7,0xFD,0x9F,0x6B,0x55}; feed(&driver,junk,sizeof(junk)); }
  feed(&driver,data,size);
}
static void update(void) {
  int i;
  for (i=5;i<=7;++i) if (models[i].moving && Due(clock_ms,models[i].end) && !stale) {
    int64_t delta=((int64_t)models[i].pulses*65536+1600)/3200;
    if (wrong_distance) delta/=2;
    models[i].pos+=models[i].direction?-delta:delta; models[i].moving=0;
  }
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *f,uint16_t n,uint32_t timeout) {
  uint8_t out[64]={0}; uint32_t mag; int a,i; (void)timeout;
  if (u==&pc) {
    assert(log_size+n<sizeof(console_log)); memcpy(console_log+log_size,f,n); log_size+=n; console_log[log_size]=0;
    return HAL_OK;
  }
  assert(u==&driver && u->id==6 && n>=3U); ++sent; a=f[0];
  if (!a) {
    if (f[1]==0x15) {
      assert(address_test && n==3 && f[2]==0x6B);
      if (drop==actual_id) return HAL_OK;
      out[0]=(uint8_t)actual_id; out[1]=0x15;
      out[2]=(uint8_t)(address_badreply?0:actual_id); out[3]=0x6B;
      feed(&driver,out,4);
      if (address_multi) { out[0]=out[2]=9; feed(&driver,out,4); }
      return HAL_OK;
    }
    assert(f[1]==0xFE || f[1]==0xFF);
    if (f[1]==0xFE) {
      ++broadcast_stops;
      if (fail_stop) return HAL_ERROR;
      /* Deliberately retain pending cache: do not assume stop clears it. */
      for (i=5;i<=7;++i) models[i].moving=0;
    } else {
      if (fail_trigger) return HAL_ERROR;
      for (i=5;i<=7;++i) {
        assert(models[i].pending);
        models[i].pending=0; models[i].moving=1; models[i].end=clock_ms+20U;
      }
      ++triggers;
    }
    return HAL_OK;
  }
  if (address_test) {
    assert(a>=1 && a<=255);
    if (a!=actual_id) return HAL_OK;
    if (f[1]==0xAE) {
      assert(n==6 && f[2]==0x4B && f[3]==1 && f[4]>=1 && f[5]==0x6B);
      ++address_writes; out[0]=(uint8_t)a; out[1]=0xAE; out[2]=address_reject?0xE2:2; out[3]=0x6B;
      if (!address_reject && !address_noapply) { actual_id=saved_id=f[4]; }
      if (address_new_ack) out[0]=(uint8_t)actual_id;
      if (!address_lost_ack) feed(&driver,out,4);
      return HAL_OK;
    }
  } else assert(a>=5 && a<=7); /* Normal movement may never address chassis IDs. */
  if (a==drop) return HAL_OK;
  out[0]=(uint8_t)a; out[1]=f[1];
  switch (f[1]) {
    case 0xFE:
      if (fail_stop) return HAL_ERROR;
      models[a].moving=0; out[2]=2; out[3]=0x6B; reply(out,4); break;
    case 0x42:
      out[2]=0x21; out[3]=0x15; out[4]=0x19; out[6]=2;
      out[9]=bad_config?32:16; out[21]=0; out[22]=1; out[32]=0x6B; reply(out,33); break;
    case 0x1A: out[2]=0; out[3]=6; out[4]=0x6B; reply(out,5); break;
    case 0xF3: models[a].enabled=1; out[2]=2; out[3]=0x6B; reply(out,4); break;
    case 0xFD:
      assert(f[5]==(a==5U?10U:a==6U?100U:50U));
      assert(n==13 && f[10]==2 && f[12]==0x6B);
      if (a==reject_load) { out[2]=0xE2; out[3]=0x6B; reply(out,4); break; }
      models[a].direction=f[2]; models[a].rpm=((uint32_t)f[3]<<8)|f[4];
      models[a].pulses=((uint32_t)f[6]<<24)|((uint32_t)f[7]<<16)|((uint32_t)f[8]<<8)|f[9];
      if (f[11]) models[a].pending=1;
      else { models[a].moving=1; models[a].end=clock_ms+20U; }
      out[2]=2; out[3]=0x6B; reply(out,4); break;
    case 0x3A:
      out[2]=(uint8_t)((models[a].enabled?1:0)|((!models[a].moving || stale)?2:0));
      if (stall && a==6) out[2]|=0x0C;
      out[3]=0x6B; reply(out,4); break;
    case 0x36:
      out[2]=(uint8_t)(models[a].pos<0); mag=(uint32_t)(models[a].pos<0?-models[a].pos:models[a].pos);
      out[3]=(uint8_t)(mag>>24); out[4]=(uint8_t)(mag>>16); out[5]=(uint8_t)(mag>>8); out[6]=(uint8_t)mag;
      out[7]=0x6B; reply(out,8); break;
    case 0x1F: out[2]=0; out[3]=206; out[4]=0x22; out[5]=0x14; out[6]=0x6B; reply(out,7); break;
    default: assert(0);
  }
  return HAL_OK;
}
void Competition_Command(const char *s) {
  ArmBench_Command((strcmp(s,"arm on")==0)?"on":(strcmp(s,"arm off")==0)?"off":s);
}
void Competition_Stop(const char *s,uint8_t f) { ArmBench_Stop(s,f); }
void MotorBench_OnRx(UART_HandleTypeDef *u) { (void)u; }
void MotorBench_OnError(UART_HandleTypeDef *u) { (void)u; }
static void tick(unsigned ms) { while (ms--) { ++clock_ms; update(); AppConsole_Poll(); ArmBench_Poll(); } }
static void command(const char *s) { tick(5); feed(&pc,(const uint8_t *)s,strlen(s)); tick(5); }
static void reset(void) {
  memset(models,0,sizeof(models)); clock_ms=0U; sent=triggers=broadcast_stops=0;
  drop=reject_load=bad_config=stale=wrong_distance=stall=noise=fail_trigger=fail_stop=0;
  address_test=address_writes=address_multi=address_badreply=0;
  address_reject=address_new_ack=address_lost_ack=address_noapply=0;
  actual_id=saved_id=1;
  log_size=0U; AppConsole_Init(&pc); ArmBench_Init(&pc,&driver);
  assert(!sent && !armed && motion.phase==IDLE && !plan_mask);
}
static void terminal(unsigned limit) {
  while (limit-- && Busy()) tick(1);
  assert(!Busy());
}
static void stage(void) {
  command("plan 5 0 32 5\n"); command("plan 6 1 64 6\n"); command("plan 7 0 96 7\n");
}
static void address_terminal(void) {
  unsigned limit=5000;
  while (limit-- && address_op.phase!=ADDR_IDLE) tick(1);
  assert(address_op.phase==ADDR_IDLE && !exchange.busy && !exchange.done);
}
int main(void) {
  int before,i;
  setvbuf(stdout,NULL,_IONBF,0);
  reset(); command("move 5 0 32 5\n"); assert(!sent);
  command("read 5 version\n"); tick(30); assert(sent==1 && strstr(console_log,"RX (7): 05 1F"));
  puts("PASS startup locked, no automatic commands, read-only query works on USART6");
  reset(); command("arm on\n");
  for (i=5;i<=7;++i) {
    char cmd[64]; snprintf(cmd,sizeof(cmd),"move %d 1 32 5\n",i); command(cmd); terminal(5000);
    if (motion.phase!=IDLE || models[i].pos>=0 || models[i].pulses!=32) puts(console_log);
    assert(motion.phase==IDLE && models[i].pos<0 && models[i].pulses==32);
  }
  assert(!triggers); puts("PASS independent M5/M6/M7 finite relative-current moves and feedback");
  reset(); command("arm on\n"); before=sent; stage(); assert(sent==before && plan_mask==7);
  command("run\n"); terminal(5000); assert(motion.phase==IDLE && triggers==1 && !plan_mask);
  assert(models[5].pulses==32 && models[6].pulses==64 && models[7].pulses==96);
  assert(models[5].rpm==5 && models[6].rpm==6 && models[7].rpm==7);
  assert(models[5].pos>0 && models[6].pos<0 && models[7].pos>0);
  before=sent; command("run\n"); assert(sent==before);
  puts("PASS three-axis plan sends nothing until run; independent parameters, one trigger, consumed plan");
  reset(); models[7].pending=1; models[7].pulses=9999;
  command("arm on\n"); command("plan 5 0 32 5\n"); command("run\n"); terminal(5000);
  assert(motion.phase==IDLE && triggers==1 && models[6].pulses==0 && models[7].pulses==0);
  assert(models[7].pos==0); puts("PASS partial plan overwrites all three pending caches before broadcast");
  reset(); command("arm on\n"); stage(); reject_load=6; command("run\n"); terminal(5000);
  assert(motion.phase==FAULT && !triggers && !armed && !plan_mask);
  before=sent; command("arm on\n"); command("move 5 0 32\n"); assert(sent==before);
  reject_load=0; command("clearfault\n"); command("arm on\n"); command("plan 7 1 32\n");
  command("run\n"); terminal(5000); assert(motion.phase==IDLE && triggers==1 && models[5].pulses==0);
  puts("PASS rejected preload never triggers; fault locks; recovery overwrites previous partial preload");
  reset(); command("arm on\n"); stage(); drop=6; command("run\n"); terminal(5000);
  assert(motion.phase==FAULT && !triggers && motion.stop_failed);
  command("clearfault\n"); assert(motion.phase==FAULT);
  drop=0; command("stopall\n"); terminal(5000); assert(!motion.stop_failed && motion.phase==FAULT);
  command("clearfault\n"); assert(motion.phase==IDLE && !armed);
  puts("PASS disconnected motor blocks trigger and requires successful stop confirmation before recovery");
  reset(); command("arm on\n"); stage(); command("run\n");
  while (motion.phase!=LOAD) tick(1);
  command("!"); terminal(5000); assert(!triggers && !armed && !plan_mask);
  puts("PASS immediate ! without Enter cancels preloads and locks all motion");
  reset(); command("arm on\n"); stage(); command("run\n"); while (!triggers) tick(1);
  before=sent; command("move 5 0 32\n"); assert(strstr(console_log,"Busy:")); (void)before;
  command("stopall\n"); terminal(5000); assert(!armed && motion.phase==IDLE);
  for (i=5;i<=7;++i) assert(!models[i].moving && models[i].enabled);
  puts("PASS busy mutation rejected, stopall halts group without disabling lift holding torque");
  reset(); command("arm on\n"); bad_config=1; command("move 5 0 32\n"); terminal(5000);
  assert(motion.phase==FAULT && models[5].pulses==0);
  puts("PASS per-axis driver configuration mismatch fails before movement");
  reset(); command("arm on\n"); stale=1; command("move 5 0 32\n"); terminal(20000); assert(motion.phase==FAULT);
  reset(); command("arm on\n"); wrong_distance=1; command("move 7 0 32\n"); terminal(20000); assert(motion.phase==FAULT);
  puts("PASS stale arrival flag and wrong travel distance cannot report DONE");
  reset(); command("arm on\n"); stage(); stall=1; command("run\n"); terminal(5000);
  assert(motion.phase==FAULT && broadcast_stops);
  puts("PASS stalled lift aborts the full group");
  reset(); command("arm on\n"); stage(); fail_trigger=1; command("run\n"); terminal(5000);
  assert(motion.phase==FAULT && !triggers);
  puts("PASS trigger transmit failure latches fault");
  reset(); command("arm on\n");
  command("move 4 0 32\n"); command("move 5 2 32\n"); command("move 5 0 1601\n");
  command("move 5 0 32 501\n"); command("move 5 0 429496729632\n");
  command("move 5 0 0\n"); command("move 5 0 32 5 extra\n");
  command("forward 100\n"); command("tx 00 FF 66 6B\n"); assert(!sent);
  { char long_line[220]; memset(long_line,'x',sizeof(long_line)); long_line[sizeof(long_line)-1]='\n';
    feed(&pc,(const uint8_t *)long_line,sizeof(long_line)); tick(10); assert(!sent); }
  puts("PASS address/direction/range/overflow/extra-token/line validation; chassis and raw mutation unavailable");
  reset(); noise=1; command("arm on\n"); stage(); command("run\n"); terminal(5000);
  assert(motion.phase==IDLE && triggers==1);
  puts("PASS unrelated motor notifications do not replace command acknowledgements");
  reset(); command("arm on\n"); stage();
  { uint8_t flood[600]; memset(flood,'x',sizeof(flood)); feed(&pc,flood,sizeof(flood)); tick(1); }
  terminal(5000); assert(motion.phase==FAULT && !armed && !plan_mask);
  puts("PASS console RX overflow stops and locks the group");
  reset(); command("arm on\n"); stage(); command("run\n"); while (!triggers) tick(1);
  HAL_UART_ErrorCallback(&driver); tick(1); terminal(5000); assert(motion.phase==FAULT);
  puts("PASS motor UART error during motion aborts all axes");
  reset(); command("arm on\n"); stage(); command("arm off\n"); terminal(5000);
  assert(!armed && !plan_mask && !triggers); fail_stop=1; command("stopall\n"); terminal(5000);
  assert(motion.phase==FAULT && motion.stop_failed);
  puts("PASS arm off discards staged motion; failed stop cannot be reported as successful");
  reset(); address_test=1; command("arm on\n"); stage();
  command("addr scan single\n"); address_terminal();
  assert(!armed && !plan_mask && !address_writes && strstr(console_log,"ADDR FOUND: 1"));
  command("read 1 version\n"); tick(30); assert(strstr(console_log,"RX (7): 01 1F"));
  puts("PASS single-driver discovery locks arm, clears plans and allows factory-ID diagnostics");
  for (i=5;i<=7;++i) {
    char cmd[64]; reset(); address_test=1;
    snprintf(cmd,sizeof(cmd),"addr set 1 %d single\n",i); command(cmd); address_terminal();
    assert(actual_id==i && saved_id==i && address_writes==1 && strstr(console_log,"ADDR VERIFIED:"));
    assert(!armed && !triggers && !models[i].enabled);
    /* Model driver power cycle: restore persisted ID and query it again. */
    actual_id=saved_id; command("addr scan single\n"); address_terminal(); assert(address_writes==1);
  }
  puts("PASS 1->5/6/7 writes SAVE=1 once, verifies new address, persists across modeled driver restart");
  reset(); address_test=1; actual_id=saved_id=255;
  command("addr set 255 7 single\n"); address_terminal(); assert(actual_id==7 && address_writes==1);
  command("addr set 7 7 single\n"); address_terminal(); assert(address_writes==1);
  puts("PASS maintenance supports old ID 255; unchanged ID avoids redundant flash writes");
  reset(); address_test=1; address_new_ack=1;
  command("addr set 1 5 single\n"); address_terminal(); assert(actual_id==5 && strstr(console_log,"ADDR VERIFIED:"));
  reset(); address_test=1; address_lost_ack=1;
  command("addr set 1 6 single\n"); address_terminal(); assert(address_writes==1 && strstr(console_log,"ADDR VERIFIED:"));
  puts("PASS ACK using new ID or lost ACK still verified by new-ID position query without rewrite");
  reset(); address_test=1; address_reject=1;
  command("addr set 1 5 single\n"); address_terminal(); assert(actual_id==1 && address_writes==1);
  assert(strstr(console_log,"driver rejected") && !strstr(console_log,"ADDR VERIFIED:"));
  reset(); address_test=1; address_noapply=1;
  command("addr set 1 5 single\n"); address_terminal();
  assert(actual_id==1 && address_writes==1 && strstr(console_log,"ADDR UNCONFIRMED:"));
  puts("PASS explicit write rejection and false success ACK never claim verified address");
  reset(); address_test=1;
  command("addr set 2 5 single\n"); address_terminal(); assert(!address_writes);
  reset(); address_test=1; address_multi=1;
  command("addr set 1 5 single\n"); address_terminal(); assert(!address_writes);
  reset(); address_test=1; address_badreply=1;
  command("addr set 1 5 single\n"); address_terminal(); assert(!address_writes);
  reset(); address_test=1; drop=1;
  command("addr set 1 5 single\n"); address_terminal(); assert(!address_writes);
  reset(); address_test=1; fail_stop=1;
  command("addr set 1 5 single\n"); address_terminal(); assert(!address_writes);
  puts("PASS mismatched/multiple/malformed/missing discovery replies and failed stop block address write");
  reset(); address_test=1;
  command("addr scan\n"); command("addr set 1 5\n"); command("addr set 0 5 single\n");
  command("addr set 1 0 single\n"); command("addr set 1 256 single\n");
  command("addr set 1 4294967297 single\n"); command("addr set 1 5 single extra\n"); assert(!sent);
  reset(); command("arm on\n"); stage(); command("run\n");
  while (motion.phase!=LOAD) tick(1);
  command("addr set 1 5 single\n"); command("addr scan single\n");
  assert(address_op.phase==ADDR_IDLE && !address_writes);
  command("!\n"); terminal(5000);
  puts("PASS maintenance requires explicit single token and bounded IDs; rejected during motion");
  reset(); address_test=1; command("addr set 1 5 single\n");
  while (address_op.phase!=ADDR_WRITE) tick(1);
  command("arm on\n"); assert(!armed);
  /* Inject ! before the write can run, without letting command() advance time first. */
  reset(); address_test=1; command("addr set 1 5 single\n");
  while (address_op.phase!=ADDR_WRITE) tick(1);
  feed(&pc,(const uint8_t *)"!",1); tick(1); terminal(5000);
  assert(address_op.phase==ADDR_IDLE && !address_writes && !armed);
  puts("PASS address operation excludes motion unlock; immediate stop cancels maintenance before write");
  reset();
  command("convert 5 deg 3.6\n"); command("convert 5 pulses 320\n");
  assert(!sent && strstr(console_log,"3.600 deg -> 32 pulses") && strstr(console_log,"320 pulses = 36.000 deg"));
  command("convert 5 deg 181\n"); assert(strstr(console_log,"1609 pulses (above single-move pulse cap)"));
  puts("PASS degree-to-pulse and reverse preview with provisional 1:1 ratio never sends motion");
  reset(); command("arm on\n"); command("rotate cw 5.625 6\n"); terminal(5000);
  assert(motion.phase==IDLE && models[5].pulses==50 && models[5].direction==0 && models[5].rpm==6);
  command("rotate ccw 5.625\n"); terminal(5000);
  assert(motion.phase==IDLE && models[5].direction==1 && models[5].pos==0);
  command("cal set 5 6400 360\n"); command("cal dir 5 1\n"); command("arm on\n");
  command("rotate cw 5.625\n"); terminal(5000);
  assert(models[5].pulses==100 && models[5].direction==1);
  puts("PASS clockwise/counterclockwise degree commands honor corrected gearing and direction mapping");
  reset(); command("arm on\n"); command("lift up 1\n"); terminal(5000);
  assert(models[6].pulses==44 && models[6].direction==0);
  command("rail forward 1\n"); terminal(5000); assert(models[7].pulses==51 && models[7].direction==1);
  command("move 7 0 32\n"); terminal(5000); assert(models[7].pulses==32);
  puts("PASS user-authorized example defaults permit mm moves at startup without reference commands");
  reset(); command("cal set 6 320 8\n"); command("cal dir 6 1\n");
  command("cal set 7 320 16\n"); command("cal dir 7 0\n");
  command("convert 6 pulses 100\n"); command("convert 7 mm 3.2\n");
  assert(!sent && strstr(console_log,"100 pulses = 2.500 mm") && strstr(console_log,"3.200 mm -> 64 pulses"));
  command("arm on\n"); command("lift up 2.5 7\n"); terminal(5000);
  assert(models[6].pulses==100 && models[6].direction==1 && models[6].rpm==7);
  command("lift down 2.5\n"); terminal(5000); assert(models[6].direction==0 && models[6].pos==0);
  command("rail forward 3.2\n"); terminal(5000); assert(models[7].pulses==64 && models[7].direction==0);
  command("rail backward 3.2\n"); terminal(5000); assert(models[7].direction==1 && models[7].pos==0);
  puts("PASS measured end-effector lift/rail scales convert mm in both directions with no duplicate lift multiplier");
  reset(); command("cal set 6 320 8\n"); command("cal dir 6 1\n");
  command("cal set 7 320 16\n"); command("cal dir 7 0\n");
  command("arm on\n"); before=sent;
  command("plan rotate ccw 3.6 5\n"); command("plan lift up 2.5 6\n"); command("plan rail backward 3.2 7\n");
  assert(sent==before && plan_mask==7);
  command("run\n"); terminal(5000); assert(motion.phase==IDLE && triggers==1);
  assert(models[5].pulses==32 && models[6].pulses==100 && models[7].pulses==64);
  assert(models[5].direction==1 && models[6].direction==1 && models[7].direction==1);
  assert(models[5].rpm==5 && models[6].rpm==6 && models[7].rpm==7);
  puts("PASS mixed degree/mm plans generate correct independent pulse frames before one synchronized trigger");
  reset(); command("arm on\n"); command("plan rotate cw 3.6\n");
  command("cal set 6 320 8\n"); assert(!armed && !plan_mask && !sent);
  command("plan 5 0 32\n"); command("cal dir 7 1\n"); assert(!plan_mask && !armed);
  command("cal set 5 6400 360\n"); command("cal defaults\n");
  assert(ArmUnits_Get(0)->pulses==3200 && ArmUnits_Get(1)->pulses==3200 && ArmUnits_Get(2)->positive_direction==1);
  command("cal set 6 320 8\n"); AppConsole_Init(&pc); ArmBench_Init(&pc,&driver);
  assert(ArmUnits_Get(1)->pulses==3200 && ArmUnits_Get(1)->travel_milli==73000 && ArmUnits_Get(0)->pulses==3200 && !armed);
  puts("PASS valid calibration changes invalidate plans/arming; defaults and MCU reset restore compiled profiles");
  reset(); command("arm on\n"); command("rotate cw 0.056\n"); command("rotate cw 180.1\n");
  command("rotate cw 1.2345\n"); command("rotate cw -1\n"); command("rotate cw nan\n");
  command("rotate cw 1e2\n"); command("rotate cw .5\n"); command("rotate cw 1.\n");
  command("rotate cw 1 501\n"); command("rotate cw 1000000.001\n");
  command("rotate cw 1 5 extra\n"); command("rotate cw 0\n"); command("lift sideways 1\n");
  command("cal set 6 0 8\n"); command("cal set 6 320 0\n"); command("cal dir 6 2\n");
  command("convert 5 mm 1\n"); assert(!sent && ArmUnits_Get(1)->pulses==3200 && ArmUnits_Get(1)->travel_milli==73000 && ArmUnits_Get(1)->positive_direction==0);
  command("rotate cw 0.057\n"); terminal(5000); assert(models[5].pulses==1);
  puts("PASS fractional syntax, zero/one-pulse threshold, wrong units, calibration validity and existing motion caps");
  reset(); command("arm on\n"); command("rotate cw 3.6\n");
  while (motion.phase!=LOAD) tick(1);
  command("cal set 5 6400 360\n"); command("cal dir 5 1\n");
  assert(ArmUnits_Get(0)->pulses==3200 && ArmUnits_Get(0)->positive_direction==0);
  command("!\n"); terminal(5000); assert(!armed && motion.phase==IDLE);
  { uint32_t value;
    assert(ArmUnits_ParseMilli("1000000.000",&value) && value==1000000000U);
    assert(!ArmUnits_ParseMilli("9999999999999999",&value));
    assert(ArmUnits_SetScale(0,1000000000U,1U));
    assert(!ArmUnits_ToPulses(0,1000000000U,&value));
    assert(ArmUnits_SetScale(0,1U,1000000000U));
    assert(!ArmUnits_FromPulses(0,UINT32_MAX,&value));
  }
  puts("PASS calibration mutation rejected while moving, emergency stop retained, 64-bit conversion overflow guarded");
  reset();
  assert(default_rpm[0]==ARM_M5_DEFAULT_RPM && default_rpm[1]==ARM_M6_DEFAULT_RPM && default_rpm[2]==ARM_M7_DEFAULT_RPM);
  command("speed 5 7\n"); command("speed 6 8\n"); command("speed 7 9\n");
  assert(!sent && default_rpm[0]==7 && default_rpm[1]==8 && default_rpm[2]==9);
  command("arm on\n"); command("move 5 0 32\n"); terminal(5000); assert(models[5].rpm==7);
  command("move 6 0 32\n"); terminal(5000); assert(models[6].rpm==8);
  command("move 7 0 32\n"); terminal(5000); assert(models[7].rpm==9);
  command("rotate cw 3.6\n"); terminal(5000); assert(models[5].rpm==7);
  command("move 5 0 32 4\n"); terminal(5000); assert(models[5].rpm==4 && default_rpm[0]==7);
  puts("PASS per-axis default RPM macros and RAM overrides drive raw/physical moves; explicit RPM is one-shot");
  reset(); command("speed 5 7\n"); command("speed 6 8\n"); command("speed 7 9\n");
  command("arm on\n"); command("plan rotate cw 3.6\n"); command("plan 6 1 32\n"); command("plan 7 0 32\n");
  assert(plan[0].rpm==7 && plan[1].rpm==8 && plan[2].rpm==9);
  command("run\n"); terminal(5000); assert(models[5].rpm==7 && models[6].rpm==8 && models[7].rpm==9);
  command("plan 5 0 32\n"); command("speed all 6\n"); assert(!plan_mask && default_rpm[0]==6 && default_rpm[2]==6);
  command("speed defaults\n"); assert(default_rpm[0]==ARM_M5_DEFAULT_RPM && default_rpm[1]==ARM_M6_DEFAULT_RPM);
  puts("PASS synchronized plans capture each default speed; speed updates clear stale plans and defaults reload macros");
  reset(); command("cal set 6 80 2\n"); command("speed 6 8\n");
  command("config export\n");
  assert(!sent && strstr(console_log,"#define ARM_M6_CAL_PULSES 80U") &&
         strstr(console_log,"#define ARM_M6_CAL_TRAVEL_MILLI 2000U") &&
         strstr(console_log,"#define ARM_M6_POS_DIR 0U") &&
         strstr(console_log,"#define ARM_M6_DEFAULT_RPM 8U"));
  AppConsole_Init(&pc); ArmBench_Init(&pc,&driver);
  assert(ArmUnits_Get(1)->pulses==3200 && ArmUnits_Get(1)->travel_milli==73000 && ArmUnits_Get(1)->positive_direction==0 && default_rpm[1]==ARM_M6_DEFAULT_RPM);
  puts("PASS config export emits exact reusable macro values; startup restores compiled calibration/direction/speed");
  reset(); command("cal set 6 80 2\n"); command("arm on\n");
  command("lift up 1\n"); terminal(5000); assert(models[6].direction==0 && models[6].pulses==40);
  command("lift down 1\n"); terminal(5000); assert(models[6].direction==1 && models[6].pos==0);
  puts("PASS measured M6 correction survives startup: UP sends DIR=0, DOWN sends DIR=1");
  reset(); command("speed 5 7\n"); command("speed 6 8\n"); command("speed 7 9\n");
  command("speed all 501\n"); command("speed 5 0\n"); command("speed 6 -1\n");
  command("speed 7 1.5\n"); command("speed 8 5\n"); command("speed 5 5 extra\n");
  assert(default_rpm[0]==7 && default_rpm[1]==8 && default_rpm[2]==9 && !sent);
  command("arm on\n"); command("move 5 0 32\n"); while (motion.phase!=LOAD) tick(1);
  command("speed 5 12\n"); command("speed defaults\n"); assert(default_rpm[0]==7);
  command("!\n"); terminal(5000);
  assert(PulseLimit(0)==1600 && PulseLimit(1)==8767 && PulseLimit(2)==5093);
  puts("PASS invalid/busy speed updates are atomic and physical caps map to current calibration");
  reset(); command("arm on\n");
  command("rotate cw 180\n"); terminal(5000); assert(motion.phase==IDLE && models[5].pulses==1600);
  command("lift up 200\n"); terminal(5000); assert(models[6].pulses==8767 && models[6].direction==0);
  command("rail forward 100\n"); terminal(5000); assert(models[7].pulses==5093);
  before=sent; command("rotate cw 180.001\n"); command("lift up 200.001\n"); command("rail forward 100.001\n");
  command("move 5 0 1601\n"); command("move 6 0 8768\n"); command("move 7 0 5094\n"); assert(sent==before);
  puts("PASS exact 180deg/200mm/100mm limits execute; over-limit physical inputs rejected before rounding and raw pulses bounded");
  reset(); command("cal set 5 6400 360\n"); command("cal set 6 160 2\n"); command("cal set 7 40 4\n");
  assert(PulseLimit(0)==3200 && PulseLimit(1)==16000 && PulseLimit(2)==1000);
  command("arm on\n"); command("rotate cw 180\n"); terminal(5000); assert(models[5].pulses==3200);
  command("lift up 50\n"); terminal(5000); assert(models[6].pulses==4000);
  command("rail backward 50\n"); terminal(5000); assert(models[7].pulses==500);
  before=sent; command("move 7 0 1001\n"); command("plan rail forward 100.001\n"); assert(sent==before && !plan_mask);
  puts("PASS live calibration recalculates caps for direct, staged and raw moves without changing physical maximums");
  reset(); assert(fixed_travel[0]==90000 && fixed_travel[1]==100000 && fixed_travel[2]==50000);
  command("rotate cw\n"); assert(!sent); command("arm on\n"); command("rotate cw\n"); terminal(5000);
  assert(models[5].pulses==800 && models[5].direction==0);
  command("rotate ccw\n"); terminal(5000); assert(models[5].pos==0);
  command("lift up\n"); terminal(5000); assert(models[6].pulses==4384 && models[6].direction==0);
  command("lift down\n"); terminal(5000); assert(models[6].pos==0);
  command("rail forward\n"); terminal(5000); assert(models[7].pulses==2547);
  puts("PASS distance-free commands execute macro preset relative strokes and retain arm interlock");
  reset(); command("preset 5 135.5\n"); command("preset 6 42.25\n"); command("preset 7 10\n");
  assert(!sent && fixed_travel[0]==135500 && fixed_travel[1]==42250);
  command("speed 5 7\n"); command("speed 6 8\n"); command("arm on\n"); command("rotate cw\n"); terminal(5000);
  assert(models[5].pulses==1204 && models[5].rpm==7);
  command("lift up\n"); terminal(5000); assert(models[6].pulses==1852 && models[6].rpm==8);
  command("lift down 1.5 4\n"); terminal(5000);
  assert(models[6].pulses==66 && models[6].rpm==4 && fixed_travel[1]==42250 && default_rpm[1]==8);
  command("cal set 6 160 2\n"); command("arm on\n"); command("lift up\n"); terminal(5000);
  assert(models[6].pulses==3380 && fixed_travel[1]==42250);
  puts("PASS preset edits and default speeds apply to next stroke; explicit one-shot values and calibration preserve preset units");
  reset(); command("preset 5 60\n"); command("preset 6 25\n"); command("preset 7 30\n");
  command("arm on\n"); before=sent;
  command("plan rotate ccw\n"); command("plan lift up\n"); command("plan rail backward\n");
  assert(sent==before && plan_mask==7 && plan[0].pulses==533 && plan[1].pulses==1096 && plan[2].pulses==1528);
  command("run\n"); terminal(5000); assert(triggers==1 && motion.phase==IDLE);
  command("plan lift down\n"); command("preset 6 20\n"); assert(!plan_mask);
  puts("PASS fixed strokes can stage independently then synchronize; preset updates clear old staged targets");
  reset(); command("preset 5 120\n"); command("preset 6 45.5\n"); command("config export\n");
  assert(!sent && strstr(console_log,"#define ARM_M5_FIXED_TRAVEL_MILLI 120000U") &&
         strstr(console_log,"#define ARM_M6_FIXED_TRAVEL_MILLI 45500U"));
  command("preset defaults\n"); assert(fixed_travel[0]==90000 && fixed_travel[1]==100000);
  command("preset 6 40\n"); AppConsole_Init(&pc); ArmBench_Init(&pc,&driver); assert(fixed_travel[1]==100000 && !armed);
  puts("PASS preset export and defaults/reset use macro-backed startup settings without unintended motion");
  reset(); command("preset 5 180.001\n"); command("preset 6 200.001\n"); command("preset 7 0\n");
  command("preset 6 -2\n"); command("preset 8 10\n"); command("preset 5 20 extra\n");
  assert(!sent && fixed_travel[0]==90000 && fixed_travel[1]==100000);
  command("arm on\n"); command("lift up\n"); while (motion.phase!=LOAD) tick(1);
  command("preset 6 25\n"); command("preset defaults\n"); assert(fixed_travel[1]==100000);
  command("!\n"); terminal(5000); assert(!armed && !plan_mask && motion.phase==IDLE);
  command("arm on\n"); command("lift down\n"); terminal(5000); assert(models[6].pulses==4384);
  puts("PASS invalid/busy preset changes rejected and group stop retains stored stroke for explicit subsequent command");
  reset();
  assert(fixed_travel[1]==100000 && max_travel[1]==200000 && PulseLimit(1)==8767);
  command("config export\n");
  assert(strstr(console_log,"#define ARM_M6_FIXED_TRAVEL_MILLI 100000U"));
  command("preset 6 200\n"); assert(fixed_travel[1]==200000 && !sent);
  command("arm on\n"); command("lift down\n"); terminal(5000);
  assert(motion.phase==IDLE && models[6].pulses==8767 && models[6].direction==1);
  command("preset defaults\n"); assert(fixed_travel[1]==100000);
  command("lift up\n"); terminal(5000);
  assert(models[6].pulses==4384 && models[6].direction==0);
  assert(PulseLimit(0)==1600 && PulseLimit(2)==5093);
  puts("PASS M6 200mm maximum and 100mm macro preset/export/defaults; M5/M7 caps unchanged");
  reset();
  assert(max_travel[2]==100000 && fixed_travel[2]==50000 && PulseLimit(2)==5093);
  command("preset 7 100\n"); assert(fixed_travel[2]==100000 && !sent);
  command("arm on\n"); command("rail backward\n"); terminal(5000);
  assert(motion.phase==IDLE && models[7].pulses==5093 && models[7].direction==0);
  before=sent; command("preset 7 100.001\n"); command("plan rail forward 100.001\n"); assert(sent==before && !plan_mask);
  command("preset defaults\n"); command("rail forward\n"); terminal(5000);
  assert(fixed_travel[2]==50000 && models[7].pulses==2547);
  assert(PulseLimit(0)==1600 && PulseLimit(1)==8767 && fixed_travel[1]==100000);
  puts("PASS M7 100mm maximum with 50mm default stroke; bounds/preset/reset and other axes preserved");
  reset(); assert(default_rpm[0]==50 && default_rpm[1]==250 && default_rpm[2]==150);
  command("arm on\n"); command("lift up 1\n"); terminal(5000); assert(models[6].rpm==250);
  reset(); command("speed all 500\n"); assert(default_rpm[0]==500 && default_rpm[1]==500 && default_rpm[2]==500);
  command("speed all 501\n"); assert(default_rpm[0]==500 && default_rpm[1]==500 && default_rpm[2]==500);
  command("arm on\n"); command("rotate cw 1 500\n"); terminal(5000); assert(models[5].rpm==500);
  command("lift up 1 500\n"); terminal(5000); assert(models[6].rpm==500);
  command("rail forward 1 500\n"); terminal(5000); assert(models[7].rpm==500);
  before=sent; command("rotate cw 1 501\n"); command("lift up 1 501\n"); command("rail forward 1 501\n");
  command("move 5 0 32 501\n"); command("plan 6 0 32 501\n"); assert(sent==before && !plan_mask);
  assert(max_travel[0]==180000 && max_travel[1]==200000 && max_travel[2]==100000);
  puts("PASS arm axes enforce 500 RPM limits and preserve physical travel caps");
  reset(); command("arm on\n");
  command("rail forward 1\n"); terminal(5000);
  assert(models[7].direction==1U && models[7].pulses==51U);
  command("rail backward 1\n"); terminal(5000);
  assert(models[7].direction==0U && models[7].pos==0);
  command("plan rail forward 2\n"); assert(plan[2].direction==1U && plan[2].pulses==102U);
  command("run\n"); terminal(5000); assert(models[7].direction==1U && models[7].pulses==102U);
  command("plan rail backward 2\n"); assert(plan[2].direction==0U && plan[2].pulses==102U);
  command("run\n"); terminal(5000); assert(models[7].direction==0U && models[7].pos==0);
  command("move 7 0 32\n"); terminal(5000); assert(models[7].direction==0U && models[7].pulses==32U);
  command("cal dir 7 0\n"); assert(!armed && ArmUnits_Get(2)->positive_direction==0U);
  command("cal defaults\n"); assert(!armed && ArmUnits_Get(2)->positive_direction==1U);
  assert(ArmUnits_Get(0)->positive_direction==0U && ArmUnits_Get(1)->positive_direction==0U);
  puts("PASS M7 user-confirmed reversal applies to finite/staged rail moves and reset; raw direction bytes and other axes remain unchanged");
  reset(); command("convert 7 mm 100\n");
  assert(!sent && strstr(console_log,"100.000 mm -> 5093 pulses") && PulseLimit(2)==5093U);
  command("convert 7 pulses 3200\n"); assert(strstr(console_log,"3200 pulses = 62.830 mm"));
  /* Replay the former profile explicitly, then verify defaults restore the
   * user-specified pinion revolution ratio and direction, without any traffic. */
  command("cal set 7 80 4\n"); command("convert 7 mm 100\n");
  assert(!sent && strstr(console_log,"100.000 mm -> 2000 pulses") && PulseLimit(2)==2000U);
  command("cal defaults\n"); assert(ArmUnits_Get(2)->pulses==3200U && ArmUnits_Get(2)->travel_milli==62830U);
  assert(ArmUnits_Get(2)->positive_direction==1U && PulseLimit(2)==5093U);
  command("config export\n"); assert(strstr(console_log,"#define ARM_M7_CAL_TRAVEL_MILLI 62830U") &&
    strstr(console_log,"#define ARM_M7_POS_DIR 1U"));
  assert(!sent && !armed);
  puts("PASS M7 default/export is 3200 pulses per 62.830mm; old 0.25 scale replays explicitly; defaults restore correction without motor traffic");
  reset();
  { uint32_t pulses,travel,previous=0U;
    assert(ArmUnits_ToPulses(2U,62830U,&pulses) && pulses==3200U);
    assert(ArmUnits_FromPulses(2U,3200U,&travel) && travel==62830U);
    /* Across the complete allowed millimetre input grid, converted travel
     * must be monotonic and within half a physical pulse of the requested
     * rack displacement. This catches integer pulses/mm approximations. */
    for (uint32_t amount=0U;amount<=100000U;++amount) {
      int64_t error;
      assert(ArmUnits_ToPulses(2U,amount,&pulses) && pulses>=previous && pulses<=5093U);
      error=(int64_t)pulses*62830-(int64_t)amount*3200;
      assert(error>=-31415 && error<=31415); previous=pulses;
    }
    assert(ArmUnits_ToPulses(2U,9U,&pulses) && pulses==0U);
    assert(ArmUnits_ToPulses(2U,10U,&pulses) && pulses==1U);
  }
  command("arm on\n"); before=sent;
  command("rail forward 0.009\n"); assert(sent==before);
  command("rail forward 0.010\n"); terminal(5000); assert(models[7].pulses==1U);
  command("rail forward 62.83\n"); terminal(5000); assert(models[7].pulses==3200U && models[7].direction==1U);
  puts("PASS M7 exact pinion revolution and full 0..100mm millimetre grid preserve nearest-pulse precision and the one-pulse threshold");
  reset(); command("status\n"); assert(!strstr(console_log,"cached pulses="));
  command("arm on\n"); wrong_distance=1; command("lift up 20 30\n"); terminal(20000);
  assert(motion.phase==FAULT && !armed && motion.flags[1]==3U && motion.sampled==2U);
  before=sent; command("status\n"); assert(sent==before && motion.phase==FAULT && !armed);
  assert(strstr(console_log,"cached pulses=877 RPM=30 base=+0 pos=+8980 counts"));
  wrong_distance=0; command("clearfault\n"); command("arm on\n");
  command("lift down 20 30\n"); terminal(20000); before=sent; command("status\n");
  assert(sent==before && strstr(console_log,"cached pulses=877 RPM=30 base=+8980 pos=-8981 counts"));
  reset(); bad_config=1; command("arm on\n"); command("lift up 20\n"); terminal(5000);
  command("status\n"); assert(!motion.sampled && !strstr(console_log,"cached pulses="));
  puts("PASS cached feedback preserves signed full-magnitude baseline/last position after timeout, remains read-only while faulted, and suppresses unsampled positions");
  reset(); before=sent; assert(!ArmBench_RouteAction(0,0,90000U,12U) && sent==before);
  command("arm on\n"); assert(ArmBench_RouteAction(0,0,90000U,12U));
  assert(!ArmBench_RouteAction(1,0,1000U,12U)); terminal(5000); assert(models[5].pulses==800U && models[5].rpm==12U); tick(8);
  assert(ArmBench_RouteAction(2,0,62830U,0U)); terminal(5000); assert(models[7].pulses==3200U && models[7].rpm==ARM_M7_DEFAULT_RPM && models[7].direction==1U); tick(8);
  before=sent;
  assert(!ArmBench_RouteAction(3,0,1000U,12U) && !ArmBench_RouteAction(0,2,1000U,12U));
  assert(!ArmBench_RouteAction(0,0,180001U,12U) && !ArmBench_RouteAction(1,0,200001U,12U));
  assert(!ArmBench_RouteAction(2,0,100001U,12U) && !ArmBench_RouteAction(2,0,1U,12U));
  assert(!ArmBench_RouteAction(0,0,1000U,501U) && sent==before && motion.phase==IDLE);
  puts("PASS typed route arm actions retain calibration, speed inheritance/override, lock/busy checks and quantized travel limits without text commands");
  reset(); command("arm on\n"); command("ref set\n"); tick(40);
  models[5].pos=50000; models[6].pos=-90000; models[7].pos=12345;
  assert(ArmBench_CheckRouteStart()); assert(ArmBench_RouteReady());
  assert(ArmBench_RouteAction(1U,1U,20000U,30U));
  terminal(2500);assert(motion.phase==IDLE && models[6].pulses==877U);
  assert(!strstr(console_log,"route arm start does not match reference"));
  puts("PASS typed route start ignores M5/M6/M7 encoder offsets; M6 uses configured stroke");
  tick(10);assert(ArmBench_RouteRail(65,70));terminal(2500);
  assert(motion.phase==IDLE && !strstr(console_log,"M6 not at recorded top"));
  tick(10);assert(ArmBench_RouteRail(70,65));terminal(2500);assert(motion.phase==IDLE);
  puts("PASS typed M7 route moves ignore absolute start/top/endpoint encoder constraints");
  reset(); command("arm on\n"); command("ref set\n"); tick(40);
  assert(ArmBench_RouteAction(1U,1U,20000U,30U));terminal(2500);
  models[6].pos-=220;
  tick(10);assert(ArmBench_RouteAction(1U,0U,20000U,30U));terminal(2500);
  assert(motion.phase==IDLE && models[6].pulses==877U && models[6].direction==0U);
  assert(models[6].pos==-220);
  tick(10);assert(ArmBench_RouteAction(1U,0U,0U,30U));assert(!ArmBench_HasFault());
  puts("PASS typed M6 return uses nominal stroke without encoder distance repair or zero-depth reference gate");
  puts("ALL 56 GROUPS PASSED");
  return 0;
}
