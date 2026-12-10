#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "app_console.h"
#include "competition.h"
#include "../../Core/Src/motor_bench.c"

typedef struct { int enabled,pending,moving; uint8_t direction; uint32_t pulses,rpm,end; int64_t pos; } Model;
static Model models[8];
static UART_HandleTypeDef pc={1,NULL},driver={2,NULL};
static UART_HandleTypeDef pi={5,NULL},hmi={3,NULL};
static uint32_t clock_ms;
static int transmissions,triggers,broadcast_stops,drop_address,reject_load,bad_config,noise,stale,stall,wrong_distance;
static unsigned realistic_duration,monitor_running,running_writes,interpolation_off;
static unsigned running_state_reads[4],running_position_reads[4];
static unsigned hmi_blank;
static uint8_t seen_dir[32][4];
static uint32_t seen_pulses[32][4],seen_rpm[32][4];
/* Full long-duration routes now retain bounded 5Hz encoder telemetry too. */
static char console_log[2000000];
static size_t log_size;

uint32_t HAL_GetTick(void) { return clock_ms; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n) {
  assert(n==1); u->rx=p; return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u) { u->rx=NULL; return HAL_OK; }
static void feed(UART_HandleTypeDef *u,const uint8_t *data,size_t size) {
  while (size--) { assert(u->rx); *u->rx=*data++; HAL_UART_RxCpltCallback(u); }
}
static void reply(const uint8_t *data,size_t size) {
  if (noise) { uint8_t other[]={7,0xFD,0x9F,0x6B,1,0xFD,0x9F,0x6B,0x55}; feed(&driver,other,sizeof(other)); }
  feed(&driver,data,size);
}
static void update_models(void) {
  int i;
  for (i=1;i<=7;++i) if (models[i].moving && (int32_t)(clock_ms-models[i].end)>=0 && !stale) {
    int64_t delta=((int64_t)models[i].pulses*65536+CHASSIS_PULSES_PER_REV/2)/CHASSIS_PULSES_PER_REV;
    if (wrong_distance) delta/=2;
    models[i].pos += models[i].direction ? -delta : delta;
    models[i].moving=0;
  }
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *f,uint16_t n,uint32_t timeout) {
  uint8_t out[64]={0}; uint32_t mag; int i,a; (void)timeout;
  if (u==&pc) { assert(log_size+n<sizeof(console_log)); memcpy(console_log+log_size,f,n); log_size+=n; console_log[log_size]=0; return HAL_OK; }
  if (u==&hmi) { if (n>=11U && !memcmp(f,"t0.txt=\"---",11U)) ++hmi_blank; return HAL_OK; }
  ++transmissions; assert(n>=3); a=f[0];
  if (monitor_running && models[1].moving) {
    if (f[1]!=0x3AU && f[1]!=0x36U) ++running_writes;
    if (a>=1 && a<=4 && f[1]==0x3AU) ++running_state_reads[a-1];
    if (a>=1 && a<=4 && f[1]==0x36U) ++running_position_reads[a-1];
  }
  if (!a) {
    if (f[1]==0xFE) { ++broadcast_stops; for (i=1;i<=7;++i) models[i].moving=models[i].pending=0; }
    if (f[1]==0xFF) {
      assert(triggers<32);
      for (i=1;i<=4;++i) {
        assert(models[i].pending); seen_dir[triggers][i-1]=models[i].direction;
        seen_pulses[triggers][i-1]=models[i].pulses;
        seen_rpm[triggers][i-1]=models[i].rpm;
        models[i].pending=0; models[i].moving=1;
        models[i].end=clock_ms+(realistic_duration?(uint32_t)(((uint64_t)models[i].pulses*60000U+models[i].rpm*CHASSIS_PULSES_PER_REV-1U)/(models[i].rpm*CHASSIS_PULSES_PER_REV)):20U);
      } ++triggers;
    }
    return HAL_OK;
  }
  if (a<1 || a>7 || a==drop_address) return HAL_OK;
  out[0]=(uint8_t)a; out[1]=f[1];
  switch (f[1]) {
    case 0xFE: models[a].moving=models[a].pending=0; out[2]=2; out[3]=0x6B; reply(out,4); break;
    case 0x42:
      out[2]=0x21; out[3]=0x15; out[4]=bad_config?0x32:0x19; out[6]=2;
      out[13]=0x6B; out[9]=(uint8_t)CHASSIS_MICROSTEPS; out[10]=(uint8_t)!interpolation_off; out[21]=0; out[22]=1; out[32]=0x6B; reply(out,33); break;
    case 0x1A: out[2]=0; out[3]=6; out[4]=0x6B; reply(out,5); break;
    case 0xF3: models[a].enabled=1; out[2]=2; out[3]=0x6B; reply(out,4); break;
    case 0xFD:
      assert(n==13 && f[5]==CHASSIS_ACCELERATION && f[10]==2 && f[11]==1 && f[12]==0x6B);
      if (a==reject_load) { out[2]=0xE2; out[3]=0x6B; reply(out,4); break; }
      models[a].pending=1; models[a].direction=f[2];
      models[a].rpm=((uint32_t)f[3]<<8)|f[4];
      models[a].pulses=((uint32_t)f[6]<<24)|((uint32_t)f[7]<<16)|((uint32_t)f[8]<<8)|f[9];
      out[2]=2; out[3]=0x6B; reply(out,4); break;
    case 0x3A:
      out[2]=(uint8_t)((models[a].enabled?1:0)|((!models[a].moving || stale)?2:0));
      if (stall && a==3 && triggers) out[2]|=0x0C;
      out[3]=0x6B; reply(out,4); break;
    case 0x36:
      out[2]=models[a].pos<0; mag=(uint32_t)(models[a].pos<0?-models[a].pos:models[a].pos);
      out[3]=(uint8_t)(mag>>24); out[4]=(uint8_t)(mag>>16); out[5]=(uint8_t)(mag>>8); out[6]=(uint8_t)mag;
      out[7]=0x6B; reply(out,8); break;
    case 0x1F: out[2]=0; out[3]=206; out[4]=0x22; out[5]=0x14; out[6]=0x6B; reply(out,7); break;
    default: break;
  }
  return HAL_OK;
}
void Competition_Command(const char *s) {
  MotorBench_Command(s);
}
void Competition_Stop(const char *s,uint8_t f) { MotorBench_Stop(s,f); }
void ArmBench_OnRx(UART_HandleTypeDef *u) { (void)u; }
void ArmBench_OnError(UART_HandleTypeDef *u) { (void)u; }
uint8_t ArmBench_IsBusy(void) { return 0U; }
uint8_t ArmBench_IsArmed(void) { return 1U; }
uint8_t ArmBench_RouteReady(void) { return 1U; }
static void tick(unsigned milliseconds) {
  while (milliseconds--) { ++clock_ms; update_models(); AppConsole_Poll(); MotorBench_Poll(); QrBridge_Poll(); }
}
static void command(const char *s) { feed(&pc,(const uint8_t *)s,strlen(s)); tick(4); }
static void reset(void) {
  memset(models,0,sizeof(models)); memset(seen_dir,0,sizeof(seen_dir)); memset(seen_pulses,0,sizeof(seen_pulses)); memset(seen_rpm,0,sizeof(seen_rpm));
  clock_ms=0; transmissions=triggers=broadcast_stops=drop_address=reject_load=bad_config=noise=stale=stall=wrong_distance=0;
  realistic_duration=monitor_running=running_writes=interpolation_off=0U;
  hmi_blank=0U;
  memset(running_state_reads,0,sizeof(running_state_reads)); memset(running_position_reads,0,sizeof(running_position_reads));
  log_size=0; AppConsole_Init(&pc); MotorBench_Init(&pc,&driver); Heading_Init();
  QrBridge_Init(&pi,&hmi);
  assert(transmissions==0 && route.phase==IDLE && length_mm==190 && width_mm==215);
  assert(DistancePulses(1000)==12732 && TurnPulses(90)==4050);
  assert(linear_rpm==CHASSIS_DEFAULT_LINEAR_RPM && turn_rpm==CHASSIS_DEFAULT_TURN_RPM);
}
static void until_terminal(unsigned limit) {
  while (limit-- && Busy()) tick(1);
  assert(!Busy());
}
static void until_phase(Phase wanted) {
  unsigned n=120000U; while (n-- && route.phase!=wanted && route.phase!=FAULT) tick(1);
  assert(route.phase==wanted);
}
static void scan(void) {
  static const char frame[]="QR,253+231+532+132\r\n";
  feed(&pi,(const uint8_t *)frame,sizeof(frame)-1U); tick(8);
}
int main(void) {
  setvbuf(stdout,NULL,_IONBF,0);
  int i,j,before;
  reset(); command("square 1000\n"); until_terminal(20000); assert(route.phase==IDLE && triggers==8);
  for (i=0;i<8;++i) for (j=0;j<4;++j) {
    static const uint8_t f[]={1,1,0,0},r[]={0,0,0,0};
    assert(seen_dir[i][j]==((i&1)?r[j]:f[j])); assert(seen_pulses[i][j]==((i&1)?4050U:12732U));
    assert(seen_rpm[i][j]==250U);
  }
  puts("PASS full square: 8 synchronized moves at the 250 RPM defaults, correct directions and pulse counts");
  reset(); command("speed linear 30\n"); command("speed turn 10\n");
  command("square 1000\n"); until_terminal(20000); assert(route.phase==IDLE && triggers==8);
  for (i=0;i<8;++i) for (j=0;j<4;++j) assert(seen_rpm[i][j]==((i&1)?10U:30U));
  puts("PASS square uses independent translation/turn RPM in all four transmitted motor frames");
  reset(); command("speed 25\n"); assert(linear_rpm==25 && turn_rpm==25);
  command("speed linear 20\n"); assert(linear_rpm==20 && turn_rpm==25);
  command("speed turn 5\n"); assert(linear_rpm==20 && turn_rpm==5);
  command("status\n"); assert(strstr(console_log,"linear-rpm=20 turn-rpm=5"));
  command("speed linear 0\n"); command("speed turn 501\n"); command("speed linear\n");
  command("speed other 5\n"); command("speed 0\n"); command("speed 501\n");
  command("speed 10 extra\n"); command("speed linear 10 extra\n");
  assert(linear_rpm==20 && turn_rpm==5 && transmissions==0);
  command("backward 100\n"); while (route.phase!=BASELINE) tick(1);
  assert(route.rpm==20 && route.deadline-clock_ms==((uint64_t)route.pulses*60000U/(20U*CHASSIS_PULSES_PER_REV))*3U+10000U);
  command("speed linear 40\n"); command("speed turn 40\n"); command("speed 40\n");
  assert(linear_rpm==20 && turn_rpm==5 && route.rpm==20);
  until_terminal(5000); assert(route.phase==IDLE && triggers==1);
  for (j=0;j<4;++j) assert(seen_rpm[0][j]==20);
  command("turn left 90\n"); while (route.phase!=BASELINE) tick(1);
  assert(route.rpm==5 && route.deadline-clock_ms==((uint64_t)route.pulses*60000U/(5U*CHASSIS_PULSES_PER_REV))*3U+10000U);
  until_terminal(5000); assert(route.phase==IDLE && triggers==2);
  for (j=0;j<4;++j) assert(seen_rpm[1][j]==5);
  command("left 100\n"); until_terminal(5000);
  command("right 100\n"); until_terminal(5000);
  for (i=2;i<4;++i) for (j=0;j<4;++j) assert(seen_rpm[i][j]==20);
  command("speed 1\n"); assert(linear_rpm==1 && turn_rpm==1);
  command("speed 80\n"); assert(linear_rpm==80 && turn_rpm==80);
  reset();
  puts("PASS speed isolation, legacy command, limits, busy rejection, step deadlines and reboot defaults");
  {
    static const char *moves[]={"forward 100\n","backward 100\n","left 100\n","right 100\n","turn left 30\n","turn right 30\n"};
    /* User-confirmed mapping relative to C5.1: F=L, B=R, L=F, R=B.
     * Turn outputs retained pending physical yaw confirmation. */
    static const uint8_t expected[6][4]={{1,1,0,0},{0,0,1,1},{0,1,1,0},{1,0,0,1},{1,1,1,1},{0,0,0,0}};
    static const uint8_t measured_forward[4]={1,1,0,0};
    for (i=0;i<6;++i) {
      reset(); command(moves[i]); until_terminal(5000);
      assert(route.phase==IDLE && triggers==1 && !memcmp(seen_dir[0],expected[i],4));
      if (i<2) {
        int longitudinal=0;
        for (j=0;j<4;++j) longitudinal+=seen_dir[0][j]==measured_forward[j]?1:-1;
        assert(longitudinal==(i==0?4:-4));
      }
      command("status\n"); assert(strstr(console_log,"wheel addresses FL=2 FR=1 RL=3 RR=4"));
    }
  }
  puts("PASS confirmed C5.2 translation mapping including square forward legs; yaw frames retained pending physical confirmation");
  reset(); noise=1; command("turn left 90\n"); until_terminal(5000); assert(route.phase==IDLE && triggers==1);
  { uint8_t wanted[]={1,1,1,1}; assert(!memcmp(seen_dir[0],wanted,4)); }
  puts("PASS unrelated asynchronous packets do not replace acknowledgements");
  reset(); command("geometry 200 250\n"); assert(TurnPulses(90)==4500); command("cal turn 1100\n"); assert(TurnPulses(90)==4950);
  command("cal straight 1100\n"); assert(DistancePulses(1000)==14006); reset(); assert(TurnPulses(90)==4050);
  command("speed 0\n"); command("forward -100\n"); command("square 3001\n"); assert(!transmissions);
  puts("PASS configuration, calibration, reboot defaults and argument validation");
  reset(); drop_address=2; command("square 1000\n"); until_terminal(5000); assert(route.phase==FAULT && triggers==0 && broadcast_stops);
  before=transmissions; command("square 1000\n"); assert(transmissions==before);
  command("stopall\n"); until_terminal(5000); assert(route.phase==FAULT);
  drop_address=0; command("stopall\n"); until_terminal(5000); command("clearfault\n");
  command("forward 100\n"); until_terminal(5000); assert(route.phase==IDLE && triggers==1);
  puts("PASS missing motor latches fault, blocks route, allows explicit recovery");
  reset(); bad_config=1; command("square 1000\n"); until_terminal(5000); assert(route.phase==FAULT && triggers==0);
  reset(); reject_load=3; command("square 1000\n"); until_terminal(5000); assert(route.phase==FAULT && triggers==0);
  puts("PASS invalid configuration and rejected preload never trigger motion");
  reset(); stale=1; command("square 100\n"); until_terminal(30000); assert(route.phase==FAULT && triggers==1);
  reset(); wrong_distance=1; command("square 100\n"); until_terminal(30000); assert(route.phase==FAULT && triggers==1);
  puts("PASS stale arrived flags and wrong displacement cannot advance route");
  reset(); stall=1; command("square 1000\n"); until_terminal(5000); assert(route.phase==FAULT && triggers==1 && broadcast_stops);
  puts("PASS stall aborts and broadcasts stop");
  reset(); command("square 1000\n"); while (!triggers) tick(1); before=transmissions;
  command("tx 01 1F 6B\n"); assert(transmissions==before); command("status\n"); assert(Busy());
  command("! "); assert(broadcast_stops); until_terminal(5000); assert(route.phase==IDLE && triggers==1);
  puts("PASS busy rejects raw commands, status works, ! stops without newline");
  reset(); command("square 1000\n"); while (!triggers) tick(1); command("stop\n"); until_terminal(5000); assert(route.phase==IDLE && broadcast_stops);
  reset(); command("square 1000\n"); while (!triggers) tick(1); HAL_UART_ErrorCallback(&driver); tick(1); until_terminal(5000); assert(route.phase==FAULT);
  puts("PASS legacy stop cancels running route; UART errors abort");
  reset(); command("id 6\n"); command("readpos\n"); tick(30); assert(strstr(console_log,"RX (8): 06 36"));
  command("tx 06 1F 6B\n"); tick(30); assert(strstr(console_log,"06 1F 00 CE"));
  puts("PASS legacy id/readpos/tx remain available for other motor addresses");
  reset(); clock_ms=0xFFFFFF00U; command("forward 100\n"); until_terminal(5000); assert(route.phase==IDLE && triggers==1);
  reset(); { uint8_t data[600]; memset(data,'x',sizeof(data)); feed(&pc,data,sizeof(data)); }
  tick(1); until_terminal(5000); assert(route.phase==FAULT && broadcast_stops);
  puts("PASS clock rollover and receive overflow fail-safe");
  reset(); before=transmissions; command("imu on\n"); command("imu status\n"); command("imu sign +1\n");
  assert(transmissions==before && route.phase==IDLE);
  puts("PASS removed IMU commands cannot start motion or change the retained position controller");
  reset(); command("speed 10\n"); realistic_duration=monitor_running=1U; command("forward 1000\n");
  until_terminal(30000); assert(clock_ms>23000U && route.phase==IDLE && triggers==1 && !running_writes && !broadcast_stops);
  for (j=0;j<4;++j) {
    assert(seen_pulses[0][j]==12732U && seen_rpm[0][j]==10U);
    assert(running_state_reads[j]>100U && running_position_reads[j]>100U);
  }
  puts("PASS 1000mm at nominal 10RPM modeled for 24 seconds: one target/trigger, no running stop/enable/config/retarget writes");
  reset(); interpolation_off=1U; command("forward 100\n"); until_terminal(5000);
  assert(route.phase==IDLE && triggers==1 && strstr(console_log,"M1 interpolation not ON") && strstr(console_log,"M4 interpolation not ON"));
  command("status\n"); assert(strstr(console_log,"acc=10 (Emm level)"));
  reset(); command("forward 100\n"); until_terminal(5000); assert(!strstr(console_log,"interpolation not ON"));
  puts("PASS interpolation-off diagnostics identify all four drivers without rewriting settings or blocking motion");
  reset(); command("speed 10\n"); realistic_duration=1U; scan(); command("route1\n"); until_phase(WAIT_QR);
  { char task[16]; assert(!QrBridge_GetCode(task,NULL,NULL)); }
  assert(triggers==2); command("next\n"); tick(1000); assert(route.phase==WAIT_QR && triggers==2);
  { const char bad[]="QR,116+123+516+231\n"; feed(&pi,(const uint8_t *)bad,sizeof(bad)-1U); tick(8); }
  assert(route.phase==WAIT_QR && triggers==2); scan(); until_phase(WAIT_OPERATOR);
  assert(triggers==6 && strstr(console_log,"ROUTE1 raw"));
  tick(300000U); command("route1\n"); assert(route.phase==WAIT_OPERATOR && triggers==6);
  command("next\nnext\n"); until_phase(WAIT_WORK);
  assert(MotorBench_WorkGroup()==1U && triggers==6);
  MotorBench_CompleteWork(); until_phase(WAIT_WORK);
  assert(triggers==9 && strstr(console_log,"ROUTE1 rough"));
  command("next\n"); assert(MotorBench_WorkGroup()==2U && triggers==9);
  MotorBench_CompleteWork(); until_phase(WAIT_WORK);
  assert(triggers==14 && strstr(console_log,"ROUTE1 temp"));
  MotorBench_CompleteWork(); until_terminal(180000); assert(triggers==20 && route.phase==IDLE && clock_ms>540000U);
  {
    const uint32_t pulses[]={1592,15279,4050,13178,4050,11777,4050,21772,4050,318,10823,4050,10823,446,446,11268,4050,22600,2101,1592};
    const Action actions[]={RIGHT,FORWARD,TURN_LEFT,LEFT,TURN_RIGHT,RIGHT,TURN_RIGHT,LEFT,TURN_RIGHT,BACKWARD,LEFT,TURN_RIGHT,LEFT,FORWARD,BACKWARD,LEFT,TURN_LEFT,RIGHT,FORWARD,RIGHT};
    const uint8_t dirs[6][4]={{1,1,0,0},{0,0,1,1},{0,1,1,0},{1,0,0,1},{1,1,1,1},{0,0,0,0}};
    for (i=0;i<20;++i) for (j=0;j<4;++j) assert(seen_pulses[i][j]==pulses[i] && seen_dir[i][j]==dirs[actions[i]][j]);
  }
  puts("PASS route1 all 20 moves match the longitudinal wheel patterns and calibrated station joins");
  puts("PASS route1 requires confirmation at raw and only work completion can release active station groups");
  reset(); command("route1\n"); until_phase(WAIT_QR); tick(180001U);
  assert(route.phase==WAIT_QR && triggers==2 && !MotorBench_HasFault());
  command("next\n"); assert(route.phase==WAIT_QR && triggers==2);
  command("! "); until_terminal(5000); assert(route.phase==IDLE && broadcast_stops);
  puts("PASS route1 missing fresh QR waits without deadline or manual-next bypass; stop remains effective");
  for (i=0;i<4;++i) {
    reset(); command("route1\n"); until_phase(WAIT_QR);
    if (i) { scan(); until_phase(WAIT_OPERATOR); }
    if(i>=2) { command("next\n"); until_phase(WAIT_WORK); MotorBench_CompleteWork(); until_phase(WAIT_WORK); }
    if(i>=3) { MotorBench_CompleteWork(); until_phase(WAIT_WORK); }
    before=triggers; command("! "); until_terminal(5000); command("next\n"); tick(2000);
    assert(triggers==before && route.phase==IDLE && broadcast_stops);
  }
  puts("PASS route1 emergency stop cancels QR/raw/rough/temp waits permanently; next never resumes a canceled route");
  reset(); command("route1\n"); until_phase(WAIT_QR); scan(); until_phase(WAIT_OPERATOR);
  drop_address=2; command("next\n"); MotorBench_CompleteWork(); until_terminal(5000); assert(route.phase==FAULT && triggers==6);
  puts("PASS route1 rechecks drivers after each wait; a disconnected motor prevents the next synchronized trigger");
  reset(); command("next\n"); command("route1 extra\n"); assert(!transmissions && route.phase==IDLE);
  command("route1\n"); until_phase(WAIT_QR); scan(); until_phase(WAIT_OPERATOR);
  before=transmissions; command("speed 30\n"); command("tx 01 1F 6B\n"); command("forward 100\n");
  assert(transmissions==before && linear_rpm==CHASSIS_DEFAULT_LINEAR_RPM && route.phase==WAIT_OPERATOR);
  puts("PASS route1 waiting state excludes parameter/raw/manual-motion mutations and malformed start/next inputs");
  reset(); command("route1\n"); until_phase(WAIT_QR); scan();
  { unsigned limit=10000U; while (limit-- && !(route.step==6U && route.phase==PAUSE)) tick(1); }
  assert(route.step==6U && route.phase==PAUSE);
  { const char queued[]="next\n"; feed(&pc,(const uint8_t *)queued,sizeof(queued)-1U); }
  clock_ms=route.next_at; MotorBench_Poll();
  assert(route.phase==WAIT_OPERATOR && triggers==6); tick(20);
  assert(route.phase==WAIT_OPERATOR && triggers==6);
  puts("PASS route1 station entry discards a pre-arrival queued next even when console parsing was deferred");
  reset(); realistic_duration=1U; command("route1\n");
  { unsigned limit=30000U; while (limit-- && !(route.step==1U && route.phase==WAIT_STATE && triggers==2)) tick(1); }
  assert(route.step==1U && models[1].moving); scan(); before=(int)hmi_blank;
  { char task[16]; assert(QrBridge_GetCode(task,NULL,NULL)); }
  tick(1000); assert(triggers==2 && models[1].moving);
  until_phase(WAIT_QR);
  assert(hmi_blank==(unsigned)before);
  { char task[16]; assert(QrBridge_GetCode(task,NULL,NULL)); }
  until_phase(WAIT_OPERATOR); assert(triggers==6 && strstr(console_log,"ROUTE1 raw"));
  puts("PASS route1 first scan during approach stays displayed through arrival and advances only after position verification, without a second scan");
  reset(); command("route1\n");
  { unsigned limit=10000U; while (limit-- && !(route.step==1U && route.phase==WAIT_STATE && triggers==2)) tick(1); }
  { const char first[]="QR,253+231+"; feed(&pi,(const uint8_t *)first,sizeof(first)-1U); tick(1); }
  until_phase(WAIT_QR);
  { const char rest[]="532+132\r\n"; feed(&pi,(const uint8_t *)rest,sizeof(rest)-1U); tick(8); }
  until_phase(WAIT_OPERATOR); assert(triggers==6 && strstr(console_log,"ROUTE1 raw"));
  puts("PASS route1 fragmented first QR may span the approach-to-wait transition without being truncated");
  reset(); command("route1\n");
  { unsigned limit=10000U; while (limit-- && !(route.step==1U && route.phase==PAUSE)) tick(1); }
  assert(route.step==1U && route.phase==PAUSE);
  { const char queued[]="QR,253+231+532+132\n"; feed(&pi,(const uint8_t *)queued,sizeof(queued)-1U); }
  clock_ms=route.next_at; MotorBench_Poll(); QrBridge_Poll();
  { char task[16]; assert(QrBridge_GetCode(task,NULL,NULL)); }
  until_phase(WAIT_OPERATOR); assert(triggers==6);
  puts("PASS route1 complete first QR queued at the exact arrival boundary survives until parser processing");
  reset(); scan(); command("route1\n"); until_phase(PAUSE); assert(route.step==0U);
  { const char queued[]="QR,156+123+516+231\n"; feed(&pi,(const uint8_t *)queued,sizeof(queued)-1U); }
  clock_ms=route.next_at; MotorBench_Poll(); QrBridge_Poll();
  { char task[16]; assert(!QrBridge_GetCode(task,NULL,NULL)); }
  until_phase(WAIT_QR); tick(1000); assert(route.phase==WAIT_QR && triggers==2);
  scan(); until_phase(WAIT_OPERATOR); assert(triggers==6);
  puts("PASS route1 scan window still discards cached and queued data from before approach and waits for a new valid frame");
  reset(); command("speed 500\n"); command("speed 501\n"); command("forward 100\n"); until_terminal(20000);
  for(i=0;i<4;++i) assert(seen_rpm[0][i]==500U);
  puts("PASS chassis accepts 500 RPM and rejects 501 RPM without replacing the accepted speed");
  speed_mask=0U; speed_tick[0]=100U; speed_previous[0]=0;
  SpeedSample(0U,65536,1100U); assert(speed_rpm_milli[0]==60000U && speed_mask==1U);
  SpeedSample(0U,32768,1600U); assert(speed_rpm_milli[0]==60000U);
  SpeedSample(0U,32768,5000U); assert(!(speed_mask&1U));
  puts("PASS encoder speed uses absolute counts/time, not command RPM; long gaps invalidate the sample");
  log_size=0U; speed_mask=15U; speed_report=0U; length_mm=190U; width_mm=215U;
  for(i=0;i<4;++i) { speed_tick[i]=2000U; speed_rpm_milli[i]=60000U; }
  route.action=FORWARD; SpeedReport(&route,2000U);
  assert(strstr(console_log,"\"wheel_rpm_milli\":[60000,60000,60000,60000]") && strstr(console_log,"\"speed_mm_s\":251"));
  route.action=TURN_RIGHT; for(i=0;i<4;++i) speed_tick[i]=2300U; SpeedReport(&route,2300U);
  assert(strstr(console_log,"\"turn_mdeg_s\":71111"));
  puts("PASS encoder telemetry computes translation and yaw magnitudes using wheel/geometry units");
  puts("ALL ADAPTED CHASSIS REGRESSIONS PASSED (start is now mission-only)");
  return 0;
}
