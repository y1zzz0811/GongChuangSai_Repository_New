#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "servo.h"
#include "servo_config.h"
#define CLAW_CLOSE SERVO_CLAW_CLOSE_US
#include "app_console.h"
static UART_HandleTypeDef pc={1,NULL};
static TIM_HandleTypeDef timer;
static char output[16384]; static size_t used;
static uint32_t now;
extern uint32_t servo_test_pclk;
extern int servo_test_fail_event,servo_test_fail_channel;
uint32_t HAL_GetTick(void) { return now; }
static void bounds(void) {
  assert(!timer.compare[0] || (timer.compare[0]>=500U && timer.compare[0]<=SERVO_CLAW_HARD_MAX_US));
  assert(!timer.compare[1] || (timer.compare[1]>=500U && timer.compare[1]<=2500U));
}
static void tick(unsigned ms) { while (ms--) { ++now; Servo_Poll(); bounds(); } }
static void settle(void) { tick(10000U); assert(!Servo_IsBusy()); }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n) { (void)n; u->rx=p; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u) { u->rx=NULL; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *p,uint16_t n,uint32_t timeout) {
  (void)timeout; assert(u==&pc && used+n<sizeof(output)); memcpy(output+used,p,n); used+=n; output[used]=0; return HAL_OK;
}
void MotorBench_OnRx(UART_HandleTypeDef *u) { (void)u; }
void MotorBench_OnError(UART_HandleTypeDef *u) { (void)u; }
void ArmBench_OnRx(UART_HandleTypeDef *u) { (void)u; }
void ArmBench_OnError(UART_HandleTypeDef *u) { (void)u; }
void Competition_Command(const char *s) { (void)s; }
void Competition_Stop(const char *s,uint8_t f) { (void)s;(void)f;Servo_Stop(); }
static void reset(void) {
  used=now=0U; memset(&timer,0,sizeof(timer)); timer.Init.Prescaler=83U; timer.Init.Period=19999U;
  servo_test_pclk=42000000U; servo_test_fail_event=0; servo_test_fail_channel=-1;
  AppConsole_Init(&pc); Servo_Init(&timer);
}
/* These functions drive mock registers only, never a physical servo. */
static void setup(unsigned ch,unsigned us) {
  char command[48]; snprintf(command,sizeof(command),"setup s%u %u unloaded",ch,us); Servo_Command(command); bounds();
}
static int measured_status(void) {
  char expected[80]; snprintf(expected,sizeof(expected),"claw open=%u close=%u us",(unsigned)SERVO_CLAW_OPEN_US,(unsigned)CLAW_CLOSE);
  return strstr(output,expected)!=NULL;
}
int main(void) {
  unsigned i;
  reset(); assert(!Servo_HasFault() && !timer.compare[0] && !timer.compare[1] && timer.started==3U);
  Servo_Command("status"); assert(measured_status() && strstr(output,"tray 1=1050 2=1650 3=2320 us"));
  puts("PASS servo 01 boot remains off and reports configured measured presets including user-adjusted claw close");
  Servo_Command("speed s1 1"); Servo_Command("speed s2 1"); Servo_Command("claw open");
  Servo_Command("s1 close"); Servo_Command("tray 2"); assert(!Servo_Set(500U,1650U)); tick(10000);
  assert(!timer.compare[0] && !timer.compare[1] && !Servo_IsBusy());
  puts("PASS servo 02 first-position protection remains effective with measured claw endpoints");
  reset(); setup(1U,500U); Servo_Command("s1 close"); assert(timer.compare[0]==500U && Servo_IsBusy());
  settle(); assert(timer.compare[0]==CLAW_CLOSE); Servo_Command("CLAW OPEN"); settle(); assert(timer.compare[0]==500U);
  Servo_Command("S1 CLOSE"); settle(); Servo_Command("claw open"); settle(); assert(timer.compare[0]==500U);
  puts("PASS servo 03 s1 and claw aliases use measured pulse variables directly and ramp both ways without overshoot");
  reset(); setup(1U,CLAW_CLOSE); assert(timer.compare[0]==CLAW_CLOSE && !Servo_HasFault());
  Servo_Command("s1 open"); settle(); assert(timer.compare[0]==500U);
  puts("PASS servo 04 both measured setup endpoints are legal and bounded");
  reset();
  for (i=CLAW_CLOSE+1U;i<=2500U;++i) { char command[48]; snprintf(command,sizeof(command),"setup s1 %u unloaded",i); Servo_Command(command); used=0U; }
  assert(!timer.compare[0]); setup(1U,499U); setup(1U,2501U); assert(!timer.compare[0] && !Servo_IsBusy());
  puts("PASS servo 05 all above-close S1 setup inputs and out-of-range endpoints reject without PWM");
  reset(); setup(1U,500U); setup(2U,1650U);
  for (i=CLAW_CLOSE+1U;i<=65535U;++i) assert(!Servo_Set((uint16_t)i,2320U));
  assert(!Servo_Set(499U,2320U) && !Servo_Set(0U,2320U) && !Servo_Set(CLAW_CLOSE,2501U));
  assert(timer.compare[0]==500U && timer.compare[1]==1650U && !Servo_IsBusy());
  puts("PASS servo 06 direct dual API rejects every S1 value above configured close atomically and leaves S2 unchanged");
  assert(Servo_Set(CLAW_CLOSE,2320U)); settle(); assert(timer.compare[0]==CLAW_CLOSE && timer.compare[1]==2320U);
  assert(Servo_Set(500U,1050U)); settle(); assert(timer.compare[0]==500U && timer.compare[1]==1050U);
  puts("PASS servo 07 bounded internal dual API remains usable for future adapters");
  reset(); setup(1U,500U); setup(2U,1650U);
  { const char *removed[]={"s1 500","s1 750","s1 751","s1 1650","both 500 1650","both 751 2000",
      "map s1 270 500 2500","claw set open 145","claw set close 135","claw set close 900"};
    for(i=0;i<sizeof(removed)/sizeof(removed[0]);++i) { Servo_Command(removed[i]); bounds(); assert(!Servo_IsBusy() && timer.compare[0]==500U && timer.compare[1]==1650U); } }
  puts("PASS servo 08 removed numeric/map/preset/serial-dual commands cannot bypass S1 limits");
  reset(); setup(1U,500U); Servo_Command("speed s1 1"); Servo_Command("s1 close"); tick(1000);
  assert(timer.compare[0]==507U); tick(1000); assert(timer.compare[0]==514U);
  tick(42000); assert(timer.compare[0]==CLAW_CLOSE && !Servo_IsBusy());
  Servo_Command("s1 open"); tick(1000); assert(timer.compare[0]==CLAW_CLOSE-7U); tick(41000); assert(timer.compare[0]==500U);
  puts("PASS servo 09 nominal 1deg/s still means 7us per second and reaches configured endpoints without changing speed scale to the claw travel span");
  reset(); setup(1U,500U); setup(2U,1650U); Servo_Command("speed s1 27"); Servo_Command("speed s2 54");
  Servo_Command("s1 close"); Servo_Command("s2 3"); tick(19); assert(timer.compare[0]==500U && timer.compare[1]==1650U);
  tick(1); assert(timer.compare[0]==504U && timer.compare[1]==1658U); tick(980);
  assert(timer.compare[0]==700U && timer.compare[1]==2050U); settle(); assert(timer.compare[0]==CLAW_CLOSE && timer.compare[1]==2320U);
  puts("PASS servo 10 two channels keep independent speed and 20ms cadence with S1 bounds enforced throughout");
  reset(); setup(1U,500U); Servo_Command("s1 close"); tick(100); assert(timer.compare[0]>500U && timer.compare[0]<CLAW_CLOSE);
  Servo_Command("s1 open"); settle(); assert(timer.compare[0]==500U);
  puts("PASS servo 11 in-flight claw reversal stays within measured endpoints");
  reset(); setup(1U,500U); Servo_Command("speed s1 90"); Servo_Command("s1 close"); now+=5000U; Servo_Poll();
  assert(timer.compare[0]==513U); Servo_Stop(); tick(10000); assert(!timer.compare[0] && !timer.compare[1]);
  Servo_Command("s1 open"); assert(!timer.compare[0]);
  puts("PASS servo 12 delayed loops do not catch up; stop cancels permanently and invalidates the reference");
  reset(); now=0xFFFFFFF0U; Servo_Stop(); setup(1U,500U); Servo_Command("speed s1 90"); Servo_Command("s1 close"); tick(20); assert(timer.compare[0]==513U);
  tick(20); assert(timer.compare[0]==526U); Servo_Command("speed s1 1"); tick(1000); assert(timer.compare[0]==533U);
  puts("PASS servo 13 tick rollover and runtime speed change retain the bounded ramp");
  reset(); setup(2U,1050U); Servo_Command("s2 2"); settle(); assert(timer.compare[1]==1650U);
  Servo_Command("TRAY 3"); settle(); assert(timer.compare[1]==2320U); Servo_Command("s2 1"); settle(); assert(timer.compare[1]==1050U && !timer.compare[0]);
  puts("PASS servo 14 s2 and tray commands index the three measured destinations directly");
  reset(); setup(2U,1650U);
  { const char *removed[]={"s2 500","s2 1050","s2 1650","s2 2320","s2 2500","tray 150","tray 270","map s2 270 500 2500"};
    for(i=0;i<sizeof(removed)/sizeof(removed[0]);++i) { Servo_Command(removed[i]); assert(timer.compare[1]==1650U && !Servo_IsBusy()); } }
  puts("PASS servo 15 removed S2 raw pulse and angle/map commands cannot change the destination");
  reset(); setup(1U,500U); setup(2U,1650U);
  { const char *bad[]={"s2 0","s2 4","s2 1 extra","tray -1","tray 1.5","tray 4294967297","s1 open extra","s1 close extra","claw shut","claw","s1","s2 -1","s2 1.5","s2 4294967297",
      "speed s1 0","speed s1 361","setup s1 500","setup s1 500 yes","setup s1 500 unloaded extra","setup s3 500 unloaded"};
    for(i=0;i<sizeof(bad)/sizeof(bad[0]);++i) { Servo_Command(bad[i]); assert(timer.compare[0]==500U && timer.compare[1]==1650U && !Servo_IsBusy()); } }
  puts("PASS servo 16 malformed/overflow/extra arguments never change outputs or targets");
  reset(); setup(1U,500U); setup(1U,CLAW_CLOSE); assert(timer.compare[0]==500U && !Servo_IsBusy());
  Servo_Command("s1 close"); setup(2U,1650U); assert(!timer.compare[1]); settle();
  puts("PASS servo 17 setup cannot overwrite an active output or bypass an in-progress ramp");
  reset(); setup(1U,500U); assert(!Servo_Set(CLAW_CLOSE,1650U)); assert(!Servo_IsBusy());
  setup(2U,1650U); assert(Servo_Set(CLAW_CLOSE,1650U)); settle();
  puts("PASS servo 18 dual API still requires references for both channels");
  reset(); Servo_Command("map s2 270 500 2000"); setup(2U,1650U); Servo_Command("map s2 270 2500 500");
  Servo_Command("status"); assert(strstr(output,"tray 1=1050 2=1650 3=2320 us"));
  Servo_Command("s2 1"); settle(); assert(timer.compare[1]==1050U);
  puts("PASS servo 19 mapping cannot modify measured tray destinations even when PWM is off");
  reset(); timer.Init.Prescaler=15U; Servo_Init(&timer); setup(1U,500U); assert(Servo_HasFault() && !timer.compare[0]);
  reset(); timer.Init.Period=9999U; Servo_Init(&timer); assert(Servo_HasFault());
  reset(); servo_test_pclk=16000000U; Servo_Init(&timer); assert(Servo_HasFault());
  puts("PASS servo 20 invalid timer clock/prescaler/period blocks all output setup");
  reset(); servo_test_fail_event=1; Servo_Init(&timer); assert(Servo_HasFault());
  reset(); servo_test_fail_channel=TIM_CHANNEL_2; Servo_Init(&timer); assert(Servo_HasFault() && !timer.compare[0] && !timer.compare[1]);
  Servo_Init(NULL); assert(Servo_HasFault()); Servo_Stop();
  puts("PASS servo 21 HAL failures or missing timer leave outputs off");
  reset(); setup(1U,CLAW_CLOSE); setup(2U,1650U); Servo_Init(&timer); assert(!Servo_HasFault() && !timer.compare[0] && !timer.compare[1]);
  Servo_Command("s1 close"); assert(!timer.compare[0]); setup(1U,500U); Servo_Command("status");
  assert(measured_status() && strstr(output,"speed=180 deg/s"));
  puts("PASS servo 22 reinitialization restores measured endpoints/default speed but never restores an active reference");
  reset(); Servo_Command("speed s1 1"); setup(1U,500U); Servo_Command("s1 close"); tick(1000); assert(timer.compare[0]==507U);
  Servo_Command("status"); Servo_Command("help"); Servo_Command("s1 open"); settle();
  Servo_Command("STOP"); assert(!timer.compare[0] && !timer.compare[1]);
  puts("PASS servo 23 speed set before setup persists, status/help are read-only and stop clears PWM");
  reset(); setup(1U,500U); setup(2U,1650U);
  for(i=0U;i<=65535U;++i) if(i!=1050U && i!=1650U && i!=2320U) assert(!Servo_Set(CLAW_CLOSE,(uint16_t)i));
  assert(!Servo_Set(625U,2320U) && !Servo_IsBusy() && timer.compare[0]==500U && timer.compare[1]==1650U);
  puts("PASS servo 24 every non-preset S2 dual API input rejects both targets atomically; S1 intermediate destinations also reject");
  reset();
  for(i=500U;i<=2500U;++i) if(i!=1050U && i!=1650U && i!=2320U) { setup(2U,i); used=0U; assert(!timer.compare[1]); }
  for(i=501U;i<CLAW_CLOSE;++i) { setup(1U,i); used=0U; assert(!timer.compare[0]); }
  { const unsigned presets[]={1050U,1650U,2320U};
    for(i=0U;i<3U;++i) { reset(); setup(2U,presets[i]); assert(timer.compare[1]==presets[i] && !Servo_IsBusy()); } }
  puts("PASS servo 25 unloaded setup accepts measured states only and rejects all other S2 electrical-range pulses and S1 intermediate pulses");
  { const unsigned presets[]={1050U,1650U,2320U}; unsigned from,to;
    for(from=0U;from<3U;++from) for(to=0U;to<3U;++to) {
      char command[24]; reset(); setup(2U,presets[from]); snprintf(command,sizeof(command),"s2 %u",to+1U); Servo_Command(command);
      assert(timer.compare[1]==presets[from]); settle(); assert(timer.compare[1]==presets[to] && !Servo_HasFault());
    } }
  puts("PASS servo 26 all nine tray state transitions, including no-op, finish at the exact measured pulse without overshoot");
  reset(); setup(2U,1050U); Servo_Command("speed s2 90"); Servo_Command("s2 3"); tick(500); assert(timer.compare[1]>1050U && timer.compare[1]<1650U);
  Servo_Command("s2 0"); Servo_Command("tray 4"); Servo_Command("s2 2320"); assert(Servo_IsBusy());
  Servo_Command("status"); assert(strstr(output,"s2 target=2320 us")); Servo_Command("s2 1"); settle(); assert(timer.compare[1]==1050U);
  puts("PASS servo 27 invalid tray input preserves an active target, and reversal uses the current ramp output");
  reset(); setup(2U,1050U); Servo_Command("speed s2 1"); Servo_Command("s2 2"); tick(1000); assert(timer.compare[1]==1057U);
  tick(90000); assert(timer.compare[1]==1650U && !Servo_IsBusy()); Servo_Stop(); Servo_Command("s2 3"); tick(1000); assert(!timer.compare[1]);
  puts("PASS servo 28 tray speed retains nominal scale and stopping invalidates its reference without automatic restart");
  reset(); Servo_Command("pulse s1 650"); Servo_Command("pulse s2 1700"); tick(1000);
  assert(!timer.compare[0] && !timer.compare[1] && !Servo_IsBusy());
  setup(1U,500U); setup(2U,1650U); Servo_Stop(); Servo_Command("pulse s1 650"); Servo_Command("pulse s2 1700");
  assert(!timer.compare[0] && !timer.compare[1]);
  puts("PASS servo 29 raw pulse commands never bypass unknown-start protection after boot or stop");
  reset(); setup(1U,500U); setup(2U,1650U); Servo_Command("speed s1 1"); Servo_Command("speed s2 1");
  Servo_Command("pulse s1 650"); Servo_Command("PULSE S2 1700"); tick(1000);
  assert(timer.compare[0]==507U && timer.compare[1]==1657U); tick(29000);
  assert(timer.compare[0]==650U && timer.compare[1]==1700U && !Servo_IsBusy());
  Servo_Command("status"); assert(measured_status() && strstr(output,"tray 1=1050 2=1650 3=2320 us"));
  Servo_Command("speed s1 30"); Servo_Command("speed s2 30"); Servo_Command("s1 close"); Servo_Command("s2 2"); settle();
  assert(timer.compare[0]==CLAW_CLOSE && timer.compare[1]==1650U);
  puts("PASS servo 30 independent raw pulses ramp at the retained speed and never overwrite measured presets");
  reset(); setup(2U,1050U); Servo_Command("pulse s2 500"); settle(); assert(timer.compare[1]==500U);
  Servo_Command("pulse s2 2500"); settle(); assert(timer.compare[1]==2500U);
  Servo_Command("s2 1"); settle(); assert(timer.compare[1]==1050U && !Servo_HasFault());
  puts("PASS servo 31 S2 raw debugging reaches both electrical endpoints and returns to a numbered tray state");
  reset(); setup(1U,500U); setup(2U,1650U); Servo_Command("s1 close");
  for(i=SERVO_CLAW_HARD_MAX_US+1U;i<=65535U;++i) { char command[40]; snprintf(command,sizeof(command),"pulse s1 %u",i); Servo_Command(command); used=0U; }
  Servo_Command("pulse s1 499"); Servo_Command("pulse s2 499"); Servo_Command("pulse s2 2501"); settle();
  assert(timer.compare[0]==CLAW_CLOSE && timer.compare[1]==1650U && !Servo_HasFault());
  puts("PASS servo 32 every S1 raw pulse above hard ceiling rejects without changing an active target or the other channel");
  reset(); setup(1U,500U); setup(2U,1650U);
  { const char *bad[]={"pulse s1 -1","pulse s2 1.5","pulse s1 4294967296","pulse s2 4294967297","pulse s3 1650",
      "pulse s1","pulse 650 s1","pulse s1 650 extra","pulse s2 0","pulse s2 1650 extra extra extra extra"};
    for(i=0;i<sizeof(bad)/sizeof(bad[0]);++i) { Servo_Command(bad[i]); assert(!Servo_IsBusy() && timer.compare[0]==500U && timer.compare[1]==1650U); } }
  puts("PASS servo 33 malformed and overflowing raw pulse inputs cannot alter outputs or presets");
  reset(); setup(1U,500U);
  { char command[40];
    snprintf(command,sizeof(command),"pulse s1 %u",(unsigned)CLAW_CLOSE);
    Servo_Command(command); settle(); assert(timer.compare[0]==CLAW_CLOSE);
    snprintf(command,sizeof(command),"pulse s1 %u",(unsigned)CLAW_CLOSE+1U);
    Servo_Command(command); settle(); assert(timer.compare[0]==CLAW_CLOSE+1U && !Servo_HasFault()); }
  Servo_Command("pulse s1 850"); settle(); assert(timer.compare[0]==850U && !Servo_HasFault());
  Servo_Command("pulse s1 851"); settle(); assert(timer.compare[0]==850U && !Servo_HasFault());
  Servo_Command("s1 close"); settle(); assert(timer.compare[0]==800U && !Servo_HasFault());
  Servo_Command("s1 open"); settle(); assert(timer.compare[0]==500U);
  puts("PASS servo 34 raw 801/850 accepted, 851 rejected, close restores 800, ramp stays within hard bounds");
  reset(); Servo_Command("preset s2 1000 1500 2300");
  assert(!timer.compare[0] && !timer.compare[1] && !Servo_IsBusy());
  Servo_Command("status"); assert(strstr(output,"tray 1=1000 2=1500 3=2300 us"));
  setup(2U,1000U); Servo_Command("s2 2"); settle(); assert(timer.compare[1]==1500U);
  Servo_Command("s2 3"); settle(); assert(timer.compare[1]==2300U);
  puts("PASS servo 35 atomic S2 RAM presets produce no motion and numbered states use the updated values");
  { const char *bad[]={"preset s2 499 1500 2300","preset s2 1000 1500 2501","preset s2 1500 1000 2300","preset s2 1000 1000 2300","preset s1 500 700 790","preset s2 1000 1500","preset s2 1000 1500 2300 extra"};
    for(i=0U;i<sizeof(bad)/sizeof(bad[0]);++i) { Servo_Command(bad[i]); assert(timer.compare[1]==2300U && !Servo_IsBusy()); used=0U; Servo_Command("status"); assert(strstr(output,"tray 1=1000 2=1500 3=2300 us")); } }
  puts("PASS servo 36 invalid/unordered/non-S2 preset writes leave all three RAM values and PWM unchanged");
  Servo_Command("s2 1"); assert(Servo_IsBusy()); Servo_Command("preset s2 900 1650 2400"); settle();
  used=0U; Servo_Command("status"); assert(strstr(output,"tray 1=1000 2=1500 3=2300 us"));
  Servo_Command("preset export"); assert(strstr(output,"#define SERVO_TRAY_1_US 1000U") && strstr(output,"#define SERVO_TRAY_3_US 2300U"));
  assert(timer.compare[1]==1000U && !timer.compare[0]);
  puts("PASS servo 37 busy preset writes reject; export is read-only and S1 remains off");
  Servo_Init(&timer); used=0U; Servo_Command("status");
  assert(strstr(output,"tray 1=1050 2=1650 3=2320 us") && !timer.compare[0] && !timer.compare[1]);
  puts("PASS servo 38 reinitialization restores compiled presets without restoring PWM reference");
  puts("ALL 38 SERVO GROUPS PASSED; hardware waveform not simulated");
  return 0;
}
