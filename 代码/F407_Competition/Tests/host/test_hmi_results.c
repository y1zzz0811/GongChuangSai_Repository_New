#include "mission.h"
#define main previous_qr_test_main
#include "test_qr_bridge.c"
#undef main

static unsigned screen_has(const char *s) {
  size_t n=strlen(s);
  for(size_t j=0;j+n<=hmi_used;++j) if(!memcmp(hmi_output+j,s,n)) return 1U;
  return 0U;
}
static void screen_reset(void) {
  Mission_Init(); reset(); tick(1000U);
  assert(screen_has("page page0\xFF\xFF\xFF"));
  hmi_used=0U;
}
static uint8_t home_complete,home_seen;
static uint32_t display_ready(void) { return SERVICE_ALL; }
static PortResult display_begin(const MissionRequest *r) {
  if(r->op==READ_QR) assert(Mission_AcceptCode("156+123+516+231"));
  if(r->op==GO_HOME) { home_seen=1U; return PORT_WAIT; }
  return PORT_DONE;
}
static PortResult display_poll(const MissionRequest *r) {
  assert(r->op==GO_HOME); return home_complete?PORT_DONE:PORT_WAIT;
}
static void display_cancel(void) { }
static void begin_mission(void) {
  MissionPorts p={display_ready,display_begin,display_poll,display_cancel};
  home_seen=home_complete=0U;
  assert(Mission_RegisterPorts(&p) && Mission_Start()); tick(1U);
}

int main(void) {
  assert(previous_qr_test_main()==0);
  screen_reset(); send("QR,156+123+516+231\n");
  QrBridge_ShowResults();tick(1U);
  assert(screen_has("page page1\xFF\xFF\xFFt2.txt=\"Grab 12/12\"\xFF\xFF\xFFt3.txt=\"Put 12/12\"\xFF\xFF\xFF"));
  hmi_used=0U; begin_mission();
  assert(screen_has("page page0\xFF\xFF\xFF")); expected("156+123+","516+231");
  hmi_used=0U;
  for(unsigned i=0;i<100U && !home_seen;++i) { Mission_Poll();tick(1U); }
  assert(home_seen && Mission_IsRunning() && !screen_has("page page1"));
  /* All 24 transfers are complete, but the vehicle is still returning home. */
  MissionSnapshot s;Mission_GetSnapshot(&s);assert(s.grabs==12U && s.places==12U);
  tick(100U);assert(!screen_has("page page1"));
  home_complete=1U;Mission_Poll();tick(1U);
  assert(Mission_GetState()==MISSION_DONE && screen_has("page page1"));
  assert(screen_has("Grab 12/12") && screen_has("Put 12/12"));
  unsigned calls=hmi_calls;tick(1000U);assert(hmi_calls==calls);
  puts("PASS HMI completion: QR restored on start; no result until GO_HOME completion; fixed results sent once");

  for(unsigned fault=0U;fault<2U;++fault) {
    screen_reset();begin_mission();hmi_used=0U;
    Mission_Stop((uint8_t)fault);tick(1U);
    assert(!screen_has("page page1") && !screen_has("12/12"));
  }
  puts("PASS HMI interrupted mission: stop/fault never shows a success page");

  screen_reset();fail_hmi=1U;QrBridge_ShowResults();tick(1U);
  assert(!hmi_used);fail_hmi=0U;tick(100U);
  assert(screen_has("page page1") && screen_has("Put 12/12"));
  hmi_used=0U;HAL_UART_ErrorCallback(&pi);tick(1U);
  assert(!screen_has("page page0"));
  QrBridge_Clear();tick(1U);
  assert(screen_has("page page0"));expected("---+---+","---+---");
  puts("PASS HMI recovery: failed page/data TX retries, result survives Pi RX error, clear restores placeholders");

  screen_reset();QrBridge_ShowResults();feed(&pc,"!",1U);
  QrBridge_Poll();assert(!hmi_used);AppConsole_Poll();
  puts("PASS HMI priority: pending stop suppresses result transmission");
  return 0;
}
