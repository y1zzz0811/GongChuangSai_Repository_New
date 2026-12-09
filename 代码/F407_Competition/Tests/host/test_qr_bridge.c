#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "qr_bridge.h"
#include "app_console.h"
#include "competition.h"
static UART_HandleTypeDef pc={1,NULL},pi={5,NULL},hmi={3,NULL};
static uint32_t now;
static uint8_t hmi_output[4096];
static char console_output[4096];
static char pi_output[80];
static size_t hmi_used,pc_used;
static unsigned hmi_calls,pi_calls,console_commands,stops,fail_hmi;
uint32_t HAL_GetTick(void) { return now; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n) { assert(n==1); u->rx=p; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u) { u->rx=NULL; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *data,uint16_t n,uint32_t timeout) {
  if (u==&hmi) {
    assert(timeout==10U); ++hmi_calls;
    if (fail_hmi) return HAL_ERROR;
    assert(hmi_used+n<sizeof(hmi_output)); memcpy(hmi_output+hmi_used,data,n); hmi_used+=n;
  } else if (u==&pc) {
    assert(pc_used+n<sizeof(console_output)); memcpy(console_output+pc_used,data,n); pc_used+=n; console_output[pc_used]=0;
  } else { assert(u==&pi && n<sizeof(pi_output)); memcpy(pi_output,data,n); pi_output[n]=0; ++pi_calls; }
  return HAL_OK;
}
void MotorBench_OnRx(UART_HandleTypeDef *u) { (void)u; }
void MotorBench_OnError(UART_HandleTypeDef *u) { (void)u; }
void ArmBench_OnRx(UART_HandleTypeDef *u) { (void)u; }
void ArmBench_OnError(UART_HandleTypeDef *u) { (void)u; }
void Competition_Command(const char *s) { (void)s; ++console_commands; }
void Competition_Stop(const char *s,uint8_t f) { (void)s; (void)f; ++stops; }
static void feed(UART_HandleTypeDef *u,const void *src,size_t n) {
  const uint8_t *p=src;
  while (n--) { assert(u->rx); *u->rx=*p++; HAL_UART_RxCpltCallback(u); }
}
static void tick(unsigned n) { while (n--) { ++now; AppConsole_Poll(); QrBridge_Poll(); } }
static void send(const char *s) { feed(&pi,s,strlen(s)); tick(8); }
static void reset(void) {
  hmi_used=pc_used=0; now=0; hmi_calls=pi_calls=console_commands=stops=fail_hmi=0;
  AppConsole_Init(&pc); QrBridge_Init(&pi,&hmi); assert(pi.rx && pc.rx && !hmi_calls);
}
static void expected(const char *a,const char *b) {
  char text[64]; int n=snprintf(text,sizeof(text),"t0.txt=\"%s\"\xff\xff\xfft1.txt=\"%s\"\xff\xff\xff",a,b);
  assert(n>0 && hmi_used>=(size_t)n && !memcmp(hmi_output+hmi_used-n,text,(size_t)n));
}
static int get(char *s,uint32_t *seq) { return QrBridge_GetCode(s,NULL,seq); }
static void observation(const char *body,uint8_t corrupt) {
  uint8_t crc=0; char packet[80];
  for(const char *p=body;*p;++p) {
    crc^=(uint8_t)*p;
    for(unsigned j=0;j<8U;++j) crc=(uint8_t)((crc<<1U)^((crc&128U)?7U:0U));
  }
  snprintf(packet,sizeof(packet),"%s,%02X\n",body,crc^corrupt);
  send(packet);
}
int main(void) {
  char code[16]; uint32_t seq,stamp; unsigned before,i;
  setvbuf(stdout,NULL,_IONBF,0);
  reset(); tick(999); assert(!hmi_calls); tick(1); assert(hmi_calls==1); expected("---+---+","---+---");
  puts("PASS 01 startup receive is immediate; HMI placeholders delayed without blocking main loop");
  send("QR,253+231+532+132\n"); expected("253+231+","532+132");
  assert(QrBridge_GetCode(code,&stamp,&seq) && !strcmp(code,"253+231+532+132") && seq==1 && stamp>=1000);
  assert(!pi_calls && !console_commands && !stops);
  puts("PASS 02 full real-world scan renders exact t0/t1 commands with binary FF FF FF terminators");
  reset(); send("QR,156+"); send("123+516+"); assert(!get(code,&seq)); send("231\r\n"); assert(get(code,&seq)); tick(1000); expected("156+123+","516+231");
  puts("PASS 03 fragmented UART frames and CRLF complete only at LF, including pre-screen-start scans");
  before=hmi_calls;
  { static const char *bad[]={"156+123+516+231\n","QR,156+123+516+231x\n","QR,116+123+516+231\n","QR,156+113+516+231\n","QR,156+123+514+231\n","QR,156+123+516+234\n","QR,756+123+516+231\n","QR,156+123+516+231\rX\n"};
    for (i=0;i<sizeof(bad)/sizeof(bad[0]);++i) send(bad[i]); }
  assert(hmi_calls==before && get(code,&seq) && !strcmp(code,"156+123+516+231") && seq==1);
  puts("PASS 04 invalid prefix/length/colors/rings/permutations leave previous valid task and display unchanged");
  send("QR,\";t0.txt=\"BAD\"\n"); send("chassis forward 100\n"); send("stopall\n");
  assert(!console_commands && !stops && !pi_calls && hmi_calls==before);
  puts("PASS 05 Pi scan data never becomes HMI script, motor command or remote-control channel");
  reset(); tick(1000); before=hmi_calls;
  send("QR,253\nQR,231\nQR,532\nQR,132\n");
  assert(hmi_calls==before && !get(code,&seq)); expected("---+---+","---+---");
  puts("PASS 06 removed single-group protocol is rejected; four short frames never accumulate into a task");
  send("QR,253+231+532+132\n"); before=hmi_calls;
  send("QR,156\nQR,123\nQR,516\nQR,231\n");
  assert(hmi_calls==before && get(code,&seq) && seq==1 && !strcmp(code,"253+231+532+132"));
  expected("253+231+","532+132");
  puts("PASS 07 short frames cannot clear or partially overwrite an existing valid task");
  send("QR,156+123+"); assert(get(code,&seq) && seq==1 && hmi_calls==before);
  send("516+231\n"); assert(get(code,&seq) && seq==2 && !strcmp(code,"156+123+516+231"));
  expected("156+123+","516+231");
  puts("PASS 08 fragmented complete frame replaces both rows atomically only after newline and validation");
  reset(); tick(1000); send("QR,253+231+532+132\n");
  { uint8_t c='X'; for (i=0;i<300;++i) feed(&pi,&c,1); } tick(8); assert(!get(code,&seq) && !stops);
  send("QR,156+123+516+231\n"); assert(!get(code,&seq)); send("QR,156+123+516+231\n"); assert(get(code,&seq));
  puts("PASS 09 RX overflow invalidates partial/cached task and resynchronizes at LF without stopping motors");
  reset(); tick(1000); { char longline[100]; memset(longline,'X',sizeof(longline)); feed(&pi,longline,sizeof(longline)); } tick(4);
  send("\nQR,253+231+532+132\n"); assert(get(code,&seq) && !strcmp(code,"253+231+532+132"));
  puts("PASS 10 overlong line is fully discarded before a new valid frame");
  reset(); tick(1000); send("QR,156+"); HAL_UART_ErrorCallback(&pi); tick(1);
  send("123+516+231\n"); assert(!get(code,&seq)); send("QR,253+231+532+132\n"); assert(get(code,&seq));
  puts("PASS 11 UART error cannot splice a broken frame into a valid task; reception restarts");
  reset(); tick(1000); { const char malformed[]="QR,156+123+516+231\0junk\n"; feed(&pi,malformed,sizeof(malformed)-1U); } tick(5); assert(!get(code,&seq));
  send("QR,253+231+532+132\n"); assert(get(code,&seq));
  puts("PASS 12 embedded NUL/non-ASCII/control input is rejected rather than truncated into a valid code");
  before=hmi_calls; fail_hmi=1; send("QR,156+123+516+231\n"); assert(get(code,&seq) && seq==2 && hmi_calls==before+1);
  QrBridge_ShowStatus(); assert(strstr(console_output,"HMI-TX=0")); tick(90); assert(hmi_calls==before+1);
  fail_hmi=0; tick(20); assert(hmi_calls==before+2); expected("156+123+","516+231");
  puts("PASS 13 HMI transmit failure remains pending and retries with backoff; task cache is distinct from screen status");
  QrBridge_Resend(); feed(&pc,"!",1); before=hmi_calls; QrBridge_Poll(); assert(hmi_calls==before); tick(1); assert(stops==1);
  puts("PASS 14 pending console emergency stop takes priority over screen rendering");
  reset(); tick(1000); send("QR,156+123+516+231\nQR,253+231+532+132\n"); assert(get(code,&seq) && seq==2); expected("253+231+","532+132");
  QrBridge_Clear(); tick(1); assert(!get(code,&seq)); expected("---+---+","---+---");
  puts("PASS 15 burst complete frames retain newest task; explicit clear invalidates cache and display");
  reset(); now=0xFFFFFF00U; QrBridge_Init(&pi,&hmi); tick(1000); expected("---+---+","---+---");
  send("QR,253+231+532+132\n"); assert(get(code,&seq));
  puts("PASS 16 delayed initialization and rendering timers handle tick rollover");
  reset(); send("QR,156+123+516+231\n");
  feed(&pi,"QR,253+231+532+132\n",19U); QrBridge_Clear(); tick(8); assert(!get(code,&seq));
  send("QR,253+231+"); QrBridge_Clear(); send("532+132\n"); assert(!get(code,&seq));
  send("QR,253+231+532+132\n"); assert(get(code,&seq));
  puts("PASS 17 scan boundary discards cached, queued and partial pre-arrival QR data; a new full frame is required");
  reset(); assert(QrBridge_RequestRaw(2U,0,0,0U));
  observation("VR,1,2,1,0,5000,-6000,RAW",1U);
  assert(strstr(console_output,"VISION rejected: crc"));
  observation("VR,9,2,1,0,5000,-6000,RAW",0U);
  observation("VR,1,2,1,0,5000,-6000,TOP",0U);
  observation("VR,1,2,0,4294967296,5000,-6000,RAW",0U);
  observation("VR,1,2,1,0,4500,-6000,RAW",0U);
  int32_t forward,left;
  assert(QrBridge_ReadRing(&forward,&left)==1 && forward==4500 && left==-6000);
  assert(strstr(console_output,"VISION accepted id=1 fwd=4500 left=-6000 um"));
  puts("PASS 18 CRC/ID/type/FRAME remain checked; valid RAW offsets reach the controller");
  reset(); assert(QrBridge_RequestRaw(2U,0,0,0U)); tick(90000U);
  assert(QrBridge_ReadRing(&forward,&left)==0 && !strstr(console_output,"VISION timeout"));
  QrBridge_CancelRing(); assert(QrBridge_ReadRing(&forward,&left)==-1);
  puts("PASS 19 no reply keeps waiting; only explicit cancellation removes the request");
  for(unsigned color=1U;color<=6U;++color) {
    char body[80],expected_request[40];
    reset(); assert(QrBridge_RequestTopColor(2U,(uint8_t)color));
    snprintf(expected_request,sizeof(expected_request),"VQ,1,2,TOP,%u\n",color);
    assert(!strcmp(pi_output,expected_request));
    observation("VR,1,2,1,0,0,0,TOP",0U); assert(!QrBridge_ReadRing(&forward,&left));
    snprintf(body,sizeof(body),"VR,1,2,1,0,0,0,TOP,%u",color%6U+1U);
    observation(body,0U); assert(!QrBridge_ReadRing(&forward,&left));
    snprintf(body,sizeof(body),"VR,1,2,1,0,5000,-6000,TOP,%u",color);
    observation(body,1U); assert(!QrBridge_ReadRing(&forward,&left));
    observation(body,0U); assert(QrBridge_ReadRing(&forward,&left)==1 && forward==5000 && left==-6000);
  }
  puts("PASS 20 six TOP colors: typed request; missing/wrong color and bad CRC rejected before matching reply");
  reset(); assert(!QrBridge_RequestTopColor(1U,0U) && !QrBridge_RequestTopColor(1U,7U));
  assert(QrBridge_RequestTop(2U) && !strcmp(pi_output,"VQ,1,2,TOP\n"));
  observation("VR,1,2,1,0,0,0,TOP,3",0U); assert(!QrBridge_ReadRing(&forward,&left));
  observation("VR,1,2,1,0,0,0,TOP",0U); assert(QrBridge_ReadRing(&forward,&left)==1);
  puts("PASS 21 legacy TOP remains uncolored and cannot accept a different response shape");
  reset(); assert(QrBridge_RequestTopColor(1U,6U)); tick(9000U);
  assert(QrBridge_ReadRing(&forward,&left)==0);
  observation("VR,1,1,1,0,0,0,TOP,6",0U);
  assert(QrBridge_ReadRing(&forward,&left)==1);
  puts("PASS 22 color TOP accepts a matching reply after the former9000ms deadline");
  for(unsigned kind=0U;kind<4U;++kind) {
    const unsigned ages[]={1501U,3001U,600000U,4294967295U};
    for(unsigned j=0U;j<sizeof(ages)/sizeof(ages[0]);++j) {
      char body[80]; reset();
      assert(kind==0U?QrBridge_RequestRing(2U):kind==1U?QrBridge_RequestTop(2U):
             kind==2U?QrBridge_RequestRaw(2U,0,0,0U):QrBridge_RequestTopColor(2U,6U));
      snprintf(body,sizeof(body),"VR,1,2,1,%u,4500,-6000%s",ages[j],
               kind==0U?"":kind==1U?",TOP":kind==2U?",RAW":",TOP,6");
      observation(body,0U); tick(501U); /* RAW previously expired after150ms. */
      assert(QrBridge_ReadRing(&forward,&left)==1 && forward==4500 && left==-6000);
      assert(!strstr(console_output,"VISION rejected") && !strstr(console_output,"expired"));
    }
      printf("PASS %u vision kind=%u accepts old/high AGE and delayed consumption\n",23U+kind,kind);
  }
  const char *const age_tokens[]={"-1","4294967296","abc",""};
  for(unsigned i=0U;i<sizeof(age_tokens)/sizeof(age_tokens[0]);++i) {
    char body[80];reset();assert(QrBridge_RequestRaw(2U,0,0,0U));
    snprintf(body,sizeof(body),"VR,1,2,1,%s,0,0,RAW",age_tokens[i]);
    observation(body,0U);assert(QrBridge_ReadRing(&forward,&left)==1);
  }
  puts("PASS 27 AGE value and syntax are opaque to MCU; only field position and CRC remain");
  for(unsigned kind=0U;kind<4U;++kind) {
    char body[80];reset();
    assert(kind==0U?QrBridge_RequestRing(2U):kind==1U?QrBridge_RequestTop(2U):
           kind==2U?QrBridge_RequestRaw(2U,0,0,0U):QrBridge_RequestTopColor(2U,6U));
    now+=3600000U; assert(QrBridge_ReadRing(&forward,&left)==0);
    snprintf(body,sizeof(body),"VR,1,2,1,0,0,0%s",kind==0U?"":kind==1U?",TOP":kind==2U?",RAW":",TOP,6");
    observation(body,0U); now+=3600000U;
    assert(QrBridge_ReadRing(&forward,&left)==1);
    assert(!strstr(console_output,"VISION rejected: late"));
  }
  puts("PASS 28 all4 vision types accept replies after1hour and consumption another1hour later");
  puts("ALL 28 QR/HMI GROUPS PASSED; no physical UART opened");
  return 0;
}
