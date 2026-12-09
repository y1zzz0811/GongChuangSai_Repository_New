#define main original_protocol_suite
#include "test_qr_bridge.c"
#undef main
int main(void) {
  (void)original_protocol_suite;
  int32_t forward,left;
  reset();assert(QrBridge_RequestRing(3U));send("VR,1,3,6,800,10000,12000,7E\n");assert(QrBridge_ReadRing(&forward,&left)==1 && forward==10000 && left==12000);
  reset();assert(QrBridge_RequestTop(3U));send("VR,1,3,6,800,10000,12000,TOP,70\n");assert(QrBridge_ReadRing(&forward,&left)==1 && forward==10000 && left==12000);
  reset();assert(QrBridge_RequestRaw(3U,0,0,0U));send("VR,1,3,6,800,10000,12000,RAW,CE\n");assert(QrBridge_ReadRing(&forward,&left)==1 && forward==10000 && left==12000);
  reset();assert(QrBridge_RequestRaw(3U,27,-12,1U));send("VR,1,3,6,800,10000,12000,RAW,CE\n");assert(QrBridge_ReadRing(&forward,&left)==1 && forward==10000 && left==12000);
  reset();assert(QrBridge_RequestTopColor(3U,6U));send("VR,1,3,6,800,10000,12000,TOP,6,72\n");assert(QrBridge_ReadRing(&forward,&left)==1 && forward==10000 && left==12000);
  puts("PASS5 actual GitHub c666 serializer frames accepted by production MCU parser");return 0;
}
