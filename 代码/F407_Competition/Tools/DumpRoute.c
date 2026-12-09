/* Host-only geometry input: reads the same compiled library as firmware. */
#include <stdio.h>
#include <string.h>
#include "route_library.h"
#include "route_config.h"
#include "app_console.h"
#include "arm_units.h"
/* Unused console editing functions are not linked to hardware in this reader. */
void App_Print(const char *s) { (void)s; }
void App_Log(const char *s,...) { (void)s; }
int App_ParseU32(const char *s,uint32_t lo,uint32_t hi,uint32_t *v) { (void)s;(void)lo;(void)hi;(void)v;return 0; }
uint8_t ArmUnits_ParseMilli(const char *s,uint32_t *v) { (void)s;(void)v;return 0; }
int main(int argc,char **argv) {
  static const char *const names[]={"FORWARD","BACKWARD","LEFT","RIGHT","TURN_LEFT","TURN_RIGHT","SCAN","RAW_STOP","ROUGH_STOP","TEMP_STOP"};
  RouteStep s; unsigned i; RouteLibrary_Init();
  if(argc==2 && (!strcmp(argv[1],"route2") || !strcmp(argv[1],"route3"))) {
    /* Actual two-batch navigation, excluding scheduler-owned station offsets. */
    RouteStation stops[]={ROUTE_START,ROUTE_SCAN,ROUTE_RAW,ROUTE_ROUGH,
      ROUTE_TEMP,ROUTE_RAW,ROUTE_ROUGH,ROUTE_TEMP,ROUTE_HOME};
    if (!strcmp(argv[1],"route3")) { stops[0]=ROUTE_START2; stops[8]=ROUTE_HOME2; }
    for(unsigned leg=1;leg<sizeof(stops)/sizeof(stops[0]);++leg) {
      uint8_t count=RouteLibrary_LegCount(stops[leg-1],stops[leg]);
      if(!count) return 1;
      for(i=0;i<count;++i) {
        if(!RouteLibrary_LegStep(stops[leg-1],stops[leg],(uint8_t)i,&s) || s.action>R_TURN_RIGHT) return 1;
        printf("%u %s\n",s.value,names[s.action]);
      }
      printf("%u LEG_END\n",stops[leg]);
    }
    return 0;
  }
  if(!RouteLibrary_Count(1)) return 1;
  for(i=0;i<RouteLibrary_Count(1);++i) {
    if(!RouteLibrary_Step(1,(uint8_t)i,&s) || s.action>R_TEMP) return 1;
    printf("%u %s\n",s.value,names[s.action]);
  }
  return 0;
}
