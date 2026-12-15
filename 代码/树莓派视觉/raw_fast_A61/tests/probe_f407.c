/* Link the production A52 parser, fake buses only. No UART is opened. */
#define main old_competition_main
#include "test_competition.c"
#undef main
#include "raw_observation_fixture.h"
int main(int argc,char **argv) {
  assert(argc==2);
  FILE *vectors=fopen(argv[1],"r");assert(vectors);
  char line[180];unsigned cases=0U;
  while(fgets(line,sizeof(line),vectors)) {
    char *bar=strchr(line,'|');assert(bar);*bar++='\0';
    int expected=atoi(line);
    reset();assert(QrBridge_RequestRawObservation());assert(take_raw_query()==1U);
    feed(&pi,(const uint8_t *)bar,(uint16_t)strlen(bar));tick(1U);
    RawObservation observation;int result=QrBridge_ReadRawObservation(&observation);
    if(result!=expected)fprintf(stderr,"case%u expected%d got%d: %s",cases,expected,result,bar);
    assert(result==expected);
    if(result==1) {
      unsigned id,frame,age,color,stable;int forward,left;
      assert(sscanf(bar,"ROR,%u,%u,%u,%u,%d,%d,%u",&id,&frame,&age,&color,&forward,&left,&stable)==7);
      assert(observation.frame==frame && observation.color==color && observation.forward_um==forward && observation.left_um==left && observation.stable==stable);
    }
    ++cases;
  }
  fclose(vectors);assert(cases>=10U);
  printf("PASS %u Python-produced ROR vectors against production F407 ROQ/ROR parser\n",cases);
  return 0;
}
