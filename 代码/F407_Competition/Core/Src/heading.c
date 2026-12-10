#include "heading.h"
#include "heading_config.h"
#include "imu.h"
#include "app_console.h"
#include "arm_bench.h"
#include "motor_bench.h"
#include "route_scene.h"
#include "servo.h"
#include <string.h>

typedef enum { OFF, MONITOR, CORRECT } Mode;
typedef enum { ROUTE_POINT, TARGET_TEST, RESPONSE_TEST } CheckKind;
static const char *const modes[]={"off","monitor","correct"};
static const char *const stations[]={"start","scan","raw","rough","temp","home","start2","home2"};
static Mode mode;
static CheckKind kind;
static ImuSample older,latest;
static uint8_t pair_count, sample_seen, wheels_still, turning, measurement_valid, motion_valid, translation_marked;
static uint8_t active, prepared, reference_valid, pilot, trimming, approach, route_id, batch;
static RouteStation station;
static uint32_t last_seq, sample_errors, reference_epoch, last_report, last_missing_report, settled_at;
static uint32_t session, session_counter, iterations, started_at, trim_at, trim_sample_errors, pulses;
static int32_t zero_yaw, rate_bias, nominal, measured, error, delta, total_trim, before_yaw, before_error, moved_yaw;
static uint16_t rpm;
static const char *last_reason;

static int32_t Abs(int32_t n) { return n<0?-n:n; }

static int32_t Wrap180(int32_t angle) {
  angle%=360000;
  if (angle>=180000) angle-=360000;
  if (angle< -180000) angle+=360000;
  return angle;
}

static int32_t Relative(const ImuSample *sample) { return Wrap180(sample->yaw_mdeg-zero_yaw); }

static uint8_t ReferenceReady(void) {
  ImuSample sample;
  return reference_valid && reference_epoch==Imu_Continuity() &&
         !Imu_ErrorPending() && Imu_GetSample(&sample);
}

static uint8_t HavePair(void) {
  return pair_count==2U && HAL_GetTick()-older.at<=IMU_FRESH_MS && !Imu_ErrorPending();
}

static uint8_t StablePair(int32_t bias) {
  return wheels_still && HavePair() && Abs(older.rate_mdps-bias)<=HEADING_STILL_MDPS &&
         Abs(latest.rate_mdps-bias)<=HEADING_STILL_MDPS;
}

static uint8_t TrackSample(void) {
  ImuSample sample;
  if (!Imu_GetSample(&sample)) { pair_count=0U; return 0U; }
  if (sample_seen && sample.seq==last_seq) return 0U;
  sample_seen=1U;
  last_seq=sample.seq;
  if (wheels_still && (int32_t)(sample.at-settled_at)<=0) return 0U;
  if (pair_count && sample.seq-latest.seq==1U && sample.at-latest.at<=IMU_FRESH_MS) {
    older=latest;
    pair_count=2U;
  } else pair_count=1U;
  latest=sample;
  return 1U;
}

static uint8_t Values(void) {
  measurement_valid=ReferenceReady() && StablePair(rate_bias);
  if (measurement_valid) {
    measured=Relative(&latest);
    error=Wrap180(nominal-measured);
  }
  return measurement_valid;
}

static void Report(const char *event) {
  char values[80], response[20];
  if (motion_valid) App_Format(response,sizeof(response),"%ld",(long)moved_yaw);
  else App_Format(response,sizeof(response),"null");
  if (measurement_valid)
    App_Format(values,sizeof(values),"\"measured\":%ld,\"error\":%ld,\"moved\":%s",(long)measured,(long)error,response);
  else App_Format(values,sizeof(values),"\"measured\":null,\"error\":null,\"moved\":%s",response);
  App_Log("@heading {\"session\":%lu,\"route\":%u,\"batch\":%u,\"station\":\"%s\",\"mode\":\"%s\",\"point\":\"%s\",\"target\":%ld,%s,\"iteration\":%lu,\"delta\":%ld,\"pulses\":%lu,\"rpm\":%u,\"ms\":%lu,\"event\":\"%s\"}\r\n",
    (unsigned long)session,(unsigned)route_id,(unsigned)batch,stations[station],modes[mode],
    approach?"approach":kind==ROUTE_POINT?"arrival":"test",
    (long)nominal,values,(unsigned long)iterations,(long)delta,(unsigned long)pulses,
    (unsigned)rpm,(unsigned long)(HAL_GetTick()-started_at),event);
}

void Heading_Init(void) {
  mode=MONITOR;
  kind=ROUTE_POINT;
  active=prepared=reference_valid=pilot=trimming=approach=turning=0U;
  measurement_valid=motion_valid=sample_seen=pair_count=translation_marked=0U;
  wheels_still=1U;
  station=ROUTE_START;
  session=session_counter=iterations=last_seq=sample_errors=reference_epoch=pulses=0U;
  route_id=batch=0U;
  zero_yaw=rate_bias=nominal=measured=error=delta=total_trim=moved_yaw=0;
  started_at=last_report=settled_at=HAL_GetTick();
  last_missing_report=last_report-1000U;
  last_reason="idle";
}

void Heading_WheelsMoving(uint8_t is_turning) {
  wheels_still=pair_count=translation_marked=0U;
  turning=is_turning;
}

void Heading_WheelsSettling(void) {
  wheels_still=1U;
  pair_count=translation_marked=0U;
  settled_at=HAL_GetTick();
  if (trimming) Report("wheels_arrived");
}

void Heading_ManualMovement(void) {
  if (!active) prepared=reference_valid=0U;
}

void Heading_PlannedTurn(uint8_t action, uint16_t degrees) {
  if (!active) return;
  int32_t angle=(int32_t)degrees*1000;
  if (action==R_TURN_RIGHT) nominal=Wrap180(nominal+angle);
  else if (action==R_TURN_LEFT) nominal=Wrap180(nominal-angle);
  turning=0U;
}

void Heading_StartRun(uint8_t id) {
  if (++session_counter==0U) ++session_counter;
  session=session_counter;
  route_id=id;
  kind=ROUTE_POINT;
  nominal=0;
  reference_valid=prepared && Imu_IsEnabled() && reference_epoch==Imu_Continuity();
  prepared=0U;
  active=1U;
}

void Heading_EndRun(void) {
  active=prepared=reference_valid=trimming=turning=0U;
}

uint8_t Heading_IsBusy(void) { return trimming; }

void Heading_Cancel(const char *reason, uint8_t fault) {
  if (trimming) {
    last_reason=reason;
    Report(fault?"fault":"stopped");
  }
  Heading_EndRun();
}

static void BeginPoint(RouteStation checkpoint,uint8_t batch_number,uint8_t before_entry) {
  station=checkpoint;
  batch=batch_number;
  approach=before_entry;
  started_at=HAL_GetTick();
  iterations=pulses=rpm=0U;
  delta=total_trim=moved_yaw=0;
  measurement_valid=motion_valid=0U;
  (void)Values();
}

static const char *NoReading(void) {
  ImuSample sample;
  if (!Imu_GetSample(&sample) || Imu_ErrorPending()) return "imu_unavailable";
  if (!ReferenceReady()) return "no_reference";
  return "unstable";
}

static void Finish(const char *reason) {
  trimming=0U;
  last_reason=reason;
  Report(reason);
  if (kind!=ROUTE_POINT) Heading_EndRun();
}

static uint8_t TrimPoseReady(void) {
  return !ArmBench_IsBusy() && !Servo_IsBusy();
}

static uint8_t TrimReady(void) {
  return TrimPoseReady() && (kind!=ROUTE_POINT || RouteScene_IsClear());
}

static uint8_t StartTrim(int32_t amount) {
  delta=amount;
  rpm=Abs(delta)<=1000?HEADING_SLOW_RPM:HEADING_FAST_RPM;
  trim_at=HAL_GetTick();
  trim_sample_errors=Imu_SampleErrors();
  if (AppConsole_StopPending()) return 0U;
  if (!MotorBench_StartHeadingTrim(delta,rpm,&pulses)) return 0U;
  before_yaw=measured;
  before_error=Abs(error);
  trimming=1U;
  last_reason="trim";
  Report("accepted");
  return 1U;
}

static void Correct(void) {
  uint32_t now=HAL_GetTick();
  if (!TrimReady()) { Finish("scene_or_pose"); return; }
  if (now-started_at>=HEADING_BUDGET_MS) { Finish("budget"); return; }
  int32_t limit=HEADING_TOTAL_TRIM_MDEG-total_trim;
  if (limit>HEADING_TRIM_LIMIT_MDEG) limit=HEADING_TRIM_LIMIT_MDEG;
  if (!limit) { Finish("angle_budget"); return; }
  int32_t response=error<0?HEADING_LEFT_RESPONSE_PERMILLE:HEADING_RIGHT_RESPONSE_PERMILLE;
  int32_t amount=(Abs(error)*1000+response/2)/response;
  if (amount>limit) amount=limit;
  if (amount<=HEADING_RESPONSE_NOISE_MDEG) { Finish("resolution"); return; }
  if (!StartTrim(error<0?-amount:amount)) Finish("trim_unavailable");
}

void Heading_ObserveArrival(RouteStation checkpoint,uint8_t batch_number) {
  if (!active || mode==OFF) return;
  BeginPoint(checkpoint,batch_number,0U);
  Finish(measurement_valid?"observed":NoReading());
}

void Heading_RoughApproach(uint8_t batch_number) {
  if (!active || mode==OFF || route_id<2U) return;
  BeginPoint(ROUTE_ROUGH,batch_number,1U);
  if (!measurement_valid) { Finish(NoReading()); return; }
  if (mode==MONITOR) { Finish("observed"); return; }
  if (!pilot) { Finish("pilot_off"); return; }
  int32_t earlier=Wrap180(nominal-Relative(&older));
  if (Abs(error)>HEADING_INITIAL_LIMIT_MDEG || Abs(earlier)>HEADING_INITIAL_LIMIT_MDEG) {
    Finish("angle_limit"); return;
  }
  if (Abs(error)<HEADING_TRIGGER_MDEG) { Finish("within_trigger"); return; }
  if (Abs(earlier)<HEADING_TRIGGER_MDEG || (error<0)!=(earlier<0)) {
    Finish("unconfirmed"); return;
  }
  Correct();
}

uint8_t Heading_TriggerAllowed(void) {
  uint32_t now=HAL_GetTick();
  return trimming && active && !AppConsole_StopPending() && trim_sample_errors==Imu_SampleErrors() &&
         ReferenceReady() && TrimReady() &&
         now-started_at<HEADING_BUDGET_MS && now-trim_at<HEADING_TRIM_BUDGET_MS;
}

void Heading_TrimTriggered(void) {
  ++iterations;
  total_trim+=Abs(delta);
  Report("triggered");
}

void Heading_TrimComplete(uint8_t moved) {
  if (!trimming || AppConsole_StopPending()) return;
  motion_valid=0U;
  (void)Values();
  if (!moved) { Finish("trim_cancelled"); return; }
  if (!measurement_valid) { Finish(NoReading()); return; }
  moved_yaw=Wrap180(measured-before_yaw);
  motion_valid=1U;
  int32_t magnitude=Abs(error), change=Abs(moved_yaw);
  if (kind==RESPONSE_TEST) { Finish("measured"); return; }
  if (change>HEADING_RESPONSE_NOISE_MDEG && (moved_yaw<0)!=(delta<0)) {
    Finish("reverse_response"); return;
  }
  if (magnitude>HEADING_INITIAL_LIMIT_MDEG || change>Abs(delta)+HEADING_RESPONSE_OVERSHOOT_MDEG) {
    Finish("angle_jump"); return;
  }
  if (magnitude<=HEADING_TOLERANCE_MDEG) { Finish("passed"); return; }
  if (change<=HEADING_RESPONSE_NOISE_MDEG || before_error-magnitude<=HEADING_RESPONSE_NOISE_MDEG) {
    Finish("no_progress"); return;
  }
  Report("resampled");
  Correct();
}

void Heading_Poll(void) {
  uint32_t observed=Imu_SampleErrors();
  if (sample_errors!=observed) pair_count=0U;
  sample_errors=observed;
  if (reference_valid && reference_epoch!=Imu_Continuity()) prepared=reference_valid=0U;
  uint8_t new_sample=TrackSample();
  if (!active || mode==OFF || turning || wheels_still || trimming || !HavePair() || !ReferenceReady()) {
    translation_marked=0U;
  } else if (new_sample) {
    int32_t difference=Wrap180(nominal-Relative(&latest));
    int32_t prior=Wrap180(nominal-Relative(&older));
    translation_marked=Abs(difference)>=HEADING_TRIGGER_MDEG && Abs(prior)>=HEADING_TRIGGER_MDEG &&
                       (difference<0)==(prior<0);
  }
}

void Heading_ReportTelemetry(void) {
  uint32_t now=HAL_GetTick();
  if (!Imu_IsEnabled() || !AppConsole_Telemetry() || now-last_report<200U) return;
  last_report=now;
  ImuSample sample;
  if (Imu_GetSample(&sample)) Imu_Report();
  else if (now-last_missing_report>=1000U) {
    last_missing_report=now;
    Imu_Report();
  }
  if (!active || mode==OFF || AppConsole_StopPending()) return;
  if (turning || trimming || !ReferenceReady() || !HavePair()) {
    App_Print("@headinglive null\r\n");
    return;
  }
  int32_t yaw=Relative(&latest), difference=Wrap180(nominal-yaw);
  App_Log("@headinglive {\"target\":%ld,\"measured\":%ld,\"error\":%ld,\"marked\":%u}\r\n",
          (long)nominal,(long)yaw,(long)difference,(unsigned)translation_marked);
}

static const char *ZeroBlock(void) {
  ImuSample sample;
  if (!Imu_IsEnabled()) return "off";
  if (Imu_ErrorPending() || !Imu_GetSample(&sample)) return "no_sample";
  if (!HavePair()) return "unstable";
  int32_t bias=(older.rate_mdps+latest.rate_mdps)/2;
  if (Abs(bias)>HEADING_MAX_BIAS_MDPS || !StablePair(bias)) return "unstable";
  return NULL;
}

static void SetReference(void) {
  zero_yaw=latest.yaw_mdeg;
  rate_bias=(older.rate_mdps+latest.rate_mdps)/2;
  reference_epoch=Imu_Continuity();
  prepared=reference_valid=1U;
}

static void ReportStatus(void) {
  const char *blocked=ZeroBlock();
  App_Log("HEADING mode=%s phase=%s prepared=%u zero_valid=%u config_ok=%u session=%lu iterations=%lu total_mdeg=%ld result=%s zero_state=%s imu=%u pilot=%u\r\n",
    modes[mode],trimming?"trim":"idle",(unsigned)prepared,(unsigned)reference_valid,
    (unsigned)Imu_ConfigReady(),(unsigned long)session,(unsigned long)iterations,(long)total_trim,last_reason,
    blocked?blocked:"ready",(unsigned)Imu_IsEnabled(),(unsigned)pilot);
}

static uint8_t ParseTarget(const char *arg,int32_t *target) {
  uint8_t negative=(uint8_t)(*arg=='-');
  if (negative || *arg=='+') ++arg;
  if (*arg<'0' || *arg>'9') return 0U;
  int32_t value=0;
  while (*arg>='0' && *arg<='9') {
    value=value*10+(*arg++-'0');
    if (value>HEADING_INITIAL_LIMIT_MDEG/1000) return 0U;
  }
  value*=1000;
  if (*arg=='.') {
    ++arg;
    int32_t multiplier=100;
    if (*arg<'0' || *arg>'9') return 0U;
    while (multiplier && *arg>='0' && *arg<='9') {
      value+=(*arg++-'0')*multiplier;
      multiplier/=10;
    }
  }
  if (*arg || value>HEADING_INITIAL_LIMIT_MDEG) return 0U;
  *target=negative?-value:value;
  return 1U;
}

void Heading_Help(void) {
  App_Print("imu status/zero/on/off | heading mode off|monitor|correct | heading status/check/test DEG/measure DEG | heading pilot on|off\r\n");
}

uint8_t Heading_Command(const char *command,uint8_t idle) {
  if (strncmp(command,"imu ",4) && strncmp(command,"heading ",8)) return 0U;
  if (!strcmp(command,"imu status")) {
    Imu_Report();
    if (!AppConsole_StopPending()) ReportStatus();
  } else if (!strcmp(command,"heading status") || !strcmp(command,"heading check")) {
    ReportStatus();
    if (!strcmp(command,"heading check") && !AppConsole_StopPending()) {
      if ((active || prepared) && !turning && ReferenceReady())
        App_Log("HEADING relative_mdeg=%ld\r\n",(long)Relative(&latest));
    }
  } else if (!strcmp(command,"imu on") || !strcmp(command,"imu off")) {
    Imu_SetEnabled((uint8_t)!strcmp(command,"imu on"));
    if (!Imu_IsEnabled()) prepared=reference_valid=pair_count=0U;
    ReportStatus();
  } else if (!idle) {
    App_Print("HEADING BLOCKED: vehicle busy/fault.\r\n");
  } else if (!strcmp(command,"imu zero")) {
    const char *blocked=ZeroBlock();
    if (blocked) App_Log("IMU ZERO BLOCKED: %s\r\n",blocked);
    else {
      SetReference();
      App_Log("IMU ZERO yaw_mdeg=%ld bias_mdps=%ld\r\n",(long)zero_yaw,(long)rate_bias);
    }
  } else if (!strncmp(command,"heading mode ",13)) {
    unsigned selected=0;
    while (selected<sizeof(modes)/sizeof(modes[0]) && strcmp(command+13,modes[selected])) ++selected;
    if (selected==sizeof(modes)/sizeof(modes[0])) App_Print("HEADING mode off|monitor|correct\r\n");
    else { mode=(Mode)selected; ReportStatus(); }
  } else if (!strcmp(command,"heading pilot on") || !strcmp(command,"heading pilot off")) {
    pilot=(uint8_t)!strcmp(command,"heading pilot on");
    ReportStatus();
  } else if (!strncmp(command,"heading test ",13) || !strncmp(command,"heading measure ",16)) {
    uint8_t measure=(uint8_t)!strncmp(command,"heading measure ",16);
    int32_t target;
    if (!ParseTarget(command+(measure?16U:13U),&target) ||
        (measure && (Abs(target)<100 || Abs(target)>HEADING_TRIM_LIMIT_MDEG)) ||
        mode!=CORRECT || !TrimPoseReady() || !ArmBench_IsArmed() || !ArmBench_RouteReady() || !Servo_ClawReady() ||
        (measure?ZeroBlock()!=NULL:(!prepared || !ReferenceReady() || !StablePair(rate_bias)))) {
      App_Print("HEADING TEST BLOCKED: check correct mode, stationary IMU, arm readiness and angle range.\r\n");
    } else {
      if (measure) SetReference();
      Heading_StartRun(0U);
      kind=measure?RESPONSE_TEST:TARGET_TEST;
      nominal=measure?Wrap180(Relative(&latest)+target):target;
      BeginPoint(ROUTE_START,0U,0U);
      if (measure) { if (!StartTrim(target)) Finish("trim_unavailable"); }
      else if (Abs(error)>HEADING_INITIAL_LIMIT_MDEG) Finish("angle_limit");
      else if (Abs(error)<=HEADING_TOLERANCE_MDEG) Finish("passed");
      else Correct();
    }
  } else Heading_Help();
  return 1U;
}
