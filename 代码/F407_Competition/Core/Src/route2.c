#include "route2.h"
#include "app_console.h"
#include "competition.h"
#include "arm_bench.h"
#include "arm_config.h"
#include "chassis_config.h"
#include "route_config.h"
#include "mission.h"
#include "motor_bench.h"
#include "heading.h"
#include "qr_bridge.h"
#include "route_scene.h"
#include "servo.h"
#include <string.h>

#define COARSE_PITCH_MM 150
#define SERVO_SETTLE_MS 300U
#define CONFIRM_TIMEOUT_MS 30000U
#define COMMISSIONING_LIMIT_MS 1800000U
#define REQUEST_LIMIT_MS 120000U
#define JOINT_RAW_TRIAL_LIMIT_MS 480000U
#define FORWARD_TOLERANCE_UM 5000
#define RAW_FORWARD_TOLERANCE_UM FORWARD_TOLERANCE_UM
#define LEFT_TOLERANCE_UM FORWARD_TOLERANCE_UM
#define ALIGN_MAX_STEPS 4U
#define SINGLE_SHIFT_LIMIT_MM 100U
#define RAW_SHIFT_LIMIT_MM SINGLE_SHIFT_LIMIT_MM
#define PICKUP_TRAVEL_LIMIT_MM CHASSIS_VISION_FORWARD_MAX_MM
#define PICKUP_RAIL_TARGET_MM 10
#define PICKUP_TRIAL 2U
#define RING_TRIAL 3U
#define STACK_TRIAL 4U
#define RAIL_NOMINAL_MM ((int16_t)(ARM_ROUTE_RAIL_MILLI/1000U))

typedef enum { QR, BASE_ACK, DRIVE, HOME_ACK, ALIGN, TRAY,
               WORK, RETURN_CHECK, ITEM_ACK, OBSERVE_TURN, OBSERVE, WAIT_RING,
               RESTORE_TURN, TRIAL_ACK, WAIT_RAW, FIRST_ITEM_CHECK,
               PICKUP_OBSERVE, PICKUP_RESULT, CORRECTION_WAIT,
               COARSE_PICK_CHECK, COARSE_PICK_STAGE, COARSE_PICK_MOVE } Phase;
typedef struct { uint8_t batch,color; } Item; /* color=0 means empty */
static Item tray[3],rough[3],temp[3];
static uint32_t confirmation_seq,confirmation_at,stable_at;
static uint8_t claw_settling,raw_reapplied;
/* A visit retains chassis alignment; M7 returns for tray placement and is
 * reapplied at the next observation pose. Never reuse a previous colour frame. */
static struct {
  uint8_t valid,batch,next_index;
  uint32_t forward_used;
  int16_t forward_net,left,rail;
} raw_alignment;
static uint8_t pending,active,awaiting,answer,work_index,ready_confirmed,settling;
static RouteStation station,destination;
/* Body-frame displacement from the mapped station pose. */
static int16_t station_offset,station_forward,coarse_pick_shift;
static uint8_t coarse_pick_parallel;
static const char *const transfer_names[]={
  "none","face_station","open_claw","lower_pick","grip","lift_pick",
  "face_tray","lower_place","release","lift_place","complete","rail_apply","rail_restore"
};
static Phase phase;
static uint8_t trial;
/* Route3 reuses every mission node; only M6 motion execution is omitted.
 * Driver health, communication, completion and stop ACK stay mandatory. */
static uint8_t route_id;
static uint8_t single_test;
static const char *single_kind;
static uint8_t pickup_budget,pickup_aligned;
static uint32_t pickup_travel;
static uint8_t raw_trial_extended;
static uint8_t joint_pickup,forward_budget;
static uint32_t forward_used;
static int16_t forward_net;
static uint32_t trial_started,trial_accounted_at;
static TransferStep current_step;
static uint8_t vision,raw_vision,rough_budget,temp_budget,rail_budget,adjustments,rail_step;
static uint8_t lift_restored_rail;
static uint8_t raw_shift_budget;
static int16_t raw_left_mm;
static int16_t rail_offset;
/* Modes coarse/parallel/shift/rail; states preparing/moving/settling/done/stopped. */
static struct {
  uint8_t round,mode,state,rpm,pending,queued;
  int16_t planned_side,planned_rail,remaining_fore;
  int16_t side,fore,rail;
  uint32_t started,elapsed;
} correction;
static const char *confirmation_kind;
static MissionRequest confirmation_request;
static const char *current_operation;
static MissionRequest current_request;
static uint32_t last_decision;
static const char *const operation_names[]={
  "go_qr","read_qr","go_raw","load_raw","go_rough","place_rough",
  "reload_rough","go_temp","place_temp","go_home"
};

static uint8_t Loading(const MissionRequest *r) {
  return r->op==LOAD_RAW || r->op==RELOAD_ROUGH;
}
static uint8_t VisualItem(const MissionRequest *r) {
  return trial>=RING_TRIAL ||
    (!trial && vision && (r->op==PLACE_ROUGH || r->op==RELOAD_ROUGH || r->op==PLACE_TEMP));
}
static uint8_t RelativeVisionRail(void) {
  return trial>=PICKUP_TRIAL || (trial && single_test && current_request.op==LOAD_RAW);
}
static uint8_t MoveVisionRail(int16_t from,int16_t to) {
  return RelativeVisionRail()?ArmBench_PickupRail(from,to):
    ArmBench_RouteRail((int16_t)(RAIL_NOMINAL_MM+from),(int16_t)(RAIL_NOMINAL_MM+to));
}
static uint8_t TopTarget(const MissionRequest *r) {
  return r->op==RELOAD_ROUGH || r->stack;
}
static uint8_t SameItem(Item item,const MissionRequest *r) {
  return item.color==r->color && item.batch==r->batch;
}
static uint8_t TrayFull(uint8_t batch) {
  unsigned i;
  for(i=0;i<3U;++i) if (!tray[i].color || tray[i].batch!=batch) return 0U;
  return 1U;
}
static uint8_t TrayEmpty(void) {
  return !tray[0].color && !tray[1].color && !tray[2].color;
}
static uint32_t Ready(void) {
  /* These ports use the operator as the observation source in commissioning. */
  return active && RouteScene_IsClear() && ArmBench_IsArmed() &&
    !ArmBench_HasFault() && !MotorBench_HasFault() && !Servo_HasFault() ? SERVICE_ALL : 0U;
}
static uint8_t DevicesIdle(void) {
  return !MotorBench_IsBusy() && !ArmBench_IsBusy() && !Servo_IsBusy();
}
static uint8_t Settled(void) {
  if (!DevicesIdle()) return 0U;
  if (claw_settling && !Servo_OutputSettled(0U,SERVO_SETTLE_MS)) return 0U;
  claw_settling=0U;
  if (!settling) return 1U;
  if (!stable_at) { stable_at=HAL_GetTick(); return 0U; }
  if (HAL_GetTick()-stable_at<SERVO_SETTLE_MS) return 0U;
  settling=0U;
  return 1U;
}
static void StartSettling(void) { settling=1U; stable_at=0U; }
static uint8_t CommandClaw(uint8_t close) {
  if (!Servo_Claw(close)) return 0U;
  /* Wait from the last PWM change. A stationary claw can proceed immediately. */
  claw_settling=1U;
  return 1U;
}

static void ReportConfirmation(const MissionRequest *r) {
  App_Log("@route2 %lu %s %s %u %u %u %u %u %u\r\n",
    (unsigned long)confirmation_seq,confirmation_kind,trial>=PICKUP_TRIAL?current_operation:operation_names[r->op],
    r->batch+1U,r->index+1U,r->color,r->op==LOAD_RAW?0U:r->ring,r->stack?2U:1U,r->index+1U);
}
static PortResult Confirm(const MissionRequest *r,const char *kind) {
  /* Formal route2 keeps only the raw pickup ready/done acknowledgements.
   * Other transitions still pass their existing arrival, posture, vision,
   * inventory and fault checks. Route3 and standalone trials stay manual. */
  if (route_id==2U && !trial && r->op!=LOAD_RAW) {
    if (!DevicesIdle()) return PORT_WAIT;
    if (!RouteScene_IsClear() || ArmBench_HasFault() ||
        MotorBench_HasFault() || Servo_HasFault()) return PORT_ERROR;
    return PORT_DONE;
  }
  if (!awaiting) {
    if (++confirmation_seq==0U) ++confirmation_seq;
    confirmation_kind=kind; awaiting=1U; answer=0U; confirmation_at=HAL_GetTick();
    confirmation_request=*r;
    ReportConfirmation(r);
    return PORT_WAIT;
  }
  if (answer==2U || HAL_GetTick()-confirmation_at>=CONFIRM_TIMEOUT_MS) {
    App_Log("ROUTE2 confirm %s id=%lu\r\n",answer==2U?"failed":"timeout",(unsigned long)confirmation_seq);
    return PORT_ERROR;
  }
  if (!answer) return PORT_WAIT;
  awaiting=answer=0U;
  return PORT_DONE;
}

static uint8_t AtDeparture(void) {
  return station==ROUTE_START || station==ROUTE_START2 || station==ROUTE_SCAN;
}
static uint8_t CanTravel(void) {
  if (AtDeparture()) return ArmBench_HasReference();
  return ArmBench_RouteReady();
}
static PortResult StartLeg(void) {
  if (!DevicesIdle() || !CanTravel() || !RouteScene_AllowLeg(station,destination)) return PORT_ERROR;
  uint8_t batch=(uint8_t)((current_request.op==GO_QR || current_request.op==GO_HOME)?0U:current_request.batch+1U);
  if (!MotorBench_StartLegFrom(station,destination,station_offset,station_forward,batch)) {
    App_Print("ROUTE2 departure path unavailable.\r\n");
    return PORT_ERROR;
  }
  if (!AtDeparture()) App_Log("ROUTE2 departure right=%d forward=%d mm.\r\n",
    (int)station_offset,(int)station_forward);
  phase=DRIVE;
  return PORT_WAIT;
}
static PortResult BeginLeg(const MissionRequest *r,RouteStation to) {
  uint8_t carrying=r->op==GO_ROUGH || r->op==GO_TEMP;
  if (!DevicesIdle() || !CanTravel() ||
      !(carrying?TrayFull(r->batch):TrayEmpty()) ||
      !RouteScene_AllowLeg(station,to)) return PORT_ERROR;
  destination=to;
  if (AtDeparture()) return StartLeg();
  phase=BASE_ACK;
  return PORT_WAIT;
}

static int16_t RingOffset(const MissionRequest *r) {
  /* Ring 3, 2, 1 in ascending map X at D and ascending map Y at E. */
  return (int16_t)(((int)2-r->ring)*COARSE_PITCH_MM);
}
static uint8_t PrepareInParallel(const MissionRequest *r) {
  return coarse_pick_parallel && (coarse_pick_shift || Loading(r) || VisualItem(r));
}
static PortResult BeginItem(const MissionRequest *r) {
  int16_t offset=0;
  uint8_t loading=Loading(r);
  uint8_t first=r->op==LOAD_RAW && r->batch==0U && r->index==0U;
  Item slot;
  if (!DevicesIdle() || (!first && !ArmBench_RouteReady()) || r->index>2U || !r->color) return PORT_ERROR;
  if (station!=(r->op==LOAD_RAW?ROUTE_RAW:r->op==PLACE_TEMP?ROUTE_TEMP:ROUTE_ROUGH)) return PORT_ERROR;
  slot=tray[r->index];
  if (loading?slot.color!=0U:!SameItem(slot,r)) return PORT_ERROR;
  if (station!=ROUTE_RAW) {
    if (r->ring<1U || r->ring>3U) return PORT_ERROR;
    if (r->op==PLACE_ROUGH && rough[r->ring-1U].color) return PORT_ERROR;
    if (r->op==RELOAD_ROUGH &&
        (!SameItem(rough[r->ring-1U],r) ||
         (r->index==0U && (!rough[0].color || !rough[1].color || !rough[2].color)))) return PORT_ERROR;
    if (r->op==PLACE_TEMP) {
      Item base=temp[r->ring-1U];
      if (r->stack?(base.color!=r->color || base.batch!=0U):base.color!=0U) return PORT_ERROR;
    }
    offset=RingOffset(r);
  }
  int16_t shift=(int16_t)(offset-station_offset);
  coarse_pick_shift=coarse_pick_parallel && !trial && station!=ROUTE_RAW?shift:0;
  if (shift && !coarse_pick_shift && !MotorBench_Shift(shift)) return PORT_ERROR;
  station_offset=offset;
  uint8_t reuse=(uint8_t)(r->op==LOAD_RAW && vision && raw_vision &&
    raw_alignment.valid && raw_alignment.batch==r->batch &&
    raw_alignment.next_index==r->index);
  if (!reuse) memset(&raw_alignment,0,sizeof(raw_alignment));
  rail_offset=0; raw_reapplied=0U; adjustments=rail_step=lift_restored_rail=0U;
  memset(&correction,0,sizeof(correction));
  App_Print("@r2align none\r\n");
  raw_left_mm=reuse?raw_alignment.left:0;
  joint_pickup=1U;
  forward_net=reuse?raw_alignment.forward_net:0;
  forward_budget=0U; /* compatibility field: fore/aft cumulative travel is unlimited */
  forward_used=reuse?raw_alignment.forward_used:0U;
  pickup_budget=0U; /* compatibility field: lateral travel is unlimited */
  pickup_travel=0U;
  pickup_aligned=0U;
  work_index=ready_confirmed=0U;
  current_step=WORK_NONE;
  if (first && !ArmBench_CheckRouteStart()) return PORT_ERROR;
  phase=first?FIRST_ITEM_CHECK:PrepareInParallel(r)?COARSE_PICK_CHECK:ALIGN;
  return PORT_WAIT;
}
static PortResult Begin(const MissionRequest *r) {
  current_operation=operation_names[r->op];
  current_request=*r;
  if (r->home!=route_id-1U) return PORT_ERROR;
  switch(r->op) {
    case GO_QR: return BeginLeg(r,ROUTE_SCAN);
    case READ_QR: phase=QR; return PORT_WAIT;
    case GO_RAW: return BeginLeg(r,ROUTE_RAW);
    case GO_ROUGH: return BeginLeg(r,ROUTE_ROUGH);
    case GO_TEMP: return BeginLeg(r,ROUTE_TEMP);
    case GO_HOME: return BeginLeg(r,r->home==2U?ROUTE_HOME2:ROUTE_HOME);
    default: return BeginItem(r);
  }
}
static PortResult Work(const MissionRequest *r) {
  RouteWorkStep action;
  if (!Settled()) return PORT_WAIT;
  /* Raw pickup waits with the claw open facing the turntable. Vision
   * transfers ask the operator before moving into the observation pose. */
  uint8_t visual=VisualItem(r),loading=Loading(r);
  TransferStep step=RouteLibrary_Transfer(station,loading,
      r->stack?RouteLibrary_StackDepth():0U,work_index,&action);
  TransferStep ready_step=loading?(visual?FACE_STATION:LOWER_PICK):LOWER_PICK;
  if (step==WORK_NONE) return PORT_ERROR;
  if (trial==PICKUP_TRIAL && step==LOWER_PICK && !pickup_aligned) {
    phase=PICKUP_OBSERVE;
    return PORT_WAIT;
  }
  if (!ready_confirmed && step==ready_step) {
    PortResult result=Confirm(r,"ready");
    if (result!=PORT_DONE) return result;
    ready_confirmed=1U;
    if (visual) {
      phase=OBSERVE_TURN;
      return PORT_WAIT;
    }
  }
  if (r->op==LOAD_RAW && step==LOWER_PICK && !pickup_aligned &&
      (single_test || (!trial && vision && raw_vision))) {
    if (!raw_reapplied) {
      raw_reapplied=1U;
      if (!trial && raw_alignment.valid && raw_alignment.rail) {
        if (!MoveVisionRail(0,raw_alignment.rail)) return PORT_ERROR;
        rail_offset=raw_alignment.rail;
        App_Log("ROUTE2 RAW reuse M7=%d mm; fresh colour observation required.\r\n",(int)rail_offset);
        return PORT_WAIT;
      }
    }
    if (!QrBridge_RequestRaw(r->color,(int16_t)(forward_net-rail_offset),raw_left_mm,
                             adjustments!=0U || forward_net || rail_offset || raw_left_mm)) return PORT_ERROR;
    phase=WAIT_RAW;
    return PORT_WAIT;
  }
  if (step==FACE_TRAY && lift_restored_rail) {
    /* The coordinated lift already restored M7 and waited for both axes. */
    rail_step=1U; lift_restored_rail=0U;
  }
  if (loading && step==FACE_TRAY && rail_offset && !rail_step) {
    /* Lift clear before restoring M7, then turn back to the tray. */
    if (!MoveVisionRail(rail_offset,0)) return PORT_ERROR;
    rail_step=1U;
    current_step=RAIL_RESTORE;
    StartSettling();
    return PORT_WAIT;
  }
  if (visual && !loading && (step==LOWER_PLACE || step==FACE_TRAY) && !rail_step) {
    /* M5 faces the target at step 4 and remains there until step 7. */
    if (rail_offset && !MoveVisionRail(step==LOWER_PLACE?0:rail_offset,
                                      step==LOWER_PLACE?rail_offset:0)) return PORT_ERROR;
    rail_step=1U;
    if (rail_offset) current_step=step==LOWER_PLACE?RAIL_APPLY:RAIL_RESTORE;
    /* LOWER_PLACE also follows an actual M5 turn: retain that original
     * buffer even with no rail move. Only the zero-offset restore is idle. */
    if (rail_offset || step==LOWER_PLACE) StartSettling();
    /* Reuse the empty-claw alignment; do not observe an occluded target
     * while carrying material. The saved M7 correction is applied above. */
    return PORT_WAIT;
  }
  if (step==WORK_COMPLETE) {
    if (!ArmBench_CheckRouteStart()) return PORT_ERROR;
    phase=RETURN_CHECK;
    return PORT_WAIT;
  }
  if (action.claw && !CommandClaw(action.claw==2U)) return PORT_ERROR;
  if (rail_offset && action.axis==1U && !action.negative &&
             action.amount>ARM_RESTORE_CLEARANCE_UM &&
             ((loading && step==LIFT_PICK) || (visual && !loading && step==LIFT_PLACE))) {
    if (!ArmBench_LiftRestore(action.amount,action.rpm,rail_offset,RelativeVisionRail())) return PORT_ERROR;
    lift_restored_rail=1U;
    StartSettling();
  } else if (action.axis!=255U && !ArmBench_RouteAction(action.axis,action.negative,action.amount,action.rpm)) return PORT_ERROR;
  current_step=step;
  ++work_index;
  rail_step=0U;
  return PORT_WAIT;
}

static uint8_t ObserveTurn(uint8_t back) {
  RouteWorkStep turn;
  TransferStep wanted=back?FACE_TRAY:FACE_STATION;
  for (uint8_t i=0U;;++i) {
    TransferStep step=RouteLibrary_Transfer(station,station==ROUTE_RAW,0U,i,&turn);
    if (step==WORK_NONE || step==WORK_COMPLETE) return 0U;
    if (step==wanted)
      return turn.axis==0U && ArmBench_RouteAction(turn.axis,turn.negative,turn.amount,turn.rpm);
  }
}

static void ReportCorrection(void) {
  static const char *const modes[]={"coarse","parallel","shift","rail"};
  static const char *const states[]={"none","preparing","moving","settling","done","stopped"};
  if(!correction.round) return;
  App_Log("@r2align %u %s %s %d %d %d %u %u %lu\r\n",
    correction.round,modes[correction.mode],states[correction.state],
    (int)correction.side,(int)correction.fore,(int)correction.rail,
    correction.rpm,correction.pending,(unsigned long)(correction.state>=4U?correction.elapsed:HAL_GetTick()-correction.started));
}

/* One stopped observation plans the complete group. Fore/aft finishes before
 * lateral movement starts. The lateral leg may still overlap M7. */
static uint8_t StartFineCorrection(int16_t right,int16_t next) {
  int16_t delta=(int16_t)(next-rail_offset);
  correction.mode=right&&delta?1U:right?2U:3U;
  correction.side=right; correction.fore=0; correction.rail=delta;
  correction.rpm=(uint8_t)(right?MotorBench_TrimSpeed(right):0U);
  correction.state=correction.mode==1U?1U:2U;
  correction.pending=(uint8_t)((right?1U:0U)|(delta?2U:0U));
  if (correction.mode==1U) { MotorBench_HoldTrim(1U); ArmBench_HoldVision(1U); }
  if (right) {
    if (!RouteScene_IsClear() || !MotorBench_TrimShift(right)) return 0U;
    pickup_travel+=(uint32_t)(right<0?-right:right);
    if (current_request.op==LOAD_RAW) raw_left_mm=(int16_t)(raw_left_mm-right);
    App_Log("@r2choice shift %d\r\n",(int)right);
  }
  if (delta) {
    if (!MoveVisionRail(rail_offset,next)) return 0U;
    rail_offset=next;
    App_Log("@r2choice rail %d\r\n",(int)rail_offset);
  }
  if (correction.mode==1U) App_Print("@r2choice parallel\r\n");
  return 1U;
}
/* Keep the80mm per-command bound. A frozen plan and its later return may
 * contain multiple sequential commands; cumulative travel is telemetry only. */
static uint8_t StartForeCorrection(void) {
  int16_t segment=correction.remaining_fore;
  if(segment>(int16_t)CHASSIS_VISION_FORWARD_MAX_MM) segment=CHASSIS_VISION_FORWARD_MAX_MM;
  if(segment<-(int16_t)CHASSIS_VISION_FORWARD_MAX_MM) segment=-(int16_t)CHASSIS_VISION_FORWARD_MAX_MM;
  if(!RouteScene_IsClear() || !MotorBench_TrimTravel(segment)) return 0U;
  correction.remaining_fore=(int16_t)(correction.remaining_fore-segment);
  correction.mode=0U; correction.side=correction.rail=0;
  correction.fore=segment;
  correction.rpm=(uint8_t)MotorBench_TrimSpeed(segment);
  correction.state=2U; correction.pending=1U;
  forward_used+=(uint32_t)(segment<0?-segment:segment);
  forward_net=(int16_t)(forward_net+segment);
  App_Log("@r2choice foreaft %d\r\n",(int)segment);
  return 1U;
}
static PortResult CorrectJointPickup(int32_t forward_um,int32_t left_um,int32_t tolerance) {
  int32_t right=(left_um < -LEFT_TOLERANCE_UM || left_um > LEFT_TOLERANCE_UM)?-left_um/1000:0;
  int32_t next=rail_offset-((forward_um < -tolerance || forward_um > tolerance)?forward_um/1000:0);
  int32_t rail_limit=trial?ARM_PICKUP_RAIL_LIMIT_MM:rail_budget;
  int32_t longitudinal=0;
  if(adjustments>=ALIGN_MAX_STEPS) {
    App_Print("PICKUP TEST alignment did not converge.\r\n"); return PORT_ERROR;
  }
  if(next < -rail_limit || next > rail_limit) {
    int32_t goal=rail_limit<PICKUP_RAIL_TARGET_MM?rail_limit:PICKUP_RAIL_TARGET_MM;
    if(next<0) goal=-goal;
    longitudinal=goal-next;
    next+=longitudinal;
  }
  if((longitudinal || right) && !RouteScene_IsClear()) {
    App_Print("PICKUP TEST chassis correction blocked: scene not clear.\r\n"); return PORT_ERROR;
  }
  /* A3: operator-requested removal of the formal visual work-zone bound.
   * Segment size, rail range, scene, feedback and stop checks remain. */
  correction.round=++adjustments;
  correction.started=HAL_GetTick();
  correction.queued=(uint8_t)(longitudinal && (right || next!=rail_offset));
  correction.planned_side=(int16_t)right; correction.planned_rail=(int16_t)next;
  App_Log("ROUTE2 PLAN %u: fore=%ld right=%ld M7-target=%ld mm; fore/aft then lateral+M7; observe after all.\r\n",
    correction.round,(long)longitudinal,(long)right,(long)next);
  correction.remaining_fore=(int16_t)longitudinal;
  if(longitudinal) {
    if(!StartForeCorrection()) return PORT_ERROR;
  } else if (!StartFineCorrection((int16_t)right,(int16_t)next)) return PORT_ERROR;
  phase=CORRECTION_WAIT;
  ReportCorrection();
  return PORT_WAIT;
}

static PortResult WaitCorrection(void) {
  if(MotorBench_HasFault() || ArmBench_HasFault() || Servo_HasFault()) return PORT_ERROR;
  if(correction.state==1U) {
    uint8_t wait=(uint8_t)((MotorBench_TrimPrepared()?0U:1U)|(ArmBench_VisionPrepared()?0U:2U));
    if(wait) return PORT_WAIT;
    MotorBench_HoldTrim(0U); ArmBench_HoldVision(0U);
    correction.state=2U; ReportCorrection();
    return PORT_WAIT;
  }
  uint8_t wait=(uint8_t)((MotorBench_IsBusy()?1U:0U)|(ArmBench_IsBusy()?2U:0U));
  if(wait!=correction.pending) { correction.pending=wait; ReportCorrection(); }
  if(!DevicesIdle()) return PORT_WAIT;
  if(correction.remaining_fore) {
    if(!StartForeCorrection()) return PORT_ERROR;
    ReportCorrection();
    return PORT_WAIT;
  }
  if(correction.queued) {
    correction.queued=0U;
    if(!StartFineCorrection(correction.planned_side,correction.planned_rail)) return PORT_ERROR;
    ReportCorrection();
    return PORT_WAIT;
  }
  correction.elapsed=HAL_GetTick()-correction.started;
  correction.state=4U; ReportCorrection();
  phase=current_request.op==LOAD_RAW?WORK:trial?PICKUP_OBSERVE:OBSERVE;
  return PORT_WAIT;
}

static PortResult AlignSingle(void) {
  int32_t forward,left;
  int result=QrBridge_ReadRing(&forward,&left);
  if (!result) return PORT_WAIT;
  if (result<0) {
    App_Print("PICKUP TEST vision request canceled.\r\n");
    return PORT_ERROR;
  }
  App_Log("ROUTE2 %s %u fwd=%ld left=%ld um\r\n",
    trial==PICKUP_TRIAL?"pickup":trial==STACK_TRIAL?"top":"ring",
    (unsigned)(trial==PICKUP_TRIAL?1U:current_request.ring),(long)forward,(long)left);
  if (forward>=-FORWARD_TOLERANCE_UM && forward<=FORWARD_TOLERANCE_UM &&
      left>=-LEFT_TOLERANCE_UM && left<=LEFT_TOLERANCE_UM) {
    if (trial==PICKUP_TRIAL) {
      pickup_aligned=1U;
      phase=WORK;
      return Work(&current_request);
    }
    if (rail_offset && !MoveVisionRail(rail_offset,0)) return PORT_ERROR;
    phase=RESTORE_TURN;
    App_Print("@r2choice aligned\r\n");
    return PORT_WAIT;
  }
  return CorrectJointPickup(forward,left,FORWARD_TOLERANCE_UM);
}

static PortResult AlignRaw(const MissionRequest *r) {
  int32_t forward,left;
  int result=QrBridge_ReadRing(&forward,&left);
  if (!result) return PORT_WAIT;
  if (result<0) {
    App_Print("ROUTE2 raw vision request canceled.\r\n");
    return PORT_ERROR;
  }
  App_Log("ROUTE2 raw %u fwd=%ld left=%ld um\r\n",(unsigned)r->color,(long)forward,(long)left);
  if (forward>=-RAW_FORWARD_TOLERANCE_UM && forward<=RAW_FORWARD_TOLERANCE_UM &&
      left>=-LEFT_TOLERANCE_UM && left<=LEFT_TOLERANCE_UM) {
    pickup_aligned=1U;
    phase=WORK;
    return Work(r);
  }
  return CorrectJointPickup(forward,left,RAW_FORWARD_TOLERANCE_UM);
}

static PortResult AlignRing(const MissionRequest *r) {
  if (trial>=RING_TRIAL) return AlignSingle();
  int32_t forward,left;
  int result=QrBridge_ReadRing(&forward,&left);
  if (!result) return PORT_WAIT;
  if (result<0) { App_Print("ROUTE2 vision request canceled.\r\n"); return PORT_ERROR; }
  App_Log("ROUTE2 %s %u fwd=%ld left=%ld um\r\n",TopTarget(r)?"top":"ring",
          r->ring,(long)forward,(long)left);
  if (left>=-LEFT_TOLERANCE_UM && left<=LEFT_TOLERANCE_UM &&
      forward>=-FORWARD_TOLERANCE_UM && forward<=FORWARD_TOLERANCE_UM) {
    /* Treat the observed ring as the mapped reference. The arm faces rear:
     * positive M7 extension puts the chassis forward of the nominal pose. */
    station_offset=RingOffset(r);
    station_forward=rail_offset;
    if (Loading(r)) {
      /* Already facing the material. Open, descend and pick from this pose. */
      do { ++work_index; } while (RouteLibrary_Transfer(station,1U,0U,work_index,NULL)==FACE_STATION);
      phase=WORK;
      App_Print("@r2choice pickup\r\n");
      return PORT_WAIT;
    }
    if (rail_offset && !MoveVisionRail(rail_offset,0)) return PORT_ERROR;
    phase=RESTORE_TURN;
    App_Print("@r2choice aligned\r\n");
    return PORT_WAIT;
  }
  return CorrectJointPickup(forward,left,FORWARD_TOLERANCE_UM);
}

static void CommitItem(const MissionRequest *r) {
  Item item={r->batch,r->color};
  if (Loading(r)) tray[r->index]=item;
  else tray[r->index]=(Item){0};
  if (r->op==PLACE_ROUGH) rough[r->ring-1U]=item;
  if (r->op==RELOAD_ROUGH) rough[r->ring-1U]=(Item){0};
  if (r->op==PLACE_TEMP) temp[r->ring-1U]=item;
}
static PortResult Arrive(void) {
  station=destination;
  station_offset=station_forward=0;
  if (station!=ROUTE_HOME && station!=ROUTE_HOME2) return PORT_DONE;
  phase=HOME_ACK;
  return PORT_WAIT;
}

static PortResult Poll(const MissionRequest *r) {
  PortResult result;
  char code[16];
  switch(phase) {
    case QR:
      if (!QrBridge_GetRouteCode(code)) return PORT_WAIT;
      if (!Mission_AcceptCode(code)) return PORT_ERROR;
      QrBridge_LockCode();
      return PORT_DONE;
    case BASE_ACK:
      result=Confirm(r,"base");
      return result==PORT_DONE?StartLeg():result;
    case DRIVE:
      if (!DevicesIdle()) return PORT_WAIT;
      if (!MotorBench_LegCompleted()) return PORT_ERROR;
      Heading_ObserveArrival(destination,(uint8_t)((r->op==GO_QR || r->op==GO_HOME)?0U:r->batch+1U));
      return Arrive();
    case HOME_ACK: return Confirm(r,"home");
    case TRIAL_ACK:
      result=Confirm(r,"ready");
      if (result!=PORT_DONE) return result;
      ready_confirmed=1U;
      phase=ALIGN;
      return PORT_WAIT;
    case FIRST_ITEM_CHECK:
      if (!DevicesIdle()) return PORT_WAIT;
      if (!ArmBench_RouteReady()) return PORT_ERROR;
      phase=PrepareInParallel(r)?COARSE_PICK_CHECK:ALIGN;
      return PORT_WAIT;
    case ALIGN:
      if (!DevicesIdle()) return PORT_WAIT;
      if (!Servo_Tray(r->index+1U)) return PORT_ERROR;
      if (!Servo_OutputSettled(1U,SERVO_SETTLE_MS)) StartSettling();
      phase=TRAY;
      return PORT_WAIT;
    case TRAY:
      if (!Settled()) return PORT_WAIT;
      if (trial && !CommandClaw(0U)) return PORT_ERROR;
      phase=trial>=RING_TRIAL?OBSERVE_TURN:WORK;
      return PORT_WAIT;
    case COARSE_PICK_CHECK: {
      if (!DevicesIdle()) return PORT_WAIT;
      if (VisualItem(r) && !ready_confirmed) {
        result=Confirm(r,"ready");
        if (result!=PORT_DONE) return result;
        ready_confirmed=1U;
      }
      /* Blind placement picks from the tray first and keeps M5 in place. */
      uint8_t turn=(uint8_t)(Loading(r) || VisualItem(r));
      if (coarse_pick_shift) {
        MotorBench_HoldTrim(1U);
        if (!MotorBench_Shift(coarse_pick_shift)) return PORT_ERROR;
      }
      if (turn) {
        ArmBench_HoldVision(1U);
        if (!ObserveTurn(0U)) return PORT_ERROR;
      }
      phase=COARSE_PICK_STAGE;
      return PORT_WAIT;
    }
    case COARSE_PICK_STAGE:
      if ((coarse_pick_shift && !MotorBench_TrimPrepared()) ||
          ((Loading(r) || VisualItem(r)) && !ArmBench_VisionPrepared())) return PORT_WAIT;
      if (!Servo_Tray(r->index+1U)) return PORT_ERROR;
      MotorBench_HoldTrim(0U);
      ArmBench_HoldVision(0U);
      phase=COARSE_PICK_MOVE;
      return PORT_WAIT;
    case COARSE_PICK_MOVE:
      if (!DevicesIdle() || !Servo_OutputSettled(1U,SERVO_SETTLE_MS)) return PORT_WAIT;
      if (VisualItem(r)) phase=OBSERVE;
      else {
        if (Loading(r)) {
          work_index=1U; /* The parallel turn already executed FACE_STATION. */
          current_step=FACE_STATION;
        }
        phase=WORK;
      }
      return PORT_WAIT;
    case WORK: return Work(r);
    case PICKUP_OBSERVE:
      if (!Settled()) return PORT_WAIT;
      if (!(trial==RING_TRIAL?QrBridge_RequestRing(r->ring):
            trial==STACK_TRIAL && r->color?QrBridge_RequestTopColor(r->ring,r->color):
            QrBridge_RequestTop(trial==PICKUP_TRIAL?1U:r->ring))) return PORT_ERROR;
      phase=PICKUP_RESULT;
      return PORT_WAIT;
    case PICKUP_RESULT: return AlignSingle();
    case CORRECTION_WAIT: return WaitCorrection();
    case OBSERVE_TURN:
      if (!Settled()) return PORT_WAIT;
      if (!ArmBench_RouteReady() || !ObserveTurn(0U)) return PORT_ERROR;
      phase=OBSERVE;
      return PORT_WAIT;
    case OBSERVE:
      if (!Settled()) return PORT_WAIT;
      if (!(TopTarget(r)?(trial && !r->color?QrBridge_RequestTop(r->ring):
            QrBridge_RequestTopColor(r->ring,r->color)):QrBridge_RequestRing(r->ring))) return PORT_ERROR;
      phase=WAIT_RING;
      return PORT_WAIT;
    case WAIT_RING: return AlignRing(r);
    case WAIT_RAW: return AlignRaw(r);
    case RESTORE_TURN:
      if (!DevicesIdle()) return PORT_WAIT;
      if (!ObserveTurn(1U)) return PORT_ERROR;
      StartSettling(); phase=WORK;
      return PORT_WAIT;
    case RETURN_CHECK:
      if (!DevicesIdle()) return PORT_WAIT;
      if (!ArmBench_RouteReady()) return PORT_ERROR;
      if (!trial && r->op==LOAD_RAW && vision && raw_vision && r->index<2U) {
        raw_alignment.valid=1U; raw_alignment.batch=r->batch;
        raw_alignment.next_index=(uint8_t)(r->index+1U);
        raw_alignment.forward_used=forward_used; raw_alignment.forward_net=forward_net;
        raw_alignment.left=raw_left_mm; raw_alignment.rail=rail_offset;
        App_Log("ROUTE2 RAW retain through item %u: fore=%d left=%d M7=%d mm.\r\n",
          (unsigned)r->index+1U,(int)forward_net,(int)raw_left_mm,(int)rail_offset);
        phase=ITEM_ACK;
        return PORT_WAIT;
      }
      if (!trial) {
        if (r->op==LOAD_RAW) {
          if (pickup_aligned) {
            station_offset=0;
            station_forward=rail_offset;
          }
          memset(&raw_alignment,0,sizeof(raw_alignment));
        }
        phase=ITEM_ACK;
        return PORT_WAIT;
      }
      if (r->op==LOAD_RAW && raw_left_mm) {
        if (!RouteScene_IsClear() || !MotorBench_TrimShift(raw_left_mm)) return PORT_ERROR;
        raw_left_mm=0;
        return PORT_WAIT;
      }
      if (joint_pickup && forward_net) {
        int16_t segment=(int16_t)-forward_net;
        if(segment>(int16_t)CHASSIS_VISION_FORWARD_MAX_MM) segment=CHASSIS_VISION_FORWARD_MAX_MM;
        if(segment<-(int16_t)CHASSIS_VISION_FORWARD_MAX_MM) segment=-(int16_t)CHASSIS_VISION_FORWARD_MAX_MM;
        if (!RouteScene_IsClear() || !MotorBench_TrimTravel(segment)) return PORT_ERROR;
        forward_net=(int16_t)(forward_net+segment);
        return PORT_WAIT;
      }
      if (single_test) return PORT_DONE;
      phase=ITEM_ACK;
      return PORT_WAIT;
    case ITEM_ACK:
      result=Confirm(r,"done");
      if (result==PORT_DONE && !trial) CommitItem(r);
      return result;
  }
  return PORT_ERROR;
}

void Route2_Init(void) {
  active=pending=awaiting=answer=settling=trial=0U;
  route_id=2U;
  single_test=0U; single_kind="none";
  vision=raw_vision=0U;
  coarse_pick_parallel=1U;
  coarse_pick_shift=0;
  raw_trial_extended=0U;
  lift_restored_rail=claw_settling=raw_reapplied=0U;
  memset(&raw_alignment,0,sizeof(raw_alignment));
  memset(&correction,0,sizeof(correction));
  rough_budget=temp_budget=raw_shift_budget=0U;
  rail_budget=ARM_PICKUP_RAIL_LIMIT_MM;
  joint_pickup=forward_budget=forward_used=0U;
  forward_net=0;
  confirmation_seq=0U;
  current_operation="idle";
  last_decision=0U;
}
void Route2_Cancel(void) {
  if(correction.state && correction.state<4U) {
    correction.elapsed=HAL_GetTick()-correction.started; correction.state=5U; ReportCorrection();
  }
  MotorBench_HoldTrim(0U); ArmBench_HoldVision(0U);
  lift_restored_rail=claw_settling=raw_reapplied=0U;
  correction.queued=0U; correction.remaining_fore=0;
  coarse_pick_shift=0;
  memset(&raw_alignment,0,sizeof(raw_alignment));
  pending=active=awaiting=answer=trial=single_test=0U; QrBridge_CancelRing();
}
uint8_t Route2_IsPending(void) { return pending; }
uint8_t Route2_IsActive(void) { return active; }
uint8_t Route2_IsWaitingForVision(void) {
  return (uint8_t)(active && (phase==QR || phase==WAIT_RING ||
                            phase==WAIT_RAW || phase==PICKUP_RESULT));
}
void Route2_RequestStart(uint8_t id) {
  if ((id!=2U && id!=3U) || Mission_GetState()!=MISSION_IDLE || !RouteScene_IsClear() ||
      !RouteLibrary_Route2Ready() || !ArmBench_IsArmed() || !Servo_ClawReady() || !Servo_OutputUs(1U) ||
      !RouteLibrary_StackDepth() || !ArmBench_HasReference()) {
    App_Print("ROUTE2 BLOCKED: check idle, scene, route parameters and arm/servo references.\r\n");
    return;
  }
  if (!Mission_SetHome(id-1U)) return;
  single_kind="none";
  route_id=id;
  pending=1U;
}
static void RequestTrial(const char *name,uint8_t slot) {
  MissionOp operation;
  uint8_t stack=0U;
  RouteStation target;
  if (!strcmp(name,"raw_load")) { operation=LOAD_RAW; target=ROUTE_RAW; }
  else if (!strcmp(name,"rough_place")) { operation=PLACE_ROUGH; target=ROUTE_ROUGH; }
  else if (!strcmp(name,"rough_pick") || !strcmp(name,"vision_pick")) { operation=RELOAD_ROUGH; target=ROUTE_ROUGH; }
  else if (!strcmp(name,"temp_place")) { operation=PLACE_TEMP; target=ROUTE_TEMP; }
  else if (!strcmp(name,"temp_stack")) { operation=PLACE_TEMP; target=ROUTE_TEMP; stack=1U; }
  else if (!strcmp(name,"vision_ring")) { operation=PLACE_ROUGH; target=ROUTE_ROUGH; }
  else if (!strcmp(name,"vision_stack")) { operation=PLACE_TEMP; target=ROUTE_TEMP; stack=1U; }
  else { App_Print("ROUTE2 BLOCKED: unknown arm trial.\r\n"); return; }
  if (Mission_GetState()!=MISSION_IDLE || !ArmBench_IsArmed() ||
      !Servo_ClawReady() || !Servo_OutputUs(1U) || (stack && !RouteLibrary_StackDepth()) ||
      !ArmBench_CheckRouteStart()) {
    App_Print("ROUTE2 BLOCKED: arm trial needs idle mission, arm and servo references.\r\n");
    return;
  }
  raw_trial_extended=0U;
  current_request=(MissionRequest){0};
  current_request.op=operation;
  current_request.index=slot-1U;
  current_request.batch=stack;
  current_request.stack=stack;
  current_operation=operation_names[operation];
  station=target;
  route_id=2U;
  trial=!strcmp(name,"vision_pick")?PICKUP_TRIAL:1U;
  if (!strcmp(name,"vision_ring")) trial=RING_TRIAL;
  if (!strcmp(name,"vision_stack")) trial=STACK_TRIAL;
  if (trial>=PICKUP_TRIAL) current_operation=name;
  joint_pickup=forward_budget=forward_used=0U;
  forward_net=0;
  single_test=0U; single_kind="none";
  pending=1U;
}
void Route2_Poll(void) {
  static const MissionPorts ports={Ready,Begin,Poll,Route2_Cancel};
  if (trial) {
    if (pending) {
      if (!DevicesIdle()) return;
      pending=0U;
      if (!ArmBench_RouteReady() || !ArmBench_IsArmed()) {
        Route2_Cancel();
        App_Print("ROUTE2 BLOCKED: arm trial reference check failed.\r\n");
        return;
      }
      active=1U;
      trial_started=trial_accounted_at=HAL_GetTick();
      awaiting=answer=settling=work_index=ready_confirmed=rail_step=lift_restored_rail=0U;
      rail_offset=raw_left_mm=0;
      memset(&correction,0,sizeof(correction));
      if (RelativeVisionRail()) ArmBench_ResetPickupRail();
      pickup_travel=pickup_aligned=adjustments=0U;
      current_step=WORK_NONE;
      ready_confirmed=single_test;
      phase=single_test?ALIGN:TRIAL_ACK;
      App_Print("ROUTE2 ARM TRIAL START\r\n");
      return;
    }
    uint32_t now=HAL_GetTick();
    if (Route2_IsWaitingForVision()) trial_started+=now-trial_accounted_at;
    trial_accounted_at=now;
    uint32_t trial_limit=raw_trial_extended && current_request.op==LOAD_RAW?JOINT_RAW_TRIAL_LIMIT_MS:REQUEST_LIMIT_MS;
    if (now-trial_started>=trial_limit) {
      Competition_Stop("arm trial timeout",1U);
      return;
    }
    PortResult result=(trial==PICKUP_TRIAL && ((!single_test && !RouteScene_IsClear()) || MotorBench_HasFault() ||
       ArmBench_HasFault() || Servo_HasFault()))?PORT_ERROR:Poll(&current_request);
    if (result==PORT_ERROR) Competition_Stop("arm trial failed",1U);
    if (result==PORT_DONE) {
      Route2_Cancel();
      App_Print("ROUTE2 ARM TRIAL DONE\r\n");
    }
    return;
  }
  if (pending && DevicesIdle()) {
    pending=0U;
    if (!ArmBench_HasReference() || !RouteScene_IsClear() || !Mission_RegisterPorts(&ports)) {
      App_Print("ROUTE2 BLOCKED: readiness check failed.\r\n"); return;
    }
    Heading_StartRun(route_id);
    memset(tray,0,sizeof(tray)); memset(rough,0,sizeof(rough)); memset(temp,0,sizeof(temp));
    station=route_id==3U?ROUTE_START2:ROUTE_START; station_offset=station_forward=0;
    active=1U; awaiting=answer=settling=0U;
    current_operation="go_qr";
    memset(&current_request,0,sizeof(current_request));
    phase=DRIVE;
    if (!Mission_StartCommissioning(COMMISSIONING_LIMIT_MS,REQUEST_LIMIT_MS)) {
      Heading_EndRun(); Route2_Cancel(); return;
    }
    App_Print("ROUTE2 COMMISSIONING START\r\n");
    App_Log("@r2mode %u\r\n",route_id);
    App_Log("ROUTE%u START: home %u; full transfers.\r\n",route_id,route_id-1U);
  }
  if (active && Mission_GetState()==MISSION_DONE) {
    Heading_EndRun();
    Route2_Cancel();
    Mission_ShowStatus();
  }
}
void Route2_Report(void) {
  MissionSnapshot snapshot;
  Mission_GetSnapshot(&snapshot);
  ReportCorrection();
  App_Log("@r2mode %u\r\n",route_id);
  App_Log("@r2trial %u\r\n",trial!=0U);
  App_Log("@r2single %s %u %u %u %lu %u %u %lu 1 1 1\r\n",single_kind,
    (unsigned)current_request.index+1U,(unsigned)current_request.ring,pickup_budget,(unsigned long)pickup_travel,
    (unsigned)((!strcmp(single_kind,"raw") || !strcmp(single_kind,"stack"))?current_request.color:0U),
    (unsigned)forward_budget,(unsigned long)forward_used);
  App_Log("@r2state %u %u %u %u %s %lu %u %u %u %u %u %lu %u %u %s %u\r\n",
    active,pending,(unsigned)snapshot.state,snapshot.home,active?current_operation:"idle",
    (unsigned long)RouteLibrary_StackDepth(),RouteScene_IsClear(),vision,rough_budget,temp_budget,rail_budget,
    (unsigned long)(awaiting && !answer?confirmation_seq:0U),snapshot.grabs,snapshot.places,
    snapshot.task_code[0]?snapshot.task_code:"unset",
    (unsigned)(RouteLibrary_Route2Ready() | (Servo_ClawReady()<<1) | 28U));
}
void Route2_ReportDecision(uint8_t force) {
  static const char *const phases[]={"qr","base_ack","drive","home_ack","align","tray",
    "work","return_check","item_ack","observe_turn","observe","wait_ring",
    "restore_turn","trial_ack","wait_raw","first_item_check",
    "pickup_observe","pickup_result","correction_wait",
    "coarse_pick_check","coarse_pick_stage","coarse_pick_move"};
  const MissionRequest *r=&current_request;
  uint32_t key=active?3U+r->op*65536U+r->batch*32768U+r->index*8192U+phase*256U+work_index*16U+(phase==WORK?current_step:0U)
                     :pending?2U:1U;
  if (!force && (key==last_decision || (!last_decision && key==1U))) return;
  last_decision=key;
  if (pending) App_Print("@r2decision prepare\r\n");
  else if (!active) App_Print("@r2decision idle\r\n");
  else App_Log("@r2decision %s %s %u %u %u %u %u %u %s\r\n",
    current_operation,phases[phase],(unsigned)r->batch+1U,(unsigned)r->index+1U,
    (unsigned)r->color,(unsigned)(r->op==LOAD_RAW?0U:r->ring),r->stack?2U:1U,
    phase==WORK?(unsigned)work_index:0U,
    transfer_names[phase==WORK?current_step:WORK_NONE]);
}
void Route2_Command(const char *command,uint8_t allow_config) {
  char line[64],*op,*arg,*result;
  uint32_t value;
  if (!strcmp(command,"pickparallel on") || !strcmp(command,"pickparallel off")) {
    if (!allow_config) { App_Print("ROUTE2 parallel pickup blocked: busy/fault.\r\n"); return; }
    coarse_pick_parallel=(uint8_t)!strcmp(command,"pickparallel on");
    App_Log("@r2pickparallel %u\r\n",coarse_pick_parallel);
    return;
  }
  if (!strcmp(command,"status")) {
    uint32_t stack_depth=RouteLibrary_StackDepth();
    App_Log("@r2pickparallel %u\r\n",coarse_pick_parallel);
    App_Print("ROUTE2 ACK policy: raw pickup ready/done only; route3 and trials unchanged.\r\n");
    Route2_Report();
    RouteLibrary_ReportNavigation();
    Route2_ReportDecision(1U);
    App_Log("route2 active=%u pending=%u stack=%lu.%03lu mm obs-clear=%u\r\n",
      active,pending,(unsigned long)(stack_depth/1000U),(unsigned long)(stack_depth%1000U),RouteScene_IsClear());
    if (awaiting && !answer) {
      App_Log("route2 waiting %s id=%lu\r\n",confirmation_kind,(unsigned long)confirmation_seq);
      ReportConfirmation(&confirmation_request);
    }
    App_Log("route2 vision=%u rawvision=%u budgets D/E/M7=%u/%u/%u mm RAW-left=%u mm\r\n",
      vision,raw_vision,rough_budget,temp_budget,rail_budget,raw_shift_budget);
    App_Print("route2 lateral/fore-aft cumulative=unlimited; per-command fore/aft<=80 mm; visual work-zone limit=OFF; route encoder/reference position checks=OFF.\r\n");
    return;
  }
  if (strlen(command)>=sizeof(line)) goto invalid;
  strcpy(line,command); op=strtok(line," "); arg=strtok(NULL," "); result=strtok(NULL," ");
  if (op && arg && !strcmp(op,"single") && !strcmp(arg,"raw")) {
    char *color_text=strtok(NULL," "),*side_text=strtok(NULL," "),*forward_text=strtok(NULL," ");
    uint32_t slot,color,side=0U,fore=0U;
    if (!allow_config || !result || !color_text || strtok(NULL," ") ||
        !App_ParseU32(result,1U,3U,&slot) || !App_ParseU32(color_text,1U,6U,&color) ||
        (side_text && (!forward_text || !RouteScene_IsClear() ||
        !App_ParseU32(side_text,0U,SINGLE_SHIFT_LIMIT_MM,&side) ||
        !App_ParseU32(forward_text,0U,PICKUP_TRAVEL_LIMIT_MM,&fore)))) goto invalid;
    RequestTrial("raw_load",(uint8_t)slot);
    if (!pending) return;
    current_request.color=(uint8_t)color;
    raw_trial_extended=(uint8_t)(side_text!=NULL);
    single_test=1U;
    single_kind="raw";
    joint_pickup=1U;
    pickup_budget=0U; forward_budget=0U; /* legacy FWD argument is parsed, not enforced */
    pickup_travel=0U;
    return;
  }
  if (op && !strcmp(op,"single")) {
    char *first=strtok(NULL," "),*second=strtok(NULL," "),*third=strtok(NULL," ");
    uint32_t slot,ring=1U,budget,fore=0U;
    uint8_t ground=(uint8_t)(arg && !strcmp(arg,"ground"));
    uint8_t color_stack=(uint8_t)(arg && !strcmp(arg,"stackcolor"));
    const char *side_text=ground?first:second;
    const char *forward_text=ground?second:third;
    if (!allow_config || !arg || !result || !side_text ||
        (!ground && !color_stack && strcmp(arg,"ring") && strcmp(arg,"stack")) ||
        !App_ParseU32(result,1U,3U,&slot) || (ground && third) || strtok(NULL," ") ||
        (!ground && !App_ParseU32(first,1U,color_stack?6U:3U,&ring)) ||
        (forward_text && (!RouteScene_IsClear() ||
        !App_ParseU32(forward_text,0U,PICKUP_TRAVEL_LIMIT_MM,&fore))) ||
        !App_ParseU32(side_text,0U,SINGLE_SHIFT_LIMIT_MM,&budget)) goto invalid;
    RequestTrial(ground?"vision_pick":!strcmp(arg,"ring")?"vision_ring":"vision_stack",(uint8_t)slot);
    if (!pending) return;
    current_request.ring=color_stack?1U:(uint8_t)ring;
    if (color_stack) current_request.color=(uint8_t)ring;
    single_test=1U;
    single_kind=ground?"ground":trial==RING_TRIAL?"ring":"stack";
    joint_pickup=1U;
    forward_budget=0U; /* legacy FWD argument is parsed, not enforced */
    pickup_budget=0U; pickup_travel=0U;
    return;
  }
  if (allow_config && op && arg && !strcmp(op,"limits")) {
    char *rail=strtok(NULL," ");
    char *fore=strtok(NULL," ");
    uint32_t d,e,m,f=PICKUP_TRAVEL_LIMIT_MM;
    if (!result || !rail || strtok(NULL," ") || !App_ParseU32(arg,0U,SINGLE_SHIFT_LIMIT_MM,&d) ||
        !App_ParseU32(result,0U,SINGLE_SHIFT_LIMIT_MM,&e) || !App_ParseU32(rail,0U,ARM_PICKUP_RAIL_LIMIT_MM,&m) ||
        (fore && !App_ParseU32(fore,0U,PICKUP_TRAVEL_LIMIT_MM,&f))) goto invalid;
    rough_budget=temp_budget=0U; rail_budget=(uint8_t)m;
    App_Print("ROUTE2 lateral/fore-aft cumulative=unlimited; M7 limit set in RAM; legacy travel quotas ignored.\r\n"); return;
  }
  if (allow_config && op && arg && !strcmp(op,"rawlimit") && !result &&
      App_ParseU32(arg,0U,RAW_SHIFT_LIMIT_MM,&value)) {
    raw_shift_budget=0U;
    App_Log("ROUTE2 raw lateral=unlimited; legacy quota ignored (%u).\r\n",(unsigned)raw_shift_budget);
    return;
  }
  if (!op || !arg) goto invalid;
  if (!strcmp(op,"pickup") && result) {
    const char *forward_text=strtok(NULL," ");
    uint32_t budget,fore=0U;
    if (!allow_config || !RouteScene_IsClear() || MotorBench_HasFault() ||
        !App_ParseU32(arg,1U,3U,&value) ||
        !App_ParseU32(result,0U,SINGLE_SHIFT_LIMIT_MM,&budget) || strtok(NULL," ") ||
        (forward_text && !App_ParseU32(forward_text,0U,PICKUP_TRAVEL_LIMIT_MM,&fore))) goto invalid;
    RequestTrial("vision_pick",(uint8_t)value);
    if (!pending) return;
    pickup_budget=0U;
    forward_budget=0U; /* legacy FWD argument is parsed, not enforced */
    joint_pickup=1U;
    return;
  }
  if (strtok(NULL," ")) goto invalid;
  if (allow_config && !result && (!strcmp(op,"vision") || !strcmp(op,"rawvision")) &&
      (!strcmp(arg,"on") || !strcmp(arg,"off"))) {
    if (!strcmp(op,"vision")) vision=(uint8_t)!strcmp(arg,"on");
    else raw_vision=(uint8_t)!strcmp(arg,"on");
    App_Log("ROUTE2 vision=%u rawvision=%u\r\n",vision,raw_vision); return;
  }
  if (!strcmp(op,"trial") && result) {
    if (!allow_config || !App_ParseU32(result,1U,3U,&value)) {
      App_Print("ROUTE2 BLOCKED: arm trial busy/fault or invalid slot.\r\n");
      return;
    }
    if (!strcmp(arg,"vision_pick") || !strcmp(arg,"vision_ring") || !strcmp(arg,"vision_stack")) goto invalid;
    RequestTrial(arg,(uint8_t)value);
    return;
  }
  if (!strcmp(op,"ack") && result && active && awaiting && !answer &&
      HAL_GetTick()-confirmation_at<CONFIRM_TIMEOUT_MS &&
      App_ParseU32(arg,1U,UINT32_MAX,&value) && value==confirmation_seq &&
      (!strcmp(result,"ok") || !strcmp(result,"fail"))) {
    answer=!strcmp(result,"ok")?1U:2U;
    App_Log("ROUTE2 ACK %lu %s\r\n",(unsigned long)value,result);
    return;
  }
invalid:
  App_Print("ROUTE2 single stackcolor SLOT COLOR SIDE [FWD] (COLOR 1..6; no ring selection)\r\n");
  App_Print("ROUTE2 single ground SLOT SIDE [FWD] | single raw SLOT COLOR [SIDE FWD] | single ring|stack SLOT RING SIDE [FWD]\r\n");
  App_Print("or status/ack ID ok|fail/trial NAME SLOT/pickup SLOT SIDE [FWD]/vision on|off/rawvision on|off/limits D E M7/rawlimit MM.\r\n");
}
