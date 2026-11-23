#include "task1_sequence.h"
#include "task1_direct_config.h"
#include "task1_board.h"
#include "task1_single_ball.h"
#include "task1_pick_place.h"
#include "task1_pick_place_config.h"
#include "chassis_motion.h"
#include "robot_config.h"
#include "servo_pwm.h"
#if TASK2_ROUTE_YOLO
#include "task2_board.h"
#endif
#include <math.h>

static Task1SequenceState state;
static uint32_t prepare_tick;
static uint32_t view_settle_tick, view_poll_tick;
static bool view_settling;
static AlignError task_error;
static float segment_mm;
static bool retract_trace_ready;

static void fail(AlignError error)
{
  state=TASK1_SEQUENCE_FAULT;
  task_error=error;
  Task1Board_Fault(error);
  Task1Single_Stop();
  Task1PickPlace_Stop();
  ArmAction1_Stop();
  ChassisMotion_RequestStop();
  (void)ChassisMotion_Service(HAL_GetTick());
}

void Task1Sequence_Init(void)
{
  state=TASK1_SEQUENCE_IDLE;
  task_error=ALIGN_ERROR_NONE;
  retract_trace_ready=false;
  Task1Single_Init();
  if(!Task1PickPlace_Init(&TASK1_PICK_PLACE_CONFIG)) fail(ALIGN_ERROR_CONFIG);
}

bool Task1Sequence_PrepareObservation(bool from_qr_pose)
{
  if(state!=TASK1_SEQUENCE_IDLE || !Task1Board_QrReady()) return false;
  if(ServoPWM_SetAngle(TIM_CHANNEL_1,70U)!=HAL_OK ||
     ServoPWM_SetAngle(TIM_CHANNEL_2,60U)!=HAL_OK ||
     !(from_qr_pose ? ArmAction1_MoveToOffsetsCdeg(TASK1_DIRECT_VIEW_CDEG) :
                      ArmAction1_MoveFromZeroShoulderFirstCdeg(TASK1_DIRECT_VIEW_CDEG))) {
    fail(ALIGN_ERROR_MOTOR); return false;
  }
  state=TASK1_SEQUENCE_PREP_VIEW;
  return true;
}

bool Task1Sequence_Start(float travel_limit_mm,uint32_t now)
{
  chassis_motion_status_t chassis;
  if(state!=TASK1_SEQUENCE_IDLE && state!=TASK1_SEQUENCE_PREP_VIEW) return false;
  if(Task1Board_Status()->state!=ALIGN_IDLE) {
    fail(Task1Board_Status()->error);
    return false;
  }
  if(!Task1Board_QrReady() || !isfinite(travel_limit_mm) || travel_limit_mm<=0.0f) {
    fail(ALIGN_ERROR_CONFIG); return false;
  }
  ChassisMotion_GetStatus(&chassis);
  if(chassis.fault_latched || !chassis.stop_confirmed || chassis.stop_pending ||
     chassis.motion_pending) {
    fail(ALIGN_ERROR_MOTOR); return false;
  }
  if(state==TASK1_SEQUENCE_IDLE && !Task1Sequence_PrepareObservation(false)) return false;
  segment_mm=travel_limit_mm;
  Task1Single_SetTravelLimit(segment_mm);
  view_settling=false;
  prepare_tick=now; state=TASK1_SEQUENCE_WAIT_ARM;
  return true;
}

Task1SequenceState Task1Sequence_State(void) { return state; }
AlignError Task1Sequence_Error(void) { return task_error; }

bool Task1Sequence_GetTravel(float *forward_mm,float *left_mm)
{
  return state==TASK1_SEQUENCE_DONE &&
         Task1Trace_Displacement(forward_mm,left_mm);
}

void Task1Sequence_Stop(void)
{
  if(state==TASK1_SEQUENCE_FAULT || state==TASK1_SEQUENCE_STOPPED) return;
  state=TASK1_SEQUENCE_STOPPED;
  Task1Single_Stop(); Task1PickPlace_Stop(); ArmAction1_Stop(); Task1Board_Stop();
  ChassisMotion_RequestStop(); (void)ChassisMotion_Service(HAL_GetTick());
}

void Task1Sequence_Update(uint32_t now)
{
  const ArmAction1Status *arm;
  chassis_motion_status_t chassis;
  const Task1SingleStatus *single;
  HAL_StatusTypeDef result;
  Task1Board_PollRx();
  if(state==TASK1_SEQUENCE_FAULT || state==TASK1_SEQUENCE_STOPPED) {
    (void)ChassisMotion_Service(HAL_GetTick()); return;
  }
  if(Task1Board_Status()->state==ALIGN_FAULT) {
    fail(Task1Board_Status()->error); return;
  }
  if(state==TASK1_SEQUENCE_IDLE) {
    (void)ChassisMotion_Service(HAL_GetTick()); return;
  }
  if(state==TASK1_SEQUENCE_WAIT_ARM || state==TASK1_SEQUENCE_RETRACT) {
    if(ChassisMotion_Service(now)!=HAL_OK) { fail(ALIGN_ERROR_MOTOR); return; }
    result=ChassisMotion_PollHealth(HAL_GetTick());
    if(result!=HAL_OK && result!=HAL_BUSY) { fail(ALIGN_ERROR_MOTOR); return; }
    ArmAction1_Update(now);
    arm=ArmAction1_GetStatus();
    if(arm->state==ARM_ACTION_FAULT || arm->state==ARM_ACTION_STOPPED) {
      fail(ALIGN_ERROR_MOTOR); return;
    }
    if(HAL_GetTick()-prepare_tick>=TASK1_DIRECT_PREPARE_TIMEOUT_MS) {
      fail(ALIGN_ERROR_TIMEOUT); return;
    }
    ChassisMotion_GetStatus(&chassis);
    if(chassis.fault_latched) { fail(ALIGN_ERROR_MOTOR); return; }
    if(arm->state!=ARM_ACTION_DONE || !arm->zero_valid ||
       !chassis.stop_confirmed || chassis.stop_pending || chassis.motion_pending) return;
    if(state==TASK1_SEQUENCE_RETRACT) {
      float forward,left;
      if(!retract_trace_ready) {
        if(!Task1Trace_RefreshParked()) { fail(ALIGN_ERROR_MOTOR); return; }
        retract_trace_ready=true;
      } else if(!Task1Trace_Poll(HAL_GetTick())) {
        fail(ALIGN_ERROR_MOTOR); return;
      }
      if(!Task1Trace_Stable()) return;
      if(!Task1Trace_Displacement(&forward,&left) ||
         forward < -ROBOT_MOTION_DISTANCE_TOLERANCE_MM ||
         forward > segment_mm+ROBOT_MOTION_DISTANCE_TOLERANCE_MM) {
        fail(ALIGN_ERROR_TIMEOUT); return;
      }
      if(!ArmAction1_VerifyHold()
#if !TASK2_ROUTE_YOLO && !R41_BALL_ONLY
         || ServoPWM_SetAngle(TIM_CHANNEL_1,20U)!=HAL_OK ||
            ServoPWM_SetAngle(TIM_CHANNEL_2,0U)!=HAL_OK
#endif
         ) { fail(ALIGN_ERROR_MOTOR); return; }
      state=TASK1_SEQUENCE_DONE;
      return;
    }
    /* Keep the chassis stopped while residual obstacle vibration decays. */
    now=HAL_GetTick();
    if(view_settling && now-view_settle_tick>=TASK1_DIRECT_VIEW_SETTLE_MS)
      result=ArmAction1_VerifyHold() ? HAL_OK : HAL_ERROR;
    else {
      if(view_settling && now-view_poll_tick<ARM_ACTION1_POLL_MS) return;
      result=ArmAction1_PollSettlingHold();
    }
    if(result==HAL_BUSY) {
      view_poll_tick=HAL_GetTick();
      if(!view_settling) { view_settling=true; view_settle_tick=view_poll_tick; }
      return;
    }
    if(result!=HAL_OK || !Task1Single_Start(HAL_GetTick())) {
      fail(ALIGN_ERROR_MOTOR); return;
    }
    state=TASK1_SEQUENCE_SINGLE;
    return;
  }
  if(state==TASK1_SEQUENCE_SINGLE) {
    Task1Single_Update(HAL_GetTick());
    single=Task1Single_GetStatus();
    if(single->phase==SINGLE_FAULT) { fail(single->error); return; }
#if R41_BALL_ONLY
    if(single->phase==SINGLE_NO_TARGET) { fail(ALIGN_ERROR_NO_TARGET); return; }
#endif
    if(single->phase==SINGLE_DONE || single->phase==SINGLE_NO_TARGET) {
      ChassisMotion_GetStatus(&chassis);
      if(chassis.fault_latched) { fail(ALIGN_ERROR_MOTOR); return; }
      if(!chassis.stop_confirmed || chassis.stop_pending || chassis.motion_pending) return;
#if TASK2_ROUTE_YOLO
      if(!Task2Board_PrepareObservation()) { fail(ALIGN_ERROR_MOTOR); return; }
#elif !R41_BALL_ONLY
      if(!ArmAction1_Retract()) { fail(ALIGN_ERROR_MOTOR); return; }
#endif
      prepare_tick=HAL_GetTick();
      state=TASK1_SEQUENCE_RETRACT;
    }
  }
}
