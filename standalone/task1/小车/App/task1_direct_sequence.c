#include "task1_sequence.h"
#include "task1_direct_config.h"
#include "task1_board.h"
#include "task1_single_ball.h"
#include "task1_pick_place.h"
#include "task1_pick_place_config.h"
#include "chassis_motion.h"

static Task1SequenceState state;
static uint32_t prepare_tick;
static bool result_pending;
static uint8_t result_slot;

static void fail(AlignError error)
{
  state=TASK1_SEQUENCE_FAULT;
  result_pending=false;
  Task1Board_Fault(error);
  Task1Single_Stop();
  Task1PickPlace_Stop();
  ArmAction1_Stop();
  ChassisMotion_RequestStop();
  (void)ChassisMotion_Service(HAL_GetTick());
}

void Task1Sequence_Init(void)
{
  state=TASK1_SEQUENCE_IDLE; result_pending=false; result_slot=0xFFU;
  Task1Single_Init();
  if(!Task1PickPlace_Init(&TASK1_PICK_PLACE_CONFIG)) fail(ALIGN_ERROR_CONFIG);
#if TASK1_DIRECT_FIXED_QR
  if(state==TASK1_SEQUENCE_IDLE && !Task1Board_SetAssumedQr(TASK1_DIRECT_QR))
    fail(ALIGN_ERROR_CONFIG);
#endif
}

bool Task1Sequence_Start(uint32_t now)
{
  chassis_motion_status_t chassis;
  if(state!=TASK1_SEQUENCE_IDLE || Task1Board_Status()->state!=ALIGN_IDLE) return false;
  ChassisMotion_GetStatus(&chassis);
  if(chassis.fault_latched) { fail(ALIGN_ERROR_MOTOR); return false; }
  ChassisMotion_RequestStop();
  if(ChassisMotion_Service(HAL_GetTick())!=HAL_OK ||
     !ArmAction1_MoveToOffsetsCdeg(TASK1_DIRECT_VIEW_CDEG)) {
    fail(ALIGN_ERROR_MOTOR); return false;
  }
  prepare_tick=now; state=TASK1_SEQUENCE_WAIT_ARM;
  return true;
}

Task1SequenceState Task1Sequence_State(void) { return state; }
bool Task1Sequence_RouteOwnsChassis(void) { return false; }

bool Task1Sequence_TakeAlignmentResult(uint8_t *slot)
{
  if(!result_pending || slot==0) return false;
  *slot=result_slot; result_pending=false; return true;
}

void Task1Sequence_Stop(void)
{
  if(state==TASK1_SEQUENCE_FAULT || state==TASK1_SEQUENCE_STOPPED) return;
  state=TASK1_SEQUENCE_STOPPED; result_pending=false;
  Task1Single_Stop(); Task1PickPlace_Stop(); ArmAction1_Stop(); Task1Board_Stop();
  ChassisMotion_RequestStop(); (void)ChassisMotion_Service(HAL_GetTick());
}

void Task1Sequence_Update(uint32_t now)
{
  const ArmAction1Status *arm;
  chassis_motion_status_t chassis;
  const Task1SingleStatus *single;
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
  if(state==TASK1_SEQUENCE_WAIT_ARM) {
    ArmAction1_Update(now);
    arm=ArmAction1_GetStatus();
    if(arm->state==ARM_ACTION_FAULT || arm->state==ARM_ACTION_STOPPED) {
      fail(ALIGN_ERROR_MOTOR); return;
    }
    if(HAL_GetTick()-prepare_tick>=TASK1_DIRECT_PREPARE_TIMEOUT_MS) {
      fail(ALIGN_ERROR_TIMEOUT); return;
    }
    if(ChassisMotion_Service(HAL_GetTick())!=HAL_OK) { fail(ALIGN_ERROR_MOTOR); return; }
    ChassisMotion_GetStatus(&chassis);
    if(chassis.fault_latched) { fail(ALIGN_ERROR_MOTOR); return; }
    if(arm->state!=ARM_ACTION_DONE || !arm->zero_valid ||
       !chassis.stop_confirmed || chassis.stop_pending || chassis.motion_pending) return;
#if TASK1_DIRECT_FIXED_QR
    if(!Task1Board_Status()->qr_valid || Task1Board_Status()->qr[0]!=TASK1_DIRECT_QR[0] ||
       Task1Board_Status()->qr[1]!=TASK1_DIRECT_QR[1] ||
       Task1Board_Status()->qr[2]!=TASK1_DIRECT_QR[2]) {
      fail(ALIGN_ERROR_CONFIG); return;
    }
#else
    if(!Task1Board_Status()->qr_valid) return;
#endif
    if(!ArmAction1_VerifyHold() || !Task1Single_Start(HAL_GetTick())) {
      fail(ALIGN_ERROR_MOTOR); return;
    }
    state=TASK1_SEQUENCE_SINGLE;
    return;
  }
  if(state==TASK1_SEQUENCE_SINGLE || state==TASK1_SEQUENCE_DONE) {
    uint8_t slot;
    Task1Single_Update(HAL_GetTick());
    single=Task1Single_GetStatus();
    if(single->phase==SINGLE_FAULT) { fail(single->error); return; }
    if(Task1Single_TakeResult(&slot)) { result_slot=slot; result_pending=true; }
    if(single->phase==SINGLE_DONE || single->phase==SINGLE_NO_TARGET)
      state=TASK1_SEQUENCE_DONE;
  }
}
