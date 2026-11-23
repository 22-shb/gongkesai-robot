#include "task1_sequence.h"
#include "task1_board.h"
#include "uart5_task8_test.h"
#include "chassis_motion.h"
#include "turn_control.h"
#include "task1_pick_place.h"
#include "task1_pick_place_config.h"
#include "task1_single_ball.h"

static Task1SequenceState state;
static uint32_t wait_arm_tick;
static bool result_pending;
static uint8_t result_position;

static void fail(void)
{
  state = TASK1_SEQUENCE_FAULT;
  result_pending=false;
#if TASK1_SINGLE_BALL_ENABLED
  Task1Single_Stop();
#endif
  Task1PickPlace_Stop();
  if (Task1Board_Status()->state != ALIGN_FAULT) Task1Board_Fault(ALIGN_ERROR_MOTOR);
  Uart5Task8Test_Stop();
  Turn_Stop();
  ChassisMotion_RequestStop();
  (void)ChassisMotion_Service(HAL_GetTick());
}

void Task1Sequence_Init(void)
{
  state = TASK1_SEQUENCE_IDLE;
  result_pending=false; result_position=0xFFU;
#if TASK1_SINGLE_BALL_ENABLED
  Task1Single_Init();
#endif
  if (!Task1PickPlace_Init(&TASK1_PICK_PLACE_CONFIG) ||
      Uart5Task8Test_Init() != HAL_OK) fail();
}

bool Task1Sequence_Start(uint32_t now_ms)
{
  if (state != TASK1_SEQUENCE_IDLE || Task1Board_Status()->state != ALIGN_IDLE) return false;
  if (Uart5Task8Test_Start(now_ms) != HAL_OK) { fail(); return false; }
  state = TASK1_SEQUENCE_ROUTE; return true;
}

Task1SequenceState Task1Sequence_State(void) { return state; }
bool Task1Sequence_RouteOwnsChassis(void)
{ return state == TASK1_SEQUENCE_ROUTE || state == TASK1_SEQUENCE_WAIT_ARM; }

bool Task1Sequence_TakeAlignmentResult(uint8_t *position)
{
  if(!result_pending || position==0) return false;
  *position=result_position; result_pending=false; return true;
}

void Task1Sequence_Stop(void)
{
  if (state == TASK1_SEQUENCE_STOPPED || state == TASK1_SEQUENCE_FAULT) return;
  state = TASK1_SEQUENCE_STOPPED;
  result_pending=false;
#if TASK1_SINGLE_BALL_ENABLED
  Task1Single_Stop();
#endif
  Task1PickPlace_Stop();
  Task1Board_Stop(); Uart5Task8Test_Stop(); Turn_Stop();
  ChassisMotion_RequestStop();
  (void)ChassisMotion_Service(HAL_GetTick());
}

void Task1Sequence_Update(uint32_t now_ms)
{
  const Uart5Task8Status *route;
  const ArmAction1Status *arm;
  chassis_motion_status_t chassis;
  Task1Board_PollRx();
  if (state != TASK1_SEQUENCE_FAULT && state != TASK1_SEQUENCE_STOPPED &&
      Task1Board_Status()->state == ALIGN_FAULT) { fail(); return; }
  if (state == TASK1_SEQUENCE_FAULT || state == TASK1_SEQUENCE_STOPPED) {
    Task1Board_Service(); return;
  }
  if (state == TASK1_SEQUENCE_IDLE) {
    (void)ChassisMotion_Service(HAL_GetTick()); return;
  }
#if TASK1_SINGLE_BALL_ENABLED
  if(state==TASK1_SEQUENCE_SINGLE || (state==TASK1_SEQUENCE_DONE &&
     Task1Single_GetStatus()->phase!=SINGLE_IDLE)) {
    uint8_t picked;
    Task1Single_Update(HAL_GetTick());
    if(Task1Single_GetStatus()->phase==SINGLE_FAULT) { fail(); return; }
    if(Task1Single_TakeResult(&picked)) { result_position=picked; result_pending=true; }
    if(Task1Single_GetStatus()->phase==SINGLE_DONE ||
       Task1Single_GetStatus()->phase==SINGLE_NO_TARGET) state=TASK1_SEQUENCE_DONE;
    return;
  }
#endif
  if (state == TASK1_SEQUENCE_ALIGNING || state == TASK1_SEQUENCE_DONE ||
      state == TASK1_SEQUENCE_PICK_PLACE) {
    /* Apply fresh loss/result/timeout before the arm monitor's motor Service:
     * it must not dispatch a previous pending speed ahead of a new stop. */
    Task1Board_Service();
    if (Task1Board_Status()->state == ALIGN_FAULT) { fail(); return; }
    if(state==TASK1_SEQUENCE_PICK_PLACE ||
       (state==TASK1_SEQUENCE_DONE && Task1PickPlace_GetStatus()->state!=TASK1_PICK_IDLE)) {
      Task1PickPlace_Update(HAL_GetTick());
      if(Task1PickPlace_GetStatus()->state==TASK1_PICK_FAULT) { fail(); return; }
      if(Task1PickPlace_GetStatus()->state==TASK1_PICK_DONE) state=TASK1_SEQUENCE_DONE;
      return;
    }
    Uart5Task8Test_Update(HAL_GetTick());
    route = Uart5Task8Test_GetStatus();
    if (route->state == UART5_TASK8_FAULT || route->state == UART5_TASK8_STOPPED) {
      fail(); return;
    }
    if (state==TASK1_SEQUENCE_ALIGNING &&
        (Task1Board_Status()->state==ALIGN_DONE || Task1Board_Status()->state==ALIGN_NO_TARGET)) {
      uint8_t position;
      if(!Task1Board_TakeResult(&position)) return;
      result_position=position; result_pending=true;
      if(position>=1U && position<=3U) {
        ChassisMotion_GetStatus(&chassis);
        if(!chassis.stop_confirmed || chassis.stop_pending || chassis.motion_pending ||
           !Task1PickPlace_Start(position,HAL_GetTick())) { fail(); return; }
        state=TASK1_SEQUENCE_PICK_PLACE;
      } else state=TASK1_SEQUENCE_DONE;
    }
    return;
  }
  if (state == TASK1_SEQUENCE_ROUTE) {
    if(Task1Board_Status()->qr_valid) Uart5Task8Test_OnQrReceived();
    MapPath_Update(HAL_GetTick());
  }
  /* DONE route still monitors the final arm hold, without running map moves. */
  Uart5Task8Test_Update(HAL_GetTick());
  route = Uart5Task8Test_GetStatus();
  if (route->state == UART5_TASK8_FAULT || route->state == UART5_TASK8_STOPPED) {
    fail(); return;
  }
  if (state == TASK1_SEQUENCE_ROUTE && route->state == UART5_TASK8_DONE) {
    state = TASK1_SEQUENCE_WAIT_ARM; wait_arm_tick = HAL_GetTick();
  }
  if (state == TASK1_SEQUENCE_WAIT_ARM) {
    arm = ArmAction1_GetStatus();
    ChassisMotion_GetStatus(&chassis);
    if (now_ms-wait_arm_tick < 0x80000000U && now_ms-wait_arm_tick >= 20000U) {
      fail(); return;
    }
    if (arm->state != ARM_ACTION_DONE || !arm->zero_valid || !arm->at_action1 ||
        chassis.stop_pending || !chassis.stop_confirmed || chassis.motion_pending) return;
    if (!ArmAction1_VerifyHold()) { fail(); return; }
#if TASK1_SINGLE_BALL_ENABLED
    if(!Task1Single_Start(HAL_GetTick())) { fail(); return; }
    state=TASK1_SEQUENCE_SINGLE;
#else
    if(!Task1Board_Start()) { fail(); return; }
    state = TASK1_SEQUENCE_ALIGNING;
#endif
    /* No pre-handoff XY may be applied in this iteration. */
    return;
  }
}
