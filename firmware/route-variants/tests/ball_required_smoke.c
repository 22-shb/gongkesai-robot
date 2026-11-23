#include "task1_sequence.h"
#include "task1_single_ball.h"
#include "task1_pick_place.h"
#include "task1_board.h"
#include "chassis_motion.h"
#include "servo_pwm.h"
#include <assert.h>
#include <stdio.h>

static uint32_t tick;
static unsigned stop_requests;
static VisionAlign vision;
static Task1SingleStatus single;
static ArmAction1Status arm;

uint32_t HAL_GetTick(void) { return tick; }
bool Task1Board_QrReady(void) { return true; }
const VisionAlign *Task1Board_Status(void) { return &vision; }
void Task1Board_PollRx(void) {}
void Task1Board_Stop(void) {}
void Task1Board_Fault(AlignError error) { vision.state=ALIGN_FAULT; vision.error=error; }
void Task1Single_Init(void) { single.phase=SINGLE_IDLE; }
void Task1Single_SetTravelLimit(float mm) { assert(mm==660.0f); }
bool Task1Single_Start(uint32_t now) { assert(now==tick); single.phase=SINGLE_LOOK; return true; }
void Task1Single_Update(uint32_t now) { assert(now==tick); }
void Task1Single_Stop(void) { single.phase=SINGLE_STOPPED; }
const Task1SingleStatus *Task1Single_GetStatus(void) { return &single; }
bool Task1PickPlace_Init(const Task1PickConfig *config) { return config!=NULL; }
void Task1PickPlace_Stop(void) {}
HAL_StatusTypeDef ServoPWM_SetAngle(uint32_t channel,uint16_t angle)
{ (void)channel; (void)angle; return HAL_OK; }
bool ArmAction1_MoveToOffsetsCdeg(const int32_t offsets[ARM_MOTOR_COUNT])
{ return offsets!=NULL; }
bool ArmAction1_MoveFromZeroShoulderFirstCdeg(const int32_t offsets[ARM_MOTOR_COUNT])
{ return offsets!=NULL; }
const ArmAction1Status *ArmAction1_GetStatus(void) { return &arm; }
void ArmAction1_Update(uint32_t now) { assert(now==tick); }
void ArmAction1_Stop(void) { arm.state=ARM_ACTION_STOPPED; }
bool ArmAction1_VerifyHold(void) { return arm.state==ARM_ACTION_DONE; }
HAL_StatusTypeDef ArmAction1_PollSettlingHold(void) { return HAL_OK; }
void ChassisMotion_RequestStop(void) { ++stop_requests; }
HAL_StatusTypeDef ChassisMotion_Service(uint32_t now) { assert(now==tick); return HAL_OK; }
HAL_StatusTypeDef ChassisMotion_PollHealth(uint32_t now) { assert(now==tick); return HAL_OK; }
void ChassisMotion_GetStatus(chassis_motion_status_t *status)
{ *status=(chassis_motion_status_t){.stop_confirmed=true}; }
bool Task1Trace_RefreshParked(void) { return true; }
bool Task1Trace_Poll(uint32_t now) { assert(now==tick); return true; }
bool Task1Trace_Stable(void) { return true; }
bool Task1Trace_Displacement(float *forward,float *left)
{ *forward=125.0f; *left=0.0f; return true; }

static void begin(void)
{
  vision.state=ALIGN_IDLE;
  arm.state=ARM_ACTION_DONE;
  arm.zero_valid=1U;
  stop_requests=0U;
  Task1Sequence_Init();
  assert(Task1Sequence_Start(660.0f,tick));
  Task1Sequence_Update(++tick);
  assert(Task1Sequence_State()==TASK1_SEQUENCE_SINGLE);
}

int main(void)
{
  float forward,left;
  begin();
  single.phase=SINGLE_NO_TARGET;
  Task1Sequence_Update(++tick);
  assert(Task1Sequence_State()==TASK1_SEQUENCE_FAULT);
  assert(Task1Sequence_Error()==ALIGN_ERROR_NO_TARGET && stop_requests==1U);
  assert(!Task1Sequence_GetTravel(&forward,&left));
  begin();
  single.phase=SINGLE_DONE;
  Task1Sequence_Update(++tick);
  Task1Sequence_Update(++tick);
  assert(Task1Sequence_GetTravel(&forward,&left));
  assert(forward==125.0f && left==0.0f && stop_requests==0U);
  puts("BALL2: no-target stops, completed pick allows route handoff PASS");
  return 0;
}
