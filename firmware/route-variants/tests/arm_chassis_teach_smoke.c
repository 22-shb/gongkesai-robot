#include "arm_chassis_sequence.h"
#include "chassis_motion.h"
#include "drivebase.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#if TASK3_ROUTE_YOLO
#include "task2_board.h"
#include "task3_board.h"
#endif
#if TASK1_ROUTE_YOLO
#include "chassis_task1.h"
#include "task1_board.h"
#include "task1_sequence.h"
#endif

static uint32_t tick;
static MapStatus route;
static chassis_motion_status_t chassis;
static ArmAction1Status arm;
static unsigned map_starts, map_updates, pauses, resumes, arm_zeros;
static unsigned arm_executes, arm_retracts, arm_stops, wheel_stops;
static bool hold_map_start;
static const MapStep steps[] = {
  {MAP_FORWARD, 650.0f, 0.0f, 110U},
  {MAP_STRAFE, 580.0f, 0.0f, 110U},
  {MAP_MOVE_XY, 100.0f, 100.0f, 110U},
#if TASK1_ROUTE_YOLO
  [TASK1_TASK_STEP_INDEX-1U]={MAP_TURN_ABSOLUTE, 89.25f, 0.0f, 110U},
  [TASK1_TASK_STEP_INDEX]={MAP_TASK1, TASK1_FORWARD_MM, 0.0f, TASK1_SPEED_RPM},
#if TASK3_ROUTE_YOLO
  [TASK2_ROUTE_STEP_INDEX]={MAP_PA1_PULSE_MS,1000.0f,0.0f,0U},
  [TASK3_ROUTE_STEP_INDEX-1U]={MAP_MOVE_XY_CLOSED_LOOP,0.0f,30.0f,110U},
  [TASK3_ROUTE_STEP_INDEX]={MAP_FORWARD,930.0f,0.0f,120U},
#endif
#endif
};
static const uint16_t step_count=sizeof(steps)/sizeof(steps[0]);

#if TASK1_ROUTE_YOLO
static bool qr_received, qr_ack_enabled;
static VisionAlign board;
static Task1SequenceState task1_state;
static unsigned task1_prepares, task1_starts;
static unsigned obstacle_hold_checks;
bool Task1Board_QrReady(void) { return qr_received && qr_ack_enabled; }
void Task1Board_SetQrAckEnabled(bool enabled)
{
  if(enabled) {
    assert(route.step_index<=2U);
    assert(arm.state==ARM_ACTION_DONE && arm.at_action1);
  }
  qr_ack_enabled=enabled;
}
const VisionAlign *Task1Board_Status(void) { return &board; }
bool imu_is_valid_at(uint32_t now) { assert(now==tick); return true; }
Task1SequenceState Task1Sequence_State(void) { return task1_state; }
bool Task1Sequence_PrepareObservation(bool from_qr_pose)
{
  assert(from_qr_pose && qr_received && qr_ack_enabled && route.step_index<=2U);
  assert(arm.state==ARM_ACTION_DONE && arm.at_action1);
  ++task1_prepares;
  arm.state=ARM_ACTION_MOVING;
  task1_state=TASK1_SEQUENCE_PREP_VIEW;
  return true;
}
bool Task1Sequence_Start(float distance,uint32_t now)
{
  assert(now==tick && distance==TASK1_FORWARD_MM);
  assert(route.state==MAP_PAUSED && route.step_index==TASK1_TASK_STEP_INDEX);
  assert(chassis.stop_confirmed);
  ++task1_starts;
  task1_state=TASK1_SEQUENCE_WAIT_ARM;
  return true;
}
void Task1Sequence_Stop(void) {}
void Task1Sequence_Update(uint32_t now) { (void)now; }
bool Task1Sequence_GetTravel(float *forward,float *left)
{
#if R41_BALL_ONLY
  assert(task1_state==TASK1_SEQUENCE_DONE);
  *forward=125.0f; *left=0.0f;
  return true;
#else
  (void)forward; (void)left; return false;
#endif
}
bool MapPath_ResumeTask1(float forward,float left,uint32_t now)
{
#if R41_BALL_ONLY
  assert(forward==125.0f && left==0.0f && now==tick);
  assert(route.state==MAP_PAUSED && route.step_index==TASK1_TASK_STEP_INDEX);
  ++resumes;
  route.state=MAP_START_STEP;
  return true;
#else
  (void)forward; (void)left; (void)now; return false;
#endif
}
#endif

#if TASK3_ROUTE_YOLO
Task3Control task3;
static bool task2_done, task3_done;
static unsigned task3_starts, task3_stops, task3_resumes;

bool Task2Board_Active(void) { return false; }
bool Task2Board_Done(void) { return task2_done; }
bool Task2Board_Failed(void) { return false; }
void Task2Board_Stop(void) {}
bool Task2Board_Start(uint8_t color,uint32_t now)
{ (void)color; (void)now; assert(!"unexpected Task 2 restart"); return false; }
void Task2Board_Update(uint32_t now) { assert(now==tick); }
bool MapPath_CompleteTask2(uint32_t now)
{
  assert(now==tick && route.step_index==TASK2_ROUTE_STEP_INDEX && route.state==MAP_PAUSED);
  ++route.step_index;
  route.state=MAP_START_STEP;
  return true;
}

bool Task3Board_Start(uint8_t shape,uint32_t now)
{
  assert(now==tick && shape==3U && route.step_index==TASK3_ROUTE_STEP_INDEX);
  assert(chassis.stop_confirmed && !chassis.motion_pending);
  ++task3_starts;
  task3.state=TASK3_WAIT;
  return true;
}
void Task3Board_Service(void) {}
void Task3Board_Stop(void)
{
  if(task3.state==TASK3_WAIT || task3.state==TASK3_DONE)++task3_stops;
}
bool Task3Board_Done(void) { return task3_done; }
bool Task3Board_GetTravel(float *forward) { *forward=125.0f; return true; }
bool MapPath_ResumeTask3(float forward,uint32_t now)
{
  assert(now==tick && forward==125.0f && task3_done && route.state==MAP_PAUSED);
  ++task3_resumes;
  route.state=MAP_START_STEP;
  return true;
}
#endif

uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { (void)ms; assert(!"No startup delay"); }
bool drive_init(void) { assert(chassis.stop_confirmed); return true; }
void drive_update(uint32_t now) { assert(now == tick); }
bool MapPath_Start(const MapStep *s, uint16_t count, uint32_t now)
{
  assert(s == steps && count == step_count && now == tick);
  map_starts++;
  route.step_count = count;
  route.step_index = 0U;
  route.state = MAP_START_STEP;
  return true;
}
bool MapPath_PauseAfter(uint16_t completed_steps)
{
  assert(route.state == MAP_START_STEP);
#if TASK1_ROUTE_YOLO
#if TASK3_ROUTE_YOLO
  if (route.step_index==TASK2_ROUTE_STEP_INDEX+1U)
    assert(completed_steps==TASK3_ROUTE_STEP_INDEX);
  else
#endif
  assert(completed_steps==(route.step_index==2U ? TASK1_TASK_STEP_INDEX : 2U));
#else
  assert(completed_steps==2U);
#endif
  pauses++;
  return true;
}
bool MapPath_Resume(uint32_t now)
{
  assert(now == tick && route.state == MAP_PAUSED && route.step_index == 2U);
  resumes++;
  route.state = MAP_START_STEP;
  return true;
}
void MapPath_Update(uint32_t now)
{
  assert(now == tick);
  map_updates++;
  if (route.state == MAP_START_STEP && !hold_map_start)
  {
    route.state = MAP_MOVING;
    chassis.stop_confirmed = false;
  }
}
void MapPath_GetStatus(MapStatus *out) { *out = route; }
void MapPath_Abort(MapFault fault)
{ (void)fault; route.state = MAP_FAULT; }
void ChassisMotion_RequestStop(void)
{ wheel_stops++; chassis.stop_pending = true; chassis.stop_confirmed = false; }
HAL_StatusTypeDef ChassisMotion_Service(uint32_t now)
{
  assert(now == tick);
  if (chassis.stop_pending)
  { chassis.stop_pending = false; chassis.stop_confirmed = true; }
  return HAL_OK;
}
HAL_StatusTypeDef ChassisMotion_PollHealth(uint32_t now)
{ assert(now == tick); return HAL_OK; }
void ChassisMotion_GetStatus(chassis_motion_status_t *out) { *out = chassis; }

void ArmAction1_Init(void)
{ memset(&arm, 0, sizeof(arm)); arm.state = ARM_ACTION_WAIT_ZERO; }
bool ArmAction1_ConfirmZero(void)
{ assert(arm.state == ARM_ACTION_WAIT_ZERO); arm_zeros++; arm.state = ARM_ACTION_READY; arm.zero_valid = 1U; return true; }
bool ArmAction1_Execute(void)
{ assert(arm.state == ARM_ACTION_READY); arm_executes++; arm.state = ARM_ACTION_MOVING; return true; }
bool ArmAction1_ExecuteFromZeroShoulderFirst(void)
{ return ArmAction1_Execute(); }
bool ArmAction1_Retract(void)
{ assert(arm.state == ARM_ACTION_DONE && arm.at_action1); arm_retracts++; arm.state = ARM_ACTION_MOVING; return true; }
bool ArmAction1_RetractOpening(void)
{ return ArmAction1_Retract(); }
bool ArmAction1_VerifyHold(void)
{ return arm.state == ARM_ACTION_READY || arm.state == ARM_ACTION_DONE; }
#if TASK1_ROUTE_YOLO
bool ArmAction1_VerifyTravelHold(bool allow_pose_deviation)
{
  assert(route.state==MAP_MOVING ||
         (allow_pose_deviation && (route.state==MAP_START_STEP || route.state==MAP_TURNING)));
  if (allow_pose_deviation) {
    assert(task1_prepares==1U && route.step_index<TASK1_TASK_STEP_INDEX);
    obstacle_hold_checks++;
  }
  return arm.state==ARM_ACTION_DONE;
}
#endif
void ArmAction1_Update(uint32_t now) { assert(now == tick); }
void ArmAction1_Stop(void) { arm_stops++; arm.state = ARM_ACTION_STOPPED; }
const ArmAction1Status *ArmAction1_GetStatus(void) { return &arm; }

static void Reset(void)
{
  tick = 0U;
  memset(&route, 0, sizeof(route));
  memset(&chassis, 0, sizeof(chassis));
  chassis.stop_confirmed = true;
  hold_map_start = false;
  map_starts = map_updates = pauses = resumes = arm_zeros = 0U;
  arm_executes = arm_retracts = arm_stops = wheel_stops = 0U;
#if TASK1_ROUTE_YOLO
  qr_received=qr_ack_enabled=false;
  task1_prepares=task1_starts=obstacle_hold_checks=0U;
  task1_state=TASK1_SEQUENCE_IDLE;
  memset(&board,0,sizeof(board));
#endif
  ArmChassisSequence_Init();
}
static void Step(void) { tick++; ArmChassisSequence_Update(tick); }

#if TASK3_ROUTE_YOLO
static void CheckTask3Handoff(bool stop)
{
  Reset();
  memset(&task3,0,sizeof(task3));
  task2_done=true;
  task3_done=false;
  task3_starts=task3_stops=task3_resumes=0U;
  board.qr_valid=true;
  board.qr[2]=3U;
  assert(ArmChassisSequence_Start(steps,step_count));
  Step();
  route.step_index=TASK2_ROUTE_STEP_INDEX;
  route.state=MAP_PAUSED;
  chassis.stop_confirmed=true;
  Step();
  assert(route.step_index==TASK2_ROUTE_STEP_INDEX+1U && pauses==2U);
  route.step_index=TASK3_ROUTE_STEP_INDEX-1U;
  route.state=MAP_MOVING;
  arm.state=ARM_ACTION_DONE;
  Step();
  assert(task3_starts==0U);
  route.step_index=TASK3_ROUTE_STEP_INDEX;
  route.state=MAP_PAUSED;
  chassis.stop_confirmed=true;
  Step();
  assert(task3_starts==1U && task3_resumes==0U);
  task3.state=TASK3_DONE; /* Alignment alone must never resume the map. */
  Step();
  assert(task3_resumes==0U && route.state==MAP_PAUSED);
  if (stop)
  {
    ArmChassisSequence_Stop();
    assert(task3_stops==1U && task3_resumes==0U && route.state==MAP_FAULT);
  }
  else
  {
    task3_done=true;
    Step();
    assert(task3_resumes==1U && route.state==MAP_START_STEP);
  }
}
#endif

int main(void)
{
  unsigned old_updates, old_retracts;
  Reset();
  Step();
  assert(arm_zeros == 0U && map_starts == 0U && arm_executes == 0U);
  assert(ArmChassisSequence_Start(steps, step_count));
  assert(arm_zeros == 1U && map_starts == 1U && pauses == 1U);
  assert(arm_executes == 0U && ArmChassisSequence_GetStatus()->state == ARM_CHASSIS_STARTING);
  Step();
  assert(route.state == MAP_MOVING && route.step_index == 0U);
  assert(arm_executes == 1U && ArmChassisSequence_GetStatus()->state == ARM_CHASSIS_RUNNING);
  route.step_index = 1U; Step();
  assert(arm_retracts == 0U && resumes == 0U);
  route.step_index = 2U; route.state = MAP_PAUSED; chassis.stop_confirmed = true;
#if TASK1_ROUTE_YOLO
  qr_received=true;
#endif
  Step();
  assert(arm_retracts == 0U && resumes == 0U); /* Wait for action 1 to finish. */
#if TASK1_ROUTE_YOLO
  assert(!qr_ack_enabled); /* A code received during the arm move stays queued. */
#endif
  arm.state = ARM_ACTION_DONE; arm.at_action1 = 1U;
  Step();
#if TASK1_ROUTE_YOLO
  assert(arm_retracts==0U && task1_prepares==1U && resumes==0U);
  arm.state=ARM_ACTION_DONE;
  Step();
  assert(arm_retracts==0U && resumes==1U);
#else
  assert(arm_retracts == 1U && resumes == 1U);
#endif
  assert(route.step_index == 2U && route.state == MAP_MOVING);
  assert(ArmChassisSequence_GetStatus()->state == ARM_CHASSIS_FOLLOWING);
  arm.state = ARM_ACTION_DONE; arm.at_action1 = 0U;
  route.state = MAP_DONE; route.step_index = step_count; chassis.stop_confirmed = true;
  Step();
  assert(ArmChassisSequence_GetStatus()->state == ARM_CHASSIS_DONE);
  old_updates = map_updates; old_retracts = arm_retracts; Step();
  assert(map_updates == old_updates && arm_retracts == old_retracts);

  Reset(); assert(ArmChassisSequence_Start(steps, step_count)); Step();
  arm.state = ARM_ACTION_FAULT; Step();
  assert(ArmChassisSequence_GetStatus()->state == ARM_CHASSIS_FAULT);
  assert(wheel_stops > 1U && arm_stops == 1U && !ArmChassisSequence_Start(steps, step_count));
  Reset(); assert(ArmChassisSequence_Start(steps, step_count)); Step();
  ArmChassisSequence_Stop();
  assert(ArmChassisSequence_GetStatus()->state == ARM_CHASSIS_STOPPED);
  assert(arm_stops == 1U && wheel_stops > 1U);
#if TASK1_ROUTE_YOLO
  Reset(); assert(ArmChassisSequence_Start(steps,step_count)); Step();
  route.step_index=1U; route.state=MAP_MOVING;
  arm.state=ARM_ACTION_DONE; arm.at_action1=1U;
  Step();
  assert(qr_ack_enabled && arm_retracts==0U && resumes==0U);
  qr_received=true;
  Step();
  assert(arm_retracts==0U && task1_prepares==1U && resumes==0U && !chassis.stop_confirmed);
  route.step_index=2U; route.state=MAP_PAUSED; chassis.stop_confirmed=true;
  Step();
  assert(resumes==0U && arm_retracts==0U);
  arm.state=ARM_ACTION_DONE;
  Step();
  assert(resumes==1U && arm_retracts==0U);
  route.step_index=7U;
  tick+=ARM_ACTION1_POLL_MS;
  Step();
  assert(obstacle_hold_checks==1U);
  route.state=MAP_START_STEP;
  hold_map_start=true;
  tick+=ARM_ACTION1_POLL_MS;
  Step();
  assert(obstacle_hold_checks==2U);
  hold_map_start=false;
  route.step_index=TASK1_EXTRA_ZERO_STEP_INDEX;
  route.state=MAP_TURNING;
  tick+=ARM_ACTION1_POLL_MS;
  Step();
  assert(obstacle_hold_checks==3U);
  route.step_index=TASK1_TASK_STEP_INDEX-TASK1_POST_TURN_LEFT_STEP_COUNT-1U;
  route.state=MAP_TURNING;
  tick+=ARM_ACTION1_POLL_MS;
  Step(); Step();
  assert(obstacle_hold_checks==4U);
  assert(task1_prepares==1U && task1_starts==0U);
  route.step_index=TASK1_TASK_STEP_INDEX; route.state=MAP_PAUSED; chassis.stop_confirmed=true;
  Step();
  assert(task1_starts==1U && task1_prepares==1U);
#if R41_BALL_ONLY
  task1_state=TASK1_SEQUENCE_DONE;
  Step();
  assert(resumes==2U && arm_retracts==0U && arm.at_action1);
  route.state=MAP_DONE; route.step_index=step_count; chassis.stop_confirmed=true;
  Step();
  assert(ArmChassisSequence_GetStatus()->state==ARM_CHASSIS_DONE);
  puts("R41_BallOnly: route resumes and finishes with the arm raised PASS");
#endif

  Reset(); assert(ArmChassisSequence_Start(steps,step_count)); Step();
  route.step_index=2U; route.state=MAP_PAUSED; chassis.stop_confirmed=true;
  arm.state=ARM_ACTION_DONE; arm.at_action1=1U;
  Step();
  tick+=59998U;
  Step();
  assert(route.state==MAP_PAUSED && qr_ack_enabled && resumes==0U && arm_retracts==0U);
  Step();
  assert(ArmChassisSequence_GetStatus()->error==ARM_CHASSIS_ERROR_QR);
  assert(route.state==MAP_FAULT && resumes==0U && arm_retracts==0U);
  assert(!qr_ack_enabled);
  puts("R41: QR goes straight to Task1 view, travel holds it, first turn sends no arm move PASS");
#endif
  puts("arm_chassis_teach: first forward + arm goal; step-2 finish -> home + step 3; faults and stop PASS");
#if TASK3_ROUTE_YOLO
  CheckTask3Handoff(false);
  CheckTask3Handoff(true);
  puts("Task 3 route handoff: PASS");
#endif
  return 0;
}
