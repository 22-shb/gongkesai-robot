#include "arm_chassis_sequence.h"
#include "chassis_motion.h"
#include "drivebase.h"
#if TASK1_ROUTE_YOLO
#include "chassis_task1.h"
#include "imu.h"
#include "task1_board.h"
#include "task1_sequence.h"
#endif
#if TASK2_ROUTE_YOLO
#include "task2_board.h"
#endif
#if TASK3_ROUTE_YOLO
#include "task3_board.h"
#endif
#include <string.h>
static ArmChassisStatus sequence;
#if TASK1_ROUTE_YOLO
#define TASK1_QR_WAIT_TIMEOUT_MS 60000U
static uint32_t qr_wait_tick;
static bool qr_waiting, opening_view_started;
#endif
#if ARM_CHASSIS_TEACH_MODE
static uint32_t arm_hold_tick;
#endif
static void StopChassis(void)
{
  MapPath_Abort(MAP_FAULT_MOTOR);
  ChassisMotion_RequestStop();
  sequence.chassis_stop_status = ChassisMotion_Service(HAL_GetTick());
}
#if TASK1_ROUTE_YOLO
static void StopTask1(void)
{
  Task1SequenceState state=Task1Sequence_State();
  Task1Board_SetQrAckEnabled(false);
#if TASK2_ROUTE_YOLO
  Task2Board_Stop();
#endif
#if TASK3_ROUTE_YOLO
  Task3Board_Stop();
#endif
  if (state==TASK1_SEQUENCE_WAIT_ARM || state==TASK1_SEQUENCE_SINGLE ||
      state==TASK1_SEQUENCE_RETRACT || state==TASK1_SEQUENCE_PREP_VIEW) Task1Sequence_Stop();
}
#endif
static void Fail(ArmChassisError error)
{
  sequence.state = ARM_CHASSIS_FAULT;
  sequence.error = error;
#if TASK1_ROUTE_YOLO
  StopTask1();
#endif
  StopChassis();
#if ARM_CHASSIS_TEACH_MODE
  ArmAction1_Stop();
#endif
}
void ArmChassisSequence_Init(void)
{
  memset(&sequence, 0, sizeof(sequence));
  sequence.state = ARM_CHASSIS_WAIT_START;
#if TASK1_ROUTE_YOLO
  qr_waiting=opening_view_started=false;
#endif
#if ARM_CHASSIS_TEACH_MODE
  ArmAction1_Init();
  arm_hold_tick = HAL_GetTick();
#endif
}
const ArmChassisStatus *ArmChassisSequence_GetStatus(void) { return &sequence; }
bool ArmChassisSequence_Start(const MapStep *steps, uint16_t count)
{
  chassis_motion_status_t chassis;
  if (sequence.state != ARM_CHASSIS_WAIT_START) { return false; }
  if (steps == NULL || count == 0U
#if ARM_CHASSIS_TEACH_MODE
      || count <= 2U
#endif
      )
  { Fail(ARM_CHASSIS_ERROR_ROUTE); return false; }
#if TASK1_ROUTE_YOLO
  if (count<=TASK1_TASK_STEP_INDEX ||
      steps[TASK1_TASK_STEP_INDEX-1U].type!=MAP_TURN_ABSOLUTE ||
      steps[TASK1_TASK_STEP_INDEX].type!=MAP_TASK1)
  { Fail(ARM_CHASSIS_ERROR_ROUTE); return false; }
#if TASK2_ROUTE_YOLO
  if (count<=TASK2_ROUTE_STEP_INDEX || steps[TASK2_ROUTE_STEP_INDEX].type!=MAP_PA1_PULSE_MS)
  { Fail(ARM_CHASSIS_ERROR_ROUTE); return false; }
#endif
#endif
#if TASK3_ROUTE_YOLO
  if (count<=TASK3_ROUTE_STEP_INDEX ||
      (steps[TASK3_ROUTE_STEP_INDEX-1U].type!=MAP_STRAFE &&
       !(steps[TASK3_ROUTE_STEP_INDEX-1U].type==MAP_MOVE_XY_CLOSED_LOOP &&
         steps[TASK3_ROUTE_STEP_INDEX-1U].value1==0.0f &&
         steps[TASK3_ROUTE_STEP_INDEX-1U].value2>0.0f)) ||
      steps[TASK3_ROUTE_STEP_INDEX].type!=MAP_FORWARD)
  { Fail(ARM_CHASSIS_ERROR_ROUTE); return false; }
#endif
  ChassisMotion_RequestStop();
  sequence.chassis_stop_status = ChassisMotion_Service(HAL_GetTick());
  ChassisMotion_GetStatus(&chassis);
  if (sequence.chassis_stop_status != HAL_OK || chassis.fault_latched || !chassis.stop_confirmed ||
      chassis.stop_pending || chassis.motion_pending)
  { Fail(ARM_CHASSIS_ERROR_CHASSIS); return false; }
#if ARM_CHASSIS_TEACH_MODE
  /* PA0 is the human confirmation of the physical zero pose. No driver zero. */
  if (!ArmAction1_ConfirmZero())
  { Fail(ARM_CHASSIS_ERROR_ARM); return false; }
#endif
  if (!drive_init()) { Fail(ARM_CHASSIS_ERROR_CHASSIS); return false; }
  if (!MapPath_Start(steps, count, HAL_GetTick()))
  { Fail(ARM_CHASSIS_ERROR_ROUTE); return false; }
#if ARM_CHASSIS_TEACH_MODE
  if (!MapPath_PauseAfter(2U))
  { Fail(ARM_CHASSIS_ERROR_ROUTE); return false; }
#endif
  sequence.state = ARM_CHASSIS_STARTING;
  return true;
}
void ArmChassisSequence_Stop(void)
{
  if (sequence.state == ARM_CHASSIS_STOPPED || sequence.state == ARM_CHASSIS_FAULT)
  { return; }
  sequence.state = ARM_CHASSIS_STOPPED;
#if TASK1_ROUTE_YOLO
  StopTask1();
#endif
  StopChassis();
#if ARM_CHASSIS_TEACH_MODE
  ArmAction1_Stop();
#endif
}
#if TASK1_ROUTE_YOLO
static void UpdateTask1(void)
{
  float forward,left;
  Task1SequenceState task_state;
  const ArmAction1Status *arm=ArmAction1_GetStatus();
  if (!imu_is_valid_at(HAL_GetTick()))
  {
    MapPath_Abort(MAP_FAULT_IMU);
    Fail(ARM_CHASSIS_ERROR_ROUTE);
    return;
  }
  task_state=Task1Sequence_State();
  if (task_state==TASK1_SEQUENCE_IDLE && arm->state==ARM_ACTION_MOVING)
  {
    HAL_StatusTypeDef health=ChassisMotion_PollHealth(HAL_GetTick());
    if (health!=HAL_OK && health!=HAL_BUSY)
    { Fail(ARM_CHASSIS_ERROR_CHASSIS); return; }
    ArmAction1_Update(HAL_GetTick());
    if (arm->state==ARM_ACTION_FAULT || arm->state==ARM_ACTION_STOPPED)
      Fail(ARM_CHASSIS_ERROR_ARM);
    return;
  }
  if ((task_state==TASK1_SEQUENCE_IDLE || task_state==TASK1_SEQUENCE_PREP_VIEW) &&
      !Task1Sequence_Start(TASK1_FORWARD_MM,HAL_GetTick()))
  { Fail(ARM_CHASSIS_ERROR_TASK1); return; }
  Task1Sequence_Update(HAL_GetTick());
  task_state=Task1Sequence_State();
  if (task_state==TASK1_SEQUENCE_FAULT || task_state==TASK1_SEQUENCE_STOPPED)
  { Fail(ARM_CHASSIS_ERROR_TASK1); return; }
  if (task_state==TASK1_SEQUENCE_DONE)
  {
    if (!Task1Sequence_GetTravel(&forward,&left) ||
        !MapPath_ResumeTask1(forward,left,HAL_GetTick()))
    { Fail(ARM_CHASSIS_ERROR_TASK1); return; }
#if TASK2_ROUTE_YOLO
    if (!MapPath_PauseAfter(TASK2_ROUTE_STEP_INDEX)) Fail(ARM_CHASSIS_ERROR_ROUTE);
#endif
  }
}
#endif
#if TASK2_ROUTE_YOLO
static void UpdateTask2(const chassis_motion_status_t *chassis)
{
  uint32_t now = HAL_GetTick();
  if (!imu_is_valid_at(now) || !chassis->stop_confirmed ||
      chassis->stop_pending || chassis->motion_pending || Task2Board_Failed())
  { Fail(ARM_CHASSIS_ERROR_TASK2); return; }
  if (!Task2Board_Active() && !Task2Board_Done())
  {
    const VisionAlign *vision = Task1Board_Status();
    if (!Task2Board_Start(vision->qr_valid ? vision->qr[1] : 0U, now))
    { Fail(ARM_CHASSIS_ERROR_TASK2); return; }
  }
  Task2Board_Update(HAL_GetTick());
  if (Task2Board_Failed())
  { Fail(ARM_CHASSIS_ERROR_TASK2); return; }
  if (Task2Board_Done())
  {
    if (!MapPath_CompleteTask2(HAL_GetTick()))
    { Fail(ARM_CHASSIS_ERROR_TASK2); return; }
#if TASK3_ROUTE_YOLO
    if (!MapPath_PauseAfter(TASK3_ROUTE_STEP_INDEX)) Fail(ARM_CHASSIS_ERROR_ROUTE);
#endif
  }
}
#endif
#if TASK3_ROUTE_YOLO
static void UpdateTask3(void)
{
  uint32_t now = HAL_GetTick();
  float forward_mm;
  if (!imu_is_valid_at(now) || task3.state==TASK3_FAULT)
  { Fail(ARM_CHASSIS_ERROR_TASK3); return; }
  if (task3.state==TASK3_IDLE)
  {
    const VisionAlign *vision=Task1Board_Status();
    chassis_motion_status_t chassis;
    ChassisMotion_GetStatus(&chassis);
    if (!chassis.stop_confirmed || chassis.stop_pending || chassis.motion_pending ||
        !Task3Board_Start(vision->qr_valid ? vision->qr[2] : 0U, now))
    { Fail(ARM_CHASSIS_ERROR_TASK3); return; }
  }
  Task3Board_Service();
  if (task3.state==TASK3_FAULT || (Task3Board_Done() &&
      (!Task3Board_GetTravel(&forward_mm) || !MapPath_ResumeTask3(forward_mm,HAL_GetTick()))))
    Fail(ARM_CHASSIS_ERROR_TASK3);
}
#endif
void ArmChassisSequence_Update(uint32_t now_ms)
{
  /* Keep the map snapshot off the 1 KiB MCU stack. */
  static MapStatus route;
  chassis_motion_status_t chassis;
#if ARM_CHASSIS_TEACH_MODE
  const ArmAction1Status *arm;
  bool opening_ready;
#endif
  HAL_StatusTypeDef result = ChassisMotion_Service(now_ms);
  if (sequence.state == ARM_CHASSIS_WAIT_START ||
      sequence.state == ARM_CHASSIS_STOPPED || sequence.state == ARM_CHASSIS_FAULT)
  { return; }
  ChassisMotion_GetStatus(&chassis);
  if (result != HAL_OK || chassis.fault_latched)
  { Fail(ARM_CHASSIS_ERROR_CHASSIS); return; }
  if (sequence.state == ARM_CHASSIS_STARTING ||
      sequence.state == ARM_CHASSIS_RUNNING ||
      sequence.state == ARM_CHASSIS_FOLLOWING)
  {
    MapPath_Update(HAL_GetTick());
    MapPath_GetStatus(&route);
    if (route.state == MAP_FAULT
#if !ARM_CHASSIS_TEACH_MODE
        || route.state == MAP_PAUSED
#endif
        )
    { Fail(ARM_CHASSIS_ERROR_ROUTE); return; }
#if TASK3_ROUTE_YOLO
    if (route.state==MAP_PAUSED && route.step_index==TASK3_ROUTE_STEP_INDEX)
    {
      UpdateTask3();
      return;
    }
#endif
#if TASK2_ROUTE_YOLO
    if (route.state==MAP_PAUSED && route.step_index==TASK2_ROUTE_STEP_INDEX)
    {
      UpdateTask2(&chassis);
      return;
    }
#endif
#if TASK1_ROUTE_YOLO
    if (route.state==MAP_PAUSED && route.step_index==TASK1_TASK_STEP_INDEX)
    {
      UpdateTask1();
      return;
    }
#endif
    if (route.state == MAP_MOVING || route.state == MAP_TURNING ||
        route.state == MAP_ARCING || route.state == MAP_ALIGNING)
    {
      if (sequence.state == ARM_CHASSIS_STARTING)
      {
#if ARM_CHASSIS_TEACH_MODE
        /* The first chassis move has been dispatched; send the arm goal now. */
#if TASK1_ROUTE_YOLO
        if (!ArmAction1_ExecuteFromZeroShoulderFirst())
#else
        if (!ArmAction1_Execute())
#endif
        { Fail(ARM_CHASSIS_ERROR_ARM); return; }
#endif
        sequence.state = ARM_CHASSIS_RUNNING;
      }
    }
  }
  else { MapPath_GetStatus(&route); }
  if (route.state == MAP_DONE
#if ARM_CHASSIS_TEACH_MODE
      || route.state == MAP_PAUSED
#endif
      )
  {
    drive_update(HAL_GetTick());
    result = ChassisMotion_PollHealth(HAL_GetTick());
    ChassisMotion_GetStatus(&chassis);
    if ((result != HAL_OK && result != HAL_BUSY) || chassis.fault_latched)
    { Fail(ARM_CHASSIS_ERROR_CHASSIS); return; }
#if !ARM_CHASSIS_TEACH_MODE
    if (chassis.stop_confirmed && !chassis.stop_pending && !chassis.motion_pending)
    { sequence.state = ARM_CHASSIS_DONE; }
    else if (sequence.state == ARM_CHASSIS_DONE)
    { Fail(ARM_CHASSIS_ERROR_CHASSIS); }
#endif
  }
#if ARM_CHASSIS_TEACH_MODE
  ArmAction1_Update(HAL_GetTick());
  arm = ArmAction1_GetStatus();
  if (arm->state == ARM_ACTION_FAULT || arm->state == ARM_ACTION_STOPPED)
  { Fail(ARM_CHASSIS_ERROR_ARM); return; }
  if ((arm->state == ARM_ACTION_READY || arm->state == ARM_ACTION_DONE) &&
      HAL_GetTick() - arm_hold_tick >= ARM_ACTION1_POLL_MS)
  {
#if TASK1_ROUTE_YOLO
    /* Keep the same hold policy across the obstacle approach and its step boundaries. */
    bool opening_travel = opening_view_started && route.step_index<TASK1_TASK_STEP_INDEX &&
        (route.state==MAP_MOVING || route.state==MAP_START_STEP || route.state==MAP_TURNING);
    bool travel_hold = arm->state==ARM_ACTION_DONE &&
        (route.state==MAP_MOVING || opening_travel);
    if (!(travel_hold ? ArmAction1_VerifyTravelHold(opening_travel) : ArmAction1_VerifyHold()))
#else
    if (!ArmAction1_VerifyHold())
#endif
    { Fail(ARM_CHASSIS_ERROR_ARM); return; }
    arm_hold_tick = HAL_GetTick();
  }
  ChassisMotion_GetStatus(&chassis);
  if (chassis.fault_latched)
  { Fail(ARM_CHASSIS_ERROR_CHASSIS); return; }
  if (route.state == MAP_PAUSED && route.step_index != 2U)
  { Fail(ARM_CHASSIS_ERROR_ROUTE); return; }
#if TASK1_ROUTE_YOLO
  if (sequence.state==ARM_CHASSIS_RUNNING && !opening_view_started &&
      arm->state==ARM_ACTION_DONE && arm->at_action1)
  {
    Task1Board_SetQrAckEnabled(true);
    if (Task1Board_QrReady())
    {
      if (!Task1Sequence_PrepareObservation(true)) { Fail(ARM_CHASSIS_ERROR_TASK1); return; }
      opening_view_started=true;
    }
  }
  if (route.state==MAP_PAUSED && route.step_index==2U && !opening_view_started)
  {
    uint32_t now=HAL_GetTick();
    if (!qr_waiting) { qr_waiting=true; qr_wait_tick=now; }
    if (Task1Board_Status()->state==ALIGN_FAULT || now-qr_wait_tick>=TASK1_QR_WAIT_TIMEOUT_MS)
      Fail(ARM_CHASSIS_ERROR_QR);
    return;
  }
#endif
  opening_ready=sequence.state==ARM_CHASSIS_RUNNING && route.state==MAP_PAUSED &&
#if TASK1_ROUTE_YOLO
      opening_view_started && arm->state==ARM_ACTION_DONE &&
#else
      arm->state==ARM_ACTION_DONE && arm->at_action1 &&
#endif
      chassis.stop_confirmed && !chassis.stop_pending && !chassis.motion_pending;
  if (opening_ready)
  {
#if !TASK1_ROUTE_YOLO
    if (!ArmAction1_Retract())
    { Fail(ARM_CHASSIS_ERROR_ARM); return; }
#endif
    if (!MapPath_Resume(HAL_GetTick()))
    { Fail(ARM_CHASSIS_ERROR_ROUTE); return; }
#if TASK1_ROUTE_YOLO
    if (!MapPath_PauseAfter(TASK1_TASK_STEP_INDEX))
    { Fail(ARM_CHASSIS_ERROR_ROUTE); return; }
#endif
    sequence.state = ARM_CHASSIS_FOLLOWING;
    MapPath_Update(HAL_GetTick());
    MapPath_GetStatus(&route);
    if (route.state == MAP_FAULT)
    { Fail(ARM_CHASSIS_ERROR_ROUTE); return; }
  }
  if (route.state == MAP_DONE && sequence.state == ARM_CHASSIS_FOLLOWING &&
      arm->state == ARM_ACTION_DONE && (!arm->at_action1
#if TASK2_ROUTE_YOLO
          || Task2Board_Done()
#elif R41_BALL_ONLY
          || Task1Sequence_State()==TASK1_SEQUENCE_DONE
#endif
          ) &&
      chassis.stop_confirmed && !chassis.stop_pending && !chassis.motion_pending)
  { sequence.state = ARM_CHASSIS_DONE; }
  else if (sequence.state == ARM_CHASSIS_DONE &&
           (!chassis.stop_confirmed || chassis.stop_pending || chassis.motion_pending))
  { Fail(ARM_CHASSIS_ERROR_CHASSIS); }
#endif
}
