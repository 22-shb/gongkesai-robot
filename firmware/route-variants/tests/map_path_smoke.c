#include "map_path.h"
#include "chassis_task1.h"
#include "chassis_motion.h"
#include "motion_control.h"
#include "turn_control.h"
#include "turn_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#if TASK1_ROUTE_YOLO
void ZDT_SetWheelReadRetryBudget(uint8_t retries) { (void)retries; }
#endif

static GPIO_PinState pa1_level;
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  assert(port == GPIOA && pin == GPIO_PIN_1);
  pa1_level = state;
}
static uint32_t tick;
static MapStep commands[20];
static const MapStep *test_active_steps = map_path_steps;
static unsigned int command_count, stop_count, enable_count;
static unsigned int straight_closed_loop_count;
static HAL_StatusTypeDef command_result, wait_result, enable_result, health_result;
static chassis_motion_status_t chassis;
static turn_status_t turn;
static MotionStatus motion;
static ArcStatus arc;
static uint32_t wait_timeout;
static float fake_yaw_deg;
static float last_straight_yaw_target;
static float fake_rate;
float imu_get_gyro_z_dps(void) { return fake_rate; }
bool imu_has_gyro_z(void) { return true; }

float angle_wrap_180(float deg)
{
  while (deg >= 180.0f) { deg -= 360.0f; }
  while (deg < -180.0f) { deg += 360.0f; }
  return deg;
}

uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { (void)ms; assert(!"map executor must not sleep"); }
HAL_StatusTypeDef ChassisMotion_EnableAndVerify(void)
{
  enable_count++;
  return enable_result;
}
void ChassisMotion_GetStatus(chassis_motion_status_t *status) { *status = chassis; }
void ChassisMotion_RequestStop(void)
{
  stop_count++;
  chassis.stop_pending = true;
}
HAL_StatusTypeDef ChassisMotion_PollHealth(uint32_t now_ms)
{
  (void)now_ms;
  return health_result;
}
static HAL_StatusTypeDef Record(MapStepType type, float a, float b, uint16_t rpm)
{
  assert(command_count < 20U);
  commands[command_count++] = (MapStep){type, a, b, rpm};
  return command_result;
}
HAL_StatusTypeDef ChassisMotion_ForwardDistanceMm(float mm, uint16_t rpm,
                                                  uint8_t acceleration)
{
  assert(acceleration == CHASSIS_MOTION_EMM_ACCEL_GRADE);
  return Record(MAP_FORWARD_POSITION, mm, 0.0f, rpm);
}
MotionResult drive_straight_mm(float distance_mm, float target_yaw_deg,
                               float max_rpm)
{
  last_straight_yaw_target = target_yaw_deg;
  straight_closed_loop_count++;
  motion.state = MOTION_STATE_RUNNING;
  motion.result = MOTION_RESULT_RUNNING;
  motion.target_distance_mm = distance_mm;
  motion.target_yaw_deg = target_yaw_deg;
  return (Record(MAP_FORWARD, distance_mm, 0.0f,
                 (uint16_t)max_rpm) == HAL_OK) ?
         MOTION_RESULT_RUNNING : MOTION_RESULT_DRIVE_FAULT;
}
MotionResult drive_vector_mm(float forward, float left, float yaw, float rpm)
{
  last_straight_yaw_target=yaw;
  motion.state=MOTION_STATE_RUNNING; motion.result=MOTION_RESULT_RUNNING;
  motion.target_distance_mm=hypotf(forward,left); motion.target_yaw_deg=yaw;
  return Record(MAP_MOVE_XY_CLOSED_LOOP,forward,left,(uint16_t)rpm)==HAL_OK ?
      MOTION_RESULT_RUNNING : MOTION_RESULT_DRIVE_FAULT;
}
void motion_get_status(MotionStatus *status) { *status = motion; }
void motion_update(uint32_t now_ms) { (void)now_ms; }
void motion_stop(void)
{
  motion.state = MOTION_STATE_IDLE;
  motion.result = MOTION_RESULT_IDLE;
}
float imu_get_yaw_deg(void) { return fake_yaw_deg; }
void drive_update(uint32_t now_ms) { (void)now_ms; }
bool drive_is_healthy(uint32_t now_ms)
{
  (void)now_ms;
  return true;
}
HAL_StatusTypeDef ChassisMotion_StrafeDistanceMm(float mm, uint16_t rpm,
                                                 uint8_t acceleration)
{
  assert(acceleration == CHASSIS_MOTION_EMM_ACCEL_GRADE);
  return Record(MAP_STRAFE, mm, 0.0f, rpm);
}
HAL_StatusTypeDef ChassisMotion_MoveMm(float forward, float strafe, uint16_t rpm,
                                       uint8_t acceleration)
{
  assert(acceleration == CHASSIS_MOTION_EMM_ACCEL_GRADE);
  return Record(MAP_MOVE_XY, forward, strafe, rpm);
}
HAL_StatusTypeDef ChassisMotion_ArcRight(float angle, float center_radius,
                                         float rotation_radius, uint16_t rpm,
                                         uint8_t acceleration)
{
  assert(acceleration == CHASSIS_MOTION_EMM_ACCEL_GRADE);
  assert(fabsf(rotation_radius - 250.0f) < 0.001f);
  return Record(MAP_ARC_RIGHT, angle, center_radius, rpm);
}
void arc_init(void) { memset(&arc, 0, sizeof(arc)); }
void arc_stop(void) { if (arc.state != ARC_STATE_FAULT) arc.state = ARC_STATE_IDLE; }
void arc_get_status(ArcStatus *status) { *status = arc; }
void arc_update(uint32_t now) { (void)now; }
bool arc_start_right(float angle, float radius, float rotation, float rpm, float heading, uint32_t now)
{
  (void)now; assert(rotation == 250.0f);
  arc.state = ARC_STATE_RUNNING; arc.target_heading_deg = heading;
  arc.target_center_mm = angle * 0.0174532925f * radius;
  arc.forward_rpm = 28.333334f;
  return Record(MAP_ARC_RIGHT, angle, radius, (uint16_t)rpm) == HAL_OK;
}
HAL_StatusTypeDef Turn_StartRelative(float deg, uint16_t rpm)
{
  turn.state = TURN_STATE_PREPARING;
  return Record(MAP_TURN_RELATIVE, deg, 0.0f, rpm);
}
void Turn_Stop(void) { turn.stop_requested = true; }
void Turn_GetStatus(turn_status_t *status) { *status = turn; }
void ChassisMotion_BeginWait(uint32_t timeout) { wait_timeout = timeout; }
HAL_StatusTypeDef ChassisMotion_PollMoveDone(uint32_t now_ms)
{
  (void)now_ms;
  return wait_result;
}
uint32_t ChassisMotion_MoveDurationMs(float mm, uint16_t rpm)
{
  assert((rpm == 60U) || (rpm == 40U) || (rpm == 50U) || (rpm == 100U) || (rpm == 110U));
  return (uint32_t)(fabsf(mm) * 10.0f + 2000.0f);
}
static MapStatus Status(void)
{
  MapStatus status;
  MapPath_GetStatus(&status);
  return status;
}
static void Reset(void)
{
  test_active_steps = map_path_steps;
  tick = 0U;
  command_count = stop_count = enable_count = 0U;
  straight_closed_loop_count = 0U;
  fake_yaw_deg = 12.5f;
  fake_rate = 0.0f;
  command_result = enable_result = health_result = HAL_OK;
  wait_result = HAL_BUSY;
  (void)memset(&chassis, 0, sizeof(chassis));
  (void)memset(&turn, 0, sizeof(turn));
  (void)memset(&motion, 0, sizeof(motion));
  MapPath_Init();
}
static void Update(void)
{
  tick += 20U;
  MapPath_OnImuSample(tick);
  MapPath_Update(tick);
}
static void TestCompleteConfiguredTenSteps(void)
{
  static const MapStep expected[] =
  {
    {MAP_FORWARD_POSITION, 650.0f, 0.0f, 110U},
    {MAP_STRAFE, 580.0f, 0.0f, 110U},
    {MAP_MOVE_XY, 141.421356f, 141.421356f, 110U},
    {MAP_FORWARD_POSITION, 840.0f, 0.0f, 40U},
    {MAP_TURN_RELATIVE, -0.5f, 0.0f, 5U},
    {MAP_STRAFE, 845.0f, 0.0f, 110U},
    {MAP_FORWARD_POSITION, 920.0f, 0.0f, 110U},
    {MAP_STRAFE, -30.0f, 0.0f, 110U},
    {MAP_TURN_RELATIVE, -89.5f, 0.0f, 110U},
    {MAP_STRAFE, 40.0f, 0.0f, 110U},
    {MAP_FORWARD, 2950.0f, 0.0f, 110U},
    {MAP_STRAFE, -30.0f, 0.0f, 110U},
    {MAP_TURN_RELATIVE, -89.25f, 0.0f, 40U},
    {MAP_FORWARD, 2550.0f, 0.0f, 110U}
  };
  unsigned int i;
  static const float headings[14] =
      {0, 0, 0, 0, 0, 0, 0, 0, 89.5f, 89.5f, 89.5f, 89.5f, 178.75f, 178.75f};
  Reset();
  fake_yaw_deg = 0.0f;
  assert(map_path_step_count == 14U);
  assert(map_path_steps[8].type == MAP_TURN_ABSOLUTE && map_path_steps[8].rpm == 110U);
  assert(map_path_steps[12].type == MAP_TURN_ABSOLUTE && map_path_steps[12].rpm == 40U);
  assert(MapPath_Start(map_path_steps, map_path_step_count, tick));
  tick = 100U;
  MapPath_Update(tick);
  assert(command_count == 0U && enable_count == 0U);
  for (i = 0U; i < 14U; i++)
  {
    wait_result = HAL_BUSY;
    chassis.stop_pending = false;
    chassis.stop_confirmed = false;
    if (i == 4U) fake_yaw_deg = 0.5f;
    Update();
    assert(command_count == i + 1U);
    assert(fabsf(Status().planned_heading_deg - headings[i]) < 0.001f);
    assert(fabsf(Status().current_heading_deg + fake_yaw_deg) < 0.001f);
    assert(fabsf(Status().heading_error_deg -
                 angle_wrap_180(headings[i] + fake_yaw_deg)) < 0.001f);
    assert(commands[i].type == expected[i].type);
    assert(fabsf(commands[i].value1 - expected[i].value1) < 0.001f);
    assert(fabsf(commands[i].value2 - expected[i].value2) < 0.001f);
    assert(commands[i].rpm == expected[i].rpm);
    Update();
    assert(Status().step_index == i && command_count == i + 1U);
    if ((expected[i].type == MAP_TURN_RELATIVE) ||
        (expected[i].type == MAP_ARC_RIGHT))
    {
      if (expected[i].type == MAP_ARC_RIGHT)
      {
        assert(Status().state == MAP_ARCING);
        assert(fabsf(Status().arc_forward_rpm - 28.333334f) < 0.001f);
      }
      arc.state = ARC_STATE_DONE;
      turn.state = TURN_STATE_DONE;
      fake_yaw_deg = -headings[i];
      Update();
      assert(Status().step_index == i); /* Stop must finish before next step. */
      chassis.stop_confirmed = true;
    }
    else if (expected[i].type == MAP_FORWARD)
    {
      motion.state = MOTION_STATE_DONE;
      motion.result = MOTION_RESULT_DONE;
    }
    else
    {
      if (i == 2U) { assert(wait_timeout >= 4828U); }
      wait_result = HAL_OK;
      Update();
      assert(Status().step_index == i && chassis.stop_pending);
      Update(); /* A pending stop must not permit a new segment. */
      assert(Status().step_index == i && command_count == i + 1U);
      chassis.stop_pending = false;
      chassis.stop_confirmed = true;
    }
    Update();
    assert(Status().step_index == i + 1U);
  }
  assert(Status().state == MAP_DONE && command_count == 14U);
  assert(Status().planned_heading_deg == 178.75f);
  puts("map planned headings: 0 0 0 0 0 0 0 0 +89.5 +89.5 +89.5 +89.5 +178.75 +178.75");
  assert(straight_closed_loop_count == 2U);
  assert(enable_count == 1U && stop_count == 9U);
  Update();
  assert(command_count == 14U);
}
static void FinishCurrentStep(void)
{
  MapStepType type = test_active_steps[Status().step_index].type;
  if ((type == MAP_ARC_RIGHT) || (type == MAP_TURN_ABSOLUTE))
  {
    fake_yaw_deg = -Status().planned_heading_deg;
    arc.state = ARC_STATE_DONE;
    turn.state = TURN_STATE_DONE;
    chassis.stop_pending = true;
    chassis.stop_confirmed = false;
    Update();
    assert(Status().state == ((type == MAP_ARC_RIGHT) ? MAP_ARCING : MAP_TURNING));
    chassis.stop_pending = false;
    chassis.stop_confirmed = true;
  }
  else if (type == MAP_FORWARD)
  {
    motion.state = MOTION_STATE_DONE;
    motion.result = MOTION_RESULT_DONE;
  }
  else
  {
    wait_result = HAL_OK;
    Update();
    assert(chassis.stop_pending);
    chassis.stop_pending = false;
    chassis.stop_confirmed = true;
  }
  Update();
}
static void TestRoutePrefixesAndRestart(void)
{
  uint16_t count, i;
  for (count = 1U; count <= 14U; count++)
  {
    Reset();
    assert(MapPath_Start(map_path_steps, count, tick));
    for (i = 0U; i < count; i++)
    {
      wait_result = HAL_BUSY;
      Update();
      assert(command_count == i + 1U);
      FinishCurrentStep();
    }
    assert(Status().state == MAP_DONE && Status().step_count == count);
    assert(Status().step_index == count);
    assert(Status().planned_heading_deg ==
           ((count >= 13U) ? 178.75f : ((count >= 9U) ? 89.5f : 0.0f)));
    Update(); Update();
    assert(command_count == count);
    assert(MapPath_Start(map_path_steps, 1U, tick));
    assert(Status().planned_heading_deg == 0.0f);
  }
  puts("map prefixes 1..14: DONE without starting the next step");
}
static void TestHeadingWrapAndFailedTurn(void)
{
  const MapStep half_turn[] = {{MAP_ARC_RIGHT, 180.0f, 425.0f, 45U}};
  const MapStep left_turn[] = {{MAP_TURN_RELATIVE, 90.0f, 0.0f, 30U}};
  Reset();
  assert(MapPath_Start(half_turn, 1U, tick));
  fake_yaw_deg = -179.0f;
  Update();
  assert(Status().planned_heading_deg == 180.0f);
  assert(Status().current_heading_deg == 179.0f);
  assert(Status().heading_error_deg == 1.0f);
  fake_yaw_deg = 179.0f;
  Update();
  assert(Status().heading_error_deg == -1.0f);
  fake_yaw_deg = -180.0f;
  arc.state = ARC_STATE_DONE;
  chassis.stop_confirmed = true;
  Update();
  fake_yaw_deg = -180.0f;
  Update();
  assert(Status().planned_heading_deg == 180.0f);
  assert(Status().current_heading_deg == 180.0f);
  assert(Status().heading_error_deg == 0.0f);
  Reset();
  assert(MapPath_Start(left_turn, 1U, tick));
  Update();
  assert(Status().planned_heading_deg == -90.0f);
  turn.state = TURN_STATE_FAULT;
  Update();
  assert(Status().state == MAP_FAULT);
  assert(Status().planned_heading_deg == -90.0f);
  Update();
  assert(Status().step_index == 0U && command_count == 1U);
}
static void TestAbsoluteArcStarts(void)
{
  const MapStep arcs[] = {
    {MAP_ARC_RIGHT, 90.0f, 425.0f, 45U},
    {MAP_ARC_RIGHT, 90.0f, 425.0f, 45U}
  };
  Reset();
  fake_yaw_deg = -2.0f;
  assert(MapPath_Start(arcs, 2U, tick));
  Update();
  assert(commands[0].type == MAP_ARC_RIGHT);
  assert(fabsf(commands[0].value1 - 90.0f) < 0.001f);
  assert(Status().planned_heading_deg == 90.0f);
  fake_yaw_deg = -90.0f;
  arc.state = ARC_STATE_DONE;
  chassis.stop_confirmed = true;
  Update();
  fake_yaw_deg = -92.0f;
  Update();
  assert(command_count == 2U);
  assert(commands[1].type == MAP_ARC_RIGHT);
  assert(fabsf(commands[1].value1 - 90.0f) < 0.001f);
  assert(Status().planned_heading_deg == 180.0f);
  puts("absolute arcs: nominal 90-degree length retained with +90/+180 fixed targets");
  Reset();
  fake_yaw_deg = 0.0f;
  {
    const MapStep half_turn[] = {{MAP_ARC_RIGHT, 180.0f, 425.0f, 45U}};
    assert(MapPath_Start(half_turn, 1U, tick));
    Update();
    assert(commands[0].type == MAP_ARC_RIGHT && commands[0].value1 == 180.0f);
  }
}
static void TestArcOwnershipAndFaultSnapshot(void)
{
  static const MapStep route[] = {{MAP_ARC_RIGHT,90,425,45}};
  Reset(); fake_yaw_deg=0;
  assert(MapPath_Start(route,1,tick)); Update();
  assert(turn.state == TURN_STATE_IDLE && command_count == 1);
  arc.state=ARC_STATE_ALIGNING; arc.forward_rpm=0; Update();
  assert(Status().state==MAP_ALIGNING && command_count==1);
  arc.actual_center_mm=700; arc.state=ARC_STATE_FAULT; arc.fault=ARC_FAULT_DISTANCE;
  Update(); assert(Status().state==MAP_FAULT && Status().fault==MAP_FAULT_ARC_DISTANCE);
  assert(Status().arc.actual_center_mm==700 && Status().arc.fault==ARC_FAULT_DISTANCE);
  Update(); Update(); assert(command_count==1 && Status().step_index==0);
}
static void TestStraightUsesTheoreticalHeading(void)
{
  const MapStep route[] = {
    {MAP_ARC_RIGHT, 90.0f, 425.0f, 45U},
    {MAP_FORWARD, 2250.0f, 0.0f, 50U},
    {MAP_ARC_RIGHT, 90.0f, 425.0f, 45U},
    {MAP_FORWARD, 2150.0f, 0.0f, 50U}
  };
  Reset();
  fake_yaw_deg = 0.0f;
  assert(MapPath_Start(route, 4U, tick));
  Update();
  arc.state = ARC_STATE_DONE;
  chassis.stop_confirmed = true;
  fake_yaw_deg = -90.0f;
  Update();
  fake_yaw_deg = -92.0f; /* Disturb heading after arc completed. */
  Update();
  assert(last_straight_yaw_target == -90.0f);
  fake_yaw_deg = -94.0f;
  Update();
  assert(last_straight_yaw_target == -90.0f && straight_closed_loop_count == 1U);
  motion.state = MOTION_STATE_DONE;
  Update();
  fake_yaw_deg = -90.0f;
  Update();
  arc.state = ARC_STATE_DONE;
  fake_yaw_deg = -180.0f;
  Update();
  fake_yaw_deg = 179.0f; /* Map +181 wraps to -179; target stays map +180. */
  Update();
  assert(last_straight_yaw_target == -180.0f);
  puts("straight targets remain map +90/+180 across drift and wrap: PASS");
}

static void TestNoAdvanceAfterFailure(void)
{
  unsigned int failure;
  for (failure = 0U; failure < 4U; failure++)
  {
    Reset();
    assert(MapPath_Start(map_path_steps, map_path_step_count, tick));
    if (failure == 0U) { enable_result = HAL_ERROR; }
    if (failure == 1U) { command_result = HAL_ERROR; }
    Update();
    if (failure == 2U)
    {
      wait_result = HAL_ERROR;
      Update();
    }
    if (failure == 3U)
    {
      wait_result = HAL_TIMEOUT;
      Update();
    }
    assert(Status().state == MAP_FAULT && stop_count == 1U);
    unsigned int sent = command_count;
    command_result = wait_result = enable_result = HAL_OK;
    Update(); Update();
    assert(command_count == sent && Status().step_index == 0U);
    assert(!MapPath_Start(map_path_steps, map_path_step_count, tick));
  }
}
static void TestImuAndTurnFailures(void)
{
  const MapStep one_turn[] = {{MAP_TURN_RELATIVE, 90.0f, 0.0f, 30U}};
  Reset();
  assert(MapPath_Start(map_path_steps, map_path_step_count, tick));
  tick = 1100U;
  MapPath_Update(tick);
  assert(Status().fault == MAP_FAULT_IMU && command_count == 0U);
  Reset();
  assert(MapPath_Start(map_path_steps, map_path_step_count, tick));
  Update();
  tick += 251U;
  MapPath_Update(tick);
  assert(Status().fault == MAP_FAULT_IMU);
  Reset();
  assert(MapPath_Start(one_turn, 1U, tick));
  Update();
  health_result = HAL_ERROR;
  Update();
  assert(Status().fault == MAP_FAULT_MOTOR);
  Reset();
  assert(MapPath_Start(one_turn, 1U, tick));
  Update();
  turn.state = TURN_STATE_FAULT;
  Update();
  assert(Status().fault == MAP_FAULT_TURN);
  Reset();
  assert(MapPath_Start(one_turn, 1U, tick));
  Update();
  tick += 30001U;
  MapPath_OnImuSample(tick);
  MapPath_Update(tick);
  assert(Status().fault == MAP_FAULT_TIMEOUT);
}
static void TestAbsoluteTurn(void)
{
  /* Appended enum value: permits a behavioural red test before implementation. */
  const MapStep step = {(MapStepType)6, 90.0f, 0.0f, 17U};
  unsigned int i;
  const float starts[] = {2.0f, -2.0f};
  const float residuals[] = {0.09f, 0.11f, 0.3f, 3.0f, 3.01f};
  for (i=0; i<2; i++) {
    Reset(); fake_yaw_deg=-starts[i];
    assert(MapPath_Start(&step,1,tick)); Update();
    assert(Status().state==MAP_TURNING && !Status().arc_status_valid);
    assert(commands[0].type==MAP_TURN_RELATIVE);
    assert(commands[0].value1==-(90.0f-starts[i]) && commands[0].rpm==17);
  }
  for (i=0; i<5; i++) {
    Reset(); fake_yaw_deg=0;
    assert(MapPath_Start(&step,1,tick)); Update();
    turn.state=TURN_STATE_DONE; fake_yaw_deg=-(90.0f-residuals[i]);
    Update(); assert(Status().state==MAP_TURNING && command_count==1);
    chassis.stop_confirmed=true; Update();
    if(i==0) assert(Status().state==MAP_DONE);
    else if(i==4) assert(Status().state==MAP_FAULT && Status().fault==MAP_FAULT_TURN);
    else {
      assert(Status().state==MAP_TURNING && command_count==2);
      assert(commands[1].rpm==5 && fabsf(commands[1].value1+residuals[i])<0.001f);
      turn.state=TURN_STATE_DONE; Update();
      assert(command_count==3);
      turn.state=TURN_STATE_DONE; Update();
      assert(Status().state==MAP_FAULT);
      Update(); assert(command_count==3);
    }
  }
  Reset(); fake_yaw_deg=-90;
  assert(MapPath_Start(&step,1,tick)); Update();
  assert(command_count==0 && chassis.stop_pending);
  chassis.stop_pending=false; chassis.stop_confirmed=true; fake_rate=4;
  for(i=0;i<20;i++) Update();
  assert(Status().state==MAP_TURNING);
  fake_rate=0;
  for(i=0;i<14;i++) Update();
  assert(Status().state==MAP_TURNING);
  for(i=0;i<3;i++) Update();
  assert(Status().state==MAP_DONE && command_count==0);
  {
    const MapStep wrap={(MapStepType)6,-179,0,17};
    Reset(); fake_yaw_deg=-179;
    assert(MapPath_Start(&wrap,1,tick)); Update();
    assert(commands[0].value1==-2.0f);
  }
  {
    const MapStep wrap={(MapStepType)6,179,0,17};
    Reset(); fake_yaw_deg=179;
    assert(MapPath_Start(&wrap,1,tick)); Update();
    assert(commands[0].value1==2.0f);
  }
  {
    MapStep beyond_half_turn = {MAP_TURN_ABSOLUTE,188.75f,0,20};
    Reset(); fake_yaw_deg = -89.5f;
    assert(MapPath_Start(&beyond_half_turn,1,tick)); Update();
    assert(commands[0].value1 == -99.25f);
    turn.state = TURN_STATE_DONE; fake_yaw_deg = 171.25f;
    chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
    assert(Status().state == MAP_DONE && Status().planned_heading_deg == 188.75f);
    assert(Status().heading_error_deg == 0);
    Reset(); beyond_half_turn.value1 = 360.25f;
    assert(!MapPath_Start(&beyond_half_turn,1,tick));
    beyond_half_turn.value1 = 188.75f; beyond_half_turn.type = MAP_TURN_RELATIVE;
    assert(!MapPath_Start(&beyond_half_turn,1,tick));
  }
  for(i=0;i<5;i++) {
    Reset(); fake_yaw_deg=0;
    assert(MapPath_Start(&step,1,tick)); Update();
    if(i==0) { turn.state=TURN_STATE_FAULT; Update(); }
    if(i==1) { tick+=251; MapPath_Update(tick); }
    if(i==2) { health_result=HAL_ERROR; Update(); }
    if(i==3) { tick+=30001; MapPath_OnImuSample(tick); MapPath_Update(tick); }
    if(i==4) {
      turn.state=TURN_STATE_DONE; fake_yaw_deg=-88.7f;
      chassis.stop_confirmed=true; command_result=HAL_ERROR; Update();
    }
    assert(Status().state==MAP_FAULT && Status().step_index==0);
    { unsigned int sent=command_count; Update(); Update(); assert(command_count==sent); }
  }
  puts("absolute turn: +/-2 starts, stop gate, residual boundaries, bounded correction, zero request, wrap: PASS");
}
static void TestPauseAndResume(void)
{
  Reset(); fake_yaw_deg=0;
  assert(!MapPath_Resume(tick));
  assert(MapPath_Start(map_path_steps,2,tick));
  assert(!MapPath_PauseAfter(0) && !MapPath_PauseAfter(3));
  assert(MapPath_PauseAfter(1)); Update();
  assert(command_count==1 && !MapPath_PauseAfter(1));
  wait_result=HAL_OK; Update();
  assert(chassis.stop_pending && Status().state==MAP_MOVING);
  Update(); assert(Status().state==MAP_MOVING); /* Stop before checkpoint. */
  chassis.stop_pending=false;chassis.stop_confirmed=true; Update();
  assert(Status().state==MAP_PAUSED && Status().step_index==1);
  tick+=5000; MapPath_OnImuSample(tick);MapPath_Update(tick);
  assert(command_count==1 && Status().state==MAP_PAUSED);
  assert(MapPath_Resume(tick) && !MapPath_Resume(tick));
  Update();assert(command_count==2 && commands[1].type==MAP_STRAFE);
  assert(commands[1].value1==580.0f); /* No replay of first position move. */

  {
    const MapStep route[]={{MAP_ARC_RIGHT,90,425,40},{MAP_FORWARD,2950,0,50}};
    Reset();fake_yaw_deg=0;assert(MapPath_Start(route,2,tick));
    assert(MapPath_PauseAfter(1));Update();
    arc.state=ARC_STATE_DONE;chassis.stop_confirmed=true;fake_yaw_deg=-90;Update();
    assert(Status().state==MAP_PAUSED && Status().planned_heading_deg==90);
    tick+=5000;assert(MapPath_Resume(tick));Update();
    assert(last_straight_yaw_target==-90 && Status().planned_heading_deg==90);
  }
  Reset();assert(MapPath_Start(map_path_steps,1,tick));assert(MapPath_PauseAfter(1));
  Update();wait_result=HAL_OK;Update();chassis.stop_pending=false;chassis.stop_confirmed=true;Update();
  assert(Status().state==MAP_PAUSED);tick=UINT32_MAX-20;assert(MapPath_Resume(tick));
  assert(Status().state==MAP_DONE);Update();assert(command_count==1);
  puts("map checkpoints: stop gate, pause, resume next step and preserved heading PASS");
}

static void TestTask1Route(void)
{
  uint16_t count, i;
  unsigned int prefix_straights = 0U;
  const MapStep *route = Task1_GetTestRoute(&count);
  assert(route != NULL && count == 23 && Task1_GetTestRoute(NULL) == NULL);
  for (i = 0; i < 9; i++)
  {
    uint16_t dest = i < 6U ? i : i + 1U;
    assert(route[dest].type == (map_path_steps[i].type == MAP_FORWARD_POSITION ? MAP_FORWARD : map_path_steps[i].type));
    assert(route[dest].value1 == map_path_steps[i].value1);
    assert(route[dest].value2 == map_path_steps[i].value2);
    assert(route[dest].rpm == map_path_steps[i].rpm);
  }
  assert(route[9].type == MAP_TURN_ABSOLUTE && route[9].value1 == 89.5 && route[9].rpm == 110);
  assert(route[3].type == MAP_FORWARD && route[3].value1 == 840 && route[3].rpm == 40);
  assert(route[10].type == MAP_STRAFE && route[10].value1 == 50 && route[10].rpm == 110);
  assert(route[11].type == MAP_TASK1 && route[11].value1 == 660 && route[11].rpm == 110);
  assert(route[12].type == MAP_WAIT_MS && route[12].value1 == 5000 && route[12].rpm == 0);
  assert(route[13].type == MAP_FORWARD && route[13].value1 == 1730 && route[13].rpm == 110);
  assert(route[15].type == MAP_WAIT_MS && route[15].value1 == 1000 && route[15].rpm == 0);
  assert(route[16].type == MAP_FORWARD && route[16].value1 == 550 && route[16].rpm == 110);
  assert(route[17].type == MAP_STRAFE && route[17].value1 == -30 && route[17].rpm == 110);
  assert(route[18].type == MAP_TURN_ABSOLUTE && route[18].value1 == 178.75 && route[18].rpm == 40);
  assert(route[19].type == MAP_STRAFE && route[19].value1 == 30 && route[19].rpm == 110);
  assert(route[20].type == MAP_FORWARD && route[20].value1 == 930 && route[20].rpm == 110);
  assert(route[21].type == MAP_WAIT_MS && route[21].value1 == 1000 && route[21].rpm == 0);
  assert(route[22].type == MAP_FORWARD && route[22].value1 == 1610 && route[22].rpm == 110);
  assert(route[14].type == MAP_PA1_PULSE_MS && route[14].value1 == 1000 && route[14].rpm == 0);
  for (i = 0; i < count; i++) {
    assert(route[i].rpm == ((route[i].type == MAP_WAIT_MS || route[i].type == MAP_PA1_PULSE_MS) ? 0U : (i == 3U ? 40U : (i == 4U || i == 6U ? 5U : (i == 18U ? 40U : 110U)))));
  }
  assert(route[4].type == MAP_TURN_ABSOLUTE && route[4].value1 == 0 && route[4].rpm == 5);
  assert(route[5].type == MAP_STRAFE && route[5].value1 == 845 && route[5].rpm == 110);
  assert(route[6].type == MAP_TURN_ABSOLUTE && route[6].value1 == 0 && route[6].rpm == 5);
  assert(route[7].type == MAP_FORWARD && route[7].value1 == 920 && route[7].rpm == 110);
  Reset(); test_active_steps = route; fake_yaw_deg = 0;
  assert(MapPath_Start(route, count, tick));
  for (i = 0; i < 10; i++)
  {
    wait_result = HAL_BUSY;
    if (i == 4 || i == 6) fake_yaw_deg = 0.5f;
    Update();
    if (route[i].type == MAP_FORWARD) prefix_straights++;
    assert(Status().step_index == i && straight_closed_loop_count == prefix_straights);
    FinishCurrentStep();
    assert(Status().step_index == i + 1);
  }
  assert(Status().state == MAP_START_STEP && command_count == 10);
  Update();
  assert(Status().step_index == 10 && Status().state == MAP_MOVING);
  assert(command_count == 11 && straight_closed_loop_count == 3);
  assert(commands[3].value1 == 840 && commands[3].rpm == 40);
  assert(commands[10].type == MAP_STRAFE && commands[10].value1 == 50);
  wait_result = HAL_OK; Update();
  assert(chassis.stop_pending && Status().step_index == 10);
  Update(); assert(straight_closed_loop_count == 3 && Status().step_index == 10);
  chassis.stop_pending = false; chassis.stop_confirmed = true;
  Update(); assert(Status().state == MAP_START_STEP && Status().step_index == 11);
  fake_yaw_deg = -91; /* Turn accepted, then drift: retain theoretical +89.5. */
  Update();
  assert(straight_closed_loop_count == 4 && command_count == 12);
  assert(Status().state == MAP_MOVING && Status().planned_heading_deg == 89.5);
  assert(last_straight_yaw_target == -89.5 && commands[11].type == MAP_FORWARD);
  assert(commands[11].value1 == 660 && commands[11].rpm == 110);
  Update(); assert(straight_closed_loop_count == 4 && Status().step_index == 11);
  motion.state = MOTION_STATE_DONE; motion.result = MOTION_RESULT_DONE;
  Update(); assert(Status().state == MAP_START_STEP && Status().step_index == 12);
  Update(); assert(Status().state == MAP_WAITING && chassis.stop_pending);
  tick += 5000; Update(); /* No timer progress before stop acknowledgement. */
  assert(Status().state == MAP_WAITING && command_count == 12);
  chassis.stop_pending = false; chassis.stop_confirmed = true;
  Update();
  tick += 4979; Update(); /* Exactly 4999ms after acknowledgement. */
  assert(Status().state == MAP_WAITING && command_count == 12);
  Update(); assert(Status().state == MAP_START_STEP && Status().step_index == 13);
  Update();
  assert(command_count == 13 && straight_closed_loop_count == 5);
  assert(commands[12].value1 == 1730 && commands[12].rpm == 110);
  assert(last_straight_yaw_target == -89.5);
  motion.state = MOTION_STATE_DONE; motion.result = MOTION_RESULT_DONE;
  Update(); assert(Status().state == MAP_START_STEP && Status().step_index == 14);
  Update(); assert(Status().state == MAP_WAITING && chassis.stop_pending);
  assert(pa1_level == GPIO_PIN_RESET);
  tick += 1000; Update(); assert(pa1_level == GPIO_PIN_RESET);
  chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
  assert(pa1_level == GPIO_PIN_SET && command_count == 13);
  tick += 979; Update(); assert(pa1_level == GPIO_PIN_SET);
  Update(); assert(pa1_level == GPIO_PIN_RESET && Status().step_index == 15);
  Update(); assert(Status().state == MAP_WAITING && chassis.stop_pending);
  tick += 1000; Update(); assert(Status().state == MAP_WAITING && command_count == 13);
  chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
  tick += 979; Update(); /* Exactly 999ms after confirmed stop. */
  assert(Status().state == MAP_WAITING && command_count == 13);
  Update(); assert(Status().state == MAP_START_STEP && Status().step_index == 16);
  Update(); assert(commands[13].value1 == 550 && commands[13].rpm == 110);
  assert(last_straight_yaw_target == -89.5 && straight_closed_loop_count == 6);
  motion.state = MOTION_STATE_DONE; motion.result = MOTION_RESULT_DONE;
  Update(); Update();
  assert(Status().step_index == 17 && commands[14].type == MAP_STRAFE && commands[14].value1 == -30);
  wait_result = HAL_OK; Update(); assert(chassis.stop_pending);
  chassis.stop_pending = false; chassis.stop_confirmed = true;
  Update(); Update();
  assert(Status().step_index == 18 && Status().state == MAP_TURNING);
  assert(commands[15].type == MAP_TURN_RELATIVE && commands[15].rpm == 40);
  assert(Status().planned_heading_deg == 178.75);
  turn.state = TURN_STATE_DONE; fake_yaw_deg = -178.75; /* Fixed map endpoint. */
  chassis.stop_confirmed = false; Update();
  assert(Status().state == MAP_TURNING);
  chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
  assert(Status().state == MAP_START_STEP && Status().step_index == 19);
  wait_result = HAL_BUSY; Update();
  assert(commands[16].type == MAP_STRAFE && commands[16].value1 == 30);
  wait_result = HAL_OK; Update(); assert(chassis.stop_pending);
  Update(); assert(command_count == 17); /* Final forward waits for the strafe stop. */
  chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
  fake_yaw_deg = -180; Update(); /* Residual must not redefine the 178.75 target. */
  assert(commands[17].value1 == 930 && commands[17].rpm == 110);
  assert(last_straight_yaw_target == -178.75 && straight_closed_loop_count == 7);
  motion.state = MOTION_STATE_DONE; motion.result = MOTION_RESULT_DONE; Update();
  assert(Status().state == MAP_START_STEP && Status().step_index == 21);
  Update(); assert(Status().state == MAP_WAITING && chassis.stop_pending);
  tick += 1000; Update(); assert(Status().state == MAP_WAITING && command_count == 18);
  chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
  tick += 979; Update(); /* 999ms since confirmed stop. */
  assert(Status().state == MAP_WAITING && command_count == 18);
  Update(); assert(Status().state == MAP_START_STEP && Status().step_index == 22);
  Update(); assert(Status().state == MAP_MOVING && Status().step_index == 22);
  assert(commands[18].value1 == 1610 && commands[18].rpm == 110);
  assert(last_straight_yaw_target == -178.75 && straight_closed_loop_count == 8);
  motion.state = MOTION_STATE_DONE; motion.result = MOTION_RESULT_DONE; Update();
  assert(Status().state == MAP_DONE && Status().step_index == 23);
  Update(); assert(command_count == 19 && straight_closed_loop_count == 8);

  Reset();
  assert(MapPath_Start(&route[11], 1, tick)); Update();
  motion.state = MOTION_STATE_FAULT; motion.result = MOTION_RESULT_DRIVE_FAULT;
  Update();
  assert(Status().state == MAP_FAULT && Status().straight_fault_valid);
  assert(Status().straight_fault.target_distance_mm == 660);
  Update(); assert(command_count == 1);
  {
    MapStep invalid = route[11];
    Reset(); invalid.value1 = 600;
    assert(!MapPath_Start(&invalid, 1, tick)); /* No metadata/execution mismatch. */
    invalid = route[11]; invalid.rpm = 60;
    assert(!MapPath_Start(&invalid, 1, tick));
  }
  puts("task1: 660/wait5/1730/PA1-high1s-low/wait1/550/right30/turn178.75/left30/930/wait1/1610 PASS");
}

static void TestStoppedWait(void)
{
  const MapStep route[] = {{MAP_WAIT_MS,5000,0,0},{MAP_FORWARD,1730,0,50}};
  MapStep invalid = route[0];
  Reset(); invalid.value1 = -1; assert(!MapPath_Start(&invalid,1,tick));
  invalid = route[0]; invalid.rpm = 50; assert(!MapPath_Start(&invalid,1,tick));
  Reset(); tick = UINT32_MAX - 2000U;
  assert(MapPath_Start(route,2,tick)); Update();
  chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
  tick += 4979U; Update(); assert(Status().state == MAP_WAITING && command_count == 0);
  Update(); assert(Status().state == MAP_START_STEP);
  Update(); assert(command_count == 1);
  Reset(); assert(MapPath_Start(route,2,tick)); Update();
  chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
  chassis.fault_latched = true; Update();
  assert(Status().state == MAP_FAULT && command_count == 0);
  Reset(); assert(MapPath_Start(route,2,tick)); Update();
  MapPath_Abort(MAP_FAULT_MOTOR); tick += 6000; Update();
  assert(Status().state == MAP_FAULT && command_count == 0);
  puts("stopped wait: boundary, tick wrap, invalid values, fault/abort prevent restart PASS");
}

static void TestPa1Pulse(void)
{
  const MapStep pulse = {MAP_PA1_PULSE_MS,1000,0,0};
  MapStep invalid = pulse;
  unsigned int failure;
  Reset(); assert(pa1_level == GPIO_PIN_RESET);
  invalid.value1 = 0; assert(!MapPath_Start(&invalid,1,tick));
  invalid = pulse; invalid.rpm = 1; assert(!MapPath_Start(&invalid,1,tick));
  invalid = pulse; invalid.value2 = 1; assert(!MapPath_Start(&invalid,1,tick));
  Reset(); tick = UINT32_MAX - 2500U;
  assert(MapPath_Start(&pulse,1,tick)); Update();
  tick += 2000U; Update(); assert(pa1_level == GPIO_PIN_RESET);
  chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
  assert(pa1_level == GPIO_PIN_SET);
  tick += 979U; Update(); assert(pa1_level == GPIO_PIN_SET && Status().state == MAP_WAITING);
  tick += 1U; MapPath_OnImuSample(tick); MapPath_Update(tick);
  assert(pa1_level == GPIO_PIN_RESET && Status().state == MAP_DONE);
  for (failure = 0; failure < 4; failure++)
  {
    Reset(); assert(MapPath_Start(&pulse,1,tick)); Update();
    chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
    assert(pa1_level == GPIO_PIN_SET);
    if (failure == 0) MapPath_Abort(MAP_FAULT_MOTOR);
    else if (failure == 1) { chassis.fault_latched = true; Update(); }
    else if (failure == 2) { chassis.stop_confirmed = false; Update(); }
    else { tick += 251U; MapPath_Update(tick); }
    assert(pa1_level == GPIO_PIN_RESET && Status().state == MAP_FAULT);
    Update(); assert(pa1_level == GPIO_PIN_RESET && command_count == 0);
  }
  puts("PA1 pulse: stop gate, 999/1000ms, wrap, abort/motor/IMU fail low PASS");
}
static void TestPositionChaining(void)
{
  const MapStep route[] = {
    {MAP_FORWARD_POSITION,650,0,100}, {MAP_STRAFE,580,0,100},
    {MAP_TURN_ABSOLUTE,0,0,100}, {MAP_WAIT_MS,5000,0,0}
  };
  const MapStep positions[] = {
    {MAP_FORWARD_POSITION,650,0,100}, {MAP_STRAFE,580,0,100},
    {MAP_FORWARD_POSITION,830,0,100}
  };
  unsigned int i;
  Reset(); fake_yaw_deg = 0;
  assert(!MapPath_ChainPositionSteps(4));
  assert(MapPath_Start(route,4,tick));
  assert(!MapPath_ChainPositionSteps(0) && !MapPath_ChainPositionSteps(5));
  assert(MapPath_ChainPositionSteps(4));
  Update(); assert(!MapPath_ChainPositionSteps(4));
  Update(); assert(command_count == 1 && Status().step_index == 0);
  wait_result = HAL_OK; Update();
  assert(Status().step_index == 1 && stop_count == 0 && command_count == 1);
  Update(); assert(command_count == 2);
  Update(); assert(Status().step_index == 1 && chassis.stop_pending);
  assert(stop_count == 1); /* Must stop before zero calibration. */
  chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
  Update(); assert(Status().state == MAP_TURNING && stop_count == 2);
  chassis.stop_pending = false; chassis.stop_confirmed = true;
  for (i = 0; i < 18 && Status().step_index == 2; i++) Update();
  assert(Status().step_index == 3 && Status().planned_heading_deg == 0);
  Update(); assert(Status().state == MAP_WAITING && chassis.stop_pending);
  tick += 5000; Update(); assert(Status().state == MAP_WAITING);
  chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
  tick += 4979; Update(); assert(Status().state == MAP_WAITING);
  Update(); assert(Status().state == MAP_DONE && command_count == 2);

  Reset(); assert(MapPath_Start(positions,3,tick));
  assert(MapPath_ChainPositionSteps(2)); Update(); wait_result = HAL_OK; Update();
  assert(Status().step_index == 1 && stop_count == 0);
  Update(); Update();
  assert(Status().step_index == 1 && chassis.stop_pending && stop_count == 1);
  Reset(); assert(MapPath_Start(positions,3,tick));
  assert(MapPath_ChainPositionSteps(3) && MapPath_PauseAfter(1));
  Update(); wait_result = HAL_OK; Update();
  assert(chassis.stop_pending && Status().step_index == 0);
  chassis.stop_pending = false; chassis.stop_confirmed = true; Update();
  assert(Status().state == MAP_PAUSED && command_count == 1);
  Reset(); assert(MapPath_Start(positions,3,tick));
  assert(MapPath_ChainPositionSteps(3)); Update();
  chassis.fault_latched = true; wait_result = HAL_OK; Update();
  assert(Status().state == MAP_FAULT && Status().step_index == 0);
  Update(); assert(command_count == 1);
  puts("position chaining: feedback gate, no extra stop, calibration/wait/prefix/pause/fault barriers PASS");
}

static void TestPositionTimeoutClassification(void)
{
  const MapStep move = {MAP_STRAFE,845,0,100};
  unsigned int cause;
  for(cause=0;cause<2;cause++)
  {
    Reset(); assert(MapPath_Start(&move,1,tick)); Update();
    wait_result = HAL_TIMEOUT;
    chassis.fault_detail = cause == 0 ? CHASSIS_DETAIL_STATUS_IO : CHASSIS_DETAIL_WAIT_LIMIT;
    Update();
    assert(Status().state == MAP_FAULT && Status().last_status == HAL_TIMEOUT);
    assert(Status().fault == (cause == 0 ? MAP_FAULT_MOTOR : MAP_FAULT_TIMEOUT));
    Update(); assert(Status().step_index == 0 && command_count == 1);
  }
  puts("position fault classification: status RX timeout is motor fault, wait deadline is move timeout PASS");
}
int main(void)
{
  TestPositionTimeoutClassification();
  TestPositionChaining();
  TestPa1Pulse();
  TestStoppedWait();
  TestTask1Route();
  TestPauseAndResume();
  TestAbsoluteTurn();
  TestStraightUsesTheoreticalHeading();
  TestAbsoluteArcStarts();
  TestArcOwnershipAndFaultSnapshot();
  TestCompleteConfiguredTenSteps();
  TestRoutePrefixesAndRestart();
  TestHeadingWrapAndFailedTurn();
  TestNoAdvanceAfterFailure();
  TestImuAndTurnFailures();
  puts("map fourteen-step/failure tests: PASS");
  return 0;
}
