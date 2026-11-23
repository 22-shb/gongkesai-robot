#include "map_path.h"

#include "chassis_motion.h"
#include "chassis_task1.h"
#include "drivebase.h"
#include "imu.h"
#include "map_config.h"
#include "motion_control.h"
#include "robot_config.h"
#include "turn_config.h"
#include "turn_control.h"
#if TASK1_ROUTE_YOLO || R41_ROUTE_ONLY
#include "zdt_x42s.h"
#endif

#include <math.h>
#include <stddef.h>
#include <string.h>

/* Fourteen-action map: calibrate absolute zero after the fourth move;
 * both later turns are absolute and in-place.
 * Default finishes the final 2550 mm straight after the +178.75 turn. */
const MapStep map_path_steps[] =
{
  /* Original six position moves are retained, with zero calibration after #4. */
  {MAP_FORWARD_POSITION, PATH_FORWARD_MM, 0.0f, PATH_SPEED_RPM},
  {MAP_STRAFE, PATH_STRAFE_MM, 0.0f, PATH_SPEED_RPM},
  {MAP_MOVE_XY, PATH_DIAGONAL_MM * 0.70710678f,
                PATH_DIAGONAL_MM * 0.70710678f, PATH_SPEED_RPM},
  {MAP_FORWARD_POSITION, PATH_FORWARD2_MM, 0.0f, PATH_FORWARD2_RPM},
  {MAP_TURN_ABSOLUTE, 0.0f, 0.0f, PATH_ZERO_ALIGN_RPM},
  {MAP_STRAFE, PATH_STRAFE2_MM, 0.0f, PATH_SPEED_RPM},
  {MAP_FORWARD_POSITION, PATH_FORWARD3_MM, 0.0f, PATH_SPEED_RPM},
  {MAP_STRAFE, PATH_PRE_TURN_STRAFE_MM, 0.0f, PATH_SPEED_RPM},
  {MAP_TURN_ABSOLUTE, PATH_ARC_RIGHT_DEG, 0.0f, PATH_TURN1_RPM},
  {MAP_STRAFE, PATH_POST_TURN_STRAFE_MM, 0.0f, PATH_SPEED_RPM},
  {MAP_FORWARD, PATH_FORWARD5_MM, 0.0f, PATH_FORWARD5_RPM},
  {MAP_STRAFE, PATH_PRE_TURN2_STRAFE_MM, 0.0f, PATH_SPEED_RPM},
  {MAP_TURN_ABSOLUTE, PATH_ARC2_TARGET_HEADING_DEG, 0.0f, PATH_TURN2_RPM},
  {MAP_FORWARD, PATH_FORWARD6_MM, 0.0f, PATH_FORWARD6_RPM}
};
const uint16_t map_path_step_count =
    (uint16_t)(sizeof(map_path_steps) / sizeof(map_path_steps[0]));

static struct
{
  const MapStep *steps;
  MapStatus status;
  float completed_heading_deg;
  uint32_t step_started_ms;
  uint32_t last_imu_ms;
  bool has_imu;
  bool enabled;
  bool position_complete;
  uint16_t pause_after_step;
  uint16_t chain_prefix_steps;
  bool absolute_stop_only;
  bool absolute_stable;
  uint32_t absolute_stable_ms;
  uint8_t absolute_corrections;
#if TASK1_ROUTE_YOLO
  bool task1_remainder_valid;
  float task1_remaining_mm, task1_left_mm;
#endif
#if TASK3_ROUTE_YOLO
  float task3_forward_mm;
#endif
} map;

static void MapPath_UpdateHeadingStatus(void)
{
  /* Map uses RIGHT-positive headings. Convert at the controller boundary. */
  map.status.current_heading_deg = -imu_get_yaw_deg();
  map.status.heading_error_deg = angle_wrap_180(
      map.status.planned_heading_deg - map.status.current_heading_deg);
}

static bool MapPath_IsStraight(const MapStep *step)
{
  return step->type == MAP_FORWARD || step->type == MAP_TASK1 ||
         step->type == MAP_MOVE_XY_CLOSED_LOOP;
}

static bool MapPath_IsPosition(const MapStep *step)
{
  return step->type == MAP_FORWARD_POSITION || step->type == MAP_STRAFE ||
         step->type == MAP_MOVE_XY;
}

static bool MapPath_IsStoppedTimer(const MapStep *step)
{
  return step->type == MAP_WAIT_MS || step->type == MAP_PA1_PULSE_MS;
}

static bool MapPath_ArcSpeeds(const MapStep *step, float *forward_rpm,
                              uint16_t *turn_rpm)
{
  float radius_ratio;
  float inner_rpm;
  float turn_rpm_float;

  if ((step == NULL) || (forward_rpm == NULL) || (turn_rpm == NULL) ||
      (step->type != MAP_ARC_RIGHT) || !isfinite(step->value1) ||
      !isfinite(step->value2) || (step->value1 <= 0.0f) ||
      (step->value1 > TURN_CONFIG_MAX_REQUEST_DEG) ||
      (step->value2 <= PATH_ARC_ROTATION_RADIUS_MM) || (step->rpm == 0U) ||
      ((float)step->rpm > ROBOT_MAX_WHEEL_RPM))
  {
    return false;
  }
  radius_ratio = (step->value2 - PATH_ARC_ROTATION_RADIUS_MM) /
                 (step->value2 + PATH_ARC_ROTATION_RADIUS_MM);
  inner_rpm = (float)step->rpm * radius_ratio;
  *forward_rpm = ((float)step->rpm + inner_rpm) * 0.5f;
  turn_rpm_float = ((float)step->rpm - inner_rpm) * 0.5f;
  *turn_rpm = (uint16_t)(turn_rpm_float + 0.5f);
  if (*turn_rpm == 0U)
  {
    *turn_rpm = 1U;
  }
  return (*turn_rpm <= TURN_CONFIG_MAX_WHEEL_RPM) &&
         ((*forward_rpm - (float)*turn_rpm) > 0.0f) &&
         ((*forward_rpm + (float)*turn_rpm) <= ROBOT_MAX_WHEEL_RPM);
}

static MapFault MapPath_FaultFromMotion(MotionResult result)
{
  switch (result)
  {
    case MOTION_RESULT_INVALID_ARGUMENT:
      return MAP_FAULT_ARGUMENT;
    case MOTION_RESULT_IMU_FAULT:
      return MAP_FAULT_IMU;
    case MOTION_RESULT_DRIVE_FAULT:
      return MAP_FAULT_MOTOR;
    case MOTION_RESULT_TIMEOUT:
      return MAP_FAULT_TIMEOUT;
    default:
      return MAP_FAULT_STRAIGHT;
  }
}

void MapPath_Init(void)
{
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  (void)memset(&map, 0, sizeof(map));
  arc_init();
  map.status.last_status = HAL_OK;
}

bool MapPath_Start(const MapStep *steps, uint16_t count, uint32_t now_ms)
{
  uint16_t index;
  if ((steps == NULL) || (count == 0U) || (count > 32U) ||
      ((map.status.state != MAP_IDLE) && (map.status.state != MAP_DONE)))
  {
    return false;
  }
  for (index = 0U; index < count; index++)
  {
    const MapStep *step = &steps[index];
    float arc_forward_rpm = 0.0f;
    uint16_t arc_turn_rpm = 0U;
    if ((step->type == MAP_ARC_RIGHT) &&
        !MapPath_ArcSpeeds(step, &arc_forward_rpm, &arc_turn_rpm))
    {
      return false;
    }
    if (!isfinite(step->value1) || !isfinite(step->value2) ||
        ((step->rpm == 0U) && !MapPath_IsStoppedTimer(step)) ||
        ((float)step->rpm > ROBOT_MAX_WHEEL_RPM) ||
        ((unsigned int)step->type > MAP_MOVE_XY_CLOSED_LOOP) ||
        (MapPath_IsStoppedTimer(step) &&
         ((step->value1 <= 0.0f) || (step->value1 > ROBOT_MOTION_TASK_TIMEOUT_MS) ||
          (step->value2 != 0.0f) || (step->rpm != 0U))) ||
        ((step->type == MAP_TASK1) &&
         ((step->value1 != TASK1_FORWARD_MM) || (step->value2 != 0.0f) ||
          (step->rpm != TASK1_SPEED_RPM))) ||
        ((step->type == MAP_TURN_ABSOLUTE) &&
         ((fabsf(step->value1) > PATH_MAX_ABSOLUTE_HEADING_DEG) ||
          (step->value2 != 0.0f) || (step->rpm > TURN_CONFIG_MAX_WHEEL_RPM))) ||
        (((step->type == MAP_FORWARD) ||
          (step->type == MAP_FORWARD_POSITION)) && (step->value1 <= 0.0f)) ||
        ((step->type == MAP_STRAFE) && (step->value1 == 0.0f)) ||
        (((step->type == MAP_MOVE_XY) || (step->type == MAP_MOVE_XY_CLOSED_LOOP)) && (step->value1 == 0.0f) &&
         (step->value2 == 0.0f)) ||
        ((step->type == MAP_ARC_RIGHT) &&
         ((step->value1 <= 0.0f) || (step->value1 > 360.0f) ||
          (step->value2 <= PATH_ARC_ROTATION_RADIUS_MM))) ||
        ((step->type == MAP_TURN_RELATIVE) &&
         ((step->value1 == 0.0f) ||
          (fabsf(step->value1) > TURN_CONFIG_MAX_REQUEST_DEG) ||
          (step->rpm > TURN_CONFIG_MAX_WHEEL_RPM))))
    {
      return false;
    }
  }
  map.steps = steps;
  map.pause_after_step = 0U;
  map.chain_prefix_steps = 0U;
#if TASK3_ROUTE_YOLO
  map.task3_forward_mm = 0.0f;
#endif
  map.status.state = MAP_START_STEP;
  map.status.fault = MAP_FAULT_NONE;
  map.status.step_index = 0U;
  map.status.step_count = count;
  map.status.arc_forward_rpm = 0.0f;
  map.status.last_status = HAL_OK;
  map.completed_heading_deg = 0.0f;
  map.status.planned_heading_deg = 0.0f;
  map.status.straight_fault_valid = false;
  map.status.arc_status_valid = false;
  (void)memset(&map.status.straight_fault, 0, sizeof(map.status.straight_fault));
  MapPath_UpdateHeadingStatus();
  map.step_started_ms = now_ms;
  return true;
}

bool MapPath_PauseAfter(uint16_t completed_steps)
{
  if (map.status.state != MAP_START_STEP || completed_steps <= map.status.step_index ||
      completed_steps > map.status.step_count)
  { return false; }
  map.pause_after_step = completed_steps;
  return true;
}

bool MapPath_Resume(uint32_t now_ms)
{
  if (map.status.state != MAP_PAUSED) { return false; }
  map.pause_after_step = 0U;
  map.status.state = map.status.step_index == map.status.step_count ? MAP_DONE : MAP_START_STEP;
  map.step_started_ms = now_ms;
  return true;
}

bool MapPath_ChainPositionSteps(uint16_t prefix_steps)
{
  if (map.status.state != MAP_START_STEP || map.status.step_index != 0U ||
      prefix_steps == 0U || prefix_steps > map.status.step_count)
    return false;
  map.chain_prefix_steps = prefix_steps;
  return true;
}

void MapPath_OnImuSample(uint32_t sample_ms)
{
  map.last_imu_ms = sample_ms;
  map.has_imu = true;
}

void MapPath_Abort(MapFault fault)
{
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  if (map.status.state == MAP_FAULT)
  {
    return;
  }
  if ((map.steps != NULL) && (map.status.step_index < map.status.step_count) &&
      MapPath_IsStraight(&map.steps[map.status.step_index]) &&
      !map.status.straight_fault_valid)
  {
    motion_get_status(&map.status.straight_fault);
    map.status.straight_fault_valid = true;
  }
  map.status.state = MAP_FAULT;
  map.status.fault = fault;
  if (map.status.arc_status_valid) arc_get_status(&map.status.arc);
  arc_stop();
  motion_stop();
  Turn_Stop();
  ChassisMotion_RequestStop();
}

static void MapPath_Next(uint32_t now_ms)
{
  if (map.steps[map.status.step_index].type == MAP_PA1_PULSE_MS)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  }
  /* Commit theoretical progress only after this step completed successfully. */
  map.completed_heading_deg = map.status.planned_heading_deg;
  map.status.step_index++;
  map.status.arc_forward_rpm = 0.0f;
  map.status.state = (map.status.step_index == map.status.step_count) ?
                     MAP_DONE : MAP_START_STEP;
  if (map.pause_after_step != 0U && map.status.step_index == map.pause_after_step)
  { map.status.state = MAP_PAUSED; }
  map.step_started_ms = now_ms;
}

#if TASK3_ROUTE_YOLO
bool MapPath_ResumeTask3(float forward_mm, uint32_t now_ms)
{
  chassis_motion_status_t chassis;
  if (map.status.state != MAP_PAUSED || map.status.step_index != TASK3_ROUTE_STEP_INDEX ||
      map.status.step_index >= map.status.step_count ||
      map.steps[map.status.step_index].type != MAP_FORWARD || !isfinite(forward_mm) ||
      forward_mm >= map.steps[map.status.step_index].value1) return false;
  ChassisMotion_GetStatus(&chassis);
  if (chassis.fault_latched || !chassis.stop_confirmed ||
      chassis.stop_pending || chassis.motion_pending) return false;
  map.task3_forward_mm = forward_mm;
  return MapPath_Resume(now_ms);
}
#endif

#if TASK1_ROUTE_YOLO
#if TASK2_ROUTE_YOLO
bool MapPath_CompleteTask2(uint32_t now_ms)
{
  if (map.status.state != MAP_PAUSED || map.status.step_index >= map.status.step_count ||
      map.steps[map.status.step_index].type != MAP_PA1_PULSE_MS) return false;
  map.pause_after_step = 0U;
  MapPath_Next(now_ms);
  return true;
}
#endif
bool MapPath_ResumeTask1(float forward_mm, float left_mm, uint32_t now_ms)
{
  chassis_motion_status_t chassis;
  if (map.status.state != MAP_PAUSED || map.status.step_index >= map.status.step_count ||
      map.steps[map.status.step_index].type != MAP_TASK1 ||
      !isfinite(forward_mm) || !isfinite(left_mm))
    return false;
  ChassisMotion_GetStatus(&chassis);
  if (chassis.fault_latched || !chassis.stop_confirmed ||
      chassis.stop_pending || chassis.motion_pending) return false;
  map.task1_remaining_mm = map.steps[map.status.step_index].value1 - forward_mm;
  map.task1_left_mm = -left_mm;
  map.task1_remainder_valid = true;
  return MapPath_Resume(now_ms);
}
#endif

static void MapPath_StartStep(uint32_t now_ms)
{
  const MapStep *step = &map.steps[map.status.step_index];
  HAL_StatusTypeDef result;
  MotionResult motion_result = MOTION_RESULT_IDLE;
  float forward_mm = step->value1;
  float max_distance_mm = fabsf(step->value1);
#if TASK3_ROUTE_YOLO
  if (map.status.step_index == TASK3_ROUTE_STEP_INDEX)
    forward_mm -= map.task3_forward_mm;
#endif
  float arc_forward_rpm = 0.0f;
  uint16_t arc_turn_rpm = 0U;
  map.position_complete = false;
  map.absolute_stop_only = false;
  map.absolute_stable = false;
  map.absolute_corrections = 0U;
  map.status.planned_heading_deg = map.completed_heading_deg;
  if (step->type == MAP_ARC_RIGHT)
  {
    map.status.planned_heading_deg += step->value1;
  }
  else if (step->type == MAP_TURN_RELATIVE)
  {
    /* Generic relative requests retain their existing LEFT-positive input. */
    map.status.planned_heading_deg -= step->value1;
  }
  else if (step->type == MAP_TURN_ABSOLUTE)
  {
    map.status.planned_heading_deg = step->value1;
    map.status.arc_status_valid = false;
  }
  MapPath_UpdateHeadingStatus();
  if (MapPath_IsStoppedTimer(step))
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    ChassisMotion_RequestStop();
    map.status.state = MAP_WAITING;
    map.step_started_ms = now_ms;
    return;
  }
  if (!map.enabled)
  {
    result = ChassisMotion_EnableAndVerify();
    map.status.last_status = result;
    if (result != HAL_OK)
    {
      MapPath_Abort(MAP_FAULT_MOTOR);
      return;
    }
    map.enabled = true;
  }
  switch (step->type)
  {
    case MAP_FORWARD_POSITION:
      result = ChassisMotion_ForwardDistanceMm(step->value1, step->rpm,
                                               CHASSIS_MOTION_EMM_ACCEL_GRADE);
      break;
    case MAP_FORWARD:
      /* Follow the theoretical map heading while moving. A residual measured
       * at the arc endpoint must never become this straight's new target. */
      motion_result = drive_straight_mm(forward_mm,
                                        -map.status.planned_heading_deg,
                                        (float)step->rpm);
      result = (motion_result == MOTION_RESULT_RUNNING) ? HAL_OK : HAL_ERROR;
      break;
    case MAP_MOVE_XY_CLOSED_LOOP:
      motion_result = drive_vector_mm(step->value1,step->value2,
                                     -map.status.planned_heading_deg,(float)step->rpm);
      result = (motion_result == MOTION_RESULT_RUNNING) ? HAL_OK : HAL_ERROR;
      break;
    case MAP_TASK1:
#if TASK1_ROUTE_YOLO
      if (map.task1_remainder_valid)
      {
        float remaining = hypotf(map.task1_remaining_mm, map.task1_left_mm);
        map.task1_remainder_valid = false;
        if (remaining <= ROBOT_MOTION_DISTANCE_TOLERANCE_MM)
        {
          MapPath_Next(now_ms);
          return;
        }
        motion_result = drive_vector_mm(map.task1_remaining_mm, map.task1_left_mm,
                                        -map.status.planned_heading_deg, (float)step->rpm);
      }
      else
#endif
      motion_result = Task1_Start(map.status.planned_heading_deg);
      result = (motion_result == MOTION_RESULT_RUNNING) ? HAL_OK : HAL_ERROR;
      break;
    case MAP_STRAFE:
      result = ChassisMotion_StrafeDistanceMm(step->value1, step->rpm,
                                              CHASSIS_MOTION_EMM_ACCEL_GRADE);
      break;
    case MAP_MOVE_XY:
      max_distance_mm = fmaxf(fabsf(step->value1 - step->value2),
                              fabsf(step->value1 + step->value2));
      result = ChassisMotion_MoveMm(step->value1, step->value2, step->rpm,
                                     CHASSIS_MOTION_EMM_ACCEL_GRADE);
      break;
    case MAP_ARC_RIGHT:
      if (!MapPath_ArcSpeeds(step, &arc_forward_rpm, &arc_turn_rpm))
      {
        MapPath_Abort(MAP_FAULT_ARGUMENT);
        return;
      }
      map.status.arc_forward_rpm = arc_forward_rpm;
      /* Nominal route angle fixes length; measured initial yaw cannot change it. */
      result = arc_start_right(step->value1, step->value2,
                               PATH_ARC_ROTATION_RADIUS_MM, (float)step->rpm,
                               map.status.planned_heading_deg, now_ms) ? HAL_OK : HAL_ERROR;
      map.status.arc_status_valid = true;
      arc_get_status(&map.status.arc);
      break;
    case MAP_TURN_RELATIVE:
      result = Turn_StartRelative(step->value1, step->rpm);
      break;
    case MAP_TURN_ABSOLUTE:
      if (fabsf(map.status.heading_error_deg) <= TURN_CONFIG_ANGLE_TOLERANCE_DEG)
      {
        /* Even an already-aligned chassis must stop and prove it is stable. */
        map.absolute_stop_only = true;
        ChassisMotion_RequestStop();
        result = HAL_OK;
      }
      else
      {
        result = Turn_StartRelative(-map.status.heading_error_deg, step->rpm);
      }
      break;
    default:
      MapPath_Abort(MAP_FAULT_ARGUMENT);
      return;
  }
  map.status.last_status = result;
  if (result != HAL_OK)
  {
    if (MapPath_IsStraight(step))
    {
      motion_get_status(&map.status.straight_fault);
      map.status.straight_fault.result = motion_result;
      map.status.straight_fault.target_distance_mm = step->value1;
      map.status.straight_fault_valid = true;
      MapPath_Abort(MapPath_FaultFromMotion(motion_result));
    }
    else
    {
      MapPath_Abort(((step->type == MAP_TURN_RELATIVE) ||
                     (step->type == MAP_TURN_ABSOLUTE) ||
                     (step->type == MAP_ARC_RIGHT)) ?
                     MAP_FAULT_TURN : MAP_FAULT_MOTOR);
    }
    return;
  }
  map.step_started_ms = HAL_GetTick();
  if ((step->type == MAP_TURN_RELATIVE) || (step->type == MAP_TURN_ABSOLUTE))
  {
    map.status.state = MAP_TURNING;
  }
  else if (step->type == MAP_ARC_RIGHT)
  {
    map.status.state = MAP_ARCING;
  }
  else if (MapPath_IsStraight(step))
  {
    map.status.state = MAP_MOVING;
  }
  else
  {
    ChassisMotion_BeginWait(
        ChassisMotion_MoveDurationMs(max_distance_mm, step->rpm));
    map.status.state = MAP_MOVING;
  }
  (void)now_ms;
}

static void MapPath_UpdateStep(uint32_t now_ms)
{
  chassis_motion_status_t chassis_status;
  HAL_StatusTypeDef result;
  turn_status_t turn_status;
  const MapStep *step;
  MapPath_UpdateHeadingStatus();
  if ((map.status.state == MAP_IDLE) || (map.status.state == MAP_DONE) ||
      (map.status.state == MAP_PAUSED) ||
      (map.status.state == MAP_FAULT))
  {
    return;
  }
  step = &map.steps[map.status.step_index];
  if ((map.status.state == MAP_MOVING) &&
      MapPath_IsStraight(step))
  {
    motion_update(now_ms);
  }
  else if ((map.status.state == MAP_ARCING) || (map.status.state == MAP_ALIGNING))
  {
    arc_update(now_ms);
    arc_get_status(&map.status.arc);
    map.status.arc_forward_rpm = map.status.arc.forward_rpm;
  }
  else
  {
    drive_update(now_ms);
  }
  now_ms = HAL_GetTick();
  ChassisMotion_GetStatus(&chassis_status);
  if (chassis_status.fault_latched)
  {
    map.status.last_status = chassis_status.last_status;
    MapPath_Abort(MAP_FAULT_MOTOR);
    return;
  }
  if (!map.has_imu)
  {
    if ((now_ms - map.step_started_ms) > TURN_CONFIG_PREPARE_TIMEOUT_MS)
    {
      MapPath_Abort(MAP_FAULT_IMU);
    }
    return;
  }
  if ((now_ms - map.last_imu_ms) > ROBOT_IMU_TIMEOUT_MS)
  {
    MapPath_Abort(MAP_FAULT_IMU);
    return;
  }
  if ((now_ms - map.step_started_ms) > ROBOT_MOTION_TASK_TIMEOUT_MS)
  {
    MapPath_Abort(MAP_FAULT_TIMEOUT);
    return;
  }
  if (map.status.state == MAP_START_STEP)
  {
    if (drive_is_healthy(now_ms) && !chassis_status.stop_pending)
    {
      MapPath_StartStep(now_ms);
    }
    return;
  }
  if (map.status.state == MAP_WAITING)
  {
    if (!map.position_complete)
    {
      if (chassis_status.stop_confirmed && !chassis_status.stop_pending &&
          !chassis_status.motion_pending)
      {
        map.position_complete = true;
        map.step_started_ms = now_ms;
        if (step->type == MAP_PA1_PULSE_MS)
        {
          HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
        }
      }
      return;
    }
    if (!chassis_status.stop_confirmed || chassis_status.stop_pending ||
        chassis_status.motion_pending)
    {
      MapPath_Abort(MAP_FAULT_MOTOR);
      return;
    }
    if ((now_ms - map.step_started_ms) >= (uint32_t)step->value1)
    { MapPath_Next(now_ms); }
    return;
  }
  if (map.status.state == MAP_MOVING)
  {
    if (MapPath_IsStraight(step))
    {
      MotionStatus motion_status;
      motion_get_status(&motion_status);
      if (motion_status.state == MOTION_STATE_DONE)
      {
        MapPath_Next(HAL_GetTick());
      }
      else if (motion_status.state == MOTION_STATE_FAULT)
      {
        MapPath_Abort(MapPath_FaultFromMotion(motion_status.result));
      }
      return;
    }
    if (map.position_complete)
    {
      /* Position completion is latched. Wait for the existing stop service
       * before advancing, including the selected prefix's final step. */
      if (chassis_status.stop_confirmed && !chassis_status.stop_pending)
      {
        MapPath_Next(now_ms);
      }
      return;
    }
    result = ChassisMotion_PollMoveDone(now_ms);
    map.status.last_status = result;
    if (result == HAL_OK)
    {
      uint16_t next_index = map.status.step_index + 1U;
      if (next_index < map.chain_prefix_steps &&
          next_index < map.status.step_count &&
          next_index != map.pause_after_step &&
          MapPath_IsPosition(step) && MapPath_IsPosition(&map.steps[next_index]) &&
          !chassis_status.stop_pending && !chassis_status.motion_pending &&
          drive_is_healthy(HAL_GetTick()))
      {
        /* Position feedback completed this segment. Keep calibration, turn
         * and timed-wait stop barriers; never pre-send a complete route. */
        MapPath_Next(HAL_GetTick());
        return;
      }
      map.position_complete = true;
      ChassisMotion_RequestStop();
    }
    else if (result != HAL_BUSY)
    {
      ChassisMotion_GetStatus(&chassis_status);
      MapPath_Abort((result == HAL_TIMEOUT &&
                    chassis_status.fault_detail == CHASSIS_DETAIL_WAIT_LIMIT) ?
                     MAP_FAULT_TIMEOUT : MAP_FAULT_MOTOR);
    }
    return;
  }
  if ((map.status.state == MAP_ARCING) || (map.status.state == MAP_ALIGNING))
  {
    ArcStatus *status = &map.status.arc;
    if (status->state == ARC_STATE_FAULT)
    {
      MapFault fault = MAP_FAULT_TURN;
      if (status->fault == ARC_FAULT_IMU) fault = MAP_FAULT_IMU;
      else if (status->fault == ARC_FAULT_DRIVE) fault = MAP_FAULT_MOTOR;
      else if (status->fault == ARC_FAULT_TIMEOUT) fault = MAP_FAULT_TIMEOUT;
      else if (status->fault == ARC_FAULT_DISTANCE) fault = MAP_FAULT_ARC_DISTANCE;
      MapPath_Abort(fault);
    }
    else if ((status->state == ARC_STATE_DONE) && chassis_status.stop_confirmed &&
             !chassis_status.stop_pending)
      MapPath_Next(now_ms);
    else if ((status->state == ARC_STATE_ALIGNING) || (status->state == ARC_STATE_SETTLING))
      map.status.state = MAP_ALIGNING;
    return;
  }
  if ((step->type == MAP_TURN_ABSOLUTE) && !drive_is_healthy(now_ms))
  {
    MapPath_Abort(MAP_FAULT_MOTOR);
    return;
  }
  Turn_GetStatus(&turn_status);
  if (turn_status.state == TURN_STATE_FAULT)
  {
    MapFault fault = MAP_FAULT_TURN;
    if (turn_status.fault == TURN_FAULT_MOTOR_COMMUNICATION) fault = MAP_FAULT_MOTOR;
    else if ((turn_status.fault == TURN_FAULT_IMU_TIMEOUT) ||
             (turn_status.fault == TURN_FAULT_IMU_GAP) ||
             (turn_status.fault == TURN_FAULT_IMU_JUMP) ||
             (turn_status.fault == TURN_FAULT_PREPARE_TIMEOUT)) fault = MAP_FAULT_IMU;
    else if (turn_status.fault == TURN_FAULT_TASK_TIMEOUT) fault = MAP_FAULT_TIMEOUT;
    MapPath_Abort(fault);
    return;
  }
  result = ChassisMotion_PollHealth(now_ms);
  if ((result != HAL_OK) && (result != HAL_BUSY))
  {
    map.status.last_status = result;
    MapPath_Abort(MAP_FAULT_MOTOR);
    return;
  }
  if (step->type == MAP_TURN_ABSOLUTE)
  {
    /* Turn DONE reflects its relative integration. Accept only the independent
     * map endpoint after a confirmed stop; preparation drift is corrected here. */
    if ((map.absolute_stop_only || (turn_status.state == TURN_STATE_DONE)) &&
        chassis_status.stop_confirmed && !chassis_status.stop_pending)
    {
      MapPath_UpdateHeadingStatus();
      if (map.absolute_stop_only)
      {
        if (!imu_has_gyro_z() ||
            (fabsf(imu_get_gyro_z_dps()) > TURN_CONFIG_STOP_RATE_DEG_PER_SEC))
        {
          map.absolute_stable = false;
          return;
        }
        if (!map.absolute_stable)
        {
          map.absolute_stable = true;
          map.absolute_stable_ms = now_ms;
        }
        if ((now_ms - map.absolute_stable_ms) < TURN_CONFIG_STOP_STABLE_MS)
          return;
      }
      if (fabsf(map.status.heading_error_deg) <= TURN_CONFIG_ANGLE_TOLERANCE_DEG)
      {
        MapPath_Next(now_ms);
      }
      else if ((fabsf(map.status.heading_error_deg) <=
                TURN_CONFIG_MAX_CORRECTION_ERROR_DEG) &&
               (map.absolute_corrections < TURN_CONFIG_MAX_CORRECTION_ATTEMPTS))
      {
        map.absolute_corrections++;
        map.absolute_stop_only = false;
        result = Turn_StartRelative(-map.status.heading_error_deg,
            (uint16_t)TURN_CONFIG_FINE_CORRECTION_MAX_RPM);
        map.status.last_status = result;
        if (result != HAL_OK) MapPath_Abort(MAP_FAULT_TURN);
      }
      else MapPath_Abort(MAP_FAULT_TURN);
    }
    else map.absolute_stable = false;
    return;
  }
  if ((turn_status.state == TURN_STATE_DONE) &&
      chassis_status.stop_confirmed && !chassis_status.stop_pending)
  {
    MapPath_Next(HAL_GetTick());
  }
}

void MapPath_Update(uint32_t now_ms)
{
#if TASK1_ROUTE_YOLO || R41_ROUTE_ONLY
  /* A shared budget bounds additional serial wait time across all wheels. */
  uint8_t retries = 0U;
  if (map.status.state == MAP_MOVING) retries = 2U;
  else if (map.status.state == MAP_TURNING ||
           (map.status.state == MAP_START_STEP && map.status.step_index > 0U &&
            map.status.step_index < TASK1_TASK_STEP_INDEX)) retries = 1U;
  ZDT_SetWheelReadRetryBudget(retries);
#endif
  MapPath_UpdateStep(now_ms);
#if TASK1_ROUTE_YOLO || R41_ROUTE_ONLY
  ZDT_SetWheelReadRetryBudget(0U);
#endif
}

void MapPath_GetStatus(MapStatus *status)
{
  if (status != NULL)
  {
    MapPath_UpdateHeadingStatus();
    *status = map.status;
  }
}
