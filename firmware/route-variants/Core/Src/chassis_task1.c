#include "chassis_task1.h"
#include "map_config.h"
#include <stddef.h>

MotionResult Task1_Start(float map_heading_deg)
{
  return drive_straight_mm(TASK1_FORWARD_MM, -map_heading_deg,
                           (float)TASK1_SPEED_RPM);
}

const MapStep *Task1_GetTestRoute(uint16_t *count)
{
  static MapStep route[TASK1_TEST_STEP_COUNT];
  uint16_t i, source;
  if (count == NULL) { return NULL; }
  *count = 0U;
  if (map_path_step_count < TASK1_ROUTE_PREFIX_COUNT ||
      map_path_steps[TASK1_ROUTE_PREFIX_COUNT - 1U].type != MAP_TURN_ABSOLUTE)
  { return NULL; }
  i = 0U;
  for (source = 0U; source < TASK1_ROUTE_PREFIX_COUNT; source++)
  {
    if (source == TASK1_EXTRA_ZERO_STEP_INDEX)
    {
      route[i].type = MAP_TURN_ABSOLUTE;
      route[i].value1 = 0.0f;
      route[i].value2 = 0.0f;
      route[i].rpm = PATH_ZERO_ALIGN_RPM;
      i++;
    }
    route[i] = map_path_steps[source];
    /* Equal motor pulses do not close chassis yaw. Early forwards use the
     * same encoder-distance/IMU-heading control as the later straights. */
    if (route[i].type == MAP_FORWARD_POSITION) route[i].type = MAP_FORWARD;
    i++;
  }
  #if !TASK1_SKIP_POST_TURN_LEFT
  route[i].type = MAP_STRAFE;
  route[i].value1 = TASK1_POST_TURN_LEFT_MM;
  route[i].value2 = 0.0f;
  route[i].rpm = TASK1_POST_TURN_LEFT_RPM;
  i++;
  #endif
  route[i].type = MAP_TASK1;
  route[i].value1 = TASK1_FORWARD_MM;
  route[i].value2 = 0.0f;
  route[i].rpm = TASK1_SPEED_RPM;
  i++;
#if TASK1_POST_WAIT_STEP_COUNT
  route[i].type = MAP_WAIT_MS;
  route[i].value1 = (float)TASK1_WAIT_MS;
  route[i].value2 = 0.0f;
  route[i].rpm = 0U;
  i++;
#endif
  route[i].type = MAP_FORWARD;
  route[i].value1 = TASK1_CONTINUE_MM;
  route[i].value2 = 0.0f;
  route[i].rpm = TASK1_SPEED_RPM;
  i++;
  route[i].type = MAP_PA1_PULSE_MS;
  route[i].value1 = (float)TASK1_PA1_PULSE_MS;
  route[i].value2 = 0.0f;
  route[i].rpm = 0U;
  i++;
  route[i].type = MAP_WAIT_MS;
  route[i].value1 = (float)TASK1_CONTINUE_WAIT_MS;
  route[i].value2 = 0.0f;
  route[i].rpm = 0U;
  i++;
  route[i].type = MAP_FORWARD;
  route[i].value1 = TASK1_EXTRA_FORWARD_MM;
  route[i].value2 = 0.0f;
  route[i].rpm = TASK1_SPEED_RPM;
  i++;
  route[i].type = MAP_STRAFE;
  route[i].value1 = PATH_PRE_TURN2_STRAFE_MM;
  route[i].value2 = 0.0f;
  route[i].rpm = PATH_SPEED_RPM;
  i++;
  route[i].type = MAP_TURN_ABSOLUTE;
  route[i].value1 = PATH_ARC2_TARGET_HEADING_DEG;
  route[i].value2 = 0.0f;
  route[i].rpm = PATH_TURN2_RPM;
  i++;
  route[i].type = MAP_STRAFE;
  route[i].value1 = TASK1_FINAL_LEFT_MM;
  route[i].value2 = 0.0f;
  route[i].rpm = PATH_SPEED_RPM;
  i++;
  route[i].type = MAP_FORWARD;
  route[i].value1 = TASK1_FINAL_FORWARD_MM;
  route[i].value2 = 0.0f;
  route[i].rpm = TASK1_SPEED_RPM;
  i++;
  route[i].type = MAP_WAIT_MS;
  route[i].value1 = (float)TASK1_FINAL_WAIT_MS;
  route[i].value2 = 0.0f;
  route[i].rpm = 0U;
  i++;
  route[i].type = MAP_FORWARD;
  route[i].value1 = TASK1_LAST_FORWARD_MM;
  route[i].value2 = 0.0f;
  route[i].rpm = TASK1_SPEED_RPM;
#if defined(CHASSIS_ROUTE_R41) && CHASSIS_ROUTE_R41
  /* Formal R41: hold map yaw in forward and diagonal moves. */
  for (i=0U;i<TASK1_TEST_STEP_COUNT;i++)
  {
    if (route[i].type == MAP_MOVE_XY) route[i].type = MAP_MOVE_XY_CLOSED_LOOP;
    if (route[i].type == MAP_FORWARD || route[i].type == MAP_MOVE_XY_CLOSED_LOOP)
      route[i].rpm = (i == 3U) ? 50U : TASK1_SPEED_RPM;
  }
  route[1].value1 = 550.0f; /* Step 2: left 565 - 15 mm. */
  route[7].value1 = 970.0f; /* Step 8: forward. */
  route[9].value1 = 89.25f; /* First fixed map heading: 89.5 - 0.25 deg. */
  route[TASK3_ROUTE_STEP_INDEX - 2U].value1 = PATH_ARC2_TARGET_HEADING_DEG;
  route[TASK3_ROUTE_STEP_INDEX - 2U].rpm = 50U;
  /* Finish the short lateral correction from encoder feedback and map yaw. */
  route[TASK3_ROUTE_STEP_INDEX - 1U].type = MAP_MOVE_XY_CLOSED_LOOP;
  route[TASK3_ROUTE_STEP_INDEX - 1U].value1 = 0.0f;
  route[TASK3_ROUTE_STEP_INDEX - 1U].value2 = TASK1_FINAL_LEFT_MM;
#endif
#if R41_ROUTE_ONLY || R41_BALL_ONLY
  i = 0U;
  for (source = 0U; source < TASK1_TEST_STEP_COUNT; source++)
  {
    MapStep step = route[source];
    if (step.type == MAP_PA1_PULSE_MS || step.type == MAP_WAIT_MS) continue;
#if R41_ROUTE_ONLY
    if (step.type == MAP_TASK1) step.type = MAP_FORWARD;
#endif
    route[i++] = step;
  }
  *count = i;
#else
  *count = TASK1_TEST_STEP_COUNT;
#endif
  return route;
}
