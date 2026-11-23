#include "route_executor.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static MotionStatus fake_motion;
static float started_distance;
static float started_yaw;
static unsigned int stop_count;

void motion_init(void)
{
  (void)memset(&fake_motion, 0, sizeof(fake_motion));
  fake_motion.state = MOTION_STATE_IDLE;
}

MotionResult drive_straight_mm(float distance_mm, float target_yaw_deg,
                               float max_rpm)
{
  (void)max_rpm;
  started_distance = distance_mm;
  started_yaw = target_yaw_deg;
  fake_motion.state = MOTION_STATE_RUNNING;
  fake_motion.result = MOTION_RESULT_RUNNING;
  return MOTION_RESULT_RUNNING;
}

MotionResult turn_to_yaw(float target_yaw_deg, float max_rpm)
{
  (void)max_rpm;
  started_yaw = target_yaw_deg;
  fake_motion.state = MOTION_STATE_RUNNING;
  fake_motion.result = MOTION_RESULT_RUNNING;
  return MOTION_RESULT_RUNNING;
}

MotionResult turn_relative(float delta_deg, float max_rpm)
{
  return turn_to_yaw(delta_deg, max_rpm);
}

void motion_configure_segment(float tolerance, float decel_distance_mm)
{
  (void)tolerance;
  (void)decel_distance_mm;
}

void motion_update(uint32_t now_ms)
{
  (void)now_ms;
}

void motion_stop(void)
{
  stop_count++;
}

void motion_get_status(MotionStatus *status)
{
  *status = fake_motion;
}

void drive_stop(void)
{
  stop_count++;
}

float imu_get_yaw_deg(void)
{
  return 0.0f;
}

static RouteStatus Status(void)
{
  RouteStatus status;

  route_executor_get_status(&status);
  return status;
}

static void TestRouteProgressAndOffset(void)
{
  const RouteSegment segments[] =
  {
    {SEG_STRAIGHT, 500.0f, 0.0f, 30.0f, 8.0f, 150.0f, 0U},
    {SEG_TURN_ABS, 90.0f, 0.0f, 20.0f, 1.5f, 0.0f, 0U}
  };

  route_executor_init();
  assert(route_executor_set_calibration_offset(0U, 20.0f));
  assert(route_executor_start(segments, 2U, 0U, 0U));
  route_executor_update(0U);
  assert(Status().state == ROUTE_RUNNING);
  assert(started_distance == 520.0f);
  assert(started_yaw == 0.0f);

  fake_motion.state = MOTION_STATE_DONE;
  fake_motion.result = MOTION_RESULT_DONE;
  route_executor_update(100U);
  assert(Status().state == ROUTE_SETTLING);
  route_executor_update(300U);
  assert(Status().state == ROUTE_START_SEGMENT);
  route_executor_update(301U);
  assert(Status().state == ROUTE_RUNNING);
  assert(started_yaw == 90.0f);

  fake_motion.state = MOTION_STATE_DONE;
  route_executor_update(400U);
  route_executor_update(600U);
  assert(Status().state == ROUTE_DONE);
  assert(stop_count > 0U);
}

static void TestWaitAndUnsupportedAction(void)
{
  const RouteSegment wait_route[] =
  {
    {SEG_WAIT, 50.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U},
    {SEG_ACTION, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 7U}
  };

  route_executor_init();
  assert(route_executor_start(wait_route, 2U, 0U, 100U));
  route_executor_update(100U);
  route_executor_update(149U);
  assert(Status().state == ROUTE_RUNNING);
  route_executor_update(150U);
  assert(Status().state == ROUTE_SETTLING);
  route_executor_update(350U);
  route_executor_update(351U);
  assert(Status().state == ROUTE_FAULT);
  assert(Status().fault == ROUTE_FAULT_ACTION_UNSUPPORTED);
}

int main(void)
{
  TestRouteProgressAndOffset();
  TestWaitAndUnsupportedAction();
  puts("route executor smoke tests: PASS");
  return 0;
}
