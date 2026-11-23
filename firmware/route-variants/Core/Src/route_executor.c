#include "route_executor.h"

#include "drivebase.h"
#include "imu.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ROUTE_MAX_SEGMENTS (32U)
#define ROUTE_INTER_SEGMENT_SETTLE_MS (200U)

typedef struct
{
  const RouteSegment *segments;
  RouteStatus status;
  float calibration_offset_mm[ROUTE_MAX_SEGMENTS];
  uint32_t segment_started_ms;
  uint32_t settle_started_ms;
} route_context_t;

static route_context_t route;

void route_executor_init(void)
{
  (void)memset(&route, 0, sizeof(route));
  route.status.state = ROUTE_IDLE;
  motion_init();
}

bool route_executor_start(const RouteSegment *segments, uint16_t count,
                          uint16_t start_segment, uint32_t now_ms)
{
  if ((segments == NULL) || (count == 0U) ||
      (count > ROUTE_MAX_SEGMENTS) || (start_segment >= count) ||
      ((route.status.state != ROUTE_IDLE) &&
       (route.status.state != ROUTE_DONE) &&
       (route.status.state != ROUTE_FAULT)))
  {
    return false;
  }

  route.segments = segments;
  route.status.state = ROUTE_START_SEGMENT;
  route.status.fault = ROUTE_FAULT_NONE;
  route.status.segment_index = start_segment;
  route.status.segment_count = count;
  route.status.motion_result = MOTION_RESULT_IDLE;
  route.segment_started_ms = now_ms;
  return true;
}

static void route_enter_fault(RouteFault fault)
{
  motion_stop();
  drive_stop();
  route.status.state = ROUTE_FAULT;
  route.status.fault = fault;
}

static void route_start_current(uint32_t now_ms)
{
  const RouteSegment *segment =
      &route.segments[route.status.segment_index];
  MotionResult result = MOTION_RESULT_INVALID_ARGUMENT;

  route.status.segment_type = segment->type;
  route.status.target = segment->value1;
  route.segment_started_ms = now_ms;

  switch (segment->type)
  {
    case SEG_STRAIGHT:
      route.status.target +=
          route.calibration_offset_mm[route.status.segment_index];
      result = drive_straight_mm(route.status.target, segment->value2,
                                 segment->max_speed);
      motion_configure_segment(segment->tolerance,
                               segment->decel_distance_mm);
      break;
    case SEG_TURN_ABS:
      result = turn_to_yaw(segment->value1, segment->max_speed);
      motion_configure_segment(segment->tolerance, 0.0f);
      break;
    case SEG_WAIT:
      route.status.state = ROUTE_RUNNING;
      route.status.motion_result = MOTION_RESULT_RUNNING;
      return;
    case SEG_ACTION:
      route_enter_fault(ROUTE_FAULT_ACTION_UNSUPPORTED);
      return;
    default:
      route_enter_fault(ROUTE_FAULT_INVALID_SEGMENT);
      return;
  }

  route.status.motion_result = result;
  if (result == MOTION_RESULT_DONE)
  {
    route.status.state = ROUTE_SETTLING;
    route.settle_started_ms = now_ms;
  }
  else if (result == MOTION_RESULT_RUNNING)
  {
    route.status.state = ROUTE_RUNNING;
  }
  else
  {
    route_enter_fault(ROUTE_FAULT_MOTION);
  }
}

static void route_finish_segment(uint32_t now_ms)
{
  drive_stop();
  route.status.state = ROUTE_SETTLING;
  route.settle_started_ms = now_ms;
}

void route_executor_update(uint32_t now_ms)
{
  MotionStatus motion_status;
  const RouteSegment *segment;

  if ((route.status.state == ROUTE_IDLE) ||
      (route.status.state == ROUTE_DONE) ||
      (route.status.state == ROUTE_FAULT))
  {
    return;
  }
  if ((route.segments == NULL) ||
      (route.status.segment_index >= route.status.segment_count))
  {
    route_enter_fault(ROUTE_FAULT_INVALID_ROUTE);
    return;
  }
  if (route.status.state == ROUTE_START_SEGMENT)
  {
    route_start_current(now_ms);
    return;
  }

  segment = &route.segments[route.status.segment_index];
  if (route.status.state == ROUTE_RUNNING)
  {
    if (segment->type == SEG_WAIT)
    {
      if ((now_ms - route.segment_started_ms) >= (uint32_t)segment->value1)
      {
        route_finish_segment(now_ms);
      }
      return;
    }

    motion_update(now_ms);
    motion_get_status(&motion_status);
    route.status.motion_result = motion_status.result;
    route.status.actual_distance_mm = motion_status.actual_distance_mm;
    route.status.yaw_deg = motion_status.current_yaw_deg;
    if (motion_status.state == MOTION_STATE_DONE)
    {
      route_finish_segment(now_ms);
    }
    else if (motion_status.state == MOTION_STATE_FAULT)
    {
      route_enter_fault(ROUTE_FAULT_MOTION);
    }
    return;
  }

  if ((route.status.state == ROUTE_SETTLING) &&
      ((now_ms - route.settle_started_ms) >= ROUTE_INTER_SEGMENT_SETTLE_MS))
  {
    route.status.segment_index++;
    if (route.status.segment_index >= route.status.segment_count)
    {
      drive_stop();
      route.status.state = ROUTE_DONE;
    }
    else
    {
      route.status.state = ROUTE_START_SEGMENT;
    }
  }
}

void route_executor_stop(void)
{
  motion_stop();
  drive_stop();
  route.status.state = ROUTE_IDLE;
  route.status.fault = ROUTE_FAULT_NONE;
}

bool route_executor_set_calibration_offset(uint16_t segment_index,
                                           float offset_mm)
{
  if ((segment_index >= ROUTE_MAX_SEGMENTS) || !isfinite(offset_mm))
  {
    return false;
  }
  route.calibration_offset_mm[segment_index] = offset_mm;
  return true;
}

void route_executor_get_status(RouteStatus *status)
{
  if (status != NULL)
  {
    *status = route.status;
  }
}
