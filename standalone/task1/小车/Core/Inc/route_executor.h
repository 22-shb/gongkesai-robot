#ifndef ROUTE_EXECUTOR_H
#define ROUTE_EXECUTOR_H

#include "motion_control.h"
#include "route_table.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  ROUTE_IDLE = 0,
  ROUTE_START_SEGMENT,
  ROUTE_RUNNING,
  ROUTE_SETTLING,
  ROUTE_DONE,
  ROUTE_FAULT
} RouteState;

typedef enum
{
  ROUTE_FAULT_NONE = 0,
  ROUTE_FAULT_INVALID_ROUTE,
  ROUTE_FAULT_INVALID_SEGMENT,
  ROUTE_FAULT_MOTION,
  ROUTE_FAULT_ACTION_UNSUPPORTED
} RouteFault;

typedef struct
{
  RouteState state;
  RouteFault fault;
  uint16_t segment_index;
  uint16_t segment_count;
  SegmentType segment_type;
  float target;
  float actual_distance_mm;
  float yaw_deg;
  MotionResult motion_result;
} RouteStatus;

void route_executor_init(void);
bool route_executor_start(const RouteSegment *segments, uint16_t count,
                          uint16_t start_segment, uint32_t now_ms);
void route_executor_update(uint32_t now_ms);
void route_executor_stop(void);
bool route_executor_set_calibration_offset(uint16_t segment_index,
                                           float offset_mm);
void route_executor_get_status(RouteStatus *status);

#endif /* ROUTE_EXECUTOR_H */
