#ifndef ROUTE_TABLE_H
#define ROUTE_TABLE_H

#include <stdint.h>

typedef enum
{
  SEG_STRAIGHT = 0,
  SEG_TURN_ABS,
  SEG_WAIT,
  SEG_ACTION
} SegmentType;

typedef struct
{
  SegmentType type;
  float value1;       /* distance_mm, yaw_deg, or wait_ms */
  float value2;       /* target yaw for a straight segment */
  float max_speed;
  float tolerance;
  float decel_distance_mm;
  uint16_t action_id;
} RouteSegment;

extern const RouteSegment route_test_segments[];
extern const uint16_t route_test_segment_count;

#endif /* ROUTE_TABLE_H */
