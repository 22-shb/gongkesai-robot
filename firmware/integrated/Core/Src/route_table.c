#include "route_table.h"

/* Commissioning route only. Distances remain nominal until measured on the
 * actual competition surface. */
const RouteSegment route_test_segments[] =
{
  {SEG_STRAIGHT, 500.0f, 0.0f, 30.0f, 8.0f, 150.0f, 0U},
  {SEG_TURN_ABS, 90.0f, 0.0f, 20.0f, 1.5f, 0.0f, 0U},
  {SEG_STRAIGHT, 500.0f, 90.0f, 30.0f, 8.0f, 150.0f, 0U},
  {SEG_TURN_ABS, 0.0f, 0.0f, 20.0f, 1.5f, 0.0f, 0U}
};

const uint16_t route_test_segment_count =
    (uint16_t)(sizeof(route_test_segments) / sizeof(route_test_segments[0]));
