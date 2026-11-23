#ifndef ARC_CONTROL_H
#define ARC_CONTROL_H
#include <stdbool.h>
#include <stdint.h>

typedef enum {
  ARC_STATE_IDLE = 0, ARC_STATE_RUNNING, ARC_STATE_ALIGNING,
  ARC_STATE_SETTLING, ARC_STATE_DONE, ARC_STATE_FAULT
} ArcState;
typedef enum {
  ARC_FAULT_NONE = 0, ARC_FAULT_IMU, ARC_FAULT_DRIVE,
  ARC_FAULT_TIMEOUT, ARC_FAULT_DISTANCE, ARC_FAULT_HEADING
} ArcFault;
typedef struct {
  ArcState state;
  ArcFault fault;
  float target_heading_deg, current_heading_deg, heading_error_deg;
  float desired_heading_deg;
  float target_center_mm, target_left_mm, target_right_mm;
  float actual_center_mm, actual_left_mm, actual_right_mm;
  float forward_rpm, turn_rpm; /* turn RPM remains chassis LEFT-positive. */
} ArcStatus;

void arc_init(void);
bool arc_start_right(float angle_deg, float center_radius_mm,
                     float rotation_radius_mm, float outer_rpm,
                     float target_heading_deg, uint32_t now_ms);
void arc_update(uint32_t now_ms);
void arc_stop(void);
void arc_get_status(ArcStatus *status);
#endif
