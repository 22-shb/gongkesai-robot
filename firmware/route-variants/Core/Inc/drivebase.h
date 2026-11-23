#ifndef DRIVEBASE_H
#define DRIVEBASE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  DRIVE_WHEEL_LF = 0,
  DRIVE_WHEEL_LR,
  DRIVE_WHEEL_RF,
  DRIVE_WHEEL_RR,
  DRIVE_WHEEL_COUNT
} DriveWheel;

typedef struct
{
  int64_t pos_count[DRIVE_WHEEL_COUNT];
  float position_deg[DRIVE_WHEEL_COUNT];
  float distance_mm[DRIVE_WHEEL_COUNT];
  float rpm[DRIVE_WHEEL_COUNT];
  uint32_t last_update_ms[DRIVE_WHEEL_COUNT];
  bool online[DRIVE_WHEEL_COUNT];
  bool fault[DRIVE_WHEEL_COUNT];
  float left_distance_mm;
  float right_distance_mm;
  float segment_distance_mm;
} DriveFeedback;

bool drive_init(void);
void drive_update(uint32_t now_ms);
bool drive_is_healthy(uint32_t now_ms);
void drive_set_wheel_rpm(float fl, float rl, float fr, float rr);
void drive_stop(void);
void drive_emergency_stop(void);
bool drive_is_stopped(void);
bool drive_read_feedback(DriveFeedback *fb);
void drive_reset_segment_origin(void);
float drive_get_segment_distance_mm(void);
float drive_position_units_to_mm(DriveWheel wheel, int64_t units);

#ifdef __cplusplus
}
#endif

#endif /* DRIVEBASE_H */
