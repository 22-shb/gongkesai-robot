#ifndef MOTION_CONTROL_H
#define MOTION_CONTROL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  float kp, ki, kd;
  float integral;
  float last_error;
  float output_limit;
} PID;

typedef enum
{
  MOTION_RESULT_IDLE = 0,
  MOTION_RESULT_RUNNING,
  MOTION_RESULT_DONE,
  MOTION_RESULT_INVALID_ARGUMENT,
  MOTION_RESULT_BUSY,
  MOTION_RESULT_IMU_FAULT,
  MOTION_RESULT_DRIVE_FAULT,
  MOTION_RESULT_TIMEOUT,
  MOTION_RESULT_OVERSHOOT,
  MOTION_RESULT_FINAL_ERROR
} MotionResult;

typedef enum
{
  MOTION_MODE_NONE = 0,
  MOTION_MODE_STRAIGHT,
  MOTION_MODE_TURN
} MotionMode;

typedef enum
{
  MOTION_STATE_IDLE = 0,
  MOTION_STATE_RUNNING,
  MOTION_STATE_SETTLING,
  MOTION_STATE_DONE,
  MOTION_STATE_FAULT,
  MOTION_STATE_ALIGNING /* Appended: zero-forward endpoint heading recovery. */
} MotionState;

typedef struct
{
  MotionMode mode;
  MotionState state;
  MotionResult result;
  float target_distance_mm;
  float actual_distance_mm;
  float target_yaw_deg;
  float current_yaw_deg;
  float yaw_error_deg;
  float gyro_z_dps;
  float base_rpm;
  float correction_rpm;
  uint32_t elapsed_ms;
} MotionStatus;

void motion_init(void);
void heading_controller_reset(void);
float heading_controller_update(float target_yaw_deg, float yaw_deg,
                                float gyro_z_dps, float dt_s);
MotionResult drive_straight_mm(float distance_mm, float target_yaw_deg,
                               float max_rpm);
/* Vehicle-frame forward/left mm, holding the supplied IMU yaw. */
MotionResult drive_vector_mm(float forward_mm, float left_mm, float target_yaw_deg, float max_rpm);
MotionResult turn_to_yaw(float target_yaw_deg, float max_rpm);
MotionResult turn_relative(float delta_deg, float max_rpm);
void motion_configure_segment(float tolerance, float decel_distance_mm);
void motion_update(uint32_t now_ms);
void motion_stop(void);
void motion_get_status(MotionStatus *status);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_CONTROL_H */
