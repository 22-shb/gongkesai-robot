#ifndef MAP_PATH_H
#define MAP_PATH_H

#include "stm32f4xx_hal.h"
#include "motion_control.h"
#include "arc_control.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  MAP_FORWARD = 0,
  MAP_STRAFE,
  MAP_MOVE_XY,
  MAP_ARC_RIGHT,
  MAP_TURN_RELATIVE,
  MAP_FORWARD_POSITION, /* Emm position command; motor controller closes distance. */
  MAP_TURN_ABSOLUTE, /* Appended: value1 is a RIGHT-positive map heading. */
  MAP_TASK1, /* Calls Task1_Start, serviced like a closed-loop straight. */
  MAP_WAIT_MS, /* value1: milliseconds after confirmed stop; rpm/value2: zero. */
  MAP_PA1_PULSE_MS, /* PA1 high for value1 ms after confirmed stop, then low. */
  MAP_MOVE_XY_CLOSED_LOOP /* Forward/left vector with encoder + IMU feedback. */
} MapStepType;

typedef struct
{
  MapStepType type;
  float value1; /* distance mm, arc/relative angle, or absolute map heading */
  float value2; /* strafe mm for MOVE_XY or center radius for ARC_RIGHT */
  uint16_t rpm;
} MapStep;

typedef enum
{
  MAP_IDLE = 0,
  MAP_START_STEP,
  MAP_MOVING,
  MAP_TURNING,
  MAP_ARCING,
  MAP_DONE,
  MAP_FAULT,
  MAP_ALIGNING, /* Appended to preserve existing OLED/debug state numbers. */
  MAP_PAUSED, /* Checkpoint after a completed and stopped step. */
  MAP_WAITING /* Timed stopped wait, health and stop button remain serviced. */
} MapState;

typedef enum
{
  MAP_FAULT_NONE = 0,
  MAP_FAULT_ARGUMENT,
  MAP_FAULT_IMU,
  MAP_FAULT_MOTOR,
  MAP_FAULT_TIMEOUT,
  MAP_FAULT_TURN,
  MAP_FAULT_STRAIGHT,
  MAP_FAULT_ARC_DISTANCE
} MapFault;

typedef struct
{
  MapState state;
  MapFault fault;
  uint16_t step_index;
  uint16_t step_count;
  float arc_forward_rpm;
  /* Map headings are RIGHT-positive. Planned is the active step's endpoint,
   * retained on completion/fault; only the error is wrapped to [-180,180). */
  float planned_heading_deg;
  float current_heading_deg;
  float heading_error_deg;
  /* Frozen before motion_stop() resets the underlying controller result. */
  bool straight_fault_valid;
  MotionStatus straight_fault;
  bool arc_status_valid;
  ArcStatus arc;
  HAL_StatusTypeDef last_status;
} MapStatus;

extern const MapStep map_path_steps[];
extern const uint16_t map_path_step_count;

void MapPath_Init(void);
bool MapPath_Start(const MapStep *steps, uint16_t count, uint32_t now_ms);
/* Configure the next checkpoint before starting a step.
 * Resume preserves heading and next-step index. */
bool MapPath_PauseAfter(uint16_t completed_steps);
/* Opt-in after Start, before Update: omit redundant stops only between
 * adjacent completed position moves inside this prefix. */
bool MapPath_ChainPositionSteps(uint16_t prefix_steps);
bool MapPath_Resume(uint32_t now_ms);
#if TASK2_ROUTE_YOLO
bool MapPath_CompleteTask2(uint32_t now_ms);
#if TASK3_ROUTE_YOLO
bool MapPath_ResumeTask3(float forward_mm, uint32_t now_ms);
#endif
#endif
#if TASK1_ROUTE_YOLO
/* Resume the paused task straight using the verified net encoder displacement. */
bool MapPath_ResumeTask1(float forward_mm, float left_mm, uint32_t now_ms);
#endif
void MapPath_OnImuSample(uint32_t sample_ms);
void MapPath_Update(uint32_t now_ms);
void MapPath_Abort(MapFault fault);
void MapPath_GetStatus(MapStatus *status);

#endif /* MAP_PATH_H */
