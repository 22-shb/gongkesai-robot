#ifndef TASK1_SINGLE_BALL_H
#define TASK1_SINGLE_BALL_H
#include "vision_align.h"
#include "task1_complete_config.h"
#include "task1_trace.h"
#ifndef TASK1_SINGLE_BALL_ENABLED
#define TASK1_SINGLE_BALL_ENABLED 1
#endif
#ifndef TASK1_POST_PICK_BIN_VISION
#define TASK1_POST_PICK_BIN_VISION 0
#endif
#ifndef TASK1_VISIBLE_TARGET_SEARCH
#define TASK1_VISIBLE_TARGET_SEARCH 0
#endif
/* Match camera tolerances. Retain the original commissioning axis mapping:
 * image X -> forward; image DY (positive up) -> negative right translation. */
#define TASK1_SINGLE_X_TOL_PX 3
#define TASK1_SINGLE_Y_TOL_PX 3
#define TASK1_SINGLE_FORWARD_SIGN 1.0f
#define TASK1_SINGLE_RIGHT_SIGN (-1.0f)
#define TASK1_SINGLE_KP 0.30f
#define TASK1_SINGLE_KP_Y 0.30f
#define TASK1_SINGLE_MAX_RPM 10.0f
#define TASK1_SINGLE_SWEEP_RAMP_STEP_RPM 3.0f
#define TASK1_SINGLE_SWEEP_RAMP_INTERVAL_MS 40U
#define TASK1_SINGLE_SEARCH_RPM 6.0f
#define TASK1_SINGLE_RX_TIMEOUT_MS 300U
#define TASK1_SINGLE_PHASE_TIMEOUT_MS 30000U
#define TASK1_SINGLE_ARM_PHASE_TIMEOUT_MS 60000U
#define TASK1_SINGLE_TASK_TIMEOUT_MS 180000U

typedef enum { SINGLE_IDLE, SINGLE_LOOK, SINGLE_COMMIT, SINGLE_PICK,
  SINGLE_RESTORE_VIEW, SINGLE_BIN, SINGLE_DONE, SINGLE_NO_TARGET,
  SINGLE_STOPPED, SINGLE_FAULT, SINGLE_BIN_LOOK, SINGLE_BIN_HOLD,
  SINGLE_RETURN_Y, SINGLE_FACE_BIN, SINGLE_BIN_RELEASE, SINGLE_BIN_RETRACT,
  SINGLE_ANCHOR_Y,SINGLE_TRACE_BACK } Task1SinglePhase;
typedef struct {
  Task1SinglePhase phase;
  AlignError error;
  uint8_t current_slot, requested_slot, color, target, token, picked_slot;
  uint8_t colors[3];
  int16_t dx,dy;
  bool carrying;
  bool search_forward;
  bool bin_found;
  uint8_t bin_score,bin_stable;
  uint8_t return_stable;
  uint8_t target_position;
  int16_t bin_x,bin_y;
  uint16_t bin_size;
  float bin_forward_rpm,bin_right_rpm; /* Requested PID output; not measured wheel speed. */
  uint32_t tx_count, rx_count;
  uint32_t last_tx_tick,last_rx_tick;
  uint8_t last_sent_command;
  Task1SinglePhase fault_from;
  bool bin_received; /* A matching MODE18 was received, even if FOUND=0. */
  uint8_t last_command, tx_status; /* HAL_OK=0, ERROR=1, BUSY=2, TIMEOUT=3. */
} Task1SingleStatus;
void Task1Single_Init(void);
void Task1Single_SetTravelLimit(float distance_mm);
bool Task1Single_Start(uint32_t now);
void Task1Single_Update(uint32_t now);
void Task1Single_Stop(void);
const Task1SingleStatus *Task1Single_GetStatus(void);
bool Task1Single_TakeResult(uint8_t *slot);
#endif
