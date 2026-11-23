#ifndef TASK1_PICK_PLACE_H
#define TASK1_PICK_PLACE_H
#include "arm_action1.h"
#define TASK1_PICK_SHOULDER_DELAY_MS 200U

typedef enum {
  TASK1_PICK_IDLE, TASK1_PICK_OPENING, TASK1_PICK_MOVING,
  TASK1_PICK_CLOSING, TASK1_PICK_BIN_MOVING, TASK1_PICK_RELEASING,
  TASK1_PICK_DONE, TASK1_PICK_STOPPED, TASK1_PICK_FAULT, TASK1_PICK_WAIT_TRANSFER,
  TASK1_PICK_LIFTING, TASK1_PICK_BIN_FACING, TASK1_PICK_WAIT_BIN_VISION,
  TASK1_PICK_BIN_RETRACTING
} Task1PickState;

typedef enum { TASK1_PATH_NONE,TASK1_PATH_LOWER,TASK1_PATH_LIFT,
  TASK1_PATH_BIN_RAISE,TASK1_PATH_BIN_TURN,TASK1_PATH_BIN_LOWER } Task1PathStage;
typedef enum { TASK1_PICK_ERROR_NONE, TASK1_PICK_ERROR_CONFIG,
  TASK1_PICK_ERROR_ARM, TASK1_PICK_ERROR_SERVO } Task1PickError;
typedef struct {
  int32_t ball_cdeg[3][ARM_MOTOR_COUNT];
  int32_t bin_cdeg[ARM_MOTOR_COUNT];
  uint32_t servo_settle_ms;
} Task1PickConfig;
typedef struct {
  bool valid;
  int64_t base_units, target_units, current_units;
} Task1PickM1Sample;
typedef struct {
  Task1PickState state;
  Task1PickError error;
  uint8_t position;
  uint16_t jaw_angle;
  HAL_StatusTypeDef servo_status;
  bool taught_path;
  Task1PathStage path_stage;
  uint8_t path_step,path_total; /* Zero-based step within current lower/lift/bin path. */
  /* Latched after verified ball arrival, before clamping; retained at bin. */
  Task1PickM1Sample m1_arrival;
} Task1PickStatus;

/* Foreground only. Angles are fixed offsets from the original confirmed zero.
 * The outer sequence must verify chassis stop before Start. Init does no I/O. */
bool Task1PickPlace_Init(const Task1PickConfig *config);
bool Task1PickPlace_Start(uint8_t position, uint32_t now_ms);
bool Task1PickPlace_StartDeferred(uint8_t position, uint32_t now_ms);
bool Task1PickPlace_ContinueToBin(void);
bool Task1PickPlace_StartFixedDrop(void);
/* Open at the rear observation pose after the outer bucket/stop gate. */
bool Task1PickPlace_ReleaseAtBin(void);
/* Raised turn only. Wait for bucket vision with the jaw closed. */
bool Task1PickPlace_FaceBin(void);
/* Reverse only visited bin path steps after release, then hold view pose. */
bool Task1PickPlace_ReturnFromBin(void);
void Task1PickPlace_Update(uint32_t now_ms);
/* Stop/fault retain the last jaw PWM command, including a carried ball. */
void Task1PickPlace_Stop(void);
const Task1PickStatus *Task1PickPlace_GetStatus(void);
#endif
