#ifndef UART5_TASK8_TEST_H
#define UART5_TASK8_TEST_H
#include "map_path.h"
#include "arm_action1.h"
#include "chassis_task1.h"
#include <stdbool.h>
#include <stdint.h>

#define UART5_TASK8_ROUTE_COUNT (TASK1_TASK_STEP_INDEX+1U)
#define UART5_TASK8_TOTAL_STEPS UART5_TASK8_ROUTE_COUNT
#define UART5_TASK8_PREPARE_INDEX (10U) /* After turn: forward660 when left50 is omitted. */
#define UART5_TASK8_SERVO_DEG (70U)
#define UART5_TASK8_GRAB_M1_CDEG (26000L)
#define UART5_TASK8_GRAB_M2_CDEG (-15300L)
#define UART5_TASK8_GRAB_M3_CDEG (37800L)
#define UART5_TASK8_BAUD_RATE (115200U)
#define UART5_TASK8_TX_TIMEOUT_MS (50U)
#define UART5_TASK8_QR_WAIT_TIMEOUT_MS (60000U)

typedef enum {
  UART5_TASK8_IDLE = 0, UART5_TASK8_ROUTE, UART5_TASK8_WAIT_STOP,
  UART5_TASK8_SENDING, UART5_TASK8_DONE, UART5_TASK8_STOPPED, UART5_TASK8_FAULT
} Uart5Task8State;
typedef enum {
  UART5_TASK8_ERROR_NONE = 0, UART5_TASK8_ERROR_CONFIG,
  UART5_TASK8_ERROR_ROUTE, UART5_TASK8_ERROR_CHASSIS,
  UART5_TASK8_ERROR_SERVO, UART5_TASK8_ERROR_UART,
  UART5_TASK8_ERROR_GRAB_POSE, UART5_TASK8_ERROR_ARM, UART5_TASK8_ERROR_QR_TIMEOUT
} Uart5Task8Error;
typedef struct {
  Uart5Task8State state;
  Uart5Task8Error error;
  uint16_t step;
  bool grab_pose_configured;
  bool early_arm_started;
  bool qr_received;
  bool early_retract_requested;
  bool early_retract_started;
  bool early_retracted;
  bool grab_goal_loaded;
  bool servo_set;
  bool arm_started;
  bool tx_attempted;
  HAL_StatusTypeDef last_status;
} Uart5Task8Status;

/* Isolated test: NOT connected to production main or its Keil project.
 * The temporary caller exclusively owns the route, IMU/turn/motor services.
 * Initialize peripherals, ZDT/drive, IMU/motion/turn/map and servo PWM first.
 * Initialize ArmAction1 and have the operator explicitly confirm physical zero
 * BEFORE starting; this module NEVER captures/recaptures zero automatically.
 * Pump the normal IMU/turn/drive/map loop, then Update() every iteration,
 * including after route completion while the arm is still completing its goal.
 * Do not concurrently run ArmChassisApp/ArmChassisSequence (their arm timing
 * differs). Preserve the initial arm action alongside forward650. In step2,
 * confirmed QR requests retraction; a still-moving first action completes
 * before the return starts. No QR holds the step2 endpoint for up to 60s.
 * Return can overlap step2/step3, without changing the original zero.
 * Route steps 1..12 only: turn89.5 -> left50 -> forward660 -> stop.
 * UART5 is full-duplex for the board layer's two-byte QR "ok" reply;
 * this route module never transmits vision commands.
 * Servo70 and arm goal are dispatched once left50 is actually moving.
 * No five-second hold, countdown, receive parser or vision correction.
 * Only the EARLY action retracts; the final grab pose is held after route completion. */
HAL_StatusTypeDef Uart5Task8Test_Init(void);
/* Optional override of the user-approved +260/-153/+378 degree grab pose.
 * Motor-shaft CENTIDEGREES relative
 * to the explicitly confirmed zero, M1/M2/M3 order; preserve multi-turn M3. */
HAL_StatusTypeDef Uart5Task8Test_SetGrabPoseCdeg(const int32_t offsets[ARM_MOTOR_COUNT]);
HAL_StatusTypeDef Uart5Task8Test_Start(uint32_t now_ms);
/* Foreground only: call after the board parser confirms a legal task code. */
void Uart5Task8Test_OnQrReceived(void);
void Uart5Task8Test_Update(uint32_t now_ms);
void Uart5Task8Test_Stop(void);
const Uart5Task8Status *Uart5Task8Test_GetStatus(void);
const MapStep *Uart5Task8Test_GetRoute(uint16_t *count);
#endif
