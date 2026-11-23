#ifndef ARM_ACTION1_H
#define ARM_ACTION1_H

#include "arm_motor.h"

#ifndef ARM_ACTION1_MODE
#define ARM_ACTION1_MODE (0)
#endif

#define ARM_ACTION1_COUNTDOWN_MS (5000U)
#define ARM_ACTION1_BASE_RPM (22U)
#define ARM_ACTION1_BASE_TURN_RPM (50U)
#define ARM_ACTION1_BASE_TURN_ACCEL_GRADE (120U) /* Gentler Emm position ramp for fast yaw. */
#define ARM_ACTION1_ELBOW_RPM (22U)
#define ARM_ACTION1_SHOULDER_RPM (60U)
/* Emm nonzero grade retains accel/decel. 180 ramps more gently than 200. */
#define ARM_ACTION1_ACCEL_GRADE (180U)
/* Fast travel finishes in ~2-3 s; do not leave feedback blind for 3 s. */
#define ARM_ACTION1_QUIET_MS (100U)
#define ARM_ACTION1_POLL_MS (100U)
#define ARM_ACTION1_TIMEOUT_MS (15000U)
#define ARM_ACTION1_TOL_UNITS (200LL)
/* Shaft feedback, 65536 units/rev. Keep initial-zero and wrong-direction
 * checks tight, but do not abort the driver's normal endpoint convergence. */
#define ARM_ACTION1_ENDPOINT_TOL_UNITS (364LL) /* ~2 degrees, arrival/hold. */
#define ARM_ACTION1_OVERSHOOT_UNITS (546LL) /* ~3 degrees, forward envelope. */
#define ARM_ACTION1_SETTLE_MS (300U)
#define ARM_ACTION1_COORD_POLL_MS (50U)
#define ARM_ACTION1_COORD_SETTLE_MS (100U)
#define ARM_ACTION1_STABLE_UNITS (40LL) /* ~0.22 degrees across settle window. */

typedef enum {
  ARM_ACTION_WAIT_ZERO = 0,
  ARM_ACTION_READY,
  ARM_ACTION_COUNTDOWN,
  ARM_ACTION_MOVING,
  ARM_ACTION_DONE,
  ARM_ACTION_FAULT,
  ARM_ACTION_STOPPED
} ArmAction1State;

typedef enum {
  ARM_ACTION_FAULT_NONE = 0,
  ARM_ACTION_FAULT_COMM,
  ARM_ACTION_FAULT_STALL,
  ARM_ACTION_FAULT_ENABLE,
  ARM_ACTION_FAULT_POSITION,
  ARM_ACTION_FAULT_TIMEOUT
} ArmAction1Fault;

typedef struct {
  ArmAction1State state;
  ArmAction1Fault fault;
  HAL_StatusTypeDef hal_status;
  HAL_StatusTypeDef stop_status;
  /* Per-axis query result, independent of a motion/position check failure. */
  HAL_StatusTypeDef feedback_status[ARM_MOTOR_COUNT];
  ArmAction1State fault_state; /* State at the first fault, before stopping. */
  uint8_t fault_axis;
  uint8_t zero_valid;
  uint8_t at_action1; /* Last successfully reached endpoint. */
  uint8_t target_is_action1;
  uint8_t flags[ARM_MOTOR_COUNT];
  int64_t base[ARM_MOTOR_COUNT];
  int64_t target[ARM_MOTOR_COUNT];
  int64_t current[ARM_MOTOR_COUNT];
  int64_t start[ARM_MOTOR_COUNT]; /* Current leg's hold reference / envelope. */
  int64_t fault_reference[ARM_MOTOR_COUNT]; /* Target for MOVE, start for HOLD. */
  uint32_t countdown_seconds;
  uint8_t launch_stage; /* 0=sync, 1/2=M3 pending/launched, 3=coordinated, 4/5=M2 pending/launched. */
  uint8_t held_axes; /* Coordinated leg: bit0=M1 nominal target unchanged, no position FD. */
  uint16_t command_rpm[ARM_MOTOR_COUNT]; /* This leg's actual per-axis caps. */
  uint32_t timeout_ms; /* Legacy15s; coordinated travel-based15..60s. */
} ArmAction1Status;

/* Main loop only; UART4 transport initialized and boot release verified.
 * ConfirmZero is a human assertion of PHYSICAL alignment, not auto homing.
 * It captures a RAM offset, enables all axes and checks holding feedback.
 * Start requires READY or DONE, and alternates action 1 / the saved zero.
 * Each leg requires a new explicit request; reset invalidates the reference.
 * Stop/fault keep enabled motors holding; they never disable a loaded arm. */
void ArmAction1_Init(void);
bool ArmAction1_ConfirmZero(void);
/* Change the action goal only while holding the confirmed zero (READY or
 * DONE after retraction). Never recaptures the baseline. Offsets are
 * motor-shaft centidegrees; the existing taught goal remains the boot default. */
bool ArmAction1_SetActionOffsetsCdeg(const int32_t offsets[ARM_MOTOR_COUNT]);
/* Immediate transition from a verified READY/DONE pose to a fixed goal
 * relative to the ORIGINAL confirmed zero; no toggle or countdown. */
bool ArmAction1_MoveToOffsetsCdeg(const int32_t offsets[ARM_MOTOR_COUNT]);
/* From verified zero, M3 leads and M2 waits for 65 degrees at the joint. */
bool ArmAction1_MoveFromZeroShoulderFirstCdeg(const int32_t offsets[ARM_MOTOR_COUNT]);
/* Scale speed by each axis travel to similar durations. Dispatch M2/M3/M1
 * with immediate per-axis commands at normal UART frame gaps, not broadcast
 * cache retriggers. Integer RPM/dispatch skew/load still require feedback.
 * Limits must be nonzero and no higher than the existing per-axis caps.
 * When a previously reached M1 nominal target is unchanged, keep it enabled
 * and monitored without resending residual M1 position corrections. */
bool ArmAction1_MoveToOffsetsCoordinatedCdeg(const int32_t offsets[ARM_MOTOR_COUNT],
                                          const uint16_t limits[ARM_MOTOR_COUNT]);
#define ARM_ACTION1_DROP_M2_RPM 55U
#define ARM_ACTION1_DROP_M3_RPM 50U
/* Rear drop only: hold the existing M1 target and launch M2/M3 together. */
bool ArmAction1_MoveDropPairCdeg(const int32_t offsets[ARM_MOTOR_COUNT]);
/* M1/M2 launch first; M3 starts after a bounded, nonblocking 0..1000ms delay. */
bool ArmAction1_MoveToOffsetsDelayedShoulderCdeg(const int32_t offsets[ARM_MOTOR_COUNT],
                                               uint32_t delay_ms);
bool ArmAction1_Start(void);
/* Application entry: execute ONLY action 1 immediately (no countdown/toggle).
 * Requires Init + explicit ConfirmZero beforehand. Call from the main loop
 * when the chassis accepts its first move, then keep calling Update each loop.
 * Returns true if started or already at action 1 with verified holding;
 * false while busy, uncalibrated, stopped, or faulted. Never recaptures zero.
 * No whole-motion wait; individual UART transactions are bounded blocking. */
bool ArmAction1_Execute(void);
bool ArmAction1_ExecuteFromZeroShoulderFirst(void);
/* Fixed return to the ConfirmZero baseline, immediate and idempotent. */
bool ArmAction1_Retract(void);
/* Opening route only: allow a small folded M3 deflection through the next start. */
bool ArmAction1_RetractOpening(void);
/* READY/DONE only. Query enabled/stall/position; fault and stop on mismatch. */
bool ArmAction1_VerifyHold(void);
#if TASK2_ROUTE_YOLO
bool ArmAction1_ReclaimAimHold(void);
#endif
/* Map translation only. Confirm a small transient hold error on the next poll. */
bool ArmAction1_VerifyTravelHold(bool allow_pose_deviation);
/* DONE only. Fresh feedback: BUSY while outside the hold window; ERROR on a driver fault. */
HAL_StatusTypeDef ArmAction1_PollSettlingHold(void);
void ArmAction1_Stop(void);
void ArmAction1_Update(uint32_t now_ms);
const ArmAction1Status *ArmAction1_GetStatus(void);

#endif
