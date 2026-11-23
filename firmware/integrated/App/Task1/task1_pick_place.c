#include "task1_pick_place.h"
#include "servo_pwm.h"
#include "task1_taught_path.h"
#include <limits.h>
#include <string.h>

static const Task1PickConfig *config;
static Task1PickStatus status;
static uint32_t phase_tick, hold_tick;
static bool defer_bin;
#if TASK1_TAUGHT_PATH_ENABLED
static int32_t bin_entry_yaw;
#endif

static void fail(Task1PickError error)
{
  status.error=error; status.state=TASK1_PICK_FAULT;
  ArmAction1_Stop(); /* Never release the jaw on a failed transfer. */
}

static bool set_jaw(uint16_t degrees)
{
  status.servo_status=ServoPWM_SetAngle(TIM_CHANNEL_2,degrees);
  if(status.servo_status!=HAL_OK) { fail(TASK1_PICK_ERROR_SERVO); return false; }
  status.jaw_angle=degrees;
  phase_tick=HAL_GetTick();
  return true;
}

#if TASK1_TAUGHT_PATH_ENABLED
static bool at_view(void)
{
  const ArmAction1Status *arm=ArmAction1_GetStatus();uint8_t i;
  for(i=0U;i<3U;i++) {
    int64_t expected=(int64_t)TASK1_TAUGHT_VIEW[i]*65536LL/36000LL;
    int64_t error=arm->target[i]-arm->base[i]-expected;
    if(error< -ARM_ACTION1_ENDPOINT_TOL_UNITS || error>ARM_ACTION1_ENDPOINT_TOL_UNITS) return false;
  }
  return true;
}
static bool path_move(void)
{
  int32_t pose[3];bool valid;
  uint16_t limits[3];
  memcpy(limits,TASK1_TAUGHT_RPM_LIMITS,sizeof(limits));
  if(status.path_stage==TASK1_PATH_LOWER)
    valid=Task1Taught_LowerPose(config->ball_cdeg[status.position-1U],status.path_step,pose);
  else if(status.path_stage==TASK1_PATH_LIFT)
    valid=Task1Taught_LiftPose(config->ball_cdeg[status.position-1U],status.path_step,pose);
  else {
    status.path_stage=status.path_step==0U?TASK1_PATH_BIN_RAISE:
      (status.path_step==1U?TASK1_PATH_BIN_TURN:TASK1_PATH_BIN_LOWER);
    limits[0]=ARM_ACTION1_BASE_TURN_RPM;
    valid=Task1Taught_BinPose(config->bin_cdeg,bin_entry_yaw,status.path_step,pose);
  }
  if(!valid) { fail(TASK1_PICK_ERROR_CONFIG);return false; }
  if(!ArmAction1_MoveToOffsetsCoordinatedCdeg(pose,limits)) {
    fail(TASK1_PICK_ERROR_ARM);return false;
  }
  return true;
}
static bool begin_bin(void)
{
  const ArmAction1Status *arm=ArmAction1_GetStatus();
  int64_t yaw=(arm->target[0]-arm->base[0])*36000LL;
  yaw=yaw<0?-((-yaw+32768LL)/65536LL):(yaw+32768LL)/65536LL;
  if(yaw>INT32_MAX || yaw<INT32_MIN) { fail(TASK1_PICK_ERROR_CONFIG);return false; }
  bin_entry_yaw=(int32_t)yaw;
  status.path_stage=TASK1_PATH_BIN_RAISE;
  /* The taught lift already reaches this observation pose. Keep step 0 as
   * the return waypoint, but avoid another residual-correction move here. */
  status.path_step=at_view()?1U:0U;
  status.path_total=TASK1_TAUGHT_BIN_STEPS;
  if(!path_move()) return false;
  status.state=TASK1_PICK_BIN_MOVING;return true;
}
#endif

bool Task1PickPlace_Init(const Task1PickConfig *new_config)
{
  (void)memset(&status,0,sizeof(status));
  config=new_config; phase_tick=hold_tick=0U;
  defer_bin=false;
  status.taught_path=TASK1_TAUGHT_PATH_ENABLED!=0;
  if(config==0 || config->servo_settle_ms==0U || config->servo_settle_ms>5000U) {
    status.state=TASK1_PICK_FAULT; status.error=TASK1_PICK_ERROR_CONFIG;
    return false;
  }
  return true;
}

bool Task1PickPlace_Start(uint8_t position, uint32_t now_ms)
{
  (void)now_ms;
  if(config==0 || status.state!=TASK1_PICK_IDLE || position<1U || position>3U)
    return false;
  if(!ArmAction1_VerifyHold()) { fail(TASK1_PICK_ERROR_ARM); return false; }
#if TASK1_TAUGHT_PATH_ENABLED
  if(!at_view()) { fail(TASK1_PICK_ERROR_CONFIG);return false; }
#endif
  status.position=position;
  if(!set_jaw(60U)) return false;
  status.state=TASK1_PICK_OPENING; hold_tick=HAL_GetTick();
  return true;
}

bool Task1PickPlace_StartDeferred(uint8_t position, uint32_t now_ms)
{
  if(!Task1PickPlace_Start(position,now_ms)) return false;
  defer_bin=true; return true;
}

bool Task1PickPlace_ContinueToBin(void)
{
  if((status.state!=TASK1_PICK_WAIT_TRANSFER && status.state!=TASK1_PICK_WAIT_BIN_VISION) ||
     !ArmAction1_VerifyHold()) return false;
#if TASK1_TAUGHT_PATH_ENABLED
  if(status.state==TASK1_PICK_WAIT_BIN_VISION) {
    status.path_step=2U;
    if(!path_move()) return false;
    status.state=TASK1_PICK_BIN_MOVING;
  } else if(!begin_bin()) return false;
#else
  if(!ArmAction1_MoveToOffsetsCdeg(config->bin_cdeg)) {
    fail(TASK1_PICK_ERROR_ARM); return false;
  }
  status.state=TASK1_PICK_BIN_MOVING;
#endif
  defer_bin=false;
  return true;
}

bool Task1PickPlace_FaceBin(void)
{
#if TASK1_TAUGHT_PATH_ENABLED
  if(status.state!=TASK1_PICK_WAIT_TRANSFER || status.jaw_angle!=0U ||
     !ArmAction1_VerifyHold() || !begin_bin()) return false;
  status.state=TASK1_PICK_BIN_FACING;
  return true;
#else
  return false;
#endif
}

bool Task1PickPlace_StartFixedDrop(void)
{
#if TASK1_TAUGHT_PATH_ENABLED
  int32_t pose[3];
  if(config==0 || status.state!=TASK1_PICK_WAIT_BIN_VISION || status.path_step!=1U) {
    fail(TASK1_PICK_ERROR_CONFIG);return false;
  }
  if(status.jaw_angle!=0U || !ServoPWM_CommandMatchesAngle(TIM_CHANNEL_2,0U)) {
    fail(TASK1_PICK_ERROR_SERVO);return false;
  }
  pose[0]=config->bin_cdeg[0]; /* Keep the existing rear M1 goal. */
  pose[1]=-51033L;
  pose[2]=59181L;
  if(!ArmAction1_MoveDropPairCdeg(pose)) { fail(TASK1_PICK_ERROR_ARM);return false; }
  status.path_step=2U;status.path_total=3U;status.path_stage=TASK1_PATH_BIN_LOWER;
  status.state=TASK1_PICK_BIN_MOVING;
  defer_bin=false;
  return true;
#else
  return false;
#endif
}

bool Task1PickPlace_ReleaseAtBin(void)
{
  /* Called only after fresh bucket alignment and confirmed chassis stop.
   * Hold the rear observation pose; opening the jaw launches no arm path. */
  if(config==0 || status.state!=TASK1_PICK_WAIT_BIN_VISION || status.jaw_angle!=0U ||
     ArmAction1_GetStatus()->state!=ARM_ACTION_DONE || !ArmAction1_VerifyHold()) return false;
#if TASK1_TAUGHT_PATH_ENABLED
  if(status.path_step!=1U || status.path_stage!=TASK1_PATH_BIN_TURN) return false;
#endif
  if(!ServoPWM_CommandMatchesAngle(TIM_CHANNEL_2,0U)) {
    fail(TASK1_PICK_ERROR_SERVO);return false;
  }
  if(!set_jaw(60U)) return false;
  status.state=TASK1_PICK_RELEASING;
  defer_bin=false;
  return true;
}

bool Task1PickPlace_ReturnFromBin(void)
{
#if TASK1_TAUGHT_PATH_ENABLED
  if(status.state!=TASK1_PICK_DONE || status.jaw_angle!=60U ||
     !ArmAction1_VerifyHold()) return false;
  /* Reverse only the path already visited. Direct release is at step 1,
   * so retract straight to step 0 without visiting the old lower poses. */
  if(status.path_step>=TASK1_TAUGHT_BIN_STEPS) return false;
  if(status.path_step==0U) return true;
  --status.path_step;
  if(!path_move()) return false;
  status.state=TASK1_PICK_BIN_RETRACTING;
  return true;
#else
  return false;
#endif
}

void Task1PickPlace_Update(uint32_t now_ms)
{
  const ArmAction1Status *arm;
  if(status.state==TASK1_PICK_IDLE || status.state==TASK1_PICK_STOPPED ||
     status.state==TASK1_PICK_FAULT) return;
  ArmAction1_Update(now_ms);
  arm=ArmAction1_GetStatus();
  if(!arm->zero_valid || arm->state==ARM_ACTION_FAULT ||
     arm->state==ARM_ACTION_STOPPED || arm->state==ARM_ACTION_WAIT_ZERO) {
    fail(TASK1_PICK_ERROR_ARM); return;
  }
  if((arm->state==ARM_ACTION_READY || arm->state==ARM_ACTION_DONE) &&
     HAL_GetTick()-hold_tick>=ARM_ACTION1_POLL_MS) {
    if(!ArmAction1_VerifyHold()) { fail(TASK1_PICK_ERROR_ARM); return; }
    hold_tick=HAL_GetTick();
  }
  switch(status.state) {
#if TASK1_TAUGHT_PATH_ENABLED
    case TASK1_PICK_BIN_FACING:
      if(arm->state!=ARM_ACTION_DONE) return;
      if(!ArmAction1_VerifyHold()) { fail(TASK1_PICK_ERROR_ARM);return; }
      if(status.path_step==0U) { ++status.path_step;(void)path_move(); }
      else status.state=TASK1_PICK_WAIT_BIN_VISION;
      break;
    case TASK1_PICK_BIN_RETRACTING:
      if(arm->state!=ARM_ACTION_DONE) return;
      if(!ArmAction1_VerifyHold()) { fail(TASK1_PICK_ERROR_ARM);return; }
      if(status.path_step>0U) { --status.path_step;(void)path_move(); }
      else status.state=TASK1_PICK_DONE;
      break;
#endif
    case TASK1_PICK_OPENING:
      if(!ServoPWM_CommandMatchesAngle(TIM_CHANNEL_2,60U)){(void)set_jaw(60U);return;}
      if(HAL_GetTick()-phase_tick<config->servo_settle_ms) return;
#if TASK1_TAUGHT_PATH_ENABLED
      status.path_stage=TASK1_PATH_LOWER;status.path_step=0U;status.path_total=TASK1_TAUGHT_LOWER_STEPS;
      if(!path_move()) return;
#else
      if(!ArmAction1_MoveToOffsetsDelayedShoulderCdeg(config->ball_cdeg[status.position-1U],
                                                    TASK1_PICK_SHOULDER_DELAY_MS)) {
        fail(TASK1_PICK_ERROR_ARM); return;
      }
#endif
      status.state=TASK1_PICK_MOVING;
      break;
    case TASK1_PICK_MOVING:
      if(!ServoPWM_CommandMatchesAngle(TIM_CHANNEL_2,60U)){fail(TASK1_PICK_ERROR_SERVO);return;}
      if(arm->state!=ARM_ACTION_DONE) return;
      if(!ArmAction1_VerifyHold()) { fail(TASK1_PICK_ERROR_ARM); return; }
#if TASK1_TAUGHT_PATH_ENABLED
      if(status.path_step+1U<status.path_total) {
        ++status.path_step;(void)path_move();return;
      }
#endif
      status.m1_arrival.base_units=arm->base[0];
      status.m1_arrival.target_units=arm->target[0];
      status.m1_arrival.current_units=arm->current[0];
      status.m1_arrival.valid=true;
      if(set_jaw(0U)) status.state=TASK1_PICK_CLOSING;
      break;
    case TASK1_PICK_CLOSING:
      if(HAL_GetTick()-phase_tick<config->servo_settle_ms) return;
#if TASK1_TAUGHT_PATH_ENABLED
      status.path_stage=TASK1_PATH_LIFT;status.path_step=0U;status.path_total=TASK1_TAUGHT_LIFT_STEPS;
      if(path_move()) status.state=TASK1_PICK_LIFTING;
      break;
    case TASK1_PICK_LIFTING:
      if(arm->state!=ARM_ACTION_DONE) return;
      if(!ArmAction1_VerifyHold()) { fail(TASK1_PICK_ERROR_ARM);return; }
      if(status.path_step+1U<status.path_total) {
        ++status.path_step;(void)path_move();return;
      }
      if(defer_bin) { status.state=TASK1_PICK_WAIT_TRANSFER;break; }
      (void)begin_bin();
#else
      if(defer_bin) { status.state=TASK1_PICK_WAIT_TRANSFER; break; }
      if(!ArmAction1_MoveToOffsetsCdeg(config->bin_cdeg)) {
        fail(TASK1_PICK_ERROR_ARM); return;
      }
      status.state=TASK1_PICK_BIN_MOVING;
#endif
      break;
    case TASK1_PICK_BIN_MOVING:
      if(!ServoPWM_CommandMatchesAngle(TIM_CHANNEL_2,0U)){fail(TASK1_PICK_ERROR_SERVO);return;}
      if(arm->state!=ARM_ACTION_DONE) return;
      if(!ArmAction1_VerifyHold()) { fail(TASK1_PICK_ERROR_ARM); return; }
#if TASK1_TAUGHT_PATH_ENABLED
      if(status.path_step+1U<status.path_total) {
        ++status.path_step;(void)path_move();return;
      }
#endif
      if(set_jaw(60U)) status.state=TASK1_PICK_RELEASING;
      break;
    case TASK1_PICK_RELEASING:
      if(HAL_GetTick()-phase_tick>=config->servo_settle_ms)
        status.state=TASK1_PICK_DONE;
      break;
    default: break; /* DONE continues holding/monitoring the bin pose. */
  }
}

void Task1PickPlace_Stop(void)
{
  if(status.state==TASK1_PICK_FAULT || status.state==TASK1_PICK_STOPPED) return;
  if(status.state!=TASK1_PICK_IDLE &&
     ArmAction1_GetStatus()->state!=ARM_ACTION_STOPPED &&
     ArmAction1_GetStatus()->state!=ARM_ACTION_FAULT) ArmAction1_Stop();
  status.state=TASK1_PICK_STOPPED;
}

const Task1PickStatus *Task1PickPlace_GetStatus(void) { return &status; }
