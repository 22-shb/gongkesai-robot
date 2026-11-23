#include "task3_board.h"
#include "task3_config.h"
#include "main.h"
#include "usart.h"
#include "arm_action1.h"
#include "chassis_motion.h"
#include "robot_config.h"
#include "servo_pwm.h"
#include <string.h>
Task3Control task3;
uint8_t task3_fault_axis;
static Task3Parser parser;
static bool stop_latched,have_pose,still_ready,pending;
static Task3Frame latest;
static uint32_t received,poll_tick,still_since;
static uint8_t poll_axis,still_mask,still_verified;
static int64_t view[3],still_position[5],wheel_origin[4],wheel_position[4];
static const float wheel_signs[4] = {ROBOT_LF_POSITION_SIGN, ROBOT_LR_POSITION_SIGN,
                                    ROBOT_RF_POSITION_SIGN, ROBOT_RR_POSITION_SIGN};
Task3PickState task3_pick;
#if TASK3_GRIP_CHANNEL
/* Action 2, session 01313E8D. Preserve the taught route and shaft turns.
 * Interior samples retained until interpolation error is at most 5 shaft deg. */
static const int32_t action2_path[][3] = {
  {25998L, 3203L, 26405L},
  {26086L, -10684L, 26507L},
  {26663L, -15285L, 27226L},
  {26373L, -35925L, 47680L},
  {26319L, -37511L, 49502L},
  {26295L, -37635L, 52843L},
  {26280L, -38638L, 53809L},
};
static uint8_t pick_step;
static uint32_t grip_tick;
#endif
static const zdt_wheel_t wheels[4]={ZDT_WHEEL_LF,ZDT_WHEEL_LR,ZDT_WHEEL_RF,ZDT_WHEEL_RR};
static int64_t absolute(int64_t v){return v<0?-v:v;}
static void reset_still(void){still_mask=still_verified=0U;still_ready=false;still_since=HAL_GetTick();}
static bool camera(uint8_t cmd,uint8_t arg)
{
  uint8_t bytes[6]={0xA5U,cmd,arg,0x5AU,'O','K'};
  if(cmd==TASK3_CAMERA_OK)return arg==0U; /* CMD9 and OK are sent together. */
  Task3Parser_Reset(&parser);
  pending=false;
  return HAL_UART_Transmit(&huart5,bytes,cmd==TASK3_SCAN_MODE ? 6U : 4U,5U)==HAL_OK;
}
static bool stop(void)
{
  uint8_t axis;bool ok=true;chassis_motion_status_t status;
  if(stop_latched && ArmAction1_GetStatus()->state!=ARM_ACTION_MOVING)return true;
  ChassisMotion_RequestStop();
  if(ChassisMotion_Service(HAL_GetTick())!=HAL_OK)ok=false;
  ChassisMotion_GetStatus(&status);
  if(!status.stop_confirmed)ok=false;
  /* Stopping keeps all arm motors enabled, including an interrupted replay. */
  if(ArmAction1_GetStatus()->state==ARM_ACTION_MOVING){
    ArmAction1_Stop();
    if(ArmAction1_GetStatus()->stop_status!=HAL_OK)ok=false;
  }else if(task3.state==TASK3_FAULT || task3.state==TASK3_STOPPED){
    for(axis=1U;axis<=3U;axis++){
      if(ZDT_Stop(ZDT_BUS_ARM,axis,ZDT_SYNC_NOW)!=HAL_OK){task3_fault_axis=axis;ok=false;}
    }
  }
  reset_still();stop_latched=ok;return ok;
}

static bool prepare(void)
{
  const ArmAction1Status *arm=ArmAction1_GetStatus();
  uint8_t wheel;
  /* Task 2 already moved to the V2 observation pose using the route's PA0 zero. */
  if(arm->state!=ARM_ACTION_DONE || !ArmAction1_VerifyHold())return false;
  for(wheel=0U;wheel<4U;wheel++){
    if(ZDT_WheelReadPosition(wheels[wheel],&wheel_origin[wheel],12U)!=HAL_OK)return false;
    wheel_position[wheel]=wheel_origin[wheel];
  }
  return true;
}

static bool drive(int16_t forward)
{
  chassis_motion_status_t status;
  if(HAL_GetTick()-task3.last_result>TASK3_FRAME_AGE_MS)return false;
  ChassisMotion_GetStatus(&status);
  if(status.stop_pending)return false;
  stop_latched=false;reset_still();
  if(ChassisMotion_SubmitWheelRpm(forward,forward,forward,forward)!=HAL_OK)return false;
  return ChassisMotion_Service(HAL_GetTick())==HAL_OK;
}
static bool stationary(void){return still_ready && stop_latched;}
bool Task3Board_Start(uint8_t shape,uint32_t now)
{
  const Task3IO io={prepare,camera,stop,drive,stationary};
  const ArmAction1Status *arm=ArmAction1_GetStatus();
  if(task3.state!=TASK3_IDLE || shape<1U || shape>3U)return false;
  task3_pick=TASK3_PICK_WAIT;
  stop_latched=have_pose=pending=false;
  task3_fault_axis=poll_axis=0U;
  poll_tick=now;
  reset_still();
  Task3_Init(&task3,io);
  Task3Parser_Reset(&parser);
  task3.shape=shape;
  if(!Task3_Start(&task3,now))return false;
  memcpy(view,arm->target,sizeof(view));
  have_pose=true;
  Task3_Prepared(&task3,HAL_GetTick());
  return task3.state==TASK3_WAIT;
}

bool Task3Board_Done(void)
{
  return task3.state==TASK3_DONE && task3_pick==TASK3_PICK_RECOVERED;
}

bool Task3Board_Active(void)
{
  return Task3_Active(&task3) || (task3.state==TASK3_DONE && !Task3Board_Done());
}

void Task3Board_Stop(void)
{
  if(!Task3Board_Active())return;
  stop_latched=false;
  Task3_Stop(&task3,HAL_GetTick());
}

void Task3Board_RxGap(bool fatal)
{
  pending=false;
  Task3Parser_Reset(&parser);
  if(fatal)Task3_Fault(&task3,TASK3_ERR_IO,HAL_GetTick());
  else Task3_Invalidate(&task3,HAL_GetTick());
}

void Task3Board_RxByte(uint8_t byte,uint32_t tick)
{
  Task3Frame f;
  int result=Task3Parser_Byte(&parser,byte,tick,&f);
  if(result<0){Task3Board_RxGap(false);return;}
  if(result==0 || !Task3_Accepts(&task3,&f))return;
  /* Brake immediately on acquisition/loss; coalesce uninterrupted observations. */
  if(!f.valid || !task3.target_seen || !f.slot || (task3.slot && task3.slot!=f.slot)){
    pending=false;
    Task3_Report(&task3,&f,tick,HAL_GetTick());
    return;
  }
  latest=f;
  received=tick;
  pending=true;
}

static float wheel_distance(uint8_t wheel,int64_t position)
{
  return (float)(position-wheel_origin[wheel])*wheel_signs[wheel]*
         ROBOT_MOTOR_POSITION_DEG_PER_LSB/360.0f*
         (3.14159265f*ROBOT_WHEEL_DIAMETER_MM)/ROBOT_GEAR_RATIO;
}

bool Task3Board_GetTravel(float *forward_mm)
{
  uint8_t wheel;
  float distance=0.0f;
  if(!Task3Board_Done() || !stationary() || forward_mm==NULL)return false;
  for(wheel=0U;wheel<4U;wheel++)distance+=wheel_distance(wheel,wheel_position[wheel]);
  *forward_mm=distance*0.25f;
  return true;
}

static void still_sample(uint8_t index,int64_t position,uint32_t now)
{
  uint8_t mask=(uint8_t)(1U<<index);
  if(!(still_mask&mask)){still_position[index]=position;still_mask|=mask;still_since=now;return;}
  if(absolute(position-still_position[index])>TASK3_STILL_TOL_UNITS){reset_still();return;}
  /* Every axis needs its OWN second sample after the full stable interval.
   * A quiet wheel must not certify an M1 position sampled before it moved. */
  if(still_mask==31U && now-still_since>=TASK3_STABLE_MS)still_verified|=mask;
  if(still_verified==31U)still_ready=true;
}
static void feedback(void)
{
  uint8_t axis,flags=0U;int64_t pos=0;HAL_StatusTypeDef result;
  uint32_t now=HAL_GetTick();
  if(!have_pose || now-poll_tick<50U || (task3.state<TASK3_WAIT || task3.state>TASK3_DONE))return;
  axis=poll_axis;
  if(axis<3U){
    result=ZDT_ReadPosition(ZDT_BUS_ARM,(uint8_t)(axis+1U),&pos,12U);
    if(result==HAL_OK)result=ZDT_ReadStatusFlags(ZDT_BUS_ARM,(uint8_t)(axis+1U),&flags,12U);
  }else{
    result=ZDT_WheelReadPosition(wheels[axis-3U],&pos,12U);
    if(result==HAL_OK)result=ZDT_WheelReadStatusFlags(wheels[axis-3U],&flags,12U);
  }
  poll_tick=HAL_GetTick();poll_axis=(uint8_t)((poll_axis+1U)%7U);
  if(result!=HAL_OK || !(flags&ZDT_STATUS_ENABLED) || (flags&(ZDT_STATUS_STALL|ZDT_STATUS_STALL_PROTECT))){
    task3_fault_axis=(uint8_t)(axis+1U);Task3_Fault(&task3,TASK3_ERR_IO,poll_tick);return;
  }
  if(axis<3U && task3_pick<TASK3_PICK_MOVING &&
     absolute(pos-view[axis])>TASK3_HOLD_TOL_UNITS){
    task3_fault_axis=(uint8_t)(axis+1U);Task3_Fault(&task3,TASK3_ERR_HOLD,poll_tick);return;
  }
  if(axis<3U && (task3_pick==TASK3_PICK_CLOSING || task3_pick==TASK3_PICK_RECOVERED) &&
     absolute(pos-ArmAction1_GetStatus()->target[axis])>TASK3_HOLD_TOL_UNITS){
    task3_fault_axis=(uint8_t)(axis+1U);Task3_Fault(&task3,TASK3_ERR_HOLD,poll_tick);return;
  }
  if(axis>=3U){
    uint8_t wheel=(uint8_t)(axis-3U);
    float distance_mm=wheel_distance(wheel,pos);
    wheel_position[wheel]=pos;
    if(TASK3_SCAN_MAX_MM &&
       (distance_mm>=(float)TASK3_SCAN_MAX_MM || distance_mm<=-(float)TASK3_SCAN_MAX_MM)){
      task3_fault_axis=(uint8_t)(axis+1U);Task3_Fault(&task3,TASK3_ERR_LIMIT,poll_tick);return;
    }
    if(task3_pick>=TASK3_PICK_OPENING &&
       absolute(pos-still_position[axis-2U])>TASK3_STILL_TOL_UNITS){
      task3_fault_axis=(uint8_t)(axis+1U);Task3_Fault(&task3,TASK3_ERR_HOLD,poll_tick);return;
    }
  }
  if(stop_latched && task3_pick==TASK3_PICK_WAIT){
    if(axis==0U)still_sample(0U,pos,poll_tick);
    else if(axis>=3U)still_sample((uint8_t)(axis-2U),pos,poll_tick);
  }
}

static void pick_service(uint32_t now)
{
#if TASK3_GRIP_CHANNEL
  static const uint16_t rpm[3]=TASK3_VIEW_RPM;
  const uint32_t channel=TASK3_GRIP_CHANNEL==1U ? TIM_CHANNEL_1 : TIM_CHANNEL_2;
  if(task3.state!=TASK3_DONE)return;
  switch(task3_pick){
    case TASK3_PICK_WAIT:
      if(!stationary() || !ArmAction1_VerifyHold() ||
         ServoPWM_SetAngle(channel,TASK3_GRIP_OPEN_DEG)!=HAL_OK)break;
      grip_tick=HAL_GetTick();
      task3_pick=TASK3_PICK_OPENING;
      return;
    case TASK3_PICK_OPENING:
      if(now-grip_tick<TASK3_GRIP_SETTLE_MS)return;
      if(!ArmAction1_MoveToOffsetsCoordinatedCdeg(action2_path[0],rpm))break;
      pick_step=0U;
      task3_pick=TASK3_PICK_MOVING;
      return;
    case TASK3_PICK_MOVING:
      ArmAction1_Update(now);
      if(ArmAction1_GetStatus()->state==ARM_ACTION_MOVING)return;
      if(ArmAction1_GetStatus()->state!=ARM_ACTION_DONE)break;
      if((size_t)pick_step+1U<sizeof(action2_path)/sizeof(action2_path[0])){
        ++pick_step;
        if(!ArmAction1_MoveToOffsetsCoordinatedCdeg(action2_path[pick_step],rpm))break;
        return;
      }
      if(!ArmAction1_VerifyHold() || ServoPWM_SetAngle(channel,TASK3_GRIP_CLOSE_DEG)!=HAL_OK)break;
      grip_tick=HAL_GetTick();
      task3_pick=TASK3_PICK_CLOSING;
      return;
    case TASK3_PICK_CLOSING: {
      static const uint16_t recover_rpm[3]=TASK3_RECOVER_RPM;
      /* Reuse the completed grasp's M1 goal. The coordinated driver holds
       * that axis in place, even with a small accepted endpoint residual. */
      const int32_t recover[3]={action2_path[pick_step][0],TASK3_RECOVER_M2_CDEG,TASK3_RECOVER_M3_CDEG};
      if(now-grip_tick<TASK3_GRIP_SETTLE_MS)return;
      if(!stationary() || !ArmAction1_MoveToOffsetsCoordinatedCdeg(recover,recover_rpm))break;
      task3_pick=TASK3_PICK_RECOVERING;
      return;
    }
    case TASK3_PICK_RECOVERING:
      ArmAction1_Update(now);
      if(ArmAction1_GetStatus()->state==ARM_ACTION_MOVING)return;
      if(ArmAction1_GetStatus()->state!=ARM_ACTION_DONE || !ArmAction1_VerifyHold())break;
      task3_pick=TASK3_PICK_RECOVERED;
      return;
    default:
      return;
  }
  stop_latched=false;
  Task3_Fault(&task3,task3_pick>=TASK3_PICK_CLOSING ? TASK3_ERR_RECOVERY : TASK3_ERR_ACTION2,HAL_GetTick());
#else
  (void)now;
#endif
}

void Task3Board_Service(void)
{
  if(pending){
    pending=false;
    Task3_Report(&task3,&latest,received,HAL_GetTick());
  }
  feedback();
  Task3_Update(&task3,HAL_GetTick());
  pick_service(HAL_GetTick());
  if(Task3_Active(&task3)){
    HAL_StatusTypeDef result=ChassisMotion_PollHealth(HAL_GetTick());
    if(result!=HAL_OK && result!=HAL_BUSY)Task3_Fault(&task3,TASK3_ERR_IO,HAL_GetTick());
  }
}
