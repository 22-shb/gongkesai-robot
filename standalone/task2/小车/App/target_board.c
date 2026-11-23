#include "target_board.h"
#include "target_config.h"
#include "main.h"
#include "usart.h"
#include "servo_pwm.h"
#include "arm_action1.h"
#include "zdt_x42s.h"
#include <string.h>
TargetControl target;
volatile uint32_t target_rx_bytes,target_rx_errors,target_rx_overflows;
uint32_t target_ok_tx_count,target_ok_tx_errors,target_rx_frame_count,target_last_reply_ms;
TargetFrame target_last_reply;
TargetMotorFault target_motor_fault;
typedef struct {uint8_t byte;uint32_t tick;} Rx;
static volatile Rx queue[TARGET_RX_CAPACITY];
static volatile uint16_t head,tail;
static volatile bool rx_error;
static TargetParser parser;
#if !TARGET_CAMERA_LINK_TEST
#if TARGET_AIM_FEEDBACK_DIAGNOSTICS
static uint8_t poll_axis;
static uint32_t poll_ms;
#endif
static uint32_t retry_stop_ms;
static uint32_t final_poll_ms;
static bool started;
static volatile bool laser_active;
static volatile uint32_t laser_started_ms;
#endif
static bool link_test_requested;
static uint32_t link_test_request_ms;
static uint32_t lock(void){uint32_t p=__get_PRIMASK();__disable_irq();return p;}
static void unlock(uint32_t p){__set_PRIMASK(p);}
void TargetBoard_LaserOff(void)
{
#if !TARGET_CAMERA_LINK_TEST
  if(laser_active){
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_1,GPIO_PIN_RESET);
    laser_active=false;
  }
#endif
}
void TargetBoard_LaserTick(void)
{
#if !TARGET_CAMERA_LINK_TEST
  if(laser_active && HAL_GetTick()-laser_started_ms>=TARGET_LASER_PULSE_MS)
    TargetBoard_LaserOff();
#endif
}
#if !TARGET_CAMERA_LINK_TEST
static void laser_start(void)
{
  uint32_t p=lock();
  laser_started_ms=HAL_GetTick();
  laser_active=true;
  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_1,GPIO_PIN_SET);
  unlock(p);
}
#endif
static void flush(void)
{
  uint32_t p=lock();head=tail=0U;rx_error=false;__HAL_UART_CLEAR_OREFLAG(&huart5);unlock(p);
  TargetParser_Reset(&parser);
}
static bool camera(uint8_t color)
{
  uint8_t cmd[6]={0xA5U,0U,0U,0x5AU,'O','K'};bool ok;
  if(!color){ok=HAL_UART_Transmit(&huart5,cmd,4U,5U)==HAL_OK;flush();return ok;}
  cmd[1]=3U;cmd[2]=color;ok=HAL_UART_Transmit(&huart5,cmd,6U,5U)==HAL_OK;
  if(ok)++target_ok_tx_count;else ++target_ok_tx_errors;
  return ok;
}
#if !TARGET_CAMERA_LINK_TEST
static void motor_failure(uint8_t axis,uint8_t command,HAL_StatusTypeDef status,uint8_t reply)
{
  if(target_motor_fault.valid)return;
  target_motor_fault.axis=axis;target_motor_fault.command=command;
  target_motor_fault.hal_status=(uint32_t)status;target_motor_fault.reply=reply;
  target_motor_fault.tick=HAL_GetTick();target_motor_fault.valid=1U;
}
#endif
static bool stop_axes(void)
{
#if TARGET_CAMERA_LINK_TEST
  return false;
#else
  uint8_t axis;bool ok=true;HAL_StatusTypeDef status;
  for(axis=1U;axis<=2U;axis++){
    status=ZDT_Stop(ZDT_BUS_ARM,axis,ZDT_SYNC_NOW);
    if(status!=HAL_OK){motor_failure(axis,0xFEU,status,0xFFU);ok=false;}
  }
  return ok;
#endif
}
static bool move_axis(uint8_t axis,int32_t delta)
{
#if TARGET_CAMERA_LINK_TEST
  (void)axis;(void)delta;return false;
#else
  int64_t mag=delta<0?-(int64_t)delta:delta;HAL_StatusTypeDef status;
  uint32_t pulses=(uint32_t)((mag*3200LL+18000LL)/36000LL);
  if(axis<1U || axis>2U || !pulses || (axis==1U && mag>TARGET_M1_MAX_STEP_CDEG) ||
     (axis==2U && mag>TARGET_M2_MAX_STEP_CDEG))return false;
  status=ZDT_MovePositionEmm(ZDT_BUS_ARM,axis,delta<0?ZDT_DIR_CCW:ZDT_DIR_CW,
     axis==1U?3U:2U,20U,pulses,ZDT_MOVE_REL_NOW,ZDT_SYNC_NOW);
  if(status!=HAL_OK){motor_failure(axis,0xFDU,status,0xFFU);return false;}
  return true;
#endif
}
static bool track_axes(int16_t x,int16_t y)
{
#if TARGET_CAMERA_LINK_TEST
  (void)x;(void)y;return false;
#else
  int16_t rpm[2];uint8_t axis;HAL_StatusTypeDef status;
  rpm[0]=x;rpm[1]=y;
  for(axis=1U;axis<=2U;axis++){
    int32_t value=rpm[axis-1U];
    if(value< -(int32_t)TARGET_TRACK_MAX_RPM || value>(int32_t)TARGET_TRACK_MAX_RPM)return false;
    status=ZDT_SetSpeedEmm(ZDT_BUS_ARM,axis,value<0?ZDT_DIR_CCW:ZDT_DIR_CW,
       (uint16_t)(value<0?-value:value),TARGET_TRACK_ACCEL,ZDT_SYNC_CACHE);
    if(status!=HAL_OK){motor_failure(axis,0xF6U,status,0xFFU);(void)stop_axes();return false;}
  }
  status=ZDT_TriggerSync(ZDT_BUS_ARM);
  if(status!=HAL_OK){motor_failure(0U,0xFFU,status,0xFFU);(void)stop_axes();return false;}
  return true;
#endif
}
static bool prepare(void)
{
#if TARGET_CAMERA_LINK_TEST
  return false;
#else
  static const int32_t pose[3]=TARGET_PREP_CDEG;
  static const uint16_t rpm[3]=TARGET_PREP_RPM;
  started=true;
  /* Already zeroed and settled at boot; reassert before any arm movement. */
  if(ServoPWM_SetAngle(TIM_CHANNEL_1,0U)!=HAL_OK ||
     ServoPWM_SetAngle(TIM_CHANNEL_2,0U)!=HAL_OK)return false;
  if(!ArmAction1_ConfirmZero())return false;
  return ArmAction1_MoveToOffsetsCoordinatedCdeg(pose,rpm);
#endif
}
bool TargetBoard_Init(void)
{
  TargetIO io={prepare,camera,stop_axes,move_axis,track_axes};
  Target_Init(&target,io);TargetParser_Reset(&parser);ArmAction1_Init();
#if !TARGET_CAMERA_LINK_TEST
#if TARGET_AIM_FEEDBACK_DIAGNOSTICS
  poll_axis=0U;poll_ms=0U;
#endif
  retry_stop_ms=final_poll_ms=0U;started=false;
#endif
  target_ok_tx_count=target_ok_tx_errors=target_rx_frame_count=target_last_reply_ms=0U;
  memset(&target_last_reply,0,sizeof(target_last_reply));
  memset(&target_motor_fault,0,sizeof(target_motor_fault));
  link_test_requested=false;link_test_request_ms=0U;
  HAL_NVIC_SetPriority(UART5_IRQn,2U,0U);HAL_NVIC_EnableIRQ(UART5_IRQn);
  __HAL_UART_ENABLE_IT(&huart5,UART_IT_RXNE);__HAL_UART_ENABLE_IT(&huart5,UART_IT_ERR);
#if !TARGET_CAMERA_LINK_TEST
  if(!stop_axes())return false; /* watchdog/reset must stop prior velocity mode */
  /* Zero BOTH servos before enabling the start key or any preparation move. */
  if(ServoPWM_InitAtAngles(0U,0U)!=HAL_OK)return false;
  HAL_Delay(1000U); /* boot only, before watchdog starts; no position feedback */
#endif
  return camera(0U);
}
void UART5_IRQHandler(void)
{
  uint32_t sr=UART5->SR;
  if((sr&(USART_SR_PE|USART_SR_FE|USART_SR_NE|USART_SR_ORE))!=0U){
    volatile uint32_t unused=UART5->DR;(void)unused;rx_error=true;++target_rx_errors;return;
  }
  if((sr&USART_SR_RXNE)!=0U){
    uint8_t b=(uint8_t)UART5->DR;uint16_t next=(uint16_t)((head+1U)%TARGET_RX_CAPACITY);
    ++target_rx_bytes;
    if(next==tail){rx_error=true;++target_rx_overflows;return;}
    queue[head].byte=b;queue[head].tick=HAL_GetTick();__DMB();head=next;
  }
}
void TargetBoard_Key(void)
{
#if TARGET_CAMERA_LINK_TEST
  return; /* diagnostic build NEVER starts an arm action */
#else
  TargetBoard_LaserOff();
  if(target.state==TARGET_IDLE){(void)Target_Start(&target,HAL_GetTick());return;}
  if(target.state==TARGET_PREP)ArmAction1_Stop();
  Target_Stop(&target,HAL_GetTick());
#endif
}
static void receive(bool dispatch)
{
  unsigned int budget=TARGET_RX_CAPACITY;
  if(rx_error){flush();if(dispatch)Target_Invalidate(&target,HAL_GetTick());}
  while(budget--){
    Rx item;TargetFrame frame;int result;uint32_t p=lock();
    if(head==tail){unlock(p);break;}
    item.byte=queue[tail].byte;item.tick=queue[tail].tick;tail=(uint16_t)((tail+1U)%TARGET_RX_CAPACITY);unlock(p);
    result=TargetParser_Byte(&parser,item.byte,item.tick,&frame);
    if(result<0 && dispatch)Target_Invalidate(&target,HAL_GetTick());
    if(result>0){
      ++target_rx_frame_count;target_last_reply_ms=item.tick;target_last_reply=frame;
      if(dispatch){Target_Update(&target,HAL_GetTick());Target_Report(&target,&frame,item.tick,HAL_GetTick());}
    }
  }
}
void TargetBoard_LinkTestService(void)
{
  /* Camera link ONLY: no motor reads/enable/move/stop and no servo PWM start. */
  uint32_t now=HAL_GetTick();
  if(!link_test_requested || now-link_test_request_ms>=TARGET_RETRY_MS){
    (void)camera(3U);link_test_request_ms=HAL_GetTick();link_test_requested=true;
  }
  receive(false);
}
void TargetBoard_Service(void)
{
#if TARGET_CAMERA_LINK_TEST
  TargetBoard_LinkTestService();
#else
  uint32_t now=HAL_GetTick();
  bool was_done=target.state==TARGET_DONE;
  if(target.state==TARGET_PREP){
    const ArmAction1Status *a;
    ArmAction1_Update(now);a=ArmAction1_GetStatus();
    if(a->state==ARM_ACTION_FAULT || a->state==ARM_ACTION_STOPPED)Target_Fault(&target,TARGET_ERR_PREP,HAL_GetTick());
    else if(a->state==ARM_ACTION_DONE){
      if(!ArmAction1_VerifyHold())Target_Fault(&target,TARGET_ERR_PREP,HAL_GetTick());
      else {int64_t pos[3];memcpy(pos,a->current,sizeof(pos));Target_Prepared(&target,pos,HAL_GetTick());}
    }
    /* Never run the old preparation hold controller during visual corrections. */
  }
  Target_Update(&target,HAL_GetTick());receive(true);now=HAL_GetTick();
  if(target.state==TARGET_VERIFY && now-final_poll_ms>=TARGET_DONE_POLL_MS){
    int64_t pos=0;HAL_StatusTypeDef status=ZDT_ReadPosition(ZDT_BUS_ARM,1U,&pos,12U);
    final_poll_ms=HAL_GetTick();
    if(status!=HAL_OK)motor_failure(1U,0x36U,status,0xFFU);
    Target_Feedback(&target,1U,status==HAL_OK,pos,1U,final_poll_ms);
  }
#if TARGET_AIM_FEEDBACK_DIAGNOSTICS
  if(target.state>=TARGET_QUIET && target.state<TARGET_VERIFY && now-poll_ms>=25U){
    int64_t pos=0;uint8_t flags=0;uint8_t axis=(uint8_t)(poll_axis+1U);
    HAL_StatusTypeDef status=ZDT_ReadPosition(ZDT_BUS_ARM,axis,&pos,12U);
    bool ok=status==HAL_OK;
    if(!ok)motor_failure(axis,0x36U,status,0xFFU);
    if(ok){status=ZDT_ReadStatusFlags(ZDT_BUS_ARM,axis,&flags,12U);ok=status==HAL_OK;if(!ok)motor_failure(axis,0x3AU,status,0xFFU);}
    poll_ms=HAL_GetTick();Target_Feedback(&target,axis,ok,pos,flags,poll_ms);poll_axis=(uint8_t)((poll_axis+1U)%3U);
  }
#else
  (void)now;
#endif
  Target_Update(&target,HAL_GetTick());
  if(!was_done && target.state==TARGET_DONE)laser_start();
  if(target.state==TARGET_FAULT)TargetBoard_LaserOff();
  if(target.state==TARGET_FAULT && ArmAction1_GetStatus()->state==ARM_ACTION_MOVING)ArmAction1_Stop();
  if(started && (target.state==TARGET_FAULT || target.state==TARGET_STOPPED) && HAL_GetTick()-retry_stop_ms>=150U){
    (void)stop_axes();retry_stop_ms=HAL_GetTick();
  }
#endif
}
