#define main map_unit_reference_main
#include "map_path_smoke.c"
#undef main
#include "firmware/uart5_task8_test.h"
#include "servo_pwm.h"
#include "usart.h"

UART_HandleTypeDef huart5;
static ArmAction1Status arm_mock;
static int32_t expected_pose[ARM_MOTOR_COUNT];
static uint32_t uart_baud, uart_inits, servo_calls, uart_calls;
static uint32_t arm_execs, retracts, arm_updates, pose_sets, arm_stops, endpoint_tick;
static uint32_t execute_fail_at;
static HAL_StatusTypeDef servo_result, uart_result, service_result;
static bool auto_stop_ack, stop_during_tx, pose_ok, retract_ok, hold_ok, finish_arm;

void MX_UART5_Init(void)
{
  uart_inits++; huart5.Instance=UART5;
  huart5.Init.BaudRate=uart_baud; huart5.Init.WordLength=UART_WORDLENGTH_8B;
  huart5.Init.StopBits=UART_STOPBITS_1; huart5.Init.Parity=UART_PARITY_NONE;
  huart5.Init.Mode=UART_MODE_RX; huart5.Init.HwFlowCtl=UART_HWCONTROL_NONE;
}
HAL_StatusTypeDef ChassisMotion_Service(uint32_t now_ms)
{
  assert(now_ms==tick);
  if(auto_stop_ack && chassis.stop_pending && service_result==HAL_OK)
  { chassis.stop_pending=false; chassis.stop_confirmed=true; }
  return service_result;
}
const ArmAction1Status *ArmAction1_GetStatus(void) { return &arm_mock; }
bool ArmAction1_SetActionOffsetsCdeg(const int32_t offsets[ARM_MOTOR_COUNT])
{
  assert(arm_mock.zero_valid && arm_mock.state==ARM_ACTION_DONE && !arm_mock.at_action1);
  assert(memcmp(offsets,expected_pose,sizeof(expected_pose))==0);
  assert(servo_calls==0U && arm_execs==1U && retracts==1U);
  assert(command_count>=3U && command_count<=11U);
  pose_sets++; return pose_ok;
}
bool ArmAction1_Execute(void)
{
  if(arm_execs==0U)
  {
    assert(servo_calls==0U && pose_sets==0U && retracts==0U);
    assert(Status().state==MAP_MOVING && Status().step_index==0U && command_count==1U);
  }
  else
  {
    assert(arm_execs==1U && servo_calls==1U && pose_sets==1U && retracts==1U);
    assert(Status().state==MAP_MOVING && Status().step_index==10U && command_count==11U);
    assert(commands[10].type==MAP_STRAFE && commands[10].value1==50.0f);
  }
  assert(uart_calls==0U); arm_execs++;
  if(arm_execs==execute_fail_at) { arm_mock.state=ARM_ACTION_FAULT; return false; }
  arm_mock.state=ARM_ACTION_MOVING; arm_mock.target_is_action1=1U; return true;
}
bool ArmAction1_Retract(void)
{
  assert(arm_execs==1U && pose_sets==0U && servo_calls==0U && uart_calls==0U);
  assert(arm_mock.state==ARM_ACTION_DONE && arm_mock.at_action1);
  assert(Status().state==MAP_PAUSED && Status().step_index==2U && command_count==2U);
  assert(chassis.stop_confirmed && !chassis.stop_pending);
  retracts++;
  if(!retract_ok) { arm_mock.state=ARM_ACTION_FAULT; return false; }
  arm_mock.state=ARM_ACTION_MOVING; arm_mock.target_is_action1=0U; return true;
}
void ArmAction1_Update(uint32_t now_ms)
{
  assert(now_ms==tick); arm_updates++;
  if(finish_arm && arm_mock.state==ARM_ACTION_MOVING)
  { arm_mock.state=ARM_ACTION_DONE; arm_mock.at_action1=arm_mock.target_is_action1; }
}
bool ArmAction1_VerifyHold(void) { return hold_ok; }
void ArmAction1_Stop(void)
{
  arm_stops++;
  if(arm_mock.state!=ARM_ACTION_FAULT) arm_mock.state=ARM_ACTION_STOPPED;
}
/* No ConfirmZero or countdown Start mocks: unintended calls fail linking. */
HAL_StatusTypeDef ServoPWM_SetAngle(uint32_t channel,uint16_t angle)
{
  assert(channel==TIM_CHANNEL_1 && angle==70U);
  assert(Status().state==MAP_MOVING && Status().step_index==10U && Status().step_count==12U);
  assert(command_count==11U && uart_calls==0U && arm_execs==1U && retracts==1U);
  servo_calls++; return servo_result;
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *port,uint8_t *data,
                                    uint16_t length,uint32_t timeout_ms)
{
  (void)port; (void)data; (void)length; (void)timeout_ms;
  uart_calls++; assert(0 && "UART5 must never transmit" ); return HAL_ERROR;
}
static void ResetTest(void)
{
  Uart5Task8Test_Stop(); Reset(); fake_yaw_deg=0.0f;
  uart_inits=servo_calls=uart_calls=arm_execs=retracts=arm_updates=pose_sets=arm_stops=0U;
  endpoint_tick=execute_fail_at=0U; uart_baud=115200U;
  servo_result=uart_result=service_result=HAL_OK;
  auto_stop_ack=pose_ok=retract_ok=hold_ok=true; stop_during_tx=finish_arm=false;
  memset(&huart5,0,sizeof(huart5)); memset(&arm_mock,0,sizeof(arm_mock));
  arm_mock.state=ARM_ACTION_READY; arm_mock.zero_valid=1U;
  expected_pose[0]=26000; expected_pose[1]=-15300; expected_pose[2]=37800;
  assert(Uart5Task8Test_Init()==HAL_OK);
}
static void StartTest(void)
{
  uint16_t count,i;
  test_active_steps=Uart5Task8Test_GetRoute(&count);
  assert(test_active_steps!=NULL && count==12U);
  assert(test_active_steps[9].type==MAP_TURN_ABSOLUTE && test_active_steps[9].value1==89.5f);
  assert(test_active_steps[10].value1==50.0f && test_active_steps[11].value1==660.0f);
  for(i=0U;i<count;i++) assert(test_active_steps[i].type!=MAP_WAIT_MS);
  assert(Uart5Task8Test_Start(tick)==HAL_OK && uart_inits==1U && pose_sets==0U);
  assert(Uart5Task8Test_Start(tick)==HAL_BUSY && Uart5Task8Test_Init()==HAL_BUSY);
  assert(Status().step_count==12U && arm_execs==0U);
}
static void BeginStep(unsigned int i)
{
  wait_result=HAL_BUSY;
  if(i==4U || i==6U) fake_yaw_deg=0.5f;
  Update(); Uart5Task8Test_Update(tick);
}
static void CompleteStep(unsigned int i)
{
  if(i==11U)
  { motion.state=MOTION_STATE_DONE; motion.result=MOTION_RESULT_DONE; Update(); endpoint_tick=tick; }
  else FinishCurrentStep();
  Uart5Task8Test_Update(tick);
}
static void ReachEarlyPause(void)
{
  StartTest(); BeginStep(0U);
  assert(arm_execs==1U && pose_sets==0U && servo_calls==0U);
  assert(Uart5Task8Test_GetStatus()->early_arm_started);
  CompleteStep(0U); BeginStep(1U); CompleteStep(1U); wait_result=HAL_BUSY;
  assert(Status().state==MAP_PAUSED && Status().step_index==2U);
  assert(command_count==2U && retracts==0U);
  Update(); Uart5Task8Test_Update(tick);
  assert(Status().state==MAP_PAUSED && command_count==2U && pose_sets==0U);
}
static void EarlyReturn(bool finish_return)
{
  ReachEarlyPause();
  finish_arm=true; Update(); Uart5Task8Test_Update(tick); finish_arm=false;
  assert(retracts==1U && arm_mock.state==ARM_ACTION_MOVING);
  assert(Status().state==MAP_MOVING && Status().step_index==2U && command_count==3U);
  assert(Uart5Task8Test_GetStatus()->early_retract_started && pose_sets==0U);
  if(finish_return)
  {
    finish_arm=true; Uart5Task8Test_Update(tick); finish_arm=false;
    assert(arm_mock.state==ARM_ACTION_DONE && !arm_mock.at_action1);
    assert(pose_sets==1U && Uart5Task8Test_GetStatus()->early_retracted);
    assert(Uart5Task8Test_GetStatus()->grab_goal_loaded);
  }
}
static void BeforePrepare(bool finish_return)
{
  unsigned int i;
  EarlyReturn(finish_return);
  for(i=2U;i<10U;i++)
  {
    BeginStep(i); assert(servo_calls==0U && arm_execs==1U && uart_calls==0U);
    CompleteStep(i);
  }
  assert(Status().step_index==10U && Status().state==MAP_START_STEP && command_count==10U);
}
static void MovingPreparation(void)
{
  BeforePrepare(true); BeginStep(10U);
  assert(servo_calls==1U && arm_execs==2U && uart_calls==0U);
  assert(Status().state==MAP_MOVING && arm_mock.state==ARM_ACTION_MOVING);
}
static void ReachEndpoint(void)
{
  MovingPreparation(); CompleteStep(10U); BeginStep(11U);
  assert(Status().state==MAP_MOVING && uart_calls==0U);
  assert(motion.target_distance_mm==660.0f && last_straight_yaw_target==-89.5f);
  CompleteStep(11U);
  assert(Uart5Task8Test_GetStatus()->state==UART5_TASK8_WAIT_STOP && uart_calls==0U);
}
static void CheckNoMoreCommands(void)
{
  unsigned int i,before=command_count;
  for(i=0U;i<100U;i++) { tick+=20U; Uart5Task8Test_Update(tick); }
  assert(command_count==before);
}
int main(void)
{
  unsigned int wrap;
  ResetTest(); arm_mock.zero_valid=0U;
  assert(Uart5Task8Test_Start(tick)==HAL_ERROR && command_count==0U && pose_sets==0U);
  for(wrap=0U;wrap<2U;wrap++)
  {
    ResetTest(); if(wrap) tick=UINT32_MAX-700U;
    ReachEndpoint(); Uart5Task8Test_Update(tick);
    assert(uart_calls==0U && !Uart5Task8Test_GetStatus()->tx_attempted);
    assert(Uart5Task8Test_GetStatus()->state==UART5_TASK8_DONE && arm_mock.state==ARM_ACTION_MOVING);
    assert(Uart5Task8Test_Init()==HAL_BUSY);
    finish_arm=true; Uart5Task8Test_Update(tick);
    assert(arm_mock.state==ARM_ACTION_DONE);
    CheckNoMoreCommands(); assert(uart_calls==0U && servo_calls==1U && arm_execs==2U && retracts==1U);
  }
  puts("full task8: early arm alongside650, wait after580, retract alongside step3, new goal only after home, grab during left50/660, RX-only/no5s/no later route, wrap PASS");
  ResetTest();
  { int32_t pose[3]={100,200,45000}; memcpy(expected_pose,pose,sizeof(pose));
    assert(Uart5Task8Test_SetGrabPoseCdeg(pose)==HAL_OK); pose[2]=0;
    EarlyReturn(true); assert(pose_sets==1U); }
  ResetTest(); uart_baud=9600U;
  assert(Uart5Task8Test_Start(tick)==HAL_ERROR && command_count==0U);
  ResetTest(); StartTest(); execute_fail_at=1U; BeginStep(0U);
  assert(Uart5Task8Test_GetStatus()->error==UART5_TASK8_ERROR_ARM && servo_calls==0U);
  ResetTest(); ReachEarlyPause(); retract_ok=false; finish_arm=true; Uart5Task8Test_Update(tick);
  assert(Uart5Task8Test_GetStatus()->error==UART5_TASK8_ERROR_ARM && command_count==2U);
  ResetTest(); EarlyReturn(false); pose_ok=false; finish_arm=true; Uart5Task8Test_Update(tick);
  assert(Uart5Task8Test_GetStatus()->error==UART5_TASK8_ERROR_ARM && servo_calls==0U);
  ResetTest(); BeforePrepare(false); BeginStep(10U);
  assert(Uart5Task8Test_GetStatus()->error==UART5_TASK8_ERROR_ARM && servo_calls==0U);
  ResetTest(); BeforePrepare(true); servo_result=HAL_ERROR; BeginStep(10U);
  assert(Uart5Task8Test_GetStatus()->error==UART5_TASK8_ERROR_SERVO && arm_execs==1U);
  ResetTest(); BeforePrepare(true); execute_fail_at=2U; BeginStep(10U);
  assert(Uart5Task8Test_GetStatus()->error==UART5_TASK8_ERROR_ARM && uart_calls==0U);
  ResetTest(); MovingPreparation(); chassis.fault_latched=true; Uart5Task8Test_Update(tick);
  assert(Uart5Task8Test_GetStatus()->error==UART5_TASK8_ERROR_CHASSIS && uart_calls==0U);
  ResetTest(); MovingPreparation(); arm_mock.state=ARM_ACTION_FAULT; Uart5Task8Test_Update(tick);
  assert(Uart5Task8Test_GetStatus()->error==UART5_TASK8_ERROR_ARM && uart_calls==0U);
  ResetTest(); MovingPreparation(); Uart5Task8Test_Stop(); CheckNoMoreCommands(); assert(uart_calls==0U);
  ResetTest(); ReachEndpoint(); auto_stop_ack=false; tick+=1000U; Uart5Task8Test_Update(tick); assert(uart_calls==0U);
  auto_stop_ack=true; Uart5Task8Test_Update(tick); assert(uart_calls==0U && Uart5Task8Test_GetStatus()->state==UART5_TASK8_DONE);
  puts("full task8 guards: early action/return/new pose sequencing, incomplete home/fault/cancel block further action; UART5 never transmits PASS");
  return 0;
}
