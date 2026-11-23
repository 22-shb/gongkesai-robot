#include "uart5_task8_test.h"
#include "chassis_task1.h"
#include "chassis_motion.h"
#include "drivebase.h"
#include "servo_pwm.h"
#include "usart.h"
#include <stddef.h>
#include <string.h>

static Uart5Task8Status test_status;
static int32_t grab_cdeg[ARM_MOTOR_COUNT];
static uint32_t arm_hold_tick;
static uint32_t qr_wait_tick;
static bool qr_wait_active;

static bool TestActive(void)
{
  return test_status.state == UART5_TASK8_ROUTE ||
         test_status.state == UART5_TASK8_WAIT_STOP ||
         test_status.state == UART5_TASK8_SENDING;
}

static void TestFail(Uart5Task8Error error, HAL_StatusTypeDef result)
{
  test_status.state = UART5_TASK8_FAULT;
  test_status.error = error;
  test_status.last_status = result;
  MapPath_Abort(MAP_FAULT_MOTOR);
  ChassisMotion_RequestStop();
  ArmAction1_Stop(); /* Keep enabled axes holding; never release a loaded arm. */
  (void)ChassisMotion_Service(HAL_GetTick());
}

HAL_StatusTypeDef Uart5Task8Test_Init(void)
{
  MapStatus route;
  if (TestActive() || (test_status.arm_started &&
      ArmAction1_GetStatus()->state == ARM_ACTION_MOVING)) { return HAL_BUSY; }
  MapPath_GetStatus(&route);
  if (route.state != MAP_IDLE && route.state != MAP_DONE && route.state != MAP_FAULT)
  { return HAL_BUSY; }
  memset(&test_status,0,sizeof(test_status));
  grab_cdeg[0] = UART5_TASK8_GRAB_M1_CDEG;
  grab_cdeg[1] = UART5_TASK8_GRAB_M2_CDEG;
  grab_cdeg[2] = UART5_TASK8_GRAB_M3_CDEG;
  test_status.grab_pose_configured = true;
  test_status.state = UART5_TASK8_IDLE;
  arm_hold_tick = HAL_GetTick();
  qr_wait_active = false;
  return HAL_OK;
}

void Uart5Task8Test_OnQrReceived(void)
{
  if(test_status.state==UART5_TASK8_ROUTE) {
    test_status.qr_received=true;
    qr_wait_active=false;
  }
}

HAL_StatusTypeDef Uart5Task8Test_SetGrabPoseCdeg(const int32_t offsets[ARM_MOTOR_COUNT])
{
  if (offsets == NULL) { return HAL_ERROR; }
  if (test_status.state != UART5_TASK8_IDLE) { return HAL_BUSY; }
  memcpy(grab_cdeg,offsets,sizeof(grab_cdeg));
  test_status.grab_pose_configured = true;
  test_status.error = UART5_TASK8_ERROR_NONE;
  test_status.last_status = HAL_OK;
  return HAL_OK;
}

const MapStep *Uart5Task8Test_GetRoute(uint16_t *count)
{
  const MapStep *route;
  uint16_t full_count;
  if (count == NULL) { return NULL; }
  *count = 0U;
  route = Task1_GetTestRoute(&full_count);
  if (route == NULL || full_count < UART5_TASK8_ROUTE_COUNT ||
      route[9].type != MAP_TURN_ABSOLUTE || route[9].value1 != 89.5f ||
#if !TASK1_SKIP_POST_TURN_LEFT
      route[10].type != MAP_STRAFE || route[10].value1 != TASK1_POST_TURN_LEFT_MM ||
#endif
      route[TASK1_TASK_STEP_INDEX].type != MAP_TASK1 || route[TASK1_TASK_STEP_INDEX].value1 != TASK1_FORWARD_MM)
  { return NULL; }
  *count = UART5_TASK8_ROUTE_COUNT;
  return route;
}

HAL_StatusTypeDef Uart5Task8Test_Start(uint32_t now_ms)
{
  MapStatus current;
  const MapStep *route;
  const ArmAction1Status *arm;
  uint16_t count;
  if (test_status.state != UART5_TASK8_IDLE) { return HAL_BUSY; }
  if (!test_status.grab_pose_configured)
  {
    test_status.error = UART5_TASK8_ERROR_GRAB_POSE;
    test_status.last_status = HAL_ERROR;
    return HAL_ERROR; /* Never fall back to the old taught action. */
  }
  MapPath_GetStatus(&current);
  if (current.state != MAP_IDLE && current.state != MAP_DONE) { return HAL_BUSY; }
  arm = ArmAction1_GetStatus();
  if (!arm->zero_valid || arm->state != ARM_ACTION_READY || arm->at_action1)
  {
    test_status.error = UART5_TASK8_ERROR_ARM;
    test_status.last_status = HAL_ERROR;
    return HAL_ERROR;
  }
  route = Uart5Task8Test_GetRoute(&count);
  if (route == NULL) { return HAL_ERROR; }
  /* UART5 is already receiving from boot in the combined application.
   * Reinitializing HAL here would silently discard its armed RX interrupt. */
  if (huart5.Instance != UART5 || huart5.Init.BaudRate != UART5_TASK8_BAUD_RATE ||
      huart5.Init.WordLength != UART_WORDLENGTH_8B ||
      huart5.Init.StopBits != UART_STOPBITS_1 ||
      huart5.Init.Parity != UART_PARITY_NONE ||
      huart5.Init.Mode != UART_MODE_TX_RX ||
      huart5.Init.HwFlowCtl != UART_HWCONTROL_NONE)
  { TestFail(UART5_TASK8_ERROR_CONFIG,HAL_ERROR); return HAL_ERROR; }
  if (!MapPath_Start(route,count,now_ms)) { return HAL_ERROR; }
  if (!MapPath_PauseAfter(2U) || !MapPath_ChainPositionSteps(count))
  { TestFail(UART5_TASK8_ERROR_ROUTE,HAL_ERROR); return HAL_ERROR; }
  test_status.state = UART5_TASK8_ROUTE;
  test_status.step = 1U;
  test_status.error = UART5_TASK8_ERROR_NONE;
  test_status.last_status = HAL_OK;
  arm_hold_tick = HAL_GetTick();
  return HAL_OK;
}

static bool ServiceArm(void)
{
  const ArmAction1Status *arm;
  ArmAction1_Update(HAL_GetTick());
  arm = ArmAction1_GetStatus();
  if (!arm->zero_valid || arm->state == ARM_ACTION_FAULT ||
      arm->state == ARM_ACTION_STOPPED || arm->state == ARM_ACTION_WAIT_ZERO)
  { TestFail(UART5_TASK8_ERROR_ARM,HAL_ERROR); return false; }
  if ((arm->state == ARM_ACTION_READY || arm->state == ARM_ACTION_DONE) &&
      HAL_GetTick()-arm_hold_tick >= ARM_ACTION1_POLL_MS)
  {
    if (!ArmAction1_VerifyHold())
    { TestFail(UART5_TASK8_ERROR_ARM,HAL_ERROR); return false; }
    arm_hold_tick = HAL_GetTick();
  }
  /* The early taught action has returned to its original RAM baseline.
   * Load the new goal only now; never overwrite that first taught motion. */
  if (test_status.early_retract_started && !test_status.early_retracted &&
      arm->state == ARM_ACTION_DONE && !arm->at_action1)
  {
    if (!ArmAction1_SetActionOffsetsCdeg(grab_cdeg))
    { TestFail(UART5_TASK8_ERROR_ARM,HAL_ERROR); return false; }
    test_status.early_retracted = true;
    test_status.grab_goal_loaded = true;
  }
  return true;
}

void Uart5Task8Test_Update(uint32_t now_ms)
{
  static MapStatus route;
  chassis_motion_status_t chassis;
  HAL_StatusTypeDef result;

  if (test_status.state == UART5_TASK8_IDLE) { return; }
  result = ChassisMotion_Service(now_ms);
  if (test_status.state == UART5_TASK8_STOPPED || test_status.state == UART5_TASK8_FAULT)
  { return; }
  ChassisMotion_GetStatus(&chassis);
  if (result != HAL_OK || chassis.fault_latched)
  { TestFail(UART5_TASK8_ERROR_CHASSIS,result == HAL_OK ? HAL_ERROR : result); return; }
  /* Continue monitoring/completing the new pose even after the route is
   * complete; UART receive/pixel control is intentionally outside this module. */
  if (!ServiceArm()) { return; }
  if (test_status.state == UART5_TASK8_DONE) { return; }
  MapPath_GetStatus(&route);
  if (route.state == MAP_FAULT || route.step_count != UART5_TASK8_ROUTE_COUNT)
  { TestFail(UART5_TASK8_ERROR_ROUTE,HAL_ERROR); return; }
  if (test_status.state == UART5_TASK8_ROUTE)
  {
    test_status.step = route.step_index < UART5_TASK8_ROUTE_COUNT ?
        (uint16_t)(route.step_index+1U) : UART5_TASK8_TOTAL_STEPS;
    /* Preserve the original early arm action while the first 650mm move runs. */
    if (!test_status.early_arm_started && route.step_index == 0U && route.state == MAP_MOVING)
    {
      if (!ArmAction1_Execute())
      { TestFail(UART5_TASK8_ERROR_ARM,HAL_ERROR); return; }
      test_status.early_arm_started = true;
    }
    /* The QR is a latched, validated event, not an arbitrary UART byte or XY.
     * A code received before step2 is acted on when step2 actually begins. */
    if(test_status.early_arm_started && test_status.qr_received &&
       ((route.step_index==1U && route.state==MAP_MOVING) ||
        (route.step_index==2U && route.state==MAP_PAUSED))) {
      test_status.early_retract_requested=true;
      if(!test_status.early_retract_started &&
         ArmAction1_GetStatus()->state==ARM_ACTION_DONE &&
         ArmAction1_GetStatus()->at_action1) {
        if(!ArmAction1_Retract())
        { TestFail(UART5_TASK8_ERROR_ARM,HAL_ERROR); return; }
        test_status.early_retract_started=true;
      }
    }
    if (route.state == MAP_PAUSED)
    {
      if (route.step_index != 2U || !test_status.early_arm_started)
      { TestFail(UART5_TASK8_ERROR_ROUTE,HAL_ERROR); return; }
      test_status.step = 2U;
      drive_update(HAL_GetTick());
      result = ChassisMotion_PollHealth(HAL_GetTick());
      ChassisMotion_GetStatus(&chassis);
      if ((result != HAL_OK && result != HAL_BUSY) || chassis.fault_latched)
      { TestFail(UART5_TASK8_ERROR_CHASSIS,HAL_ERROR); return; }
      if(!test_status.qr_received) {
        if(!qr_wait_active) { qr_wait_tick=HAL_GetTick(); qr_wait_active=true; }
        else if(HAL_GetTick()-qr_wait_tick>=UART5_TASK8_QR_WAIT_TIMEOUT_MS) {
          TestFail(UART5_TASK8_ERROR_QR_TIMEOUT,HAL_TIMEOUT);
        }
        return;
      }
      if (test_status.early_retract_started && chassis.stop_confirmed &&
          !chassis.stop_pending && !chassis.motion_pending)
      {
        if (!MapPath_Resume(HAL_GetTick()))
        { TestFail(UART5_TASK8_ERROR_ROUTE,HAL_ERROR); return; }
        MapPath_Update(HAL_GetTick());
        MapPath_GetStatus(&route);
        if (route.state == MAP_FAULT)
        { TestFail(UART5_TASK8_ERROR_ROUTE,HAL_ERROR); return; }
        test_status.step = 3U;
      }
      return;
    }
    /* Dispatch only after the post-turn translation has actually started.
     * These are immediate commands, never ArmAction1_Start's 5s countdown. */
    if (!test_status.arm_started && route.step_index == UART5_TASK8_PREPARE_INDEX &&
        route.state == MAP_MOVING)
    {
      if (!test_status.early_retracted || !test_status.grab_goal_loaded)
      { TestFail(UART5_TASK8_ERROR_ARM,HAL_ERROR); return; }
      result = ServoPWM_SetAngle(TIM_CHANNEL_1,UART5_TASK8_SERVO_DEG);
      if (result != HAL_OK) { TestFail(UART5_TASK8_ERROR_SERVO,result); return; }
      test_status.servo_set = true;
      if (!ArmAction1_Execute())
      { TestFail(UART5_TASK8_ERROR_ARM,HAL_ERROR); return; }
      test_status.arm_started = true;
    }
    if (route.state == MAP_DONE && route.step_index == UART5_TASK8_ROUTE_COUNT)
    {
      if (!test_status.arm_started || !test_status.servo_set)
      { TestFail(UART5_TASK8_ERROR_ROUTE,HAL_ERROR); return; }
      ChassisMotion_RequestStop();
      test_status.state = UART5_TASK8_WAIT_STOP;
    }
    return;
  }
  if (route.state != MAP_DONE || route.step_index != UART5_TASK8_ROUTE_COUNT)
  { TestFail(UART5_TASK8_ERROR_ROUTE,HAL_ERROR); return; }
  drive_update(HAL_GetTick());
  result = ChassisMotion_PollHealth(HAL_GetTick());
  ChassisMotion_GetStatus(&chassis);
  if ((result != HAL_OK && result != HAL_BUSY) || chassis.fault_latched)
  { TestFail(UART5_TASK8_ERROR_CHASSIS,result == HAL_OK ? HAL_ERROR : result); return; }
  if (!chassis.stop_confirmed || chassis.stop_pending || chassis.motion_pending) { return; }
  if (test_status.state == UART5_TASK8_WAIT_STOP)
  {
    /* No UART5 transmission: keep only the receiver enabled. */
    test_status.last_status = HAL_OK;
    test_status.state = UART5_TASK8_DONE;
  }
}

void Uart5Task8Test_Stop(void)
{
  if (!TestActive() && !(test_status.state == UART5_TASK8_DONE && test_status.arm_started))
  { return; }
  test_status.state = UART5_TASK8_STOPPED;
  MapPath_Abort(MAP_FAULT_MOTOR);
  ChassisMotion_RequestStop();
  ArmAction1_Stop();
  (void)ChassisMotion_Service(HAL_GetTick());
}
const Uart5Task8Status *Uart5Task8Test_GetStatus(void) { return &test_status; }
