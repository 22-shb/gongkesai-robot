#include "arm_chassis_app.h"
#include "arm_button.h"
#include "arm_motor_release.h"
#include "bno085_uart.h"
#include "chassis_motion.h"
#include "chassis_task1.h"
#include "drivebase.h"
#include "imu.h"
#include "motion_control.h"
#include "oled.h"
#include "turn_control.h"
#include "zdt_x42s.h"
#if TASK1_ROUTE_YOLO
#include "task1_board.h"
#include "task1_pick_place.h"
#include "task1_sequence.h"
#include "task1_single_ball.h"
#endif
#if TASK2_ROUTE_YOLO
#include "task2_board.h"
#endif
#if TASK3_ROUTE_YOLO
#include "task3_board.h"
#endif
#include <stdio.h>

volatile ArmChassisStatus arm_chassis_status;
volatile MapStatus arm_chassis_route_status;
static HAL_StatusTypeDef boot_status;
static bool turn_stop_seen, oled_ready;
static MapStatus route_snapshot;
static uint32_t show_tick;
#if ARM_CHASSIS_TEACH_MODE
static ArmMotorReleaseStatus release_status;
#endif
#if TASK1_ROUTE_YOLO
#define TASK1_FIRMWARE_LABEL "BALL2"
#endif
#if TASK1_ROUTE_YOLO || R41_ROUTE_ONLY
static IWDG_HandleTypeDef watchdog;
#endif

static bool KeyPressed(void)
{
  return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ==
      (ARM_BUTTON_PRESSED_HIGH != 0);
}

static const char *ArmFaultName(ArmAction1Fault fault)
{
  switch (fault)
  {
    case ARM_ACTION_FAULT_COMM: return "ARM UART";
    case ARM_ACTION_FAULT_STALL: return "ARM STALL";
    case ARM_ACTION_FAULT_ENABLE: return "ARM DISABLED";
    case ARM_ACTION_FAULT_POSITION: return "ARM POSITION";
    case ARM_ACTION_FAULT_TIMEOUT: return "ARM TIMEOUT";
    default: return "ARM CHECK";
  }
}

#if TASK1_ROUTE_YOLO
static const char *Task1TraceFaultName(Task1TraceError error)
{
  switch (error)
  {
    case TRACE_IO: return "TASK1 TRACE RX";
    case TRACE_FLAGS: return "TASK1 WHEEL FLAGS";
    case TRACE_STALE: return "TASK1 TRACE STALE";
    case TRACE_JUMP: return "TASK1 TRACE JUMP";
    case TRACE_RANGE: return "TASK1 TRACE RANGE";
    case TRACE_NO_PROGRESS: return "TASK1 RETURN STUCK";
    default: return "TASK1 TRACE CHECK";
  }
}
#endif

static void Show(void)
{
  char line[24];
  const ArmChassisStatus *state = ArmChassisSequence_GetStatus();
  OLED_NewFrame();
  MapPath_GetStatus(&route_snapshot);
#if TASK1_ROUTE_YOLO
  if (Task1Board_Status()->qr_valid)
  {
    const uint8_t *qr=Task1Board_Status()->qr;
    (void)snprintf(line,sizeof(line),"%u%u%u",(unsigned)qr[0],(unsigned)qr[1],(unsigned)qr[2]);
    OLED_PrintASCIIString(46U,4U,line,&afont24x12,OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(0U,4U,"QR",&afont8x6,OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(92U,4U,task1_qr_acks!=0U ? "TX OK" : "RX",
                          &afont8x6,OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(92U,20U,TASK1_FIRMWARE_LABEL,&afont8x6,OLED_COLOR_NORMAL);
    (void)snprintf(line,sizeof(line),"%u/%u",(unsigned)(route_snapshot.step_index+1U),
                   (unsigned)route_snapshot.step_count);
    OLED_PrintASCIIString(0U,20U,line,&afont8x6,OLED_COLOR_NORMAL);
  }
  else
#endif
  {
  OLED_PrintASCIIString(0U, 0U,
#if R41_ROUTE_ONLY
                        "R41 MAP ONLY",
#elif R41_BALL_ONLY
                        "R41 BALL ONLY",
#elif ARM_CHASSIS_TEACH_MODE
                        "CAR ARM CH1 20 R41",
#elif CHASSIS_TASK1_TEST_MODE
                        "CAR TASK1 660 R41",
#else
                        "CAR PA0 R2",
#endif
                        &afont8x6, OLED_COLOR_NORMAL);
  (void)snprintf(line, sizeof(line), "STEP %u/%u", (unsigned)(route_snapshot.step_index + 1U),
                 (unsigned)route_snapshot.step_count);
  OLED_PrintASCIIString(0U, 16U, line, &afont12x6, OLED_COLOR_NORMAL);
#if TASK1_ROUTE_YOLO
  OLED_PrintASCIIString(92U,20U,TASK1_FIRMWARE_LABEL,&afont8x6,OLED_COLOR_NORMAL);
#endif
  }
#if CHASSIS_TASK1_TEST_MODE
  if ((route_snapshot.step_index == 4U ||
       route_snapshot.step_index == TASK1_EXTRA_ZERO_STEP_INDEX) &&
      route_snapshot.state == MAP_TURNING)
  { OLED_PrintASCIIString(0U, 32U, "ALIGN MAP 0 DEG", &afont8x6, OLED_COLOR_NORMAL); }
  else if (route_snapshot.step_index == TASK1_TASK_STEP_INDEX &&
      route_snapshot.state == MAP_MOVING)
  { OLED_PrintASCIIString(0U, 32U, "TASK1 FORWARD 660MM", &afont8x6, OLED_COLOR_NORMAL); }
#if TASK2_ROUTE_YOLO
  else if (route_snapshot.step_index == TASK2_ROUTE_STEP_INDEX &&
           route_snapshot.state == MAP_PAUSED)
  {
    const TargetControl *aim = Task2Board_Target();
    (void)snprintf(line, sizeof(line), "T2 C%u X%d Y%d", (unsigned)aim->color, aim->dx, aim->dy);
    OLED_PrintASCIIString(0U, 32U, line, &afont8x6, OLED_COLOR_NORMAL);
  }
#endif
#if TASK3_ROUTE_YOLO
  else if (route_snapshot.step_index == TASK3_ROUTE_STEP_INDEX &&
           route_snapshot.state == MAP_PAUSED)
  {
    (void)snprintf(line, sizeof(line), "T3 S%u X%d P%u", (unsigned)task3.slot,
                   task3.dx, (unsigned)task3_pick);
    OLED_PrintASCIIString(0U,32U,line,&afont8x6,OLED_COLOR_NORMAL);
  }
#endif
  else if (route_snapshot.step_index == TASK2_ROUTE_STEP_INDEX &&
           route_snapshot.state == MAP_WAITING)
  { OLED_PrintASCIIString(0U, 32U, "PA1 PULSE 1S", &afont8x6, OLED_COLOR_NORMAL); }
  else if (route_snapshot.state == MAP_WAITING)
  { OLED_PrintASCIIString(0U, 32U,
        route_snapshot.step_index == TASK1_TASK_STEP_INDEX + 1U ?
        "STOP WAIT 5S" : "STOP WAIT 1S", &afont8x6, OLED_COLOR_NORMAL); }
  else if (route_snapshot.step_index == TASK1_CONTINUE_STEP_INDEX &&
           route_snapshot.state == MAP_MOVING)
  { OLED_PrintASCIIString(0U, 32U, "FORWARD 1730MM", &afont8x6, OLED_COLOR_NORMAL); }
  else if (route_snapshot.step_index == TASK2_ROUTE_STEP_INDEX + 2U &&
           route_snapshot.state == MAP_MOVING)
  { OLED_PrintASCIIString(0U, 32U, "FORWARD 550MM", &afont8x6, OLED_COLOR_NORMAL); }
  else if (route_snapshot.step_index == TASK3_ROUTE_STEP_INDEX &&
           route_snapshot.state == MAP_MOVING)
#if TASK3_ROUTE_YOLO
  { OLED_PrintASCIIString(0U, 32U, "T3 DONE / FORWARD", &afont8x6, OLED_COLOR_NORMAL); }
#else
  { OLED_PrintASCIIString(0U, 32U, "FORWARD 930MM", &afont8x6, OLED_COLOR_NORMAL); }
#endif
  else if (route_snapshot.step_index == TASK1_TEST_STEP_COUNT - 1U &&
           route_snapshot.state == MAP_MOVING)
  { OLED_PrintASCIIString(0U, 32U, "FORWARD 1610MM", &afont8x6, OLED_COLOR_NORMAL); }
#endif
  if (state->state != ARM_CHASSIS_FAULT && imu_is_valid())
  {
    long yaw_cdeg = (long)(route_snapshot.current_heading_deg * 100.0f);
    long error_cdeg = (long)(route_snapshot.heading_error_deg * 100.0f);
    long yaw_abs = yaw_cdeg < 0L ? -yaw_cdeg : yaw_cdeg;
    long error_abs = error_cdeg < 0L ? -error_cdeg : error_cdeg;
    (void)snprintf(line, sizeof(line), "Y:%c%ld.%02ld E:%c%ld.%02ld",
        yaw_cdeg < 0L ? '-' : '+', yaw_abs / 100L, yaw_abs % 100L,
        error_cdeg < 0L ? '-' : '+', error_abs / 100L, error_abs % 100L);
    OLED_PrintASCIIString(0U, 40U, line, &afont8x6, OLED_COLOR_NORMAL);
  }
  if (state->state == ARM_CHASSIS_FAULT)
  {
    const char *fault_name;
    const ArmAction1Status *arm_fault = ArmAction1_GetStatus();
    bool show_arm = state->error == ARM_CHASSIS_ERROR_ARM;
    chassis_motion_status_t detail;
    static const char *const wheel_names[4] = {"LF","LR","RF","RR"};
#if TASK1_ROUTE_YOLO
    const Task1TraceStatus *trace_fault = Task1Trace_GetStatus();
    const Task1SingleStatus *task = Task1Single_GetStatus();
    const Task1PickStatus *pick = Task1PickPlace_GetStatus();
#endif
    ChassisMotion_GetStatus(&detail);
    switch (route_snapshot.fault)
    {
      case MAP_FAULT_ARGUMENT: fault_name = "ARGUMENT"; break;
      case MAP_FAULT_IMU: fault_name = "IMU LOST"; break;
      case MAP_FAULT_MOTOR:
        if (detail.fault_detail == CHASSIS_DETAIL_POSITION_IO) fault_name = "ENCODER RX";
        else if (detail.fault_detail == CHASSIS_DETAIL_STATUS_IO) fault_name = "STATUS RX";
        else if (detail.fault_detail == CHASSIS_DETAIL_DRIVER_FLAGS) fault_name = "DRIVER FLAGS";
        else fault_name = "MOTOR / COMM";
        break;
      case MAP_FAULT_TIMEOUT:
        fault_name = detail.fault_detail == CHASSIS_DETAIL_WAIT_LIMIT ?
                     "WAIT POSITION" : "MOVE TIMEOUT";
        break;
      case MAP_FAULT_TURN: fault_name = "TURN FAILED"; break;
      case MAP_FAULT_STRAIGHT:
        if (route_snapshot.straight_fault_valid &&
            route_snapshot.straight_fault.result == MOTION_RESULT_OVERSHOOT)
          fault_name = "DIST OVERSHOOT";
        else if (route_snapshot.straight_fault_valid &&
                 route_snapshot.straight_fault.result == MOTION_RESULT_FINAL_ERROR)
          fault_name = "END ERROR";
        else fault_name = "STRAIGHT FAILED";
        break;
      case MAP_FAULT_ARC_DISTANCE: fault_name = "ARC DISTANCE"; break;
      default: fault_name = "CHECK CHASSIS"; break;
    }
#if TASK1_ROUTE_YOLO
#if TASK2_ROUTE_YOLO
    if (state->error==ARM_CHASSIS_ERROR_TASK2)
    {
      TargetError error = Task2Board_Target()->error;
      fault_name = error == TARGET_OK ? "TASK2 ARM/STOP" : Target_ErrorName(error);
    }
#endif
#if TASK3_ROUTE_YOLO
    if (state->error==ARM_CHASSIS_ERROR_TASK3)
    {
      (void)snprintf(line,sizeof(line),"T3 ERR %u AX%u",(unsigned)task3.error,(unsigned)task3_fault_axis);
      fault_name=line;
    }
    else
#endif
    if (state->error==ARM_CHASSIS_ERROR_QR)
      fault_name=Task1Board_Status()->state==ALIGN_FAULT ? "QR UART FAULT" : "QR TIMEOUT";
    if (state->error==ARM_CHASSIS_ERROR_TASK1)
    {
      switch (Task1Sequence_Error())
      {
        case ALIGN_ERROR_UART:
        case ALIGN_ERROR_OVERFLOW: fault_name="TASK1 VISION LINK"; break;
        case ALIGN_ERROR_NO_TARGET: fault_name="TASK1 NO BALL"; break;
        case ALIGN_ERROR_TIMEOUT: fault_name="TASK1 TIME/DIST"; break;
        case ALIGN_ERROR_MOTOR:
          if (arm_fault->fault!=ARM_ACTION_FAULT_NONE) show_arm=true;
          else if (trace_fault->error!=TRACE_OK) fault_name=Task1TraceFaultName(trace_fault->error);
          else if (pick->error==TASK1_PICK_ERROR_SERVO) fault_name="TASK1 JAW PWM";
          else if (pick->error==TASK1_PICK_ERROR_CONFIG) fault_name="TASK1 POSE CHECK";
          else if (detail.fault_detail==CHASSIS_DETAIL_STATUS_IO) fault_name="TASK1 STATUS RX";
          else if (detail.fault_detail==CHASSIS_DETAIL_DRIVER_FLAGS) fault_name="TASK1 WHEEL FLAGS";
          else if (detail.fault_latched) fault_name="TASK1 WHEEL COMM";
          else if (pick->error==TASK1_PICK_ERROR_ARM &&
                   task->fault_from==SINGLE_FACE_BIN) fault_name="TASK1 DROP ARM";
          else if (pick->path_stage==TASK1_PATH_BIN_TURN) fault_name="TASK1 TURN CHECK";
          else fault_name="TASK1 MOTOR CHECK";
          break;
        default: fault_name="TASK1 HANDOFF"; break;
      }
    }
#endif
    if (show_arm) fault_name=ArmFaultName(arm_fault->fault);
    if (fault_name!=line) (void)snprintf(line, sizeof(line), "%s", fault_name);
    OLED_PrintASCIIString(0U, 32U, line, &afont8x6, OLED_COLOR_NORMAL);
    if (show_arm)
    {
      uint8_t axis = arm_fault->fault_axis;
      if (axis >= 1U && axis <= ARM_MOTOR_COUNT && arm_fault->fault == ARM_ACTION_FAULT_POSITION)
      {
        int64_t delta = arm_fault->current[axis-1U] - arm_fault->fault_reference[axis-1U];
        unsigned long magnitude = (unsigned long)((delta < 0 ? -delta : delta) * 36000LL / 65536LL);
        (void)snprintf(line,sizeof(line),"M%u %c%lu.%02lu DEG",(unsigned)axis,
                       delta < 0 ? '-' : '+',magnitude/100UL,magnitude%100UL);
      }
      else
        (void)snprintf(line,sizeof(line),"M%u A%u H%u",(unsigned)axis,
                       (unsigned)arm_fault->fault_state,(unsigned)arm_fault->hal_status);
      OLED_PrintASCIIString(0U,40U,line,&afont8x6,OLED_COLOR_NORMAL);
    }
#if TASK1_ROUTE_YOLO
    else if (state->error==ARM_CHASSIS_ERROR_TASK1 &&
             (trace_fault->error!=TRACE_OK ||
              (detail.fault_detail!=CHASSIS_DETAIL_STATUS_IO &&
               detail.fault_detail!=CHASSIS_DETAIL_POSITION_IO &&
               detail.fault_detail!=CHASSIS_DETAIL_DRIVER_FLAGS)))
    {
      Task1SinglePhase phase=task->phase==SINGLE_FAULT ? task->fault_from : task->phase;
      (void)snprintf(line,sizeof(line),"P%u B%u ID%u %s",(unsigned)phase,
          (unsigned)pick->path_step,(unsigned)task->picked_slot,
          trace_fault->fault_wheel < 4U ? wheel_names[trace_fault->fault_wheel] : "");
      OLED_PrintASCIIString(0U,40U,line,&afont8x6,OLED_COLOR_NORMAL);
    }
#endif
    else if (detail.fault_detail == CHASSIS_DETAIL_WAIT_LIMIT)
    {
      (void)snprintf(line, sizeof(line), "T%lu/%lu P%X V%X",
          (unsigned long)detail.wait_elapsed_ms, (unsigned long)detail.wait_limit_ms,
          (unsigned)detail.position_reached_mask, (unsigned)detail.position_seen_mask);
      OLED_PrintASCIIString(0U, 40U, line, &afont8x6, OLED_COLOR_NORMAL);
    }
    else if (detail.fault_detail == CHASSIS_DETAIL_STATUS_IO ||
             detail.fault_detail == CHASSIS_DETAIL_POSITION_IO ||
             detail.fault_detail == CHASSIS_DETAIL_DRIVER_FLAGS)
    {
      if (detail.fault_detail != CHASSIS_DETAIL_DRIVER_FLAGS)
        (void)snprintf(line, sizeof(line), "W:%s RX",
            detail.fault_wheel < 4U ? wheel_names[detail.fault_wheel] : "??");
      else
        (void)snprintf(line, sizeof(line), "W:%s S:%02X",
            detail.fault_wheel < 4U ? wheel_names[detail.fault_wheel] : "??",
            (unsigned)detail.fault_flags);
      OLED_PrintASCIIString(0U, 40U, line, &afont8x6, OLED_COLOR_NORMAL);
    }
  }
#if TASK1_ROUTE_YOLO
  else if (route_snapshot.state==MAP_PAUSED && route_snapshot.step_index==2U)
  {
    if (Task1Board_Status()->qr_valid)
      (void)snprintf(line,sizeof(line),"WAIT ARM / OK");
    else
      (void)snprintf(line,sizeof(line),"WAIT QR RX %lu",(unsigned long)task1_rx_bytes);
    OLED_PrintASCIIString(0U,32U,line,&afont8x6,OLED_COLOR_NORMAL);
  }
#endif
#if TASK1_ROUTE_YOLO
  if (state->state!=ARM_CHASSIS_FAULT && route_snapshot.state==MAP_PAUSED &&
      route_snapshot.step_index==TASK1_TASK_STEP_INDEX)
  {
    const Task1SingleStatus *task=Task1Single_GetStatus();
    (void)snprintf(line,sizeof(line),"YOLO %u ID%u RX%lu",
        (unsigned)task->phase,(unsigned)task->picked_slot,(unsigned long)task->rx_count);
    OLED_PrintASCIIString(0U,32U,line,&afont8x6,OLED_COLOR_NORMAL);
  }
#endif
  switch (state->state)
  {
    case ARM_CHASSIS_WAIT_START:
      (void)snprintf(line, sizeof(line), "%s", imu_is_valid() ?
#if ARM_CHASSIS_TEACH_MODE
          "ALIGN ZERO PA0" : "WAIT IMU"); break;
#else
          "PRESS PA0 TO START" : "WAIT IMU"); break;
#endif
    case ARM_CHASSIS_STARTING: (void)snprintf(line, sizeof(line), "PREPARE PA0:STOP"); break;
    case ARM_CHASSIS_RUNNING: (void)snprintf(line, sizeof(line),
#if ARM_CHASSIS_TEACH_MODE
        "CAR+ARM PA0:STOP"); break;
#else
        "RUN PA0:STOP"); break;
#endif
    case ARM_CHASSIS_FOLLOWING: (void)snprintf(line, sizeof(line), "CAR+HOME PA0:STOP"); break;
    case ARM_CHASSIS_DONE: (void)snprintf(line, sizeof(line),
#if ARM_CHASSIS_TEACH_MODE
        "DONE ZERO HOLD"); break;
#else
        "DONE RESET"); break;
#endif
    case ARM_CHASSIS_STOPPED: (void)snprintf(line, sizeof(line), "STOPPED RESET"); break;
    default:
      if (route_snapshot.straight_fault_valid)
        (void)snprintf(line, sizeof(line), "FAULT E%u F%u H%u R%u",
            (unsigned)state->error, (unsigned)route_snapshot.fault,
            (unsigned)route_snapshot.last_status,
            (unsigned)route_snapshot.straight_fault.result);
      else
        (void)snprintf(line, sizeof(line), "FAULT E%u F%u H%u",
            (unsigned)state->error, (unsigned)route_snapshot.fault,
            (unsigned)route_snapshot.last_status);
      break;
  }
  if (boot_status != HAL_OK)
  { (void)snprintf(line, sizeof(line), "BOOT FAIL H%u", (unsigned)boot_status); }
  OLED_PrintASCIIString(0U, 50U, line, &afont8x6, OLED_COLOR_NORMAL);
  OLED_ShowFrame();
}
static void UpdateImuAndTurn(void)
{
  bno085_rvc_data_t sample;
  uint32_t sample_tick;
  turn_status_t turn;
  (void)BNO085_UART_Update();
  if (BNO085_UART_GetLatestWithTick(&sample, &sample_tick))
  {
    imu_on_rvc_sample(sample.yaw_cdeg, sample_tick);
    MapPath_OnImuSample(sample_tick);
    Turn_OnImuSample(sample.yaw_cdeg, sample_tick);
  }
  Turn_Update(HAL_GetTick());
  Turn_GetStatus(&turn);
  MapPath_GetStatus(&route_snapshot);
  if (turn.stop_requested)
  {
    if (!turn_stop_seen) { ChassisMotion_RequestStop(); turn_stop_seen = true; }
  }
  else if (turn.state == TURN_STATE_TURNING && route_snapshot.state == MAP_TURNING &&
           turn.output_wheel_rpm != 0.0f)
  {
    turn_stop_seen = false;
    if (ChassisMotion_SubmitTurnRpm(turn.output_wheel_rpm) != HAL_OK)
    { Turn_OnMotionFault(HAL_GetTick()); ChassisMotion_RequestStop(); }
  }
  else { turn_stop_seen = false; }
}
static void RefreshStatusAndDisplay(void)
{
  arm_chassis_status = *ArmChassisSequence_GetStatus();
  MapPath_GetStatus(&route_snapshot);
  arm_chassis_route_status = route_snapshot;
  if (oled_ready && HAL_GetTick() - show_tick >= 250U)
  { Show(); show_tick = HAL_GetTick(); }
}
void ArmChassisApp_Run(bool oled_available)
{
  const MapStep *run_steps = map_path_steps;
  uint16_t run_count = map_path_step_count;
  zdt_wheel_t wheel;
  HAL_StatusTypeDef result;
  GPIO_InitTypeDef key = {0};
#if TASK1_ROUTE_YOLO || R41_ROUTE_ONLY
  bool watchdog_reset=__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)!=RESET;
  bool watchdog_ready;
  __HAL_RCC_CLEAR_RESET_FLAGS();
#endif
  oled_ready = oled_available;
#if ARM_CHASSIS_TEACH_MODE
  boot_status = ArmMotor_Init();
#else
  boot_status = ZDT_Init();
#endif
  ChassisMotion_Init();
  if (boot_status == HAL_OK)
  {
    for (wheel = ZDT_WHEEL_LF; wheel <= ZDT_WHEEL_RR; wheel = (zdt_wheel_t)((uint8_t)wheel + 1U))
    {
      result = ZDT_WheelStop(wheel);
      if (result != HAL_OK) { boot_status = result; }
      result = ZDT_WheelEnable(wheel, false);
      if (result != HAL_OK) { boot_status = result; }
    }
  }
#if TASK1_ROUTE_YOLO || R41_ROUTE_ONLY
  if (watchdog_reset)
  {
#if ARM_CHASSIS_TEACH_MODE
    if (boot_status==HAL_OK) ArmAction1_Stop();
#endif
    boot_status=HAL_ERROR;
  }
#endif
#if ARM_CHASSIS_TEACH_MODE
  /* Support the arm while the three axes are released for zero alignment. */
  HAL_Delay(500U);
  if (boot_status == HAL_OK)
  {
    result = ArmMotorRelease_All(&release_status);
    if (result != HAL_OK || release_status.released_mask != 7U)
    { boot_status = result == HAL_OK ? HAL_ERROR : result; }
  }
#endif
  if (!imu_init() && boot_status == HAL_OK) { boot_status = HAL_ERROR; }
  motion_init();
  Turn_Init();
  MapPath_Init();
  ArmChassisSequence_Init();
#if TASK1_ROUTE_YOLO
  if (boot_status==HAL_OK)
  {
    if (!Task1Board_Init()) boot_status=HAL_ERROR;
    else
    {
      Task1Sequence_Init();
      if (Task1Sequence_State()!=TASK1_SEQUENCE_IDLE) boot_status=HAL_ERROR;
    }
  }
#endif
#if TASK1_ROUTE_YOLO || R41_ROUTE_ONLY
  watchdog.Instance=IWDG;
  watchdog.Init.Prescaler=IWDG_PRESCALER_64;
  watchdog.Init.Reload=1999U;
  watchdog_ready=HAL_IWDG_Init(&watchdog)==HAL_OK;
  if (!watchdog_ready) boot_status=HAL_ERROR;
#endif
#if CHASSIS_TASK1_TEST_MODE
  run_steps = Task1_GetTestRoute(&run_count);
  if (run_steps == NULL || run_count != TASK1_ACTIVE_STEP_COUNT)
  { boot_status = HAL_ERROR; }
#endif
  __HAL_RCC_GPIOA_CLK_ENABLE();
  key.Pin = GPIO_PIN_0;
  key.Mode = GPIO_MODE_INPUT;
  key.Pull = ARM_BUTTON_PRESSED_HIGH ? GPIO_PULLDOWN : GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &key);
  ArmButton_Init(KeyPressed(), HAL_GetTick());
  show_tick = HAL_GetTick();
  if (oled_ready) { Show(); }
  for (;;)
  {
    UpdateImuAndTurn();
#if TASK1_ROUTE_YOLO
    Task1Board_PollRx();
#endif
    if (ArmButton_Update(KeyPressed(), HAL_GetTick()))
    {
      ArmChassisState state = ArmChassisSequence_GetStatus()->state;
      if (state == ARM_CHASSIS_WAIT_START)
      {
        if (boot_status == HAL_OK && imu_is_valid())
        {
          if (ArmChassisSequence_Start(run_steps, run_count))
          {
#if CHASSIS_TASK1_TEST_MODE
            if (!MapPath_ChainPositionSteps(TASK1_CHAIN_PREFIX_STEPS))
              ArmChassisSequence_Stop();
#endif
          }
          UpdateImuAndTurn();
        }
      }
      else if (state != ARM_CHASSIS_DONE && state != ARM_CHASSIS_FAULT && state != ARM_CHASSIS_STOPPED)
      { ArmChassisSequence_Stop(); }
    }
    ArmChassisSequence_Update(HAL_GetTick());
    RefreshStatusAndDisplay();
#if TASK1_ROUTE_YOLO || R41_ROUTE_ONLY
    if (watchdog_ready) (void)HAL_IWDG_Refresh(&watchdog);
#endif
    HAL_Delay(1U);
  }
}
