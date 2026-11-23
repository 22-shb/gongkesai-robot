/* Reuse the UART wire mock, while linking the real map, turn, chassis and
 * drivebase implementations. The ordinary ZDT suite still runs separately. */
#define main zdt_suite_reference_main
#define HAL_UART_Transmit WireMock_Transmit
#include "zdt_x42s_smoke.c"
#undef HAL_UART_Transmit
#undef main
#include "map_path.h"
#include "map_config.h"
#include "chassis_task1.h"
#include "turn_control.h"
#include "drivebase.h"
#include "imu.h"
#include "motion_control.h"
#include "bno085_uart.h"
#include "turn_config.h"
#include <math.h>
#include <stdlib.h>

static GPIO_PinState pa1_level;
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  assert(port == GPIOA && pin == GPIO_PIN_1);
  pa1_level = state;
}
static uint8_t position_frames[40][13];
static unsigned int position_frame_count;
static unsigned int speed_frame_count;
static uint8_t last_speed_frame[4][8];
static bool stop_seen, drivers_checked, arc_command_seen;
static bool inject_arc_overshoot, arc_overshoot_injected;
static bool fine_correction_seen;
static bool straight_drift_injected, straight_correction_seen;
static int16_t raw_yaw;
static float absolute_residual_deg;
static bool absolute_residual_injected;
static bool diagnostic_straight_route;
static const MapStep *simulation_steps = map_path_steps;
static unsigned int alignment_turn_commands, alignment_arc_commands;
static unsigned int inplace_commands;
#if TASK1_ROUTE_YOLO
static uint8_t feedback_to_drop, feedback_replies_to_drop;
#endif

HAL_StatusTypeDef BNO085_UART_Init(void) { return HAL_OK; }
bool BNO085_UART_Update(void) { return false; }
bool BNO085_UART_GetLatest(bno085_rvc_data_t *data)
{
  (void)data;
  return false;
}
bool BNO085_UART_GetLatestWithTick(bno085_rvc_data_t *data,
                                   uint32_t *sample_tick)
{
  (void)data;
  (void)sample_tick;
  return false;
}
void BNO085_UART_GetStatus(bno085_uart_status_t *status)
{
  (void)status;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, uint8_t *data,
                                    uint16_t len, uint32_t timeout_ms)
{
#if TASK1_ROUTE_YOLO
  if (len==3U && feedback_replies_to_drop!=0U && data[1]==feedback_to_drop)
  {
    HAL_StatusTypeDef result=WireMock_Transmit(huart,data,len,timeout_ms);
    --feedback_replies_to_drop;
    rx_index=rx_len;
    response_pending=false;
    return result;
  }
#endif
  if ((len == 8U) && (data[1] == 0xF6U))
  {
    assert(data[5] == 40U); /* Actual chassis speed frames use grade 40. */
    MapStatus ms;
    int wheel = Mock_WheelIndex(huart, data[0]);
    assert(wheel >= 0);
    MapPath_GetStatus(&ms);
    if (ms.state==MAP_TURNING && (data[3]!=0 || data[4]!=0)) {
      chassis_motion_status_t cs;
      ChassisMotion_GetStatus(&cs);
      /* Right turn: left wheels forward CW, right wheels backward CW
       * because their physical motors are mirrored. Check the dispatched
       * request: Turn output may already be zero while a frame is queued. */
      assert(cs.wheel_rpm[0] + cs.wheel_rpm[2] == 0.0f);
      assert(data[2]==(((wheel<2) ? cs.wheel_rpm[wheel]>0 : cs.wheel_rpm[wheel]<0)
                     ? ZDT_DIR_CW : ZDT_DIR_CCW));
      assert(!ms.arc_status_valid);
    }
    (void)memcpy(last_speed_frame[wheel], data, len);
    speed_frame_count++;
  }
  if ((len == 13U) && (data[1] == 0xFDU))
  {
    assert(data[5] == 40U); /* Position frames restore grade 40 too. */
    assert(position_frame_count < 40U);
    (void)memcpy(position_frames[position_frame_count++], data, len);
  }
  return WireMock_Transmit(huart, data, len, timeout_ms);
}

static MapStatus MapStateNow(void)
{
  MapStatus status;
  MapPath_GetStatus(&status);
  return status;
}

static void LoopIteration(void)
{
  turn_status_t ts;
  MapStatus ms;
  mock_tick += 20U;
  Turn_GetStatus(&ts);
  ms = MapStateNow();
  if ((ms.state == MAP_TURNING) && (ms.step_index == 8U) &&
      (ts.state == TURN_STATE_PREPARING) && !absolute_residual_injected &&
      (absolute_residual_deg != 0.0f))
  {
    raw_yaw += (int16_t)lroundf(absolute_residual_deg * 100.0f);
    absolute_residual_injected = true;
  }
  if ((ms.state == MAP_MOVING) &&
      ((simulation_steps[ms.step_index].type == MAP_FORWARD) ||
       (simulation_steps[ms.step_index].type == MAP_MOVE_XY_CLOSED_LOOP) ||
       (simulation_steps[ms.step_index].type == MAP_TASK1) ||
       diagnostic_straight_route))
  {
    chassis_motion_status_t cs;
    MotionStatus motion_status;
    unsigned int wheel;
    ChassisMotion_GetStatus(&cs);
    motion_get_status(&motion_status);
    for (wheel = 0U; wheel < 4U; wheel++)
    {
      /* 20 ms wheel travel, encoded as Emm 65536-unit/revolution feedback.
       * This literal protocol scale is independent of the production config. */
      int64_t delta = (int64_t)lroundf(cs.wheel_rpm[wheel] * (65536.0f / 3000.0f));
      position_reply_units[wheel] += (wheel < 2U) ? delta : -delta;
    }
    if (!straight_drift_injected && (ms.step_index == 10U) &&
        (motion_status.actual_distance_mm > 200.0f))
    {
      raw_yaw -= 800; /* Inject an eight-degree left heading disturbance. */
      straight_drift_injected = true;
    }
    if (straight_drift_injected && (ms.step_index == 10U) &&
        (cs.wheel_rpm[0] > (cs.wheel_rpm[2] + 0.5f)))
    {
      straight_correction_seen = true;
    }
    raw_yaw -= (int16_t)lroundf(
        ((0.5f * (cs.wheel_rpm[2] + cs.wheel_rpm[3])) -
         (0.5f * (cs.wheel_rpm[0] + cs.wheel_rpm[1]))) * 2.0f);
  }
  if ((ms.state == MAP_ARCING) || (ms.state == MAP_ALIGNING))
  {
    chassis_motion_status_t cs;
    unsigned int wheel;
    ArcStatus arc; arc_get_status(&arc);
    ChassisMotion_GetStatus(&cs);
    for (wheel=0;wheel<4;wheel++)
    {
      int64_t delta=(int64_t)lroundf(cs.wheel_rpm[wheel]*65536.0f/3000.0f);
      position_reply_units[wheel]+=(wheel<2)?delta:-delta;
    }
    raw_yaw+=(int16_t)lroundf((cs.wheel_rpm[0]-cs.wheel_rpm[2])*251.32741f/3000.0f/500.0f*5729.57795f);
    if (arc.state==ARC_STATE_RUNNING && cs.wheel_rpm[0]>0 && cs.wheel_rpm[2]>0)
    { arc_command_seen=true; assert(cs.wheel_rpm[0]<=45.001f && cs.wheel_rpm[2]<=45.001f); }
    if (ms.state==MAP_ALIGNING && cs.wheel_rpm[0]*cs.wheel_rpm[2]<0)
    {
      alignment_turn_commands++; fine_correction_seen=true;
      assert(arc.forward_rpm==0 && fabsf(cs.wheel_rpm[0])<=5.0f);
    }
    if (inject_arc_overshoot && !arc_overshoot_injected && arc.state==ARC_STATE_ALIGNING)
    { raw_yaw+=200; arc_overshoot_injected=true; }
    if (!absolute_residual_injected && absolute_residual_deg!=0 && arc.state==ARC_STATE_ALIGNING)
    { raw_yaw+=(int16_t)lroundf(absolute_residual_deg*100); absolute_residual_injected=true; }
  }
  if (ts.state == TURN_STATE_TURNING)
  {
    int16_t yaw_step_cdeg=(ts.fine_correction || fabsf(ts.requested_angle_deg)<=3.0f)?10:100;
    if(ts.output_wheel_rpm>0)raw_yaw-=yaw_step_cdeg;
    if(ts.output_wheel_rpm<0)raw_yaw+=yaw_step_cdeg;
  }
  /* Match the sensor's signed +/-180-degree wrap while crossing the boundary. */
  if (raw_yaw >= 18000) raw_yaw -= 36000;
  if (raw_yaw < -18000) raw_yaw += 36000;
  MapPath_OnImuSample(mock_tick);
  imu_on_rvc_sample(raw_yaw,mock_tick);
  if(ts.state==TURN_STATE_PREPARING && !drivers_checked)
  { assert(ChassisMotion_EnableAndVerify()==HAL_OK); drivers_checked=true; }
  Turn_OnImuSample(raw_yaw,mock_tick); Turn_Update(mock_tick); Turn_GetStatus(&ts);
  if(ts.stop_requested)
  { if(!stop_seen){ChassisMotion_RequestStop();stop_seen=true;} }
  else if(ts.state==TURN_STATE_TURNING && ts.output_wheel_rpm!=0 && ms.state==MAP_TURNING)
  {
    chassis_motion_status_t cs;
    HAL_StatusTypeDef result=ChassisMotion_SubmitTurnRpm(ts.output_wheel_rpm);
    if(result!=HAL_OK) {
      Turn_OnMotionFault(mock_tick); ChassisMotion_RequestStop();
    }
    ChassisMotion_GetStatus(&cs);
    if (simulation_steps[ms.step_index].type == MAP_TURN_ABSOLUTE && result==HAL_OK) {
      inplace_commands++;
      assert(!ms.arc_status_valid && ms.arc_forward_rpm==0);
      assert(cs.wheel_rpm[0]==cs.wheel_rpm[1] && cs.wheel_rpm[2]==cs.wheel_rpm[3]);
      assert(cs.wheel_rpm[0]+cs.wheel_rpm[2]==0);
      if (fabsf(ts.requested_angle_deg)<=3.0f) {
        alignment_turn_commands++;
        assert(fabsf(cs.wheel_rpm[0])<=5);
      }
    }
    stop_seen=false;
  }
  else stop_seen=false;
  if(ChassisMotion_Service(mock_tick)!=HAL_OK) {
    Turn_OnMotionFault(mock_tick); ChassisMotion_RequestStop();
  }
  if(ts.state==TURN_STATE_IDLE || ts.state==TURN_STATE_DONE || ts.state==TURN_STATE_FAULT)drivers_checked=false;
  MapPath_Update(HAL_GetTick());
  if(MapStateNow().state==MAP_FAULT)(void)ChassisMotion_Service(HAL_GetTick());
}

static void ResetMapPrefix(uint16_t count)
{
  Mock_Reset();
  status_reply_flags = ZDT_STATUS_ENABLED | ZDT_STATUS_IN_POSITION;
  position_frame_count = 0U;
  speed_frame_count = 0U;
  (void)memset(last_speed_frame, 0, sizeof(last_speed_frame));
  diagnostic_straight_route = false;
  simulation_steps = map_path_steps;
  stop_seen = drivers_checked = arc_command_seen = false;
  arc_overshoot_injected = fine_correction_seen = false;
  straight_drift_injected = straight_correction_seen = false;
  inject_arc_overshoot = false;
  raw_yaw = 0;
  absolute_residual_deg = 0.0f;
  absolute_residual_injected = false;
  alignment_turn_commands = alignment_arc_commands = 0U;
  inplace_commands=0;
  assert(ZDT_Init() == HAL_OK);
  assert(imu_init());
  motion_init();
  Turn_Init();
  MapPath_Init();
  assert(drive_init());
  assert(MapPath_Start(map_path_steps, count, mock_tick));
}

static void ResetMap(void) { ResetMapPrefix(map_path_step_count); }

/* Keep feedback-controller diagnostics covered independently of the first
 * six position-controlled steps. Post-turn straights still use MAP_FORWARD. */
static void ResetDiagnosticStraight(void)
{
  static const MapStep straight[] = {{MAP_FORWARD, 650.0f, 0.0f, 60U}};
  ResetMapPrefix(1U);
  MapPath_Init();
  assert(MapPath_Start(straight, 1U, mock_tick));
  diagnostic_straight_route = true;
}

static void TestRealRoutePrefixesStop(void)
{
  static const uint16_t counts[] = {1U, 4U, 5U, 7U, 8U, 9U, 10U, 11U, 12U, 13U, 14U};
  unsigned int prefix, iteration;
  for (prefix = 0U; prefix < sizeof(counts) / sizeof(counts[0]); prefix++)
  {
    chassis_motion_status_t cs;
    unsigned int sent, speeds_sent;
    uint16_t count = counts[prefix];
    ResetMapPrefix(count);
    for (iteration = 0U; iteration < 5000U; iteration++)
    {
      LoopIteration();
      assert(MapStateNow().state != MAP_FAULT);
      if (MapStateNow().state == MAP_DONE) { break; }
    }
    if(MapStateNow().state!=MAP_DONE)printf("prefix %u failed M%u F%u arc A%u D%.2f/%.2f HE%.2f tick%u\n",count,MapStateNow().state,MapStateNow().fault,MapStateNow().arc.fault,MapStateNow().arc.actual_center_mm,MapStateNow().arc.target_center_mm,MapStateNow().heading_error_deg,mock_tick);
    assert(MapStateNow().state == MAP_DONE);
    assert(!MapStateNow().arc_status_valid && !arc_command_seen);
    if(count==10)assert(inplace_commands>0 && !arc_command_seen && !MapStateNow().arc_status_valid && position_frame_count==30);
    assert(MapStateNow().step_index == count);
    if (count <= 7U)
    {
      MotionStatus motion_status;
      motion_get_status(&motion_status);
      assert(motion_status.state == MOTION_STATE_IDLE);
      assert(speed_frame_count == 0U);
      assert(position_frame_count == ((count == 1U) ? 4U : ((count <= 5U) ? 14U : 22U)));
    }
    assert(MapStateNow().planned_heading_deg ==
           ((count >= 13U) ? 178.75f : ((count >= 9U) ? 89.5f : 0.0f)));
    ChassisMotion_GetStatus(&cs);
    assert(cs.stop_confirmed && !cs.stop_pending && !cs.motion_pending);
    assert(cs.wheel_rpm[0] == 0.0f && cs.wheel_rpm[1] == 0.0f);
    assert(cs.wheel_rpm[2] == 0.0f && cs.wheel_rpm[3] == 0.0f);
    sent = position_frame_count;
    speeds_sent = speed_frame_count;
    for (iteration = 0U; iteration < 20U; iteration++) { LoopIteration(); }
    assert(MapStateNow().state == MAP_DONE);
    assert(MapStateNow().step_index == count && position_frame_count == sent);
    assert(speed_frame_count == speeds_sent);
    ChassisMotion_GetStatus(&cs);
    assert(cs.stop_confirmed && !cs.stop_pending && !cs.motion_pending);
    if (count == 7U)
    {
      turn_status_t ts;
      Turn_GetStatus(&ts);
      assert(!arc_command_seen && ts.state == TURN_STATE_IDLE);
    }
    printf("real map prefix %u: stopped at heading +%.0f, arc D=%.2f/T=%.2f, HE=%.2f\n",
           (unsigned int)count, (double)MapStateNow().planned_heading_deg,
           MapStateNow().arc.actual_center_mm, MapStateNow().arc.target_center_mm,
           MapStateNow().heading_error_deg);
  }
}

static void TestRealZeroCalibration(void)
{
  unsigned int side, i;
  for(side=0;side<2;side++) {
    bool injected=false, requested=false;
    ResetMapPrefix(5);
    for(i=0;i<5000;i++) {
      MapStatus ms=MapStateNow();
      if(!injected && ms.step_index==4 && ms.state==MAP_START_STEP) {
        raw_yaw=(side==0)?50:-50; injected=true;
      }
      LoopIteration(); ms=MapStateNow();
      assert(ms.state!=MAP_FAULT);
      if(ms.state==MAP_TURNING) {
        turn_status_t ts; Turn_GetStatus(&ts);
        assert(ms.planned_heading_deg==0);
        if(!requested) {
          assert(fabsf(ts.requested_angle_deg-((side==0)?0.5f:-0.5f))<0.001f);
          requested=true;
        }
      }
      if(ms.state==MAP_DONE) break;
    }
    assert(injected && requested && MapStateNow().state==MAP_DONE);
    assert(MapStateNow().step_index==5 && position_frame_count==14);
    assert(fabsf(MapStateNow().heading_error_deg)<=0.1f);
    assert(speed_frame_count>0 && !arc_command_seen);
  }
  puts("fourth move then absolute zero: +/-0.5 drift corrected without redefining zero: PASS");
}

static void TestMapWireFramesAndImuClosedLoopTurns(void)
{
  static const float displacements[9][4] =
  {
    {650.0f,650.0f,650.0f,650.0f},
    {-580.0f,580.0f,580.0f,-580.0f},
    {0.0f,282.842712f,282.842712f,0.0f},
    {840.0f,840.0f,840.0f,840.0f},
    {-845.0f,845.0f,845.0f,-845.0f},
    {920.0f,920.0f,920.0f,920.0f},
    {30.0f,-30.0f,-30.0f,30.0f},
    {-40.0f,40.0f,40.0f,-40.0f},
    {30.0f,-30.0f,-30.0f,30.0f}
  };
  static const uint16_t position_speeds[9] =
  {
    110U, 110U, 110U, 40U, 110U, 110U, 110U, 110U, 110U
  };
  unsigned int iteration, phase, wheel, frame = 0U;
  uint16_t turn_steps_seen = 0U;
  ResetMap();
  inject_arc_overshoot = true;
  for (iteration = 0U; iteration < 5000U; iteration++)
  {
    LoopIteration();
    MapStatus ms = MapStateNow();
    if (ms.state == MAP_TURNING)
    {
      turn_status_t ts;
      Turn_GetStatus(&ts);
      assert((ms.step_index == 4U) || (ms.step_index == 8U) || (ms.step_index == 12U));
      if (ms.step_index != 4U) assert(ts.state != TURN_STATE_IDLE);
      assert(!ms.arc_status_valid && ms.arc_forward_rpm == 0.0f);
      turn_steps_seen |= (uint16_t)(1U << ms.step_index);
    }
    assert(ms.state != MAP_FAULT);
    if (ms.state == MAP_DONE) { break; }
  }
  assert(MapStateNow().state == MAP_DONE);
  assert(turn_steps_seen == ((1U << 4U) | (1U << 8U) | (1U << 12U)) && inplace_commands>0);
  assert(!arc_command_seen && !arc_overshoot_injected);
  assert(straight_drift_injected && straight_correction_seen);
  assert(position_frame_count == 34U);
  for (phase = 0U; phase < 9U; phase++)
  {
    for (wheel = 0U; wheel < 4U; wheel++)
    {
      float mm = displacements[phase][wheel];
      uint8_t expected[13];
      /* Physical addresses on the rebuilt chassis, logical LF/LR/RF/RR order. */
      static const uint8_t motor_addresses[] = {2U, 1U, 3U, 4U};
      if (mm == 0.0f) { continue; }
      zdt_dir_t dir = (wheel < 2U) ? ZDT_DIR_CW : ZDT_DIR_CCW;
      if (mm < 0.0f) { dir = (dir == ZDT_DIR_CW) ? ZDT_DIR_CCW : ZDT_DIR_CW; }
      uint32_t pulses = (uint32_t)(fabsf(mm) / (3.14159265f * 80.0f) *
                                   3200.0f + 0.5f);
      assert(ZDT_BuildEmmPositionFrame(expected, motor_addresses[wheel], dir,
                                       position_speeds[phase], 40U, pulses,
                                       ZDT_MOVE_REL_NOW,
                                       ZDT_SYNC_CACHE) == 13U);
      assert(memcmp(position_frames[frame++], expected, 13U) == 0);
    }
  }
  assert(frame == 34U && abs(raw_yaw - 17875) <= 20);
  {
    turn_status_t ts;
    Turn_GetStatus(&ts);
    assert(ts.state == TURN_STATE_DONE);
    assert(!MapStateNow().arc_status_valid);
  }
  {
    MotionStatus motion_status;
    motion_get_status(&motion_status);
    assert(motion_status.state == MOTION_STATE_DONE);
    assert(fabsf(motion_status.yaw_error_deg) <=
           ROBOT_MOTION_HEADING_TOLERANCE_DEG);
  }
}

static void TestMapAbsoluteAlignmentAndFault(void)
{
  unsigned int test, iteration;
  for (test = 0U; test < 2U; test++)
  {
    chassis_motion_status_t cs;
    ResetMapPrefix(9U);
    absolute_residual_deg = (test == 0U) ? 2.0f : 4.0f;
    for (iteration = 0U; iteration < 5000U; iteration++)
    {
      LoopIteration();
      if ((MapStateNow().state == MAP_DONE) ||
          (MapStateNow().state == MAP_FAULT)) { break; }
    }
    assert(absolute_residual_injected);
    if (test == 0U)
    {
      assert(MapStateNow().state == MAP_DONE);
      assert(MapStateNow().planned_heading_deg == 89.5f);
      assert(fabsf(MapStateNow().heading_error_deg) <= TURN_CONFIG_ANGLE_TOLERANCE_DEG);
      assert(alignment_turn_commands > 0U && alignment_arc_commands == 0U);
    }
    else
    {
      assert(MapStateNow().state == MAP_FAULT);
      assert(MapStateNow().fault == MAP_FAULT_TURN);
      assert(MapStateNow().step_index == 8U);
      assert(alignment_turn_commands == 0U);
    }
    for (iteration = 0U; iteration < 20U; iteration++) { LoopIteration(); }
    ChassisMotion_GetStatus(&cs);
    assert(cs.stop_confirmed && !cs.stop_pending && !cs.motion_pending);
    assert(cs.wheel_rpm[0] == 0.0f && cs.wheel_rpm[2] == 0.0f);
    assert(alignment_arc_commands == 0U);
    assert(MapStateNow().state == ((test == 0U) ? MAP_DONE : MAP_FAULT));
  }
  puts("real absolute residual: +2 corrected in-place; +4 faults and stops: PASS");
}

static void TestMapStopsAfterRealStatusFailure(void)
{
  unsigned int i;
  unsigned int sent;
  chassis_motion_status_t cs;

  ResetMap();
  for (i = 0U; i < 20U && MapStateNow().state == MAP_START_STEP; i++) {
    LoopIteration();
    assert(MapStateNow().state != MAP_FAULT);
  }
  assert(MapStateNow().state == MAP_MOVING);

#if TASK1_ROUTE_YOLO
  feedback_to_drop=0x3AU;
  feedback_replies_to_drop=3U;
#else
  corrupt_next_response = true;
#endif
  for (i = 0U; i < 10U && MapStateNow().state != MAP_FAULT; i++) {
    LoopIteration();
  }
  assert(MapStateNow().state == MAP_FAULT);

  sent = position_frame_count;
  LoopIteration();
  ChassisMotion_GetStatus(&cs);
  assert(cs.last_command_was_stop && cs.stop_confirmed);
  assert(!cs.stop_pending && !cs.motion_pending);
  assert(!drive_is_healthy(mock_tick));
  assert(position_frame_count == sent);
#if TASK1_ROUTE_YOLO
  assert(feedback_replies_to_drop==0U);
#endif
}

#if TASK1_ROUTE_YOLO
static void TestMapRetriesMissingWheelReplies(void)
{
  unsigned int i;
  uint8_t command;
  chassis_motion_status_t chassis;
  ResetMapPrefix(3U);
  for (i=0U;i<500U && MapStateNow().step_index==0U;++i) LoopIteration();
  assert(MapStateNow().step_index==1U && MapStateNow().state==MAP_START_STEP);
  feedback_to_drop=0x3AU;
  feedback_replies_to_drop=1U;
  LoopIteration();
  assert(feedback_replies_to_drop==0U && MapStateNow().state==MAP_MOVING);
  for (command=0x36U;command<=0x3AU;command+=4U)
  {
    ResetDiagnosticStraight();
    for (i=0U;i<40U && MapStateNow().state==MAP_START_STEP;++i) LoopIteration();
    assert(MapStateNow().state==MAP_MOVING);
    feedback_to_drop=command;
    feedback_replies_to_drop=2U;
    for (i=0U;i<10U && feedback_replies_to_drop!=0U;++i) LoopIteration();
    assert(feedback_replies_to_drop==0U && MapStateNow().state==MAP_MOVING);
    assert(drive_is_healthy(mock_tick));
    ChassisMotion_GetStatus(&chassis);
    assert(!chassis.stop_pending && !chassis.fault_latched);
    for (i=0U;i<2000U && MapStateNow().state!=MAP_DONE;++i)
    { LoopIteration(); assert(MapStateNow().state!=MAP_FAULT); }
    assert(MapStateNow().state==MAP_DONE);
  }
  puts("R41 map: one missing reply at step change and two while moving recovered PASS");
}

static void TestMapStillStopsOnDriverStall(void)
{
  unsigned int i;
  chassis_motion_status_t chassis;
  ResetMap();
  for (i=0U;i<20U && MapStateNow().state==MAP_START_STEP;++i) LoopIteration();
  assert(MapStateNow().state==MAP_MOVING);
  status_reply_flags=ZDT_STATUS_ENABLED | ZDT_STATUS_STALL;
  LoopIteration();
  ChassisMotion_GetStatus(&chassis);
  assert(MapStateNow().state==MAP_FAULT && MapStateNow().fault==MAP_FAULT_MOTOR);
  assert(chassis.stop_confirmed && chassis.fault_detail==CHASSIS_DETAIL_DRIVER_FLAGS);
  assert((chassis.fault_flags & ZDT_STATUS_STALL)!=0U);
  puts("R41 moving map: a valid driver stall report still stops in the same update PASS");
}
#endif

static void TestTurnStopsOnRealFeedbackFailure(void)
{
  unsigned int i, speeds_sent;
  chassis_motion_status_t cs;
  ResetMapPrefix(9);
  for(i=0;i<5000;i++)
  {
    LoopIteration(); assert(MapStateNow().state!=MAP_FAULT);
    if(MapStateNow().state==MAP_TURNING && inplace_commands>5)break;
  }
  assert(i<5000);
#if TASK1_ROUTE_YOLO
  feedback_to_drop=0x3AU;
  feedback_replies_to_drop=1U;
  for(i=0;i<10 && feedback_replies_to_drop!=0U;i++)LoopIteration();
  assert(feedback_replies_to_drop==0U && MapStateNow().state==MAP_TURNING);
  feedback_replies_to_drop=2U;
#else
  corrupt_next_response=true;
#endif
  for(i=0;i<10 && MapStateNow().state!=MAP_FAULT;i++)LoopIteration();
  assert(MapStateNow().state==MAP_FAULT && MapStateNow().fault==MAP_FAULT_MOTOR);
  assert(!MapStateNow().arc_status_valid);
  for(i=0;i<20;i++)LoopIteration();
  ChassisMotion_GetStatus(&cs);
  assert(cs.stop_confirmed && !cs.motion_pending && cs.wheel_rpm[0]==0 && cs.wheel_rpm[2]==0);
  speeds_sent=speed_frame_count;
  for(i=0;i<20;i++)LoopIteration();
  assert(MapStateNow().step_index==8 && speed_frame_count==speeds_sent);
  puts("real in-place turn feedback corruption: fault latched, stopped, no next step: PASS");
}

static void TestStraightFaultDiagnosticSurvivesStop(void)
{
  unsigned int i, wheel;
  MotionStatus stopped;
  ResetDiagnosticStraight();
  for (i = 0U; i < 20U && MapStateNow().state == MAP_START_STEP; i++) {
    LoopIteration();
  }
  assert(MapStateNow().state == MAP_MOVING);
  /* A feedback jump while barely moving reaches the real overshoot path. */
  for (wheel = 0U; wheel < 4U; wheel++) {
    int64_t units = (int64_t)lroundf(700.0f / (80.0f * 3.14159265f) * 65536.0f);
    position_reply_units[wheel] += (wheel < 2U) ? units : -units;
  }
  for (i = 0U; i < 20U && MapStateNow().state != MAP_FAULT; i++) {
    LoopIteration();
  }
  assert(MapStateNow().state == MAP_FAULT && MapStateNow().fault == MAP_FAULT_STRAIGHT);
  motion_get_status(&stopped);
  assert(stopped.result == MOTION_RESULT_IDLE); /* Stop behavior is preserved. */
  assert(MapStateNow().straight_fault_valid);
  assert(MapStateNow().straight_fault.result == MOTION_RESULT_OVERSHOOT);
  assert(MapStateNow().straight_fault.target_distance_mm == 650.0f);
  assert(MapStateNow().straight_fault.actual_distance_mm > 658.0f);
  {
    MotionStatus snapshot = MapStateNow().straight_fault;
    for (i = 0U; i < 20U; i++) { LoopIteration(); }
    assert(MapStateNow().state == MAP_FAULT && MapStateNow().step_index == 0U);
    assert(MapStateNow().straight_fault.result == snapshot.result);
    assert(MapStateNow().straight_fault.actual_distance_mm == snapshot.actual_distance_mm);
    assert(MapStateNow().straight_fault.elapsed_ms == snapshot.elapsed_ms);
  }
  puts("straight overshoot diagnostic survives stop and repeated updates: PASS");
}

static void TestStraightFinalErrorDiagnostic(void)
{
  unsigned int i, wheel;
  MotionStatus status;
  ResetDiagnosticStraight();
  for (i = 0U; i < 5000U; i++) {
    LoopIteration();
    assert(MapStateNow().state != MAP_FAULT);
    motion_get_status(&status);
    if (status.state == MOTION_STATE_SETTLING) { break; }
  }
  assert(status.state == MOTION_STATE_SETTLING);
  for (wheel = 0U; wheel < 4U; wheel++) {
    int64_t units = (int64_t)lroundf(40.0f / (80.0f * 3.14159265f) * 65536.0f);
    position_reply_units[wheel] += (wheel < 2U) ? units : -units;
  }
  for (i = 0U; i < 100U && MapStateNow().state != MAP_FAULT; i++) {
    LoopIteration();
  }
  assert(MapStateNow().fault == MAP_FAULT_STRAIGHT);
  assert(MapStateNow().straight_fault_valid);
  assert(MapStateNow().straight_fault.result == MOTION_RESULT_FINAL_ERROR);
  assert(MapStateNow().straight_fault.target_distance_mm == 650.0f);
  assert(MapStateNow().straight_fault.actual_distance_mm > 658.0f);
  puts("straight final-error diagnostic distinguishes R9 from overshoot R8: PASS");
}

static void TestRealEndpointResidualRecovery(void)
{
  unsigned int i;
  bool injected=false, corrected=false;
  MotionStatus status;
  ResetDiagnosticStraight();
  for(i=0;i<5000;i++) {
    motion_get_status(&status);
    if(!injected && status.state==MOTION_STATE_SETTLING) {
      raw_yaw+=28; injected=true;
    }
    LoopIteration(); motion_get_status(&status);
    assert(MapStateNow().state!=MAP_FAULT);
    if(status.state==MOTION_STATE_ALIGNING) {
      chassis_motion_status_t cs; ChassisMotion_GetStatus(&cs);
      assert(status.base_rpm==0 && cs.wheel_rpm[0]+cs.wheel_rpm[2]==0);
      assert(fabsf(cs.wheel_rpm[0])<=5);
      corrected=true;
    }
    if(MapStateNow().state==MAP_DONE) break;
  }
  assert(injected && corrected && MapStateNow().state==MAP_DONE);
  assert(status.target_distance_mm==650 && fabsf(status.yaw_error_deg)<=0.2f);
  assert(fabsf(status.actual_distance_mm-650)<=8);
  puts("real UART/IMU post-stop 0.28 degree recovery: zero forward, unchanged distance, DONE: PASS");
}

static void TestEmmShortTravelDoesNotComplete650mm(void)
{
  unsigned int i, wheel;
  ResetDiagnosticStraight();
  for (i = 0U; i < 20U && MapStateNow().state == MAP_START_STEP; i++) {
    LoopIteration();
  }
  assert(MapStateNow().state == MAP_MOVING);
  /* Vendor Emm 0x36 feedback: 65536 raw units per motor revolution.
   * The user's D=666 mm corresponds to about 36.6 mm of real wheel travel. */
  for (wheel = 0U; wheel < 4U; wheel++) {
    int64_t units = (int64_t)lroundf(36.6f / (80.0f * 3.14159265f) * 65536.0f);
    position_reply_units[wheel] += (wheel < 2U) ? units : -units;
  }
  for (i = 0U; i < 5U; i++) { LoopIteration(); }
  assert(MapStateNow().state == MAP_MOVING);
  {
    MotionStatus status;
    motion_get_status(&status);
    assert(status.actual_distance_mm > 30.0f && status.actual_distance_mm < 80.0f);
    assert(status.result == MOTION_RESULT_RUNNING);
  }
  puts("Emm raw feedback for 36.6 mm does not trip the 650 mm target: PASS");
}

static void TestEmmPositionConversion(void)
{
  unsigned int wheel;
  const float circumference = 80.0f * 3.14159265f;
  for (wheel = 0U; wheel < 4U; wheel++) {
    int64_t forward_units = (wheel < 2U) ? 65536 : -65536;
    assert(fabsf(drive_position_units_to_mm((DriveWheel)wheel, forward_units) -
                 circumference) < 0.001f);
    assert(fabsf(drive_position_units_to_mm((DriveWheel)wheel, forward_units * 2) -
                 circumference * 2.0f) < 0.001f);
    assert(fabsf(drive_position_units_to_mm((DriveWheel)wheel, -forward_units) +
                 circumference) < 0.001f);
    assert(drive_position_units_to_mm((DriveWheel)wheel, 0) == 0.0f);
  }
}

static void TestDriveLatchesRealDispatchFailure(void)
{
  unsigned int i;
  chassis_motion_status_t cs;
  Mock_Reset();
  assert(ZDT_Init() == HAL_OK);
  assert(drive_init());
  for (i = 0U; i < 4U; i++) { mock_tick += 30U; drive_update(mock_tick); }
  assert(drive_is_healthy(mock_tick));
  drive_set_wheel_rpm(10.0f, 10.0f, 10.0f, 10.0f);
  fail_transmit_number = tx_count + 2U;
  mock_tick += 50U;
  drive_update(mock_tick);
  assert(!drive_is_healthy(mock_tick));
  drive_set_wheel_rpm(15.0f, 15.0f, 15.0f, 15.0f);
  ChassisMotion_GetStatus(&cs);
  assert(cs.stop_pending && !cs.motion_pending && cs.fault_latched);
}

static void TestSmallDriftSurvivesWireQuantization(void)
{
  unsigned int direction, i;
  for (direction = 0U; direction < 2U; direction++)
  {
    bool effective_correction_seen = false;
    ResetDiagnosticStraight();
    LoopIteration(); /* Establish the zero-yaw origin before injecting drift. */
    for (i = 0U; i < 40U; i++)
    {
      raw_yaw = (direction == 0U) ? 30 : -30;
      LoopIteration();
      assert(MapStateNow().state != MAP_FAULT);
      if ((last_speed_frame[0][0] == 2U) && (last_speed_frame[2][0] == 3U))
      {
        effective_correction_seen |= (direction == 0U) ?
            (last_speed_frame[0][4] < last_speed_frame[2][4]) :
            (last_speed_frame[0][4] > last_speed_frame[2][4]);
      }
    }
    assert(last_speed_frame[0][0] == 2U && last_speed_frame[2][0] == 3U);
    assert(effective_correction_seen);
  }
  puts("0.3 degree drift changes actual integer-RPM UART commands in both directions: PASS");
}

static void TestRealStraightRejectsDriftedStartingHeading(void)
{
  unsigned int target, i;
  for (target = 0U; target < 2U; target++)
  {
    uint16_t step = (target == 0U) ? 10U : 13U;
    float heading = (target == 0U) ? -89.5f : -178.75f;
    MotionStatus status;
    ResetMapPrefix((uint16_t)(step + 1U));
    for (i = 0U; i < 5000U; i++)
    {
      LoopIteration();
      if(MapStateNow().state==MAP_FAULT)printf("start drift route failed M%u F%u arc A%u D%.2f/%.2f HE%.2f tick%u\n",MapStateNow().state,MapStateNow().fault,MapStateNow().arc.fault,MapStateNow().arc.actual_center_mm,MapStateNow().arc.target_center_mm,MapStateNow().heading_error_deg,mock_tick);
      assert(MapStateNow().state != MAP_FAULT);
      if ((MapStateNow().step_index == step) &&
          (MapStateNow().state == MAP_START_STEP)) { break; }
    }
    assert(i < 5000U);
    straight_drift_injected = true; /* Disable the separate 8-degree scenario. */
    /* Drift only after the arc has been accepted; the straight must reject
     * this measured +2-degree offset as a replacement theoretical target. */
    raw_yaw = (target == 0U) ? 9150 : 18075;
    LoopIteration();
    motion_get_status(&status);
    assert(status.state == MOTION_STATE_RUNNING);
    assert(fabsf(status.target_yaw_deg - heading) < 0.001f);
    assert(status.target_distance_mm == ((target == 0U) ? 2950.0f : 2550.0f));
    for (i = 0U; i < 100U; i++)
    {
      LoopIteration();
      assert(MapStateNow().state != MAP_FAULT);
      motion_get_status(&status);
      assert(status.target_yaw_deg == heading);
    }
    assert(fabsf(status.yaw_error_deg) < 0.2f);
  }
  puts("post-turn +2 degree starting drift returns to fixed map +89.5/+178.75 while moving: PASS");
}

static void TestRealCheckpointResume(void)
{
  unsigned int i, frames;
  chassis_motion_status_t stopped;
  ResetMapPrefix(2);assert(MapPath_PauseAfter(1));
  for(i=0;i<1000;i++) {
    LoopIteration();assert(MapStateNow().state!=MAP_FAULT);
    if(MapStateNow().state==MAP_PAUSED)break;
  }
  assert(i<1000 && MapStateNow().step_index==1 && position_frame_count==4);
  ChassisMotion_GetStatus(&stopped);
  assert(stopped.stop_confirmed && !stopped.stop_pending && !stopped.motion_pending);
  frames=position_frame_count;
  for(i=0;i<250;i++)LoopIteration();
  assert(MapStateNow().state==MAP_PAUSED && position_frame_count==frames);
  assert(MapPath_Resume(mock_tick));
  for(i=0;i<1000;i++) {
    LoopIteration();assert(MapStateNow().state!=MAP_FAULT);
    if(MapStateNow().state==MAP_DONE)break;
  }
  assert(i<1000 && MapStateNow().step_index==2 && position_frame_count==8);
  ChassisMotion_GetStatus(&stopped);assert(stopped.stop_confirmed);
  puts("real UART map checkpoint: 650 mm stop, no motion while paused, next strafe once PASS");
}

/* Exercise the real selected route and controller, not a substitute route type.
 * Each early forward must react to yaw disturbances while distance is changing. */
static void TestRealEarlyStraightHeading(void)
{
  static const uint16_t indices[3] = {0U,3U,7U};
  static const float distances[3] = {650.0f,840.0f,920.0f};
  unsigned int segment, side, iteration;
  for (segment = 0U; segment < 3U; segment++)
  {
    for (side = 0U; side < 2U; side++)
    {
      uint16_t count;
      bool injected = false, corrected = false;
      MotionStatus status;
      const MapStep *route = Task1_GetTestRoute(&count);
      assert(count == TASK1_TEST_STEP_COUNT && route[indices[segment]].type == MAP_FORWARD);
      ResetMapPrefix(1U);
      MapPath_Init();
      simulation_steps = &route[indices[segment]];
      assert(MapPath_Start(simulation_steps,1U,mock_tick));
      for (iteration = 0U; iteration < 3000U; iteration++)
      {
        chassis_motion_status_t cs;
        LoopIteration();
        motion_get_status(&status);
        ChassisMotion_GetStatus(&cs);
        assert(MapStateNow().state != MAP_FAULT);
        assert(position_frame_count == 0U);
        if (status.state == MOTION_STATE_RUNNING)
        {
          assert(status.target_yaw_deg == 0.0f);
          assert(status.target_distance_mm == distances[segment]);
          if (!injected && status.actual_distance_mm > 100.0f)
          {
            raw_yaw += side == 0U ? 100 : -100;
            injected = true;
          }
          else if (injected &&
              ((side == 0U && cs.wheel_rpm[2] > cs.wheel_rpm[0]) ||
               (side == 1U && cs.wheel_rpm[2] < cs.wheel_rpm[0])))
            corrected = true;
        }
        if (MapStateNow().state == MAP_DONE) break;
      }
      assert(iteration < 3000U && injected && corrected && speed_frame_count > 0U);
      assert(status.state == MOTION_STATE_DONE);
      assert(fabsf(status.actual_distance_mm-distances[segment]) <= 8.0f);
      assert(abs(raw_yaw) <= 20);
      printf("early step %u: %.0fmm, %s yaw disturbance corrected while moving PASS\n",
          (unsigned)indices[segment]+1U,distances[segment],side==0U?"right":"left");
    }
  }
}

static void TestRealTask1Route(void)
{
  uint16_t count;
  unsigned int i, task_starts = 0, frames_at_task = 0;
  bool pulse_seen = false; uint32_t pulse_tick = 0U;
  bool zero_seen[2] = {false,false}; bool extra_zero_injected = false;
  bool task_seen = false;
  bool wait_seen[3] = {false,false,false}, continue_seen = false, extra_seen = false;
  bool right_seen = false, faster_turn_seen[2] = {false,false};
  bool final_seen = false, final_completed = false, last_seen = false;
  uint32_t wait_tick[3] = {0U,0U,0U};
  unsigned int frames_at_wait[3] = {0U,0U,0U};
  MotionStatus motion_status;
  chassis_motion_status_t stopped;
#if TASK3_ROUTE_YOLO
  const float final_distance = 805.0f; /* 930 mm minus 125 mm measured during Task 3. */
  bool task3_resumed = false;
#else
  const float final_distance = 930.0f;
#endif
  ResetMapPrefix(1);
  simulation_steps = Task1_GetTestRoute(&count);
  assert(simulation_steps != NULL && count == TASK1_TEST_STEP_COUNT);
  straight_drift_injected = true; /* Separate long-route disturbance test. */
  MapPath_Init();
  assert(MapPath_Start(simulation_steps, count, mock_tick));
  assert(MapPath_ChainPositionSteps(TASK1_CHAIN_PREFIX_STEPS));
#if TASK3_ROUTE_YOLO
  assert(MapPath_PauseAfter(TASK3_ROUTE_STEP_INDEX));
#endif
  for (i = 0; i < 5000; i++)
  {
    if (MapStateNow().step_index == 6 && MapStateNow().state == MAP_START_STEP && !extra_zero_injected)
    { raw_yaw = 50; extra_zero_injected = true; }
    LoopIteration();
    if (MapStateNow().state == MAP_TURNING &&
        (MapStateNow().step_index == 4 || MapStateNow().step_index == 6))
    {
      unsigned int zero_index = MapStateNow().step_index == 4 ? 0U : 1U;
      turn_status_t zs;
      zero_seen[zero_index] = true;
      assert(MapStateNow().planned_heading_deg == 0);
      assert(position_frame_count == (zero_index == 0U ? 6U : 10U));
      Turn_GetStatus(&zs); assert(fabsf(zs.output_wheel_rpm) <= 5.0f);
    }
    if (MapStateNow().step_index == 5 && MapStateNow().state == MAP_MOVING)
      assert(zero_seen[0] && !zero_seen[1] && !extra_zero_injected);
    if (MapStateNow().step_index == 7 && MapStateNow().state == MAP_MOVING)
      assert(zero_seen[0] && zero_seen[1] && extra_zero_injected);
    assert(MapStateNow().state != MAP_FAULT);
    if (MapStateNow().state == MAP_TURNING &&
        (MapStateNow().step_index == 9 || MapStateNow().step_index == TASK3_ROUTE_STEP_INDEX - 2U))
    {
      turn_status_t ts;
      unsigned int turn_index = MapStateNow().step_index == 9 ? 0U : 1U;
      Turn_GetStatus(&ts);
      assert(fabsf(ts.output_wheel_rpm) <= (turn_index == 0U ? 110.0f : 40.0f));
      if (fabsf(ts.output_wheel_rpm) > 30.0f)
        faster_turn_seen[turn_index] = true;
      if (turn_index == 1U && !right_seen)
      {
        static const uint8_t addresses[4] = {2,1,3,4};
        static const zdt_dir_t directions[4] = {ZDT_DIR_CW,ZDT_DIR_CCW,ZDT_DIR_CW,ZDT_DIR_CCW};
        unsigned int wheel;
        uint8_t expected[13];
        right_seen = true;
        for (wheel = 0; wheel < 4; wheel++)
        {
          assert(ZDT_BuildEmmPositionFrame(expected,addresses[wheel],directions[wheel],
                     110,40,382,ZDT_MOVE_REL_NOW,ZDT_SYNC_CACHE) == 13);
          assert(memcmp(position_frames[position_frame_count-4+wheel],expected,13) == 0);
        }
      }
    }
    motion_get_status(&motion_status);
    if (MapStateNow().step_index < 11 && MapStateNow().step_index != 0 &&
        MapStateNow().step_index != 3 && MapStateNow().step_index != 7)
    { assert(motion_status.state != MOTION_STATE_RUNNING); }
    if (MapStateNow().step_index == 11 && MapStateNow().state == MAP_MOVING)
    {
      if (!task_seen)
      {
        task_seen = true; task_starts++; frames_at_task = position_frame_count;
        assert(inplace_commands > 0 && abs(raw_yaw - 8950) <= 20);
        {
          unsigned int wheel;
          static const uint8_t addresses[4] = {2,1,3,4};
          static const zdt_dir_t directions[4] = {ZDT_DIR_CCW,ZDT_DIR_CW,ZDT_DIR_CCW,ZDT_DIR_CW};
          uint8_t expected[13];
          assert(frames_at_task >= 4);
          for (wheel = 0; wheel < 4; wheel++)
          {
            /* Left 50mm = 637 nearest Emm pulses with the existing 80mm wheel. */
            assert(ZDT_BuildEmmPositionFrame(expected,addresses[wheel],directions[wheel],
                       110,40,637,ZDT_MOVE_REL_NOW,ZDT_SYNC_CACHE) == 13);
            assert(memcmp(position_frames[frames_at_task-4+wheel],expected,13) == 0);
          }
        }
      }
      assert(motion_status.target_distance_mm == 660);
      assert(motion_status.target_yaw_deg == -89.5f);
      assert(MapStateNow().planned_heading_deg == 89.5f);
      assert(position_frame_count == frames_at_task);
    }
    if (pa1_level == GPIO_PIN_SET)
    {
      assert(MapStateNow().step_index == TASK2_ROUTE_STEP_INDEX && MapStateNow().state == MAP_WAITING);
      ChassisMotion_GetStatus(&stopped);
      assert(stopped.stop_confirmed && !stopped.stop_pending && !stopped.motion_pending);
      assert(stopped.wheel_rpm[0] == 0 && stopped.wheel_rpm[1] == 0 &&
             stopped.wheel_rpm[2] == 0 && stopped.wheel_rpm[3] == 0);
      if (!pulse_seen) { pulse_seen = true; pulse_tick = mock_tick; }
    }
    if (MapStateNow().step_index > TASK2_ROUTE_STEP_INDEX)
    { assert(pulse_seen && mock_tick - pulse_tick >= 1000U && pa1_level == GPIO_PIN_RESET); }
    if (MapStateNow().state == MAP_WAITING && MapStateNow().step_index != TASK2_ROUTE_STEP_INDEX)
    {
      unsigned int wait_index = MapStateNow().step_index == TASK1_TASK_STEP_INDEX + 1U ? 0U :
          (MapStateNow().step_index == TASK2_ROUTE_STEP_INDEX + 1U ? 1U : 2U);
      assert((TASK1_POST_WAIT_STEP_COUNT && wait_index == 0U) ||
             MapStateNow().step_index == TASK2_ROUTE_STEP_INDEX + 1U ||
             MapStateNow().step_index == TASK3_ROUTE_STEP_INDEX + 1U);
      ChassisMotion_GetStatus(&stopped);
      if (stopped.stop_confirmed && !stopped.stop_pending)
      {
        if (!wait_seen[wait_index])
        { wait_seen[wait_index] = true; wait_tick[wait_index] = mock_tick; frames_at_wait[wait_index] = position_frame_count; }
        assert(stopped.wheel_rpm[0] == 0 && stopped.wheel_rpm[1] == 0 &&
               stopped.wheel_rpm[2] == 0 && stopped.wheel_rpm[3] == 0);
        assert(position_frame_count == frames_at_wait[wait_index]);
      }
    }
    if (MapStateNow().step_index == TASK1_CONTINUE_STEP_INDEX && MapStateNow().state == MAP_MOVING)
    {
#if TASK1_POST_WAIT_STEP_COUNT
      assert(wait_seen[0] && mock_tick - wait_tick[0] >= TASK1_WAIT_MS);
#else
      assert(!wait_seen[0]);
#endif
      continue_seen = true;
      assert(motion_status.target_distance_mm == 1730 && motion_status.target_yaw_deg == -89.5f);
    }
    if (MapStateNow().step_index == TASK2_ROUTE_STEP_INDEX + 2U && MapStateNow().state == MAP_MOVING)
    {
      assert(wait_seen[1] && mock_tick - wait_tick[1] >= 1000U);
      extra_seen = true;
      assert(motion_status.target_distance_mm == 550 && motion_status.target_yaw_deg == -89.5f);
    }
#if TASK3_ROUTE_YOLO
    if (MapStateNow().step_index == TASK3_ROUTE_STEP_INDEX && MapStateNow().state == MAP_PAUSED)
    {
      assert(!task3_resumed);
      ChassisMotion_GetStatus(&stopped);
      assert(stopped.stop_confirmed && !stopped.stop_pending && !stopped.motion_pending);
      assert(!MapPath_ResumeTask3(930.0f,mock_tick));
      assert(MapStateNow().state == MAP_PAUSED);
      assert(MapPath_ResumeTask3(125.0f,mock_tick));
      task3_resumed = true;
    }
#endif
    if (MapStateNow().step_index == TASK3_ROUTE_STEP_INDEX && MapStateNow().state == MAP_MOVING)
    {
      if (!final_seen)
      {
        static const uint8_t addresses[4] = {2,1,3,4};
        static const zdt_dir_t directions[4] = {ZDT_DIR_CCW,ZDT_DIR_CW,ZDT_DIR_CCW,ZDT_DIR_CW};
        unsigned int wheel;
        uint8_t expected[13];
        final_seen = true;
        assert(abs(raw_yaw - 17875) <= 20);
        for (wheel = 0; wheel < 4; wheel++)
        {
          /* Left 30mm: nearest Emm pulse count = 382. */
          assert(ZDT_BuildEmmPositionFrame(expected,addresses[wheel],directions[wheel],
                     110,40,382,ZDT_MOVE_REL_NOW,ZDT_SYNC_CACHE) == 13);
          assert(memcmp(position_frames[position_frame_count-4+wheel],expected,13) == 0);
        }
      }
      assert(motion_status.target_distance_mm == final_distance && motion_status.target_yaw_deg == -178.75f);
    }
    if (MapStateNow().step_index == TASK3_ROUTE_STEP_INDEX + 1U && MapStateNow().state == MAP_START_STEP)
    {
      assert(motion_status.state == MOTION_STATE_DONE && motion_status.target_distance_mm == final_distance);
      assert(fabsf(motion_status.actual_distance_mm - final_distance) <= ROBOT_MOTION_DISTANCE_TOLERANCE_MM);
      final_completed = true;
    }
    if (MapStateNow().step_index == count - 1U && MapStateNow().state == MAP_MOVING)
    {
      assert(final_completed);
      assert(wait_seen[2] && mock_tick - wait_tick[2] >= 1000U);
      last_seen = true;
      assert(motion_status.target_distance_mm == 1610 && motion_status.target_yaw_deg == -178.75f);
    }
    if (MapStateNow().state == MAP_DONE) break;
  }
  assert(i < 5000 && task_starts == 1 && task_seen && wait_seen[1] && continue_seen && extra_seen);
  assert(zero_seen[0] && zero_seen[1] && extra_zero_injected);
  assert(right_seen && faster_turn_seen[0] && faster_turn_seen[1] && final_seen && final_completed && last_seen);
  assert(MapStateNow().step_index == count && MapStateNow().planned_heading_deg == 178.75f);
  assert(abs(raw_yaw - 17875) <= 20);
  motion_get_status(&motion_status);
  assert(motion_status.state == MOTION_STATE_DONE && motion_status.target_distance_mm == 1610);
  assert(fabsf(motion_status.actual_distance_mm - 1610) <= ROBOT_MOTION_DISTANCE_TOLERANCE_MM);
  ChassisMotion_GetStatus(&stopped);
  assert(stopped.stop_confirmed && !stopped.stop_pending && !stopped.motion_pending);
  assert(stopped.wheel_rpm[0] == 0 && stopped.wheel_rpm[1] == 0 &&
         stopped.wheel_rpm[2] == 0 && stopped.wheel_rpm[3] == 0);
  frames_at_task = position_frame_count;
  for (i = 0; i < 100; i++) LoopIteration();
  assert(MapStateNow().state == MAP_DONE && position_frame_count == frames_at_task);
#if TASK3_ROUTE_YOLO
  assert(task3_resumed);
  puts("real map: left30 stop, Task 3 pause, measured 125mm deducted, next 805mm then 1610mm PASS");
#else
  puts("real task1: PA1 stopped pulse1s, turn178.75/left30 wire frames/930 wait1s then1610 feedback, stop/no2550 PASS");
#endif
}

static void TestShortStrafeAfterTurnWithoutPositionFlag(void)
{
  MapStep steps[] = {
    {MAP_TURN_ABSOLUTE, PATH_ARC2_TARGET_HEADING_DEG, 0.0f, 50U},
    {MAP_STRAFE, TASK1_FINAL_LEFT_MM, 0.0f, PATH_SPEED_RPM},
    {MAP_FORWARD, TASK1_FINAL_FORWARD_MM, 0.0f, TASK1_SPEED_RPM}
  };
  for (unsigned int closed_loop = 0U; closed_loop <= 1U; ++closed_loop)
  {
    chassis_motion_status_t chassis;
    MotionStatus motion_status;
    ResetMapPrefix(1U);
    MapPath_Init();
    if (closed_loop)
      steps[1] = (MapStep){MAP_MOVE_XY_CLOSED_LOOP, 0.0f, TASK1_FINAL_LEFT_MM, PATH_SPEED_RPM};
    simulation_steps = steps;
    assert(MapPath_Start(steps, 3U, mock_tick));
    assert(MapPath_PauseAfter(2U));
    for (unsigned int i = 0U; i < 600U; ++i)
    {
      if (MapStateNow().step_index == 1U)
        status_reply_flags = ZDT_STATUS_ENABLED;
      LoopIteration();
      if (MapStateNow().state == MAP_FAULT || MapStateNow().state == MAP_PAUSED) break;
    }
    ChassisMotion_GetStatus(&chassis);
    assert(chassis.stop_confirmed && !chassis.stop_pending && !chassis.motion_pending);
    if (!closed_loop)
    {
      assert(MapStateNow().step_index == 1U && MapStateNow().state == MAP_FAULT);
      assert(MapStateNow().fault == MAP_FAULT_TIMEOUT && MapStateNow().last_status == HAL_TIMEOUT);
      assert(chassis.fault_detail == CHASSIS_DETAIL_WAIT_LIMIT && chassis.position_seen_mask == 0xFU);
      assert(position_frame_count == 4U);
    }
    else
    {
      assert(MapStateNow().step_index == 2U && MapStateNow().state == MAP_PAUSED);
      motion_get_status(&motion_status);
      assert(motion_status.state == MOTION_STATE_DONE && position_frame_count == 0U);
      assert(fabsf(motion_status.actual_distance_mm - TASK1_FINAL_LEFT_MM) <=
             ROBOT_MOTION_DISTANCE_TOLERANCE_MM);
      assert(motion_status.target_yaw_deg == -PATH_ARC2_TARGET_HEADING_DEG);
    }
  }
  puts("post-turn left30: missing position bit reproduces timeout, encoder move reaches pause PASS");
}

#if defined(ROUTE_VARIANTS_SMOKE)
#define main map_integration_reference_main
#endif
int main(void)
{
  TestRealEarlyStraightHeading();
  TestRealTask1Route();
  TestShortStrafeAfterTurnWithoutPositionFlag();
  TestRealCheckpointResume();
  TestRealZeroCalibration();
  TestRealEndpointResidualRecovery();
  TestSmallDriftSurvivesWireQuantization();
  TestRealStraightRejectsDriftedStartingHeading();
  TestRealRoutePrefixesStop();
  TestEmmShortTravelDoesNotComplete650mm();
  TestEmmPositionConversion();
  TestStraightFaultDiagnosticSurvivesStop();
  TestStraightFinalErrorDiagnostic();
  TestMapWireFramesAndImuClosedLoopTurns();
  TestMapAbsoluteAlignmentAndFault();
  TestMapStopsAfterRealStatusFailure();
#if TASK1_ROUTE_YOLO
  TestMapRetriesMissingWheelReplies();
  TestMapStillStopsOnDriverStall();
#endif
  TestTurnStopsOnRealFeedbackFailure();
  TestDriveLatchesRealDispatchFailure();
  puts("real map/turn/chassis/protocol integration tests: PASS");
  return 0;
}
