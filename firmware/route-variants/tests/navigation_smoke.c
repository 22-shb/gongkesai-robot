#include "bno085_uart.h"
#include "drivebase.h"
#include "imu.h"
#include "motion_control.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint32_t fake_tick;
static bool fake_drive_healthy = true;
static float fake_distance_mm;
static float last_wheel_rpm[4];
static bool fake_stop_confirmed = true;

uint32_t HAL_GetTick(void)
{
  return fake_tick;
}

void HAL_Delay(uint32_t delay_ms)
{
  fake_tick += delay_ms;
}

HAL_StatusTypeDef BNO085_UART_Init(void)
{
  return HAL_OK;
}

bool BNO085_UART_Update(void)
{
  return false;
}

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

bool drive_init(void)
{
  return true;
}

void drive_update(uint32_t now_ms)
{
  (void)now_ms;
}

bool drive_is_healthy(uint32_t now_ms)
{
  (void)now_ms;
  return fake_drive_healthy;
}

void drive_set_wheel_rpm(float fl, float rl, float fr, float rr)
{
  last_wheel_rpm[0] = fl;
  last_wheel_rpm[1] = rl;
  last_wheel_rpm[2] = fr;
  last_wheel_rpm[3] = rr;
}

void drive_stop(void)
{
  (void)memset(last_wheel_rpm, 0, sizeof(last_wheel_rpm));
}

void drive_emergency_stop(void)
{
  drive_stop();
}

bool drive_is_stopped(void)
{
  return fake_stop_confirmed && (last_wheel_rpm[0] == 0.0f);
}

bool drive_read_feedback(DriveFeedback *fb)
{
  (void)fb;
  return fake_drive_healthy;
}

void drive_reset_segment_origin(void)
{
  fake_distance_mm = 0.0f;
}

float drive_get_segment_distance_mm(void)
{
  return fake_distance_mm;
}

float drive_position_units_to_mm(DriveWheel wheel, int64_t units)
{
  (void)wheel;
  (void)units;
  return 0.0f;
}

static void FeedYaw(float vehicle_yaw_deg, uint32_t tick)
{
  int16_t raw_cdeg = (int16_t)(-vehicle_yaw_deg * 100.0f);

  fake_tick = tick;
  imu_on_rvc_sample(raw_cdeg, tick);
}

static void TestAnglesAndTimeout(void)
{
  assert(fabsf(angle_wrap_180(180.0f) + 180.0f) < 0.001f);
  assert(fabsf(shortest_angle_error(-179.0f, 179.0f) - 2.0f) < 0.001f);
  assert(fabsf(shortest_angle_error(179.0f, -179.0f) + 2.0f) < 0.001f);

  fake_tick = 0U;
  assert(imu_init());
  FeedYaw(30.0f, 100U);
  assert(fabsf(imu_get_yaw_deg()) < 0.001f);
  FeedYaw(40.0f, 120U);
  assert(fabsf(imu_get_yaw_deg() - 10.0f) < 0.001f);
  assert(imu_is_valid_at(370U));
  assert(!imu_is_valid_at(371U));
  imu_zero_yaw();
  assert(fabsf(imu_get_yaw_deg()) < 0.001f);
}

static void TestHeadingAndStraightCompletion(void)
{
  MotionStatus status;
  uint32_t tick;

  fake_tick = 0U;
  fake_drive_healthy = true;
  assert(imu_init());
  FeedYaw(0.0f, 0U);
  FeedYaw(0.0f, 20U);
  motion_init();
  heading_controller_reset();
  assert(heading_controller_update(10.0f, 0.0f, 0.0f, 0.02f) > 0.0f);
  assert(drive_straight_mm(500.0f, 0.0f, 30.0f) ==
         MOTION_RESULT_RUNNING);

  for (tick = 40U; tick <= 140U; tick += 20U)
  {
    fake_distance_mm = 500.0f;
    FeedYaw(0.0f, tick);
    motion_update(tick);
  }
  motion_get_status(&status);
  assert(status.state == MOTION_STATE_SETTLING);

  FeedYaw(0.0f, 340U);
  motion_update(340U);
  motion_get_status(&status);
  assert(status.state == MOTION_STATE_DONE);
  assert(status.result == MOTION_RESULT_DONE);
}

static void ResetNavigation(void)
{
  fake_tick = 0U;
  fake_drive_healthy = true;
  fake_stop_confirmed = true;
  drive_stop();
  assert(imu_init());
  FeedYaw(0.0f, 0U);
  FeedYaw(0.0f, 20U);
  motion_init();
}

static void TestOvershootStopsBothDirections(void)
{
  MotionStatus status;
  unsigned int i;
  for (i = 0U; i < 2U; i++)
  {
    float sign = (i == 0U) ? 1.0f : -1.0f;
    ResetNavigation();
    assert(drive_straight_mm(sign * 500.0f, 0.0f, 30.0f) ==
           MOTION_RESULT_RUNNING);
    fake_distance_mm = sign * 520.0f;
    FeedYaw(0.0f, 40U);
    motion_update(40U);
    motion_get_status(&status);
    assert(status.state == MOTION_STATE_FAULT);
    assert(last_wheel_rpm[0] == 0.0f && last_wheel_rpm[3] == 0.0f);
  }
}

static void TestZeroDistanceCannotEraseActiveMove(void)
{
  MotionStatus status;
  ResetNavigation();
  assert(drive_straight_mm(500.0f, 0.0f, 30.0f) == MOTION_RESULT_RUNNING);
  FeedYaw(0.0f, 40U);
  motion_update(40U);
  assert(last_wheel_rpm[0] > 0.0f);
  assert(drive_straight_mm(0.0f, 0.0f, 30.0f) == MOTION_RESULT_BUSY);
  motion_get_status(&status);
  assert(status.state == MOTION_STATE_RUNNING);
  motion_stop();
  last_wheel_rpm[0] = 12.0f;
  assert(drive_straight_mm(0.0f, 0.0f, 30.0f) == MOTION_RESULT_DONE);
  assert(last_wheel_rpm[0] == 0.0f);
  assert(drive_straight_mm(0.0f, NAN, 30.0f) == MOTION_RESULT_INVALID_ARGUMENT);
}

static void TestDirectTurnToleranceAndElapsedStability(void)
{
  MotionStatus status;
  uint32_t tick;
  unsigned int i;
  ResetNavigation();
  assert(turn_to_yaw(90.0f, 20.0f) == MOTION_RESULT_RUNNING);
  for (tick = 300U; tick <= 400U; tick += 20U)
  {
    FeedYaw(84.0f, tick);
    motion_update(tick);
  }
  motion_get_status(&status);
  assert(status.state == MOTION_STATE_RUNNING);

  ResetNavigation();
  assert(turn_to_yaw(0.0f, 20.0f) == MOTION_RESULT_RUNNING);
  FeedYaw(0.0f, 40U);
  for (i = 0U; i < 20U; i++)
  {
    motion_update(40U);
  }
  motion_get_status(&status);
  assert(status.state == MOTION_STATE_RUNNING);
}

static void TestSettlingRechecksErrorAndStop(void)
{
  MotionStatus status;
  uint32_t tick;
  ResetNavigation();
  assert(drive_straight_mm(500.0f, 0.0f, 30.0f) == MOTION_RESULT_RUNNING);
  for (tick = 40U; tick <= 140U; tick += 20U)
  {
    fake_distance_mm = 500.0f;
    FeedYaw(0.0f, tick);
    motion_update(tick);
  }
  motion_get_status(&status);
  assert(status.state == MOTION_STATE_SETTLING);
  fake_stop_confirmed = false;
  FeedYaw(0.0f, 360U);
  motion_update(360U);
  motion_get_status(&status);
  assert(status.state == MOTION_STATE_SETTLING);
  fake_stop_confirmed = true;
  fake_distance_mm = 530.0f;
  FeedYaw(0.0f, 380U);
  motion_update(380U);
  motion_get_status(&status);
  assert(status.state == MOTION_STATE_FAULT);
}

static void TestFaultStopsAndTurnDirection(void)
{
  MotionStatus status;

  fake_tick = 0U;
  fake_drive_healthy = true;
  assert(imu_init());
  FeedYaw(0.0f, 0U);
  FeedYaw(0.0f, 20U);
  motion_init();
  assert(turn_to_yaw(90.0f, 20.0f) == MOTION_RESULT_RUNNING);
  FeedYaw(0.0f, 40U);
  motion_update(40U);
  assert(last_wheel_rpm[0] < 0.0f);
  assert(last_wheel_rpm[2] > 0.0f);

  fake_drive_healthy = false;
  FeedYaw(0.0f, 60U);
  motion_update(60U);
  motion_get_status(&status);
  assert(status.state == MOTION_STATE_FAULT);
  assert(status.result == MOTION_RESULT_DRIVE_FAULT);
  assert(last_wheel_rpm[0] == 0.0f);
}

static void TestSmallHeadingErrorHasEffectiveCorrection(void)
{
  unsigned int sign;
  uint32_t tick;
  MotionStatus status;
  for (sign = 0U; sign < 2U; sign++)
  {
    float error_yaw = (sign == 0U) ? 0.3f : -0.3f;
    ResetNavigation();
    assert(drive_straight_mm(500.0f, 0.0f, 30.0f) == MOTION_RESULT_RUNNING);
    fake_distance_mm = 100.0f;
    for (tick = 40U; tick <= 1000U; tick += 20U)
    {
      FeedYaw(error_yaw, tick);
      motion_update(tick);
    }
    /* Check actual integer-RPM command resolution, not just float PID sign. */
    if (sign == 0U)
      assert(lroundf(last_wheel_rpm[0]) > lroundf(last_wheel_rpm[2]));
    else
      assert(lroundf(last_wheel_rpm[0]) < lroundf(last_wheel_rpm[2]));
    fake_distance_mm = 500.0f;
    for (; tick <= 1300U; tick += 20U)
    {
      FeedYaw(error_yaw, tick);
      motion_update(tick);
    }
    motion_get_status(&status);
    assert(status.state == MOTION_STATE_RUNNING);
    assert(status.base_rpm == 0.0f);
    assert(fabsf(status.correction_rpm) >= 1.0f);
  }
  puts("0.3 degree drift produces effective correction; distance holds during alignment: PASS");
}

static void TestEndpointResidualRecovery(void)
{
  uint32_t tick;
  MotionStatus status;
  ResetNavigation();
  assert(drive_straight_mm(500.0f,0.0f,30.0f)==MOTION_RESULT_RUNNING);
  for(tick=40;tick<=140;tick+=20) {
    fake_distance_mm=496.0f; FeedYaw(0,tick); motion_update(tick);
  }
  motion_get_status(&status); assert(status.state==MOTION_STATE_SETTLING);
  fake_stop_confirmed=false;
  for(;tick<=500;tick+=20) { FeedYaw(0.28f,tick); motion_update(tick); }
  motion_get_status(&status);
  assert(status.state==MOTION_STATE_SETTLING && last_wheel_rpm[0]==0);
  fake_stop_confirmed=true;
  for(;tick<=560;tick+=20) { FeedYaw(0.28f,tick); motion_update(tick); }
  motion_get_status(&status);
  assert(status.state!=MOTION_STATE_FAULT && status.base_rpm==0);
  assert(last_wheel_rpm[0]+last_wheel_rpm[2]==0);
  assert(fabsf(last_wheel_rpm[0])>=1 && fabsf(last_wheel_rpm[0])<=5);
  assert(last_wheel_rpm[0]>0 && last_wheel_rpm[2]<0);
  for(;tick<=1500;tick+=20) {
    FeedYaw(0,tick); motion_update(tick);
    assert(last_wheel_rpm[0]+last_wheel_rpm[2]==0);
  }
  motion_get_status(&status);
  assert(status.state==MOTION_STATE_DONE && status.target_distance_mm==500);
  assert(status.actual_distance_mm==496 && status.target_yaw_deg==0);
  puts("post-stop 0.28 degree drift: zero-forward fine recovery and stop gate: PASS");
}
static void TestEndpointRecoveryGuards(void)
{
  unsigned int fault;
  uint32_t tick;
  MotionStatus status;
  for(fault=0;fault<5;fault++) {
    ResetNavigation();
    assert(drive_straight_mm(500,0,30)==MOTION_RESULT_RUNNING);
    for(tick=40;tick<=140;tick+=20) {
      fake_distance_mm=500; FeedYaw(0,tick); motion_update(tick);
    }
    for(;tick<=540;tick+=20) { FeedYaw(0.28f,tick); motion_update(tick); }
    motion_get_status(&status); assert(status.state==MOTION_STATE_ALIGNING);
    if(fault==0) fake_distance_mm=509;
    if(fault==1) fake_drive_healthy=false;
    if(fault==2) { tick+=251; fake_tick=tick; }
    else if(fault==3) { tick+=30001; FeedYaw(0,tick); }
    else FeedYaw((fault==4)?3.01f:0.28f,tick);
    motion_update(tick); motion_get_status(&status);
    assert(status.state==MOTION_STATE_FAULT && last_wheel_rpm[0]==0);
    assert(status.result==((fault==1)?MOTION_RESULT_DRIVE_FAULT:
      ((fault==2)?MOTION_RESULT_IMU_FAULT:((fault==3)?MOTION_RESULT_TIMEOUT:MOTION_RESULT_FINAL_ERROR))));
  }
  ResetNavigation();
  assert(drive_straight_mm(500,0,30)==MOTION_RESULT_RUNNING);
  fake_distance_mm=500;
  for(tick=40;tick<5000;tick+=20) {
    motion_get_status(&status);
    FeedYaw((status.state==MOTION_STATE_SETTLING)?0.28f:0,tick);
    motion_update(tick); motion_get_status(&status);
    assert(last_wheel_rpm[0]+last_wheel_rpm[2]==0);
    if(status.state==MOTION_STATE_FAULT) break;
  }
  assert(status.state==MOTION_STATE_FAULT && status.result==MOTION_RESULT_FINAL_ERROR);
  puts("endpoint recovery: distance/IMU/drive/timeout/large error and retries exhausted: PASS");
}
static void TestStraightGradualRamp80(void)
{
  uint32_t tick;
  MotionStatus status;
  ResetNavigation();
  assert(drive_straight_mm(660.0f,0.0f,100.0f) == MOTION_RESULT_RUNNING);
  FeedYaw(0,40U); motion_update(40U); motion_get_status(&status);
  assert(fabsf(status.base_rpm - 1.6f) < 0.001f);
  FeedYaw(0,60U); motion_update(60U); motion_get_status(&status);
  assert(fabsf(status.base_rpm - 3.2f) < 0.001f);
  for (tick = 80U; tick <= 2000U; tick += 20U)
  {
    FeedYaw(0,tick); motion_update(tick); motion_get_status(&status);
    assert(status.state == MOTION_STATE_RUNNING && status.base_rpm <= 100.0f);
  }
  assert(status.base_rpm == 100.0f);
  puts("660mm straight: gradual 80RPM/s ramp, earlier distance-based braking PASS");
}

int main(void)
{
  TestStraightGradualRamp80();
  TestEndpointRecoveryGuards();
  TestEndpointResidualRecovery();
  TestSmallHeadingErrorHasEffectiveCorrection();
  TestAnglesAndTimeout();
  TestHeadingAndStraightCompletion();
  TestFaultStopsAndTurnDirection();
  TestOvershootStopsBothDirections();
  TestZeroDistanceCannotEraseActiveMove();
  TestDirectTurnToleranceAndElapsedStability();
  TestSettlingRechecksErrorAndStop();
  puts("navigation smoke tests: PASS");
  return 0;
}
