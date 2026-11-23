#include "turn_control.h"
#include "turn_config.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void FeedStableYaw(int16_t yaw_cdeg, uint32_t tick)
{
  Turn_OnImuSample(yaw_cdeg, tick);
  Turn_OnImuSample(yaw_cdeg, tick + 20U);
  Turn_OnImuSample(yaw_cdeg, tick + 40U);
}

static turn_status_t Status(void)
{
  turn_status_t status;

  Turn_GetStatus(&status);
  return status;
}

static void Test_ParameterValidationAndZero(void)
{
  turn_status_t status;

  Turn_Init();
  assert(Turn_StartRelative(NAN, 30U) == HAL_ERROR);
  assert(Turn_StartRelative(181.0f, 30U) == HAL_ERROR);
  assert(Turn_StartRelative(-181.0f, 30U) == HAL_ERROR);
  assert(Turn_StartRelative(10.0f, 0U) == HAL_ERROR);
  assert(Turn_StartRelative(0.0f, 30U) == HAL_OK);
  status = Status();
  assert(status.state == TURN_STATE_DONE);
  assert(!status.stop_requested);
  assert(status.output_wheel_rpm == 0.0f);
}

static void Test_PositiveTurnAndBusy(void)
{
  turn_status_t status;

  Turn_Init();
  assert(Turn_StartRelative(90.0f, 30U) == HAL_OK);
  assert(Turn_StartRelative(-45.0f, 30U) == HAL_BUSY);
  FeedStableYaw(1000, 100U);
  Turn_Update(200U);
  status = Status();
  assert(status.state == TURN_STATE_TURNING);
  assert(status.output_wheel_rpm > 0.0f);
  assert(status.output_wheel_rpm <= 30.0f);
}

static void Test_WrapAndSpecified180Directions(void)
{
  turn_status_t status;

  Turn_Init();
  assert(Turn_StartRelative(30.0f, 30U) == HAL_OK);
  /* On this installation raw yaw decreases for a physical left turn. */
  FeedStableYaw(-17000, 100U);
  Turn_OnImuSample(16000, 180U);
  status = Status();
  assert(fabsf(status.turned_angle_deg - 30.0f) < 0.01f);
  assert(status.stop_requested);

  Turn_Init();
  assert(Turn_StartRelative(180.0f, 30U) == HAL_OK);
  FeedStableYaw(0, 100U);
  Turn_Update(200U);
  assert(Status().output_wheel_rpm > 0.0f);

  Turn_Init();
  assert(Turn_StartRelative(-180.0f, 30U) == HAL_OK);
  FeedStableYaw(0, 100U);
  Turn_Update(200U);
  assert(Status().output_wheel_rpm < 0.0f);
}

static void Test_OvershootStopsAndFinalErrorFaults(void)
{
  turn_status_t status;
  uint32_t tick;

  Turn_Init();
  assert(Turn_StartRelative(20.0f, 30U) == HAL_OK);
  FeedStableYaw(0, 100U);
  Turn_OnImuSample(-2500, 180U);
  status = Status();
  assert(status.state == TURN_STATE_STOPPING);
  assert(status.stop_requested);
  assert(status.output_wheel_rpm == 0.0f);
  for (tick = 400U; tick <= 800U; tick += 50U)
  {
    Turn_OnImuSample(-2500, tick);
  }
  Turn_Update(850U); /* Final-error check uses a fresh stationary sample. */
  status = Status();
  assert(status.state == TURN_STATE_FAULT);
  assert(status.fault == TURN_FAULT_FINAL_ERROR);
}

static void Test_TwoDegreeResidualRetriesFineCorrection(void)
{
  uint32_t tick;

  Turn_Init();
  assert(Turn_StartRelative(20.0f, 30U) == HAL_OK);
  FeedStableYaw(0, 100U);
  Turn_OnImuSample(-2200, 180U); /* Stop with a two-degree overshoot. */
  assert(Status().state == TURN_STATE_STOPPING);
  for (tick = 400U; tick <= 800U; tick += 50U)
  {
    Turn_OnImuSample(-2200, tick);
  }
  Turn_Update(850U);
  assert(Status().state == TURN_STATE_TURNING);
  assert(!Status().stop_requested);
  assert(Status().fine_correction);
  Turn_Update(900U);
  assert(Status().output_wheel_rpm < 0.0f);
  assert(Status().output_wheel_rpm >=
         -TURN_CONFIG_FINE_CORRECTION_MAX_RPM);

  /* A stationary sample must not immediately trip the original-direction
   * overshoot guard. The fine correction is intentionally in reverse. */
  Turn_OnImuSample(-2200, 920U);
  assert(Status().state == TURN_STATE_TURNING);
  Turn_OnImuSample(-1991, 940U);
  assert(Status().state == TURN_STATE_STOPPING);
  for (tick = 960U; tick <= 1300U; tick += 20U)
  {
    Turn_OnImuSample(-1991, tick);
  }
  Turn_Update(1300U);
  assert(Status().state == TURN_STATE_DONE);
  assert(Status().fault == TURN_FAULT_NONE);
}

static void Test_OneTenthDegreeStopTolerance(void)
{
  Turn_Init();
  assert(Turn_StartRelative(10.0f, 20U) == HAL_OK);
  FeedStableYaw(0, 100U);
  Turn_OnImuSample(-975, 180U); /* 9.75 degrees: 0.25 remains. */
  assert(Status().state == TURN_STATE_TURNING);
  assert(!Status().stop_requested);
  Turn_OnImuSample(-989, 200U); /* 9.89 degrees: 0.11 remains outside. */
  assert(Status().state == TURN_STATE_TURNING);
  Turn_OnImuSample(-991, 220U); /* 9.91 degrees: 0.09 remains inside. */
  assert(Status().state == TURN_STATE_STOPPING);
  assert(Status().stop_requested);
}

static void Test_DerivativeDampingReducesApproachCommand(void)
{
  float initial_output;

  Turn_Init();
  assert(Turn_StartRelative(10.0f, 20U) == HAL_OK);
  FeedStableYaw(0, 100U);
  Turn_Update(200U);
  initial_output = Status().output_wheel_rpm;
  assert(initial_output > 0.0f);

  /* Rapidly approach the target. D damping must reduce the command without
   * reversing direction while four degrees still remain. */
  Turn_OnImuSample(-600, 220U);
  Turn_Update(220U);
  assert(Status().state == TURN_STATE_TURNING);
  assert(Status().output_wheel_rpm >= 0.0f);
  assert(Status().output_wheel_rpm < initial_output);
}

static void Test_StoppingAlsoRequiresFreshImu(void)
{
  Turn_Init();
  assert(Turn_StartRelative(20.0f, 30U) == HAL_OK);
  FeedStableYaw(0, 100U);
  Turn_OnImuSample(-2500, 180U);
  assert(Status().state == TURN_STATE_STOPPING);
  Turn_Update(431U);
  assert(Status().state == TURN_STATE_FAULT);
  assert(Status().fault == TURN_FAULT_IMU_TIMEOUT);
}

static void Test_ImuTimeoutAndTickWrap(void)
{
  turn_status_t status;

  Turn_Init();
  assert(Turn_StartRelative(20.0f, 30U) == HAL_OK);
  FeedStableYaw(0, UINT32_MAX - 100U);
  Turn_Update(100U);
  status = Status();
  assert(status.state == TURN_STATE_TURNING);
  Turn_Update(500U);
  status = Status();
  assert(status.state == TURN_STATE_FAULT);
  assert(status.fault == TURN_FAULT_IMU_TIMEOUT);
  assert(status.stop_requested);
}

static void Test_StopRequestAndBadSample(void)
{
  turn_status_t status;

  Turn_Init();
  assert(Turn_StartRelative(20.0f, 30U) == HAL_OK);
  FeedStableYaw(0, 100U);
  Turn_OnImuSample(10000, 180U);
  status = Status();
  assert(status.state == TURN_STATE_FAULT);
  assert(status.fault == TURN_FAULT_IMU_JUMP);
  assert(status.stop_requested);

  Turn_Init();
  assert(Turn_StartRelative(20.0f, 30U) == HAL_OK);
  FeedStableYaw(0, 100U);
  Turn_Stop();
  status = Status();
  assert(status.state == TURN_STATE_STOPPING);
  assert(status.stop_requested);
}

static void Test_MotionFaultRequestsStop(void)
{
  turn_status_t status;

  Turn_Init();
  assert(Turn_StartRelative(20.0f, 30U) == HAL_OK);
  FeedStableYaw(0, 100U);
  Turn_OnMotionFault(200U);
  status = Status();
  assert(status.state == TURN_STATE_FAULT);
  assert(status.fault == TURN_FAULT_MOTOR_COMMUNICATION);
  assert(status.stop_requested);
}

static void Test_110RpmLimitAndFineApproach(void)
{
  uint32_t tick;
  turn_status_t status;
  Turn_Init();
  assert(Turn_StartRelative(90.0f, 111U) == HAL_ERROR);
  assert(Turn_StartRelative(90.0f, 110U) == HAL_OK);
  FeedStableYaw(0, 100U);
  for (tick = 160U; tick <= 1160U; tick += 20U)
  {
    Turn_OnImuSample(0, tick);
    Turn_Update(tick);
    status = Status();
    assert(status.state == TURN_STATE_TURNING);
    assert(status.output_wheel_rpm >= 0 && status.output_wheel_rpm <= 110.0f);
    if (tick == 160U) assert(fabsf(status.output_wheel_rpm - 2.4f) < 0.001f);
  }
  assert(status.output_wheel_rpm > 30.0f);
  Turn_Init();
  assert(Turn_StartRelative(2.0f, 100U) == HAL_OK);
  FeedStableYaw(0, 100U);
  for (tick = 160U; tick <= 360U; tick += 20U)
  {
    Turn_OnImuSample(0, tick);
    Turn_Update(tick);
    assert(fabsf(Status().output_wheel_rpm) <= 5.0f);
  }
  puts("turn 110RPM accepted, 111 rejected, old 30RPM cap removed, fine approach retained PASS");
}

int main(void)
{
  Test_110RpmLimitAndFineApproach();
  Test_ParameterValidationAndZero();
  Test_PositiveTurnAndBusy();
  Test_WrapAndSpecified180Directions();
  Test_OvershootStopsAndFinalErrorFaults();
  Test_TwoDegreeResidualRetriesFineCorrection();
  Test_OneTenthDegreeStopTolerance();
  Test_DerivativeDampingReducesApproachCommand();
  Test_ImuTimeoutAndTickWrap();
  Test_StoppingAlsoRequiresFreshImu();
  Test_StopRequestAndBadSample();
  Test_MotionFaultRequestsStop();
  puts("turn_control smoke tests: PASS");
  return 0;
}
