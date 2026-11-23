#include "arm_motor_test.h"
#include <string.h>

static ArmMotorTestStatus test;
static uint32_t phase_tick, last_poll_tick;
static bool enable_attempted;

static int64_t ArmTest_Abs(int64_t value)
{
  return (value < 0) ? -value : value;
}

static void ArmTest_Fault(ArmMotorTestFault fault, HAL_StatusTypeDef hal_status)
{
  test.fault = fault;
  test.hal_status = hal_status;
  test.state = ARM_TEST_FAULT;
  if (enable_attempted)
  {
    test.stop_status = ZDT_Stop(ZDT_BUS_ARM, (uint8_t)test.axis, ZDT_SYNC_NOW);
  }
}

static bool ArmTest_ReadFeedback(void)
{
  HAL_StatusTypeDef result = ZDT_ReadPosition(
      ZDT_BUS_ARM, (uint8_t)test.axis, &test.latest_position, ARM_READ_TIMEOUT_MS);
  if (result != HAL_OK)
  {
    ArmTest_Fault(ARM_TEST_FAULT_COMM, result);
    return false;
  }
  result = ZDT_ReadStatusFlags(ZDT_BUS_ARM, (uint8_t)test.axis,
                               &test.motor_flags, ARM_READ_TIMEOUT_MS);
  if (result != HAL_OK)
  {
    ArmTest_Fault(ARM_TEST_FAULT_COMM, result);
    return false;
  }
  if (test.motor_flags & (ZDT_STATUS_STALL | ZDT_STATUS_STALL_PROTECT))
  {
    ArmTest_Fault(ARM_TEST_FAULT_STALL, HAL_ERROR);
    return false;
  }
  return true;
}

static void ArmTest_Move(zdt_dir_t direction, ArmMotorTestState next_state)
{
  HAL_StatusTypeDef result = ZDT_MovePositionEmm(
      ZDT_BUS_ARM, (uint8_t)test.axis, direction, ARM_TEST_SPEED_RPM,
      ARM_TEST_ACCEL_GRADE, ARM_TEST_PULSES, ZDT_MOVE_REL_NOW, ZDT_SYNC_NOW);
  if (result != HAL_OK)
  {
    ArmTest_Fault(ARM_TEST_FAULT_COMM, result);
    return;
  }
  test.state = next_state;
  phase_tick = last_poll_tick = HAL_GetTick();
}

void ArmMotorTest_Init(void)
{
  memset(&test, 0, sizeof(test));
  test.axis = ARM_AXIS_BASE;
  test.state = ARM_TEST_IDLE;
  enable_attempted = false;
}

bool ArmMotorTest_IsActive(void)
{
  return (test.state >= ARM_TEST_CHECKING) && (test.state <= ARM_TEST_BACK);
}

bool ArmMotorTest_Start(ArmMotorAxis axis)
{
  if (ArmMotorTest_IsActive() || (axis < ARM_AXIS_BASE) ||
      (axis > ARM_AXIS_SHOULDER))
  {
    return false;
  }
  ArmMotorTest_Init();
  test.axis = axis;
  test.state = ARM_TEST_CHECKING;
  return true;
}

const ArmMotorTestStatus *ArmMotorTest_GetStatus(void) { return &test; }

void ArmMotorTest_Update(uint32_t now_ms)
{
  HAL_StatusTypeDef result;
  int64_t displacement;
  const int64_t expected =
      ((int64_t)ARM_TEST_PULSES * 65536LL) / ZDT_EMM_PULSES_PER_REV;

  switch (test.state)
  {
    case ARM_TEST_CHECKING:
      if (!ArmTest_ReadFeedback()) { return; }
      test.start_position = test.latest_position;
      enable_attempted = true;
      result = ZDT_Enable(ZDT_BUS_ARM, (uint8_t)test.axis, true, ZDT_SYNC_NOW);
      if (result != HAL_OK)
      {
        ArmTest_Fault(ARM_TEST_FAULT_COMM, result);
        return;
      }
      phase_tick = HAL_GetTick();
      test.state = ARM_TEST_ENABLE_SETTLE;
      break;

    case ARM_TEST_ENABLE_SETTLE:
      if ((now_ms - phase_tick) < ARM_TEST_ENABLE_SETTLE_MS) { return; }
      if (!ArmTest_ReadFeedback()) { return; }
      if ((test.motor_flags & ZDT_STATUS_ENABLED) == 0U)
      {
        ArmTest_Fault(ARM_TEST_FAULT_NOT_ENABLED, HAL_ERROR);
        return;
      }
      /* Enabling must not have shifted the unknown initial pose. */
      if (ArmTest_Abs(test.latest_position - test.start_position) >
          ARM_TEST_POSITION_TOL_UNITS)
      {
        ArmTest_Fault(ARM_TEST_FAULT_POSITION, HAL_ERROR);
        return;
      }
      ArmTest_Move(ZDT_DIR_CW, ARM_TEST_OUT);
      break;

    case ARM_TEST_OUT:
    case ARM_TEST_BACK:
      if ((now_ms - phase_tick) >= ARM_TEST_TIMEOUT_MS)
      {
        ArmTest_Fault(ARM_TEST_FAULT_TIMEOUT, HAL_TIMEOUT);
        return;
      }
      /* Leave the bus quiet initially, matching the verified Emm test path. */
      if ((now_ms - phase_tick) < ARM_TEST_BUS_QUIET_MS ||
          (now_ms - last_poll_tick) < ARM_TEST_POLL_MS) { return; }
      if (!ArmTest_ReadFeedback()) { return; }
      if ((test.motor_flags & ZDT_STATUS_ENABLED) == 0U)
      {
        ArmTest_Fault(ARM_TEST_FAULT_NOT_ENABLED, HAL_ERROR);
        return;
      }
      last_poll_tick = HAL_GetTick();
      displacement = ArmTest_Abs(test.latest_position - test.start_position);
      if (displacement > expected + ARM_TEST_POSITION_TOL_UNITS)
      {
        ArmTest_Fault(ARM_TEST_FAULT_POSITION, HAL_ERROR);
        return;
      }
      if ((test.motor_flags & ZDT_STATUS_IN_POSITION) == 0U) { return; }
      if (test.state == ARM_TEST_OUT)
      {
        if (ArmTest_Abs(displacement - expected) > ARM_TEST_POSITION_TOL_UNITS)
        {
          ArmTest_Fault(ARM_TEST_FAULT_POSITION, HAL_ERROR);
          return;
        }
        phase_tick = HAL_GetTick();
        test.state = ARM_TEST_PAUSE;
      }
      else
      {
        if (displacement > ARM_TEST_POSITION_TOL_UNITS)
        {
          ArmTest_Fault(ARM_TEST_FAULT_POSITION, HAL_ERROR);
          return;
        }
        test.stop_status = ZDT_Stop(ZDT_BUS_ARM, (uint8_t)test.axis, ZDT_SYNC_NOW);
        if (test.stop_status != HAL_OK)
        {
          test.fault = ARM_TEST_FAULT_COMM;
          test.hal_status = test.stop_status;
          test.state = ARM_TEST_FAULT;
          return;
        }
        test.state = ARM_TEST_DONE;
      }
      break;

    case ARM_TEST_PAUSE:
      if ((now_ms - phase_tick) >= ARM_TEST_PAUSE_MS)
      {
        /* Recheck feedback before the return command, including position. */
        if (!ArmTest_ReadFeedback()) { return; }
        if ((test.motor_flags & ZDT_STATUS_ENABLED) == 0U)
        {
          ArmTest_Fault(ARM_TEST_FAULT_NOT_ENABLED, HAL_ERROR);
          return;
        }
        if (ArmTest_Abs(ArmTest_Abs(test.latest_position - test.start_position) -
                        expected) > ARM_TEST_POSITION_TOL_UNITS)
        {
          ArmTest_Fault(ARM_TEST_FAULT_POSITION, HAL_ERROR);
          return;
        }
        ArmTest_Move(ZDT_DIR_CCW, ARM_TEST_BACK);
      }
      break;

    default:
      break;
  }
}
