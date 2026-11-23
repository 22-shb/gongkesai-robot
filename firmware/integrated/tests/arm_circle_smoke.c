#include "arm_circle_demo.h"
#include "arm_ik.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t tick, moves, triggers, enables, stop_mask, stops;
static int64_t position[3], cached[3], home[3], front[3];
static uint8_t flags[3], fail_move_id, silent_id;
static bool auto_finish, fail_stop;
uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { tick += ms; }
HAL_StatusTypeDef ZDT_ReadPosition(zdt_bus_t bus, uint8_t id, int64_t *out, uint32_t timeout)
{
  (void)timeout; assert(bus == ZDT_BUS_ARM && id >= 1U && id <= 3U);
  if (id == silent_id) return HAL_TIMEOUT;
  *out = position[id - 1U]; return HAL_OK;
}
HAL_StatusTypeDef ZDT_ReadStatusFlags(zdt_bus_t bus, uint8_t id, uint8_t *out, uint32_t timeout)
{
  (void)timeout; assert(bus == ZDT_BUS_ARM && id >= 1U && id <= 3U);
  if (id == silent_id) return HAL_TIMEOUT;
  *out = flags[id - 1U]; return HAL_OK;
}
HAL_StatusTypeDef ZDT_Enable(zdt_bus_t bus, uint8_t id, bool enable, zdt_sync_t sync)
{
  assert(bus == ZDT_BUS_ARM && sync == ZDT_SYNC_NOW);
  assert(enable); /* Demo never disables a loaded arm during execution. */
  flags[id - 1U] |= ZDT_STATUS_ENABLED; enables++; return HAL_OK;
}
HAL_StatusTypeDef ZDT_Stop(zdt_bus_t bus, uint8_t id, zdt_sync_t sync)
{
  assert(bus == ZDT_BUS_ARM && sync == ZDT_SYNC_NOW);
  stops++;
  stop_mask |= 1U << (id - 1U); cached[id - 1U] = 0;
  return fail_stop ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef ZDT_MovePositionEmm(zdt_bus_t bus, uint8_t id,
    zdt_dir_t dir, uint16_t rpm, uint8_t accel, uint32_t pulses,
    zdt_move_mode_t mode, zdt_sync_t sync)
{
  int64_t raw;
  assert(bus == ZDT_BUS_ARM && id >= 1U && id <= 3U);
  assert((flags[id - 1U] & ZDT_STATUS_ENABLED) != 0U);
  assert(pulses != 0U && rpm >= 1U && rpm <= 6U && (accel == 180U || accel == 0U));
  assert(mode == ZDT_MOVE_REL_NOW && sync == ZDT_SYNC_CACHE);
  assert(dir == ZDT_DIR_CW || dir == ZDT_DIR_CCW);
  moves++;
  raw = ((int64_t)pulses * 65536LL + ZDT_EMM_PULSES_PER_REV / 2U) /
      ZDT_EMM_PULSES_PER_REV;
  cached[id - 1U] = dir == ZDT_DIR_CCW ? -raw : raw;
  return id == fail_move_id ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef ZDT_TriggerSync(zdt_bus_t bus)
{
  unsigned i;
  assert(bus == ZDT_BUS_ARM); triggers++;
  for (i = 0; i < 3U; i++)
  {
    if (auto_finish) { position[i] += cached[i]; cached[i] = 0; }
    else flags[i] &= (uint8_t)~ZDT_STATUS_IN_POSITION;
  }
  return HAL_OK;
}
static void Reset(void)
{
  unsigned i;
  tick = moves = triggers = enables = stop_mask = stops = 0U;
  silent_id = fail_move_id = 0U; fail_stop = false; auto_finish = true;
  home[0] = -123456; home[1] = 345678; home[2] = -567890;
  front[0] = home[0] + 2048; /* Teaching permits nonzero yaw home-to-front. */
  front[1] = home[1] - 23456;
  front[2] = home[2] + 67152; /* More than one motor revolution. */
  memcpy(position, home, sizeof(position));
  memset(cached, 0, sizeof(cached));
  for (i = 0U; i < 3U; i++) flags[i] = ZDT_STATUS_IN_POSITION;
  ArmCircleDemo_Init();
}
static void Step(uint32_t ms)
{
  tick += ms; ArmCircleDemo_Update(tick);
}
static void Teach(void)
{
  Reset();
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_TEACH_HOME);
  ArmCircleDemo_Press();
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_TEACH_FRONT);
  memcpy(position, front, sizeof(position)); ArmCircleDemo_Press();
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_WAIT_START);
  assert(moves == 0U && triggers == 0U && enables == 0U);
  Step(1000U); /* Waiting to start is still released, with no hold/move query. */
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_WAIT_START);
  assert(moves == 0U && triggers == 0U && enables == 0U);
  /* Manual return differs from the first home capture by several motor
   * degrees on every axis. It must be accepted as the actual run baseline. */
  home[0] += 800; home[1] -= 1000; home[2] += 1200;
  memcpy(position, home, sizeof(position));
}
static void Begin(void)
{
  Teach(); ArmCircleDemo_Press();
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_COUNTDOWN);
  assert(moves == 0U && triggers == 0U && enables == 3U);
  Step(4999U); assert(moves == 0U && triggers == 0U);
  Step(1U);
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_RUNNING);
}
static void Geometry(void)
{
  int32_t motor[3], first[3], unchanged[3] = {111, 222, 333};
  float m[3], c[3], radius, gx, gy, gz;
  ArmIK_Config cfg;
  unsigned i, axis;
  assert(ArmIK_Init(&cfg, 0, 0, 0) == ARM_IK_OK);
  assert(ArmCirclePath_Get(0U, motor) && motor[0] == 0 && motor[1] == 0 && motor[2] == 0);
  assert(ArmCirclePath_Get(1U, motor) && motor[0] == 40500 && motor[1] == 0 && motor[2] == 0);
  assert(ArmCirclePath_Get(2U, motor) && motor[0] == -40500);
  assert(!ArmCirclePath_Get(ARM_CIRCLE_PATH_COUNT, unchanged));
  assert(unchanged[0] == 111 && unchanged[1] == 222 && unchanged[2] == 333);
  assert(!ArmCirclePath_Get(0, NULL));
  assert(ArmCirclePath_Get(4, first));
  for (i = 4U; i <= 4U + ARM_CIRCLE_SEGMENTS; i++)
  {
    assert(ArmCirclePath_Get(i, motor));
    for (axis = 0; axis < 3U; axis++) m[axis] = motor[axis] / 100.0f;
    assert(ArmIK_Forward(&cfg, m, c) == ARM_IK_OK);
    radius = hypotf(c[0], c[1]);
    gx = c[0] + 100.0f * c[0] / radius;
    gy = c[1] + 100.0f * c[1] / radius;
    gz = c[2] - 80.0f;
    assert(fabsf(gx - 220.0f) < 0.02f);
    assert(fabsf(hypotf(gy, gz - 40.0f) - ARM_CIRCLE_RADIUS_MM) < 0.02f);
  }
  assert(memcmp(first, motor, sizeof(first)) == 0);
  assert(ArmCirclePath_Get(ARM_CIRCLE_PATH_COUNT - 1U, motor));
  assert(motor[0] == 0 && motor[1] == 0 && motor[2] == 0);
}
static void BeginStream(void)
{
  unsigned n;
  Begin();
  for (n = 0; n < 500U && !ArmCircleMotion_StreamActive(); n++) Step(100U);
  assert(ArmCircleMotion_StreamActive());
  for (n = 0; n < 80U; n++) Step(100U);
  assert(ArmCircleMotion_StreamActive());
}
int main(void)
{
  unsigned i, iteration, last_index = 0U, visited = 1U;
  uint32_t before;
  uint32_t stream_stop_baseline = 0U, stream_packets = 0U;
  bool was_streaming = false;
  const ArmCircleStatus *demo;
  const ArmAction1Status *arm;
  Geometry(); Begin();
  for (iteration = 0; iteration < 2000U; iteration++)
  {
    if (ArmCircleMotion_StreamActive())
    {
      if (!was_streaming) { stream_stop_baseline = stops; was_streaming = true; }
      assert(stops == stream_stop_baseline);
      stream_packets++;
    }
    Step(100U); demo = ArmCircleDemo_GetStatus();
    assert(demo->state != ARM_CIRCLE_FAULT);
    if (demo->waypoint != last_index)
    {
      assert(demo->waypoint == last_index + 1U); visited++;
      arm = ArmAction1_GetStatus();
      if (demo->waypoint == 1U)
        assert(labs((long)(arm->target[0] - front[0] - 73728LL)) < 12);
      if (demo->waypoint == 2U)
        assert(labs((long)(arm->target[0] - front[0] + 73728LL)) < 12);
      last_index = demo->waypoint;
    }
    if (demo->state == ARM_CIRCLE_DONE) break;
  }
  assert(iteration < 2000U && visited == ARM_CIRCLE_PATH_COUNT);
  arm = ArmAction1_GetStatus();
  for (i = 0; i < 3U; i++)
  {
    assert(arm->base[i] == home[i]);
    assert(labs((long)(arm->target[i] - front[i])) <= 12);
    assert(labs((long)(position[i] - front[i])) <= 24);
  }
  assert(was_streaming && stream_packets >= 590U);
  before = moves; Step(1000U); assert(moves == before);
  /* DONE still verifies loaded-arm holding. */
  flags[2] &= (uint8_t)~ZDT_STATUS_ENABLED;
  Step(300U); assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_FAULT);
  assert(stop_mask == 7U);

  Teach(); fail_move_id = 3U; ArmCircleDemo_Press(); Step(5000U);
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_FAULT);
  assert(triggers == 0U && stop_mask == 7U);
  before = moves; ArmCircleDemo_Press(); Step(50000U); assert(moves == before);

  Teach(); ArmCircleDemo_Press(); ArmCircleDemo_Press();
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_STOPPED);
  Step(10000U); assert(moves == 0U && triggers == 0U && stop_mask == 7U);

  Teach(); auto_finish = false; ArmCircleDemo_Press(); Step(5000U);
  ArmCircleDemo_Press();
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_STOPPED);
  before = moves; ArmCircleDemo_Press(); Step(100000U); assert(moves == before);

  Teach(); auto_finish = false; ArmCircleDemo_Press(); Step(5000U); Step(45000U);
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_FAULT);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_TIMEOUT);

  Teach(); auto_finish = false; ArmCircleDemo_Press(); Step(5000U);
  position[1] += 1000; Step(100U);
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_FAULT);
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_POSITION);

  Reset(); silent_id = 2U; ArmCircleDemo_Press();
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_FAULT && moves == 0U && enables == 0U);
  Reset(); flags[0] |= ZDT_STATUS_ENABLED; ArmCircleDemo_Press();
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_FAULT && moves == 0U && enables == 0U);
  Begin(); fail_stop = true; ArmCircleDemo_Press();
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_FAULT);
  /* Stop is immediate even when the normal endpoint executor is bypassed. */
  BeginStream(); ArmCircleDemo_Press();
  assert(!ArmCircleMotion_StreamActive());
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_STOPPED);
  before = triggers; Step(10000U); assert(triggers == before);
  BeginStream(); Step(501U);
  assert(!ArmCircleMotion_StreamActive());
  assert(ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_TIMEOUT);
  BeginStream(); silent_id = 2U; Step(100U);
  assert(ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_FAULT);
  assert(!ArmCircleMotion_StreamActive());
  BeginStream(); fail_move_id = 2U;
  for (iteration = 0; iteration < 100U; iteration++)
  {
    before = triggers; Step(100U);
    if (ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_FAULT)
    { assert(triggers == before); break; }
  }
  assert(iteration < 100U && !ArmCircleMotion_StreamActive());
  BeginStream(); auto_finish = false;
  for (iteration = 0; iteration < 100U; iteration++)
  {
    Step(100U);
    if (ArmCircleDemo_GetStatus()->state == ARM_CIRCLE_FAULT) break;
  }
  assert(iteration < 100U && ArmAction1_GetStatus()->fault == ARM_ACTION_FAULT_POSITION);
  assert(!ArmCircleMotion_StreamActive());
  puts("PASS: 50mm planar circle, 102 waypoints, two-pose teaching, fixed baseline, cache failure, stop, timeout, feedback faults.");
  return 0;
}
