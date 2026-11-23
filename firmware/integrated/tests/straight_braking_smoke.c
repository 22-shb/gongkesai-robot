/* Exercise the real controller with finite motor acceleration, queued commands
 * and one wheel position sampled every 20 ms (four-wheel feedback sweep). */
#define main navigation_suite_reference_main
#include "navigation_smoke.c"
#undef main

static void TestLaggedStraight(float distance, float max_rpm,
                              unsigned int command_delay_ms, float motor_accel)
{
  float position = 0, actual_rpm = 0;
  float wheel_position[4] = {0,0,0,0};
  float commands[32] = {0};
  float published_rpm = 0;
  unsigned int index, tick, wheel = 0;
  unsigned int delay_ticks = command_delay_ms / 10U;
  MotionStatus status;
  ResetNavigation();
  assert(delay_ticks < 32U);
  assert(drive_straight_mm(distance,0,max_rpm) == MOTION_RESULT_RUNNING);
  for (tick = 30U; tick < 20000U; tick += 10U)
  {
    float applied, delta;
    /* Transport dispatches speed targets at most once every 30 ms. */
    if (tick % 30U == 0U)
      published_rpm = 0.25f * (last_wheel_rpm[0] + last_wheel_rpm[1] +
                                last_wheel_rpm[2] + last_wheel_rpm[3]);
    applied = delay_ticks == 0 ? published_rpm : commands[0];
    for (index = 0; index < delay_ticks; index++)
      commands[index] = index + 1U == delay_ticks ? published_rpm : commands[index+1U];
    /* Motor slew is a model assumption, not a measured motor guarantee. */
    delta = applied - actual_rpm;
    if (delta > motor_accel * 0.01f) delta = motor_accel * 0.01f;
    if (delta < -motor_accel * 0.01f) delta = -motor_accel * 0.01f;
    actual_rpm += delta;
    position += actual_rpm * (80.0f * 3.14159265f / 60.0f) * 0.01f;
    if (tick % 20U == 0U)
    {
      wheel_position[wheel] = position;
      wheel = (wheel + 1U) % 4U;
    }
    fake_distance_mm = 0.25f * (wheel_position[0] + wheel_position[1] +
                                wheel_position[2] + wheel_position[3]);
    fake_stop_confirmed = fabsf(actual_rpm) < 0.001f;
    FeedYaw(0,tick); motion_update(tick); motion_get_status(&status);
    if (status.state == MOTION_STATE_FAULT || status.state == MOTION_STATE_DONE)
      break;
  }
  printf("lagged %.0fmm/%.0fRPM delay%ums: R%u physical%.2f feedback%.2f at%ums\n",
      distance,max_rpm,command_delay_ms,(unsigned)status.result,position,
      status.actual_distance_mm,tick);
  fflush(stdout);
  assert(status.state == MOTION_STATE_DONE);
  assert(fabsf(position - distance) <= 8.0f);
}

/* Finite wheel slew, whole-RPM commands and 60ms transport delay. Measure yaw
 * recovery during a long straight, before any endpoint alignment can help. */
static unsigned int TestMovingHeadingResponse(float max_rpm, float disturbance)
{
  float actual[4] = {0}, queued[3][4] = {{0}}, angle = 0.0f;
  float distance = 0.0f, published[4] = {0};
  unsigned int tick, wheel, slot, stable_since = 0U, recovery_ms = 0U;
  MotionStatus status;
  ResetNavigation();
  assert(drive_straight_mm(9000.0f,0.0f,max_rpm) == MOTION_RESULT_RUNNING);
  for (tick = 40U; tick < 18000U; tick += 20U)
  {
    for (wheel = 0U; wheel < 4U; wheel++)
    {
      float delta = queued[0][wheel] - actual[wheel];
      if (delta > 1.6f) delta = 1.6f;
      if (delta < -1.6f) delta = -1.6f;
      actual[wheel] += delta;
      for (slot = 0U; slot < 2U; slot++)
        queued[slot][wheel] = queued[slot+1U][wheel];
      published[wheel] = roundf(last_wheel_rpm[wheel]);
      if (published[wheel] > 120.0f) published[wheel] = 120.0f;
      if (published[wheel] < -120.0f) published[wheel] = -120.0f;
      queued[2][wheel] = published[wheel];
    }
    /* 80mm wheels and 250mm rotation radius: 0.48 deg/s per RPM difference. */
    angle += 0.48f * (0.5f*(actual[2]+actual[3])-0.5f*(actual[0]+actual[1]))*0.02f;
    distance += 0.25f*(actual[0]+actual[1]+actual[2]+actual[3])*4.1887902f*0.02f;
    if (tick == 2000U) angle += disturbance;
    fake_distance_mm = distance;
    FeedYaw(angle,tick);
    motion_update(tick);
    motion_get_status(&status);
    assert(status.state == MOTION_STATE_RUNNING);
    if (tick >= 2000U)
    {
      assert(angle*disturbance >= -0.5f*fabsf(disturbance));
      if (fabsf(status.yaw_error_deg) <= 0.2f && fabsf(angle) <= 0.21f &&
          fabsf(status.gyro_z_dps) <= 1.0f)
      {
        if (stable_since == 0U) stable_since = tick;
        if (tick-stable_since >= 200U && recovery_ms == 0U)
          recovery_ms = tick-2000U;
      }
      else stable_since = 0U;
      /* Keep running 1s past acceptance to catch delayed overshoot/chatter. */
      if (recovery_ms != 0U && tick >= 2000U+recovery_ms+1000U)
      { assert(fabsf(angle) <= 0.3f); break; }
    }
  }
  assert(recovery_ms != 0U);
  printf("moving yaw %.0fRPM %+.0fdeg: recovered %ums final %.3fdeg\n",
      max_rpm,disturbance,recovery_ms,angle);
  return recovery_ms;
}

int main(void)
{
  assert(TestMovingHeadingResponse(40.0f,3.0f) <= 2500U);
  assert(TestMovingHeadingResponse(40.0f,-3.0f) <= 2500U);
  assert(TestMovingHeadingResponse(110.0f,3.0f) <= 2500U);
  assert(TestMovingHeadingResponse(110.0f,-3.0f) <= 2500U);
  static const float distances[] = {660,-660,550,930,1610,1730};
  unsigned int i, delay;
  for (i = 0; i < sizeof(distances)/sizeof(distances[0]); i++)
    for (delay = 30U; delay <= 90U; delay += 30U)
      TestLaggedStraight(distances[i],100,delay,120);
  TestLaggedStraight(650,110,90,80);
  TestLaggedStraight(840,40,90,80);
  TestLaggedStraight(920,110,90,80);
  TestLaggedStraight(660,50,90,120);
  TestLaggedStraight(660,100,90,80);
  TestLaggedStraight(-660,100,90,80);
  TestLaggedStraight(660,110,90,80);
  TestLaggedStraight(-660,110,90,80);
  puts("delayed straight braking: both directions, 30/60/90ms dispatch delay PASS");
  return 0;
}
