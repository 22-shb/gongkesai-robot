#define ROUTE_VARIANTS_SMOKE
#include "map_integration_smoke.c"
#undef main

int main(void)
{
  uint16_t count;
  unsigned int i;
  chassis_motion_status_t chassis;
  const MapStep *route=Task1_GetTestRoute(&count);
#if R41_BALL_ONLY
  bool resumed=false, remainder_seen=false;
#endif

  assert(route && count==18U && count==TASK1_ACTIVE_STEP_COUNT);
  assert(route[7].type==MAP_FORWARD && route[7].value1==970.0f);
  assert(route[9].type==MAP_TURN_ABSOLUTE && route[9].value1==89.25f);
  assert(route[14].type==MAP_TURN_ABSOLUTE && route[14].value1==178.75f);
  assert(route[15].type==MAP_MOVE_XY_CLOSED_LOOP && route[15].value2==30.0f);
  assert(route[16].type==MAP_FORWARD && route[16].value1==930.0f);
  assert(route[17].type==MAP_FORWARD && route[17].value1==1610.0f);
  for(i=0U;i<count;++i)
  {
    assert(route[i].type!=MAP_PA1_PULSE_MS && route[i].type!=MAP_WAIT_MS);
#if R41_ROUTE_ONLY
    assert(route[i].type!=MAP_TASK1);
#endif
  }

  ResetMapPrefix(1U);
  simulation_steps=route;
  straight_drift_injected=true;
  MapPath_Init();
  assert(MapPath_Start(route,count,mock_tick));
  assert(MapPath_ChainPositionSteps(TASK1_CHAIN_PREFIX_STEPS));
#if R41_BALL_ONLY
  assert(route[TASK1_TASK_STEP_INDEX].type==MAP_TASK1);
  assert(MapPath_PauseAfter(TASK1_TASK_STEP_INDEX));
#endif
  for(i=0U;i<6000U;++i)
  {
    MapStatus status;
    LoopIteration();
    status=MapStateNow();
    assert(status.state!=MAP_FAULT && pa1_level==GPIO_PIN_RESET);
#if R41_BALL_ONLY
    if(status.state==MAP_PAUSED)
    {
      assert(!resumed && status.step_index==TASK1_TASK_STEP_INDEX);
      assert(MapPath_ResumeTask1(125.0f,0.0f,mock_tick));
      resumed=true;
    }
    if(status.step_index==TASK1_TASK_STEP_INDEX && status.state==MAP_MOVING)
    {
      MotionStatus remainder;
      motion_get_status(&remainder);
      assert(resumed && remainder.target_distance_mm==535.0f);
      remainder_seen=true;
    }
#else
    assert(status.state!=MAP_PAUSED);
#endif
    if(status.state==MAP_DONE) break;
  }
  assert(i<6000U && MapStateNow().step_index==count);
  assert(MapStateNow().planned_heading_deg==178.75f);
  ChassisMotion_GetStatus(&chassis);
  assert(chassis.stop_confirmed && !chassis.stop_pending && !chassis.motion_pending);
#if R41_BALL_ONLY
  assert(resumed && remainder_seen);
  puts("R41_BallOnly: Task1 handoff, 125mm deducted, remaining route and final stop PASS");
#else
  puts("R41_MapOnly: all 18 steps, no task or PA1 output, final stop PASS");
#endif
  return 0;
}
