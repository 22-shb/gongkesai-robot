#define main map_reference_main
#include "map_path_smoke.c"
#undef main
int main(void)
{
  uint16_t count,i;
  const MapStep *route=Task1_GetTestRoute(&count);
  assert(count==23U);
  assert(route[1].type==MAP_STRAFE && route[1].value1==550.0f);
  assert(route[7].type==MAP_FORWARD && route[7].value1==970.0f);
  assert(route[2].type==MAP_MOVE_XY_CLOSED_LOOP && route[2].rpm==120U);
  assert(route[9].value1==89.25f && route[18].value1==178.75f && route[18].rpm==50U);
  assert(route[TASK3_ROUTE_STEP_INDEX-1U].type==MAP_MOVE_XY_CLOSED_LOOP);
  assert(route[TASK3_ROUTE_STEP_INDEX-1U].value1==0.0f);
  assert(route[TASK3_ROUTE_STEP_INDEX-1U].value2==TASK1_FINAL_LEFT_MM);
  assert(route[TASK3_ROUTE_STEP_INDEX-1U].rpm==110U);
  for(i=0U;i<count;i++)
  {
    if(route[i].type==MAP_FORWARD || route[i].type==MAP_TASK1)
      assert(route[i].rpm==(i==3U?50U:120U));
    if(route[i].type==MAP_STRAFE) assert(route[i].rpm==110U);
  }
  Reset(); test_active_steps=route; assert(MapPath_Start(route,count,tick));
  for(i=0U;i<12U;i++)
  {
    wait_result=HAL_BUSY; if(i==4U || i==6U) fake_yaw_deg=0.5f;
    Update();
    if(i==2U) { assert(commands[2].type==MAP_MOVE_XY_CLOSED_LOOP); assert(last_straight_yaw_target==0.0f); }
    if(route[i].type==MAP_MOVE_XY_CLOSED_LOOP || route[i].type==MAP_TASK1)
    { motion.state=MOTION_STATE_DONE; motion.result=MOTION_RESULT_DONE; Update(); }
    else FinishCurrentStep();
  }
  assert(last_straight_yaw_target==-89.25f);
  puts("R41 route: fixed headings, normal position strafes and final closed-loop left30 PASS");
  return 0;
}
