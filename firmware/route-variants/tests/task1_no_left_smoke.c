#define main map_reference_main
#include "map_path_smoke.c"
#undef main
#if TASK1_ROUTE_YOLO
static void TestYoloHandoff(const MapStep *route, uint16_t count, float travelled, float left)
{
  uint16_t i;
  Reset();
  test_active_steps=route;
  assert(MapPath_Start(route,count,tick));
  assert(MapPath_PauseAfter(2U));
  for(i=0U;i<TASK1_TASK_STEP_INDEX;++i)
  {
    wait_result=HAL_BUSY;
    if(i==4U || i==6U) fake_yaw_deg=0.5f;
    Update();
    if(route[i].type==MAP_MOVE_XY_CLOSED_LOOP)
    {
      motion.state=MOTION_STATE_DONE;
      Update();
    }
    else FinishCurrentStep();
    if(i==1U)
    {
      assert(Status().state==MAP_PAUSED && Status().step_index==2U);
      assert(MapPath_Resume(tick));
      assert(MapPath_PauseAfter(TASK1_TASK_STEP_INDEX));
    }
  }
  assert(Status().state==MAP_PAUSED && Status().step_index==TASK1_TASK_STEP_INDEX);
  assert(Status().planned_heading_deg==89.25f);
  Update();
  assert(command_count==TASK1_TASK_STEP_INDEX);
  chassis.stop_confirmed=false;
  assert(!MapPath_ResumeTask1(travelled,left,tick));
  chassis.stop_confirmed=true;
  assert(MapPath_ResumeTask1(travelled,left,tick));
#if TASK2_ROUTE_YOLO
  assert(MapPath_PauseAfter(TASK2_ROUTE_STEP_INDEX));
#endif
  Update();
  if(travelled<655.0f)
  {
    assert(commands[10].type==MAP_MOVE_XY_CLOSED_LOOP);
    assert(commands[10].value1==660.0f-travelled && commands[10].value2==-left);
    assert(last_straight_yaw_target==-89.25f);
    motion.state=MOTION_STATE_DONE;
    Update();
  }
  else assert(command_count==TASK1_TASK_STEP_INDEX);
  assert(Status().step_index==TASK1_CONTINUE_STEP_INDEX && Status().state==MAP_START_STEP);
  Update();
  assert(Status().state==MAP_MOVING);
  assert(commands[command_count-1U].type==MAP_FORWARD &&
         commands[command_count-1U].value1==1730.0f);
#if TASK2_ROUTE_YOLO
  motion.state=MOTION_STATE_DONE;
  Update();
  assert(Status().state==MAP_PAUSED && Status().step_index==TASK2_ROUTE_STEP_INDEX);
  Update();
  assert(!pa1_level);
  assert(MapPath_CompleteTask2(tick) && !MapPath_CompleteTask2(tick));
  assert(Status().step_index==TASK2_ROUTE_STEP_INDEX+1U && Status().planned_heading_deg==89.25f);
  Update();
  assert(Status().state==MAP_WAITING && !pa1_level);
  puts("Task2 route: paused after 1730mm, PA1 stays low until task, resumes once PASS");
#endif
}
#endif
int main(void)
{
  uint16_t count,i;
  const MapStep *route=Task1_GetTestRoute(&count);
  assert(TASK1_SKIP_POST_TURN_LEFT==1);
  assert(count==21U+TASK1_POST_WAIT_STEP_COUNT && TASK1_TASK_STEP_INDEX==10U);
  assert(route[9].type==MAP_TURN_ABSOLUTE);
  assert(route[10].type==MAP_TASK1 && route[10].value1==660.0f);
  assert(route[TASK1_CONTINUE_STEP_INDEX].type==MAP_FORWARD &&
         route[TASK1_CONTINUE_STEP_INDEX].value1==1730.0f);
  assert(route[TASK3_ROUTE_STEP_INDEX-2U].type==MAP_TURN_ABSOLUTE &&
         route[TASK3_ROUTE_STEP_INDEX-2U].value1==178.75f);
  assert(route[TASK3_ROUTE_STEP_INDEX].type==MAP_FORWARD && route[TASK3_ROUTE_STEP_INDEX].value1==930.0f);
  assert(route[count-1U].type==MAP_FORWARD && route[count-1U].value1==1610.0f);
#if defined(CHASSIS_ROUTE_R41) && CHASSIS_ROUTE_R41
  assert(route[TASK3_ROUTE_STEP_INDEX-1U].type==MAP_MOVE_XY_CLOSED_LOOP &&
         route[TASK3_ROUTE_STEP_INDEX-1U].value1==0.0f &&
         route[TASK3_ROUTE_STEP_INDEX-1U].value2==30.0f);
  assert(route[7].type==MAP_FORWARD && route[7].value1==970.0f);
  assert(route[9].value1==89.25f && route[TASK3_ROUTE_STEP_INDEX-2U].rpm==50U);
#else
  assert(route[TASK3_ROUTE_STEP_INDEX-1U].type==MAP_STRAFE &&
         route[TASK3_ROUTE_STEP_INDEX-1U].value1==30.0f);
  assert(route[9].value1==89.5f && route[TASK3_ROUTE_STEP_INDEX-2U].rpm==40U);
#endif
  Reset(); test_active_steps=route; assert(MapPath_Start(route,count,tick));
  for(i=0U;i<=10U;++i) {
    wait_result=HAL_BUSY;
    if(i==4U || i==6U) fake_yaw_deg=0.5f;
    Update();
    if(route[i].type==MAP_TASK1 || route[i].type==MAP_MOVE_XY_CLOSED_LOOP) {
      motion.state=MOTION_STATE_DONE; motion.result=MOTION_RESULT_DONE; Update();
    } else FinishCurrentStep();
  }
  assert(commands[10].type==MAP_FORWARD && commands[10].value1==660.0f);
  assert(Status().step_index==11U && command_count==11U);
  puts("Task1 no-left50: turn directly to forward660; all tail offsets and second turn preserved PASS");
#if TASK1_ROUTE_YOLO
  TestYoloHandoff(route,count,400.0f,-23.0f);
  TestYoloHandoff(route,count,657.0f,0.0f);
  puts("YOLO handoff: 260mm remainder/lane correction or endpoint, then 1730mm without a timed wait PASS");
#endif
  return 0;
}
