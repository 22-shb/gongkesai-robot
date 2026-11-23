#include "arm_chassis_sequence.h"
#include "chassis_motion.h"
#include "drivebase.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t tick;
static MapStatus route;
static chassis_motion_status_t chassis;
static unsigned map_starts, map_updates, wheel_stops;
static bool drive_ok, route_ok, dispatch, stop_auto;
static HAL_StatusTypeDef service_result, health_result;
static const MapStep steps[2] = {{MAP_FORWARD_POSITION,650,0,60},{MAP_STRAFE,580,0,60}};
uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { (void)ms; assert(!"No startup delay allowed"); }
bool drive_init(void) { assert(chassis.stop_confirmed); return drive_ok; }
void drive_update(uint32_t now) { assert(now==tick); }
bool MapPath_Start(const MapStep *s,uint16_t n,uint32_t now)
{
  assert(s==steps && n==2 && now==tick); map_starts++;
  if(route_ok) route.state=MAP_START_STEP;
  return route_ok;
}
/* No QR, arm, PauseAfter or Resume stubs: unexpected calls fail linking. */
void MapPath_Update(uint32_t now)
{
  assert(now==tick); map_updates++;
  if(dispatch && route.state==MAP_START_STEP)
  { route.state=MAP_MOVING; chassis.stop_confirmed=false; }
}
void MapPath_GetStatus(MapStatus *s) { *s=route; }
void MapPath_Abort(MapFault f) { (void)f; route.state=MAP_FAULT; }
void ChassisMotion_RequestStop(void)
{ wheel_stops++; chassis.stop_pending=true; chassis.stop_confirmed=false; }
HAL_StatusTypeDef ChassisMotion_Service(uint32_t now)
{
  assert(now==tick);
  if(stop_auto && chassis.stop_pending && service_result==HAL_OK)
  { chassis.stop_pending=false; chassis.stop_confirmed=true; }
  return service_result;
}
HAL_StatusTypeDef ChassisMotion_PollHealth(uint32_t now)
{ assert(now==tick); return health_result; }
void ChassisMotion_GetStatus(chassis_motion_status_t *s) { *s=chassis; }
static ArmChassisState State(void) { return ArmChassisSequence_GetStatus()->state; }
static void Reset(void)
{
  tick=map_starts=map_updates=wheel_stops=0;
  memset(&route,0,sizeof(route)); memset(&chassis,0,sizeof(chassis));
  drive_ok=route_ok=stop_auto=true; dispatch=false;
  service_result=health_result=HAL_OK; ArmChassisSequence_Init();
}
static bool Start(void) { return ArmChassisSequence_Start(steps,2); }
static void Step(uint32_t ms) { tick+=ms; ArmChassisSequence_Update(tick); }
static void Fault(void)
{
  unsigned old=map_starts+map_updates;
  assert(State()==ARM_CHASSIS_FAULT);
  Step(6000); assert(old==map_starts+map_updates); assert(!Start());
}
int main(void)
{
  uint32_t start_tick;
  unsigned old;
  Reset(); Step(10000); assert(State()==ARM_CHASSIS_WAIT_START && map_starts==0);
  start_tick=tick; assert(Start());
  assert(tick==start_tick && map_starts==1 && map_updates==0);
  assert(State()==ARM_CHASSIS_STARTING);
  dispatch=true; Step(1); assert(State()==ARM_CHASSIS_RUNNING);
  route.step_index=1; Step(1); assert(State()==ARM_CHASSIS_RUNNING && map_starts==1);
  route.state=MAP_DONE; chassis.stop_confirmed=true; Step(1);
  assert(State()==ARM_CHASSIS_DONE); old=map_updates;
  Step(6000); assert(map_updates==old && !Start());
  Reset(); tick=UINT32_MAX-2000; start_tick=tick;
  assert(Start()); assert(tick==start_tick);
  Reset(); service_result=HAL_TIMEOUT; assert(!Start()); assert(map_starts==0); Fault();
  Reset(); drive_ok=false; assert(!Start()); assert(map_starts==0); Fault();
  Reset(); route_ok=false; assert(!Start()); Fault();
  Reset(); stop_auto=false; assert(!Start()); assert(map_starts==0); Fault();
  Reset(); chassis.motion_pending=true; assert(!Start()); Fault();
  Reset(); assert(Start()); route.state=MAP_FAULT; Step(1); Fault();
  Reset(); assert(Start()); chassis.fault_latched=true; Step(1); Fault();
  Reset(); assert(Start()); ArmChassisSequence_Stop(); assert(State()==ARM_CHASSIS_STOPPED);
  old=wheel_stops; ArmChassisSequence_Stop(); assert(wheel_stops==old && !Start());
  Reset(); assert(!ArmChassisSequence_Start(NULL,2)); Fault();
  Reset(); assert(!ArmChassisSequence_Start(steps,0)); Fault();
  puts("PA0 direct map start without delay/QR, stop verification, faults/no-repeat/wrap PASS");
  return 0;
}
