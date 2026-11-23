#include "arc_control.h"
#include "arc_config.h"
#include "drivebase.h"
#include "imu.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint32_t tick;
static DriveFeedback feedback;
static float yaw, rate, wheels[4];
static bool imu_ok, drive_ok, stopped;
static unsigned int stops;
uint32_t HAL_GetTick(void) { return tick; }
void drive_update(uint32_t now) { (void)now; }
bool imu_is_valid_at(uint32_t now) { (void)now; return imu_ok; }
float imu_get_yaw_deg(void) { return -yaw; }
float imu_get_gyro_z_dps(void) { return -rate; }
float angle_wrap_180(float a)
{ while (a >= 180.0f) a -= 360.0f; while (a < -180.0f) a += 360.0f; return a; }
bool drive_is_healthy(uint32_t now) { (void)now; return drive_ok; }
bool drive_read_feedback(DriveFeedback *fb) { *fb = feedback; return drive_ok; }
void drive_reset_segment_origin(void)
{ memset(feedback.distance_mm, 0, sizeof(feedback.distance_mm)); }
void drive_set_wheel_rpm(float a, float b, float c, float d)
{ wheels[0]=a; wheels[1]=b; wheels[2]=c; wheels[3]=d; stopped=false; }
void drive_stop(void) { memset(wheels, 0, sizeof(wheels)); stops++; stopped=true; }
bool drive_is_stopped(void) { return stopped; }
static ArcStatus State(void) { ArcStatus s; arc_get_status(&s); return s; }
static void Reset(void)
{
  unsigned int i;
  tick=0; yaw=rate=0; imu_ok=drive_ok=stopped=true; stops=0;
  memset(&feedback, 0, sizeof(feedback)); memset(wheels, 0, sizeof(wheels));
  for(i=0;i<4;i++) feedback.online[i]=true;
  arc_init();
}
static void Update(void)
{
  unsigned int i;
  tick+=20;
  for(i=0;i<4;i++) feedback.last_update_ms[i]=tick;
  arc_update(tick);
}
static void SetCenter(float center, float angle)
{
  feedback.distance_mm[0]=feedback.distance_mm[1]=center+250.0f*angle*0.0174532925f;
  feedback.distance_mm[2]=feedback.distance_mm[3]=center-250.0f*angle*0.0174532925f;
}
static void TestGeometryAndValidation(void)
{
  Reset();
  assert(!arc_start_right(NAN,425,250,45,90,tick));
  assert(!arc_start_right(90,250,250,45,90,tick));
  assert(!arc_start_right(90,425,250,0,90,tick));
  assert(arc_start_right(90,425,250,45,90,tick));
  assert(!arc_start_right(90,425,250,45,90,tick));
  assert(fabsf(State().target_center_mm-667.58844f)<0.01f);
  assert(fabsf(State().target_left_mm-1060.2875f)<0.01f);
  assert(fabsf(State().target_right_mm-274.88936f)<0.01f);
}
static void TestTwoProgressesAndDistanceLatch(void)
{
  unsigned int i;
  Reset(); assert(arc_start_right(90,425,250,45,90,tick));
  yaw=90; SetCenter(State().target_center_mm*0.5f,45); Update();
  assert(State().state==ARC_STATE_RUNNING); /* Angle alone cannot complete. */
  assert(wheels[0]>0 && wheels[2]>0);
  Reset(); assert(arc_start_right(90,425,250,45,90,tick));
  yaw=45; SetCenter(State().target_center_mm*0.5f,45); Update();
  {
    float normal=State().turn_rpm;
    yaw=40; Update(); assert(State().turn_rpm<normal); /* Angle lags length. */
    yaw=50; Update(); assert(State().turn_rpm>normal); /* Angle leads length. */
  }
  yaw=88; SetCenter(State().target_center_mm,88); Update();
  assert(State().state==ARC_STATE_ALIGNING && State().forward_rpm==0);
  Update(); assert(wheels[0]>0 && wheels[2]<0);
  yaw=90; rate=0; Update();
  for(i=0;i<25;i++) Update();
  assert(State().state==ARC_STATE_DONE && stopped);
  assert(State().forward_rpm==0 && State().turn_rpm==0);
  assert(fabsf(State().actual_center_mm-State().target_center_mm)<=ARC_CONFIG_DISTANCE_TOLERANCE_MM);
  for(i=0;i<20;i++) Update();
  assert(State().state==ARC_STATE_DONE && wheels[0]==0 && wheels[2]==0);
}
static void TestFailuresAndStopConfirmation(void)
{
  unsigned int kind,i;
  for(kind=0;kind<5;kind++)
  {
    Reset(); assert(arc_start_right(90,425,250,45,90,tick));
    if(kind==0) imu_ok=false;
    if(kind==1) feedback.online[2]=false;
    if(kind==2) SetCenter(State().target_center_mm+20,90);
    if(kind==3) tick=ARC_CONFIG_TASK_TIMEOUT_MS+1;
    if(kind==4) feedback.distance_mm[1]=NAN;
    Update(); assert(State().state==ARC_STATE_FAULT && stopped && stops>0);
    drive_ok=imu_ok=true;
    for(i=0;i<10;i++) Update();
    assert(State().state==ARC_STATE_FAULT);
  }
  Reset(); assert(arc_start_right(90,425,250,45,90,tick));
  yaw=90; SetCenter(State().target_center_mm,90); Update();
  stopped=false; for(i=0;i<20;i++) Update();
  assert(State().state!=ARC_STATE_DONE);
  stopped=true; for(i=0;i<25;i++) Update();
  assert(State().state==ARC_STATE_DONE);
}
static void TestHeadingBoundariesAndWrap(void)
{
  static const float errors[] = {0.19f,0.21f,3.0f,3.01f};
  unsigned int i,n;
  for(i=0;i<4;i++)
  {
    Reset(); assert(arc_start_right(90,425,250,45,90,tick));
    yaw=90+errors[i]; SetCenter(State().target_center_mm,90); Update(); Update();
    if(i==0)
    { for(n=0;n<25;n++)Update(); assert(State().state==ARC_STATE_DONE); }
    else if(i==3)assert(State().state==ARC_STATE_FAULT && State().fault==ARC_FAULT_HEADING);
    else assert(State().state==ARC_STATE_ALIGNING && wheels[0]<0 && wheels[2]>0);
  }
  Reset(); yaw=90; assert(arc_start_right(90,425,250,45,180,tick));
  SetCenter(State().target_center_mm,90); yaw=-179; Update(); Update();
  assert(State().target_heading_deg==180 && fabsf(State().heading_error_deg+1)<0.001f);
  assert(wheels[0]<0 && wheels[2]>0); /* +181 -> +180 is a small left correction. */
  yaw=179; Update(); assert(fabsf(State().heading_error_deg-1)<0.001f);
  assert(wheels[0]>0 && wheels[2]<0);
  yaw=-180; Update(); for(n=0;n<25;n++)Update(); assert(State().state==ARC_STATE_DONE);
  /* All four wheels are mandatory, including each rear wheel. */
  for(i=0;i<4;i++)
  {
    Reset(); assert(arc_start_right(90,425,250,45,90,tick));
    feedback.online[i]=false; Update(); assert(State().fault==ARC_FAULT_DRIVE);
  }
  Reset(); assert(arc_start_right(90,425,250,45,90,tick));
  yaw=90; SetCenter(State().target_center_mm,90); Update(); stopped=false;
  tick+=ARC_CONFIG_ALIGN_TIMEOUT_MS+1; Update();
  assert(State().state==ARC_STATE_FAULT && State().fault==ARC_FAULT_TIMEOUT);
}
static void TestStoppedOriginRefresh(void)
{
  Reset(); tick=100;
  assert(arc_start_right(90,425,250,45,90,tick));
  SetCenter(40,0); /* Previous position move was not yet sampled by all wheels. */
  Update(); assert(wheels[0]==0 && State().actual_center_mm==0);
  assert(feedback.distance_mm[0]==0); /* Fresh stopped baseline excludes 40 mm. */
  Update(); assert(wheels[0]>0 && State().actual_center_mm==0);
}
static void TestCoupledPlantWithYawSlipAndWrap(void)
{
  unsigned int scenario,i,w;
  for(scenario=0;scenario<3;scenario++)
  {
    float heading=(scenario==2)?179.0f:89.0f;
    float angle=(scenario==2)?90.0f:89.0f;
    Reset(); yaw=heading-angle;
    assert(arc_start_right(angle,425,250,45,heading,tick));
    for(i=0;i<3000;i++)
    {
      float dl=wheels[0]*251.32741f/60.0f*0.02f;
      float dr=wheels[2]*251.32741f/60.0f*0.02f;
      float scale=(scenario==0)?0.96f:1.04f;
      feedback.distance_mm[0]+=dl; feedback.distance_mm[1]+=dl;
      feedback.distance_mm[2]+=dr; feedback.distance_mm[3]+=dr;
      rate=(dl-dr)/500.0f*57.2957795f/0.02f*scale;
      yaw=angle_wrap_180(yaw+rate*0.02f);
      Update();
      if(State().state==ARC_STATE_RUNNING)
        for(w=0;w<4;w++) assert(wheels[w]>0 && wheels[w]<=45.001f);
      if(State().state==ARC_STATE_DONE || State().state==ARC_STATE_FAULT) break;
    }
    if(State().state!=ARC_STATE_DONE)
      printf("arc plant scenario %u failed: fault %u center %.3f error %.3f\n",scenario,
             State().fault,State().actual_center_mm,State().heading_error_deg);
    assert(State().state==ARC_STATE_DONE);
    assert(fabsf(State().actual_center_mm-State().target_center_mm)<=ARC_CONFIG_DISTANCE_TOLERANCE_MM);
    assert(fabsf(angle_wrap_180(heading-yaw))<=0.2f);
  }
}
int main(void)
{
  TestGeometryAndValidation(); TestTwoProgressesAndDistanceLatch();
  TestFailuresAndStopConfirmation(); TestCoupledPlantWithYawSlipAndWrap();
  TestHeadingBoundariesAndWrap();
  TestStoppedOriginRefresh();
  puts("arc geometry, joint completion, slip, wrap, faults and stop latch: PASS");
  return 0;
}
