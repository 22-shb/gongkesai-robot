#define main navigation_reference_main
#define drive_read_feedback navigation_reference_feedback
#include "navigation_smoke.c"
#undef drive_read_feedback
#undef main
static DriveFeedback vector_feedback;
bool drive_read_feedback(DriveFeedback *fb) { *fb=vector_feedback; return fake_drive_healthy; }
int main(void)
{
  MotionStatus status;
  unsigned int i;
  float sign;
  for (sign=-1.0f;sign<=1.0f;sign+=2.0f)
  {
    fake_drive_healthy=true; fake_tick=0U; imu_init(); motion_init();
    memset(&vector_feedback,0,sizeof(vector_feedback));
    FeedYaw(0.0f,0U);
    assert(drive_vector_mm(141.421356f,sign*141.421356f,0.0f,120.0f)==MOTION_RESULT_RUNNING);
    FeedYaw(0.0f,20U); motion_update(fake_tick);
    assert(last_wheel_rpm[0]+last_wheel_rpm[1]>0.0f);
    for(i=0U;i<4U;i++) assert(fabsf(last_wheel_rpm[i])<=120.0f);
    FeedYaw(2.0f,40U); motion_update(fake_tick);
    motion_get_status(&status); assert(status.correction_rpm<0.0f);
    assert(fabsf((last_wheel_rpm[2]+last_wheel_rpm[3])-(last_wheel_rpm[0]+last_wheel_rpm[1]))>0.0f);
    vector_feedback.distance_mm[0]=141.421356f-sign*141.421356f;
    vector_feedback.distance_mm[1]=141.421356f+sign*141.421356f;
    vector_feedback.distance_mm[2]=vector_feedback.distance_mm[1];
    vector_feedback.distance_mm[3]=vector_feedback.distance_mm[0];
    for(i=0U;i<60U;i++) { FeedYaw(0.0f,60U+i*20U); motion_update(fake_tick); }
    motion_get_status(&status);
    assert(fabsf(status.actual_distance_mm-200.0f)<0.01f);
    assert(status.state==MOTION_STATE_DONE);
  }
  motion_init(); FeedYaw(0.0f,1300U);
  assert(drive_vector_mm(100.0f,100.0f,0.0f,120.0f)==MOTION_RESULT_RUNNING);
  fake_drive_healthy=false; motion_update(fake_tick);
  motion_get_status(&status); assert(status.state==MOTION_STATE_FAULT);
  for(i=0U;i<4U;i++) assert(last_wheel_rpm[i]==0.0f);
  puts("diagonal: left/right vector projection, yaw correction, endpoint stop and fault PASS");
  return 0;
}
