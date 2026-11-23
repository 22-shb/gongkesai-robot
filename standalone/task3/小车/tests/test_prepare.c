#define main legacy_unused_main
#include "arm_taught_move_smoke.c"
#undef main
#include "task3_config.h"
int main(void)
{
  const int32_t pose[3]=TASK3_VIEW_CDEG;const uint16_t rpm[3]=TASK3_VIEW_RPM;unsigned i;
  const int32_t recover[3]={26000L,TASK3_RECOVER_M2_CDEG,TASK3_RECOVER_M3_CDEG};
  const uint16_t recover_rpm[3]=TASK3_RECOVER_RPM;
  int64_t held_m1;
  Reset();direct_pose_test=coordinated_test=true;
  enabled[0]=enabled[1]=enabled[2]=true;
  assert(ArmAction1_ConfirmZero());
  expected_pulses[0]=2311;expected_pulses[1]=978;expected_pulses[2]=800;
  expected_rpm[0]=18;expected_rpm[1]=8;expected_rpm[2]=6;
  assert(ArmAction1_MoveToOffsetsCoordinatedCdeg(pose,rpm));
  assert(triggers==0 && moves==3 && coordinated_ids[0]==2 && coordinated_ids[1]==3 && coordinated_ids[2]==1);
  assert(ArmAction1_GetStatus()->state==ARM_ACTION_MOVING);
  FinishAndSettle();assert(ArmAction1_GetStatus()->state==ARM_ACTION_DONE && ArmAction1_VerifyHold());
  for(i=0;i<3;i++)assert(ArmAction1_GetStatus()->base[i]==origin[i] && enabled[i]);
  position[0]=ArmAction1_GetStatus()->target[0]+90LL;
  held_m1=position[0];
  expected_pulses[0]=0;expected_pulses[1]=-2132;expected_pulses[2]=2513;
  expected_rpm[0]=0;expected_rpm[1]=5;expected_rpm[2]=6;
  assert(ArmAction1_MoveToOffsetsCoordinatedCdeg(recover,recover_rpm));
  assert(moves==5 && coordinated_ids[3]==2 && coordinated_ids[4]==3);
  FinishAndSettle();
  assert(position[0]==held_m1 && ArmAction1_VerifyHold());
  puts("PASS recovery driver: M2 and M3 move, M1 holds its measured position");
  puts("PASS real preparation driver: +260/+110/+90 shaft degrees; original zero retained, 18/8/6 RPM, no release, feedback settle");
  return 0;
}
