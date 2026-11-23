#define main legacy_unused_main
#include "arm_taught_move_smoke.c"
#undef main
#include "target_config.h"
int main(void)
{
  const int32_t pose[3]=TARGET_PREP_CDEG;const uint16_t rpm[3]=TARGET_PREP_RPM;unsigned i;
  Reset();direct_pose_test=coordinated_test=true;
  /* Already enabled motors may HOLD the manually asserted zero; never release. */
  enabled[0]=enabled[1]=enabled[2]=true;
  assert(ArmAction1_ConfirmZero());
  expected_pulses[0]=2311;expected_pulses[1]=-1360;expected_pulses[2]=3360;
  expected_rpm[0]=14;expected_rpm[1]=8;expected_rpm[2]=20;
  assert(ArmAction1_MoveToOffsetsCoordinatedCdeg(pose,rpm));
  assert(triggers==0 && moves==3 && coordinated_ids[0]==2 && coordinated_ids[1]==3 && coordinated_ids[2]==1);
  assert(ArmAction1_GetStatus()->state==ARM_ACTION_MOVING);
  FinishAndSettle();assert(ArmAction1_GetStatus()->state==ARM_ACTION_DONE && ArmAction1_VerifyHold());
  for(i=0;i<3;i++)assert(ArmAction1_GetStatus()->base[i]==origin[i] && enabled[i]);
  puts("PASS real UART4 preparation: original zero retained, +260/-153/+378 shaft degrees, coordinated14/8/20RPM, no broadcast/release, feedback settle");
  return 0;
}
