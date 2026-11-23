#define main arm_taught_reference_main
#include "arm_taught_move_smoke.c"
#undef main
#include "firmware/uart5_task8_test.h"
int main(void)
{
  const int32_t pose[3]={UART5_TASK8_GRAB_M1_CDEG,UART5_TASK8_GRAB_M2_CDEG,UART5_TASK8_GRAB_M3_CDEG};
  int64_t saved_base[3];
  uint32_t start_tick;
  Reset(); assert(ArmAction1_ConfirmZero());
  memcpy(saved_base,ArmAction1_GetStatus()->base,sizeof(saved_base));
  assert(ArmAction1_Execute()); assert(moves==3U && triggers==1U);
  FinishAndSettle();
  assert(!ArmAction1_SetActionOffsetsCdeg(pose)); /* Not at zero. */
  assert(ArmAction1_Retract());
  assert(!ArmAction1_SetActionOffsetsCdeg(pose)); /* Moving. */
  FinishAndSettle();
  assert(ArmAction1_GetStatus()->state==ARM_ACTION_DONE && !ArmAction1_GetStatus()->at_action1);
  assert(ArmAction1_SetActionOffsetsCdeg(pose)); /* DONE and holding original zero. */
  assert(memcmp(saved_base,ArmAction1_GetStatus()->base,sizeof(saved_base))==0);
  expected_pulses[0]=2311; expected_pulses[1]=-1360; expected_pulses[2]=3360;
  expected_move_count=3U; start_tick=tick;
  assert(ArmAction1_Execute());
  assert(tick-start_tick<1000U && ArmAction1_GetStatus()->countdown_seconds==0U);
  assert(moves==9U && triggers==3U && queued[0]>0 && queued[1]<0 && queued[2]>65536LL);
  FinishAndSettle();
  assert(ArmAction1_GetStatus()->state==ARM_ACTION_DONE && ArmAction1_GetStatus()->at_action1);
  assert(ArmAction1_Execute()); assert(moves==9U && triggers==3U);
  puts("UART4 old action -> return original zero -> new +260/-153/+378: old goal preserved, base unchanged, new +2311/-1360/+3360 pulses, no5s/no homing/noFlash PASS");
  return 0;
}
