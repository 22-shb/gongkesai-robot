#define main legacy_unused_main
#include "servo_pwm_smoke.c"
#undef main
int main(void)
{
  ResetMock();assert(ServoPWM_InitAtAngles(0U,0U)==HAL_OK);
  assert(starts==2U && updates==1U && active[0]==500U && active[1]==500U);
  assert(compares[0]==500U && compares[1]==500U);
  puts("PASS production servo driver: BOTH channels first active PWM500us =0deg; no135/90deg first frame");
  return 0;
}
