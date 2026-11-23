#include "task1_taught_path.h"
#include "task1_taught_fractions.h"
#include <stddef.h>
const int32_t TASK1_TAUGHT_VIEW[3]=TASK1_TAUGHT_VIEW_CDEG;
const uint16_t TASK1_TAUGHT_RPM_LIMITS[3]={20U,22U,20U};
static int32_t interpolate(int32_t from,int32_t to,uint16_t q)
{
  int64_t value=((int64_t)to-from)*q;
  value=value<0?-((-value+5000LL)/10000LL):(value+5000LL)/10000LL;
  return (int32_t)((int64_t)from+value);
}
bool Task1Taught_LowerPose(const int32_t goal[3],uint8_t step,int32_t pose[3])
{
  uint8_t i;
  if(goal==NULL || pose==NULL || step>=TASK1_TAUGHT_LOWER_STEPS) return false;
  pose[0]=goal[0]; /* Same M1 target: leave the base enabled and holding. */
  for(i=1U;i<3U;i++) {
    /* The recorded penultimate is only used to calculate the final height.
     * It is never dispatched as an intermediate motion/stop target. */
    int32_t penultimate=interpolate(TASK1_TAUGHT_VIEW[i],goal[i],lower_progress[2U][i-1U]);
    pose[i]=interpolate(penultimate,goal[i],5000U);
  }
  return true;
}
bool Task1Taught_LiftPose(const int32_t goal[3],uint8_t step,int32_t pose[3])
{
  uint8_t i;
  if(goal==NULL || pose==NULL || step>=TASK1_TAUGHT_LIFT_STEPS) return false;
  for(i=0U;i<3U;i++) pose[i]=TASK1_TAUGHT_VIEW[i];
  return true;
}
bool Task1Taught_BinPose(const int32_t goal[3],int32_t entry_yaw,uint8_t step,int32_t pose[3])
{
  uint8_t i;
  if(goal==NULL || pose==NULL || step>=TASK1_TAUGHT_BIN_STEPS) return false;
  pose[0]=step==0U?entry_yaw:goal[0];
  for(i=1U;i<3U;i++) pose[i]=step<2U?TASK1_TAUGHT_VIEW[i]:
    interpolate(TASK1_TAUGHT_VIEW[i],goal[i],bin_progress[step-2U][i-1U]);
  return true;
}
