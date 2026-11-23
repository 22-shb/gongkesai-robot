#include "arm_circle_path.h"
#include "arm_ik.h"
#include <math.h>
#include <stddef.h>

int ArmCirclePath_Phase(float phase, float motor_deg[3])
{
  ArmIK_Config cfg;
  ArmIK_Result result;
  unsigned i;
  float gx = 220.0f, gy, cz, radius, cr;
  if (motor_deg == NULL || !(phase >= 0.0f && phase <= 6.283186f)) return 0;
  gy = ARM_CIRCLE_RADIUS_MM * cosf(phase);
  cz = 120.0f + ARM_CIRCLE_RADIUS_MM * sinf(phase);
  radius = hypotf(gx, gy); cr = radius - 100.0f;
  if (ArmIK_Init(&cfg, 0, 0, 0) != ARM_IK_OK ||
      ArmIK_Solve(&cfg, cr*gx/radius, cr*gy/radius, cz,
          ARM_IK_ELBOW_NEGATIVE, &result) != ARM_IK_OK) return 0;
  for (i = 0; i < 3; i++)
  {
    float limit = i == 0 ? 60.0f : (i == 1 ? 115.0f : 26.0f);
    if (!(result.motor_deg[i] >= -limit && result.motor_deg[i] <= limit)) return 0;
  }
  for (i = 0; i < 3; i++) motor_deg[i] = result.motor_deg[i];
  return 1;
}

int ArmCirclePath_Get(unsigned index, int32_t motor_cdeg[3])
{
  ArmIK_Result result;
  int32_t output[3] = {0, 0, 0};
  unsigned i;
  if (motor_cdeg == NULL || index >= ARM_CIRCLE_PATH_COUNT) return 0;
  if (index == 1U) output[0] = 40500; /* +90 output degrees, ratio 4.5. */
  else if (index == 2U) output[0] = -40500;
  else if (index >= 4U && index <= 4U + ARM_CIRCLE_SEGMENTS)
  {
    /* Front-facing YZ circle, centred at G=(220,0,40) relative to A.
     * Tool G-C is +100 mm radial and -80 mm vertical, not fixed world X.
     * Thus shoulder height above the board cancels from this relative demo. */
    float angle = 6.283185307179586f * (float)(index - 4U) /
        (float)ARM_CIRCLE_SEGMENTS;
    if (!ArmCirclePath_Phase(angle, result.motor_deg)) return 0;
    for (i = 0U; i < 3U; i++)
    {
      float v = result.motor_deg[i] * 100.0f;
      /* R3 numerical envelope for the 50 mm planar circle; these are NOT
       * measured joint/coupled mechanical limits. M3 actively compensates. */
      float bound = i == 0U ? 6000.0f : (i == 1U ? 11500.0f : 2600.0f);
      if (!(v >= -bound && v <= bound)) return 0;
      output[i] = (int32_t)(v < 0.0f ? v - 0.5f : v + 0.5f);
    }
  }
  for (i = 0U; i < 3U; i++) motor_cdeg[i] = output[i];
  return 1;
}
