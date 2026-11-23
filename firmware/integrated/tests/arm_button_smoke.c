#include "arm_button.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
  ArmButton_Init(false, 0U);
  assert(!ArmButton_Update(false, 40U));
  assert(!ArmButton_Update(true, 100U));
  assert(!ArmButton_Update(true, 139U));
  assert(ArmButton_Update(true, 140U));
  assert(!ArmButton_Update(true, 10000U)); /* Long press never repeats. */
  assert(!ArmButton_Update(false, 10001U));
  assert(!ArmButton_Update(false, 10041U));
  assert(!ArmButton_Update(true, 10100U));
  assert(ArmButton_Update(true, 10140U));

  ArmButton_Init(true, 0U); /* Pressed during power-on cannot confirm zero. */
  assert(!ArmButton_Update(true, 10000U));
  assert(!ArmButton_Update(false, 10001U));
  assert(!ArmButton_Update(true, 10020U)); /* Release bounce does not arm. */
  assert(!ArmButton_Update(true, 10100U));
  assert(!ArmButton_Update(false, 10200U));
  assert(!ArmButton_Update(false, 10240U));
  assert(!ArmButton_Update(true, 10300U));
  assert(!ArmButton_Update(false, 10310U));
  assert(!ArmButton_Update(true, 10320U));
  assert(!ArmButton_Update(true, 10359U));
  assert(ArmButton_Update(true, 10360U));
  assert(!ArmButton_Update(true, 10361U));

  ArmButton_Init(false, UINT32_MAX - 20U);
  assert(!ArmButton_Update(false, 19U));
  assert(!ArmButton_Update(true, 20U));
  assert(!ArmButton_Update(true, 59U));
  assert(ArmButton_Update(true, 60U));
  puts("arm_button: debounce, boot-held rejection, one edge, release and tick wrap PASS");
  return 0;
}
