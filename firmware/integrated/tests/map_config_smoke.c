#include "map_config.h"
#include <assert.h>

#ifndef EXPECTED_STEP_COUNT
#error "Specify EXPECTED_STEP_COUNT for the configuration test"
#endif

int main(void)
{
  assert(PATH_COMMISSIONING_STEP_COUNT == EXPECTED_STEP_COUNT);
  return 0;
}
