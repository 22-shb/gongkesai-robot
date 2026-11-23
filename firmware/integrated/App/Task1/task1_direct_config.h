#ifndef TASK1_DIRECT_CONFIG_H
#define TASK1_DIRECT_CONFIG_H
#include <stdint.h>
#include "task1_taught_path.h"
#define TASK1_DIRECT_PREPARE_TIMEOUT_MS 60000U
#define TASK1_DIRECT_VIEW_SETTLE_MS 600U
/* Relative to the original PA0 physical zero; preserve the tested view. */
static const int32_t TASK1_DIRECT_VIEW_CDEG[3]=TASK1_TAUGHT_VIEW_CDEG;
#endif
