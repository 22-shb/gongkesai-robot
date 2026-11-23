#ifndef TASK1_DIRECT_CONFIG_H
#define TASK1_DIRECT_CONFIG_H
#include <stdint.h>
#include "task1_taught_path.h"
/* Match ASSUMED_TASK_CODE in the new camera project. */
#define TASK1_DIRECT_FIXED_QR 1
#define TASK1_DIRECT_PREPARE_TIMEOUT_MS 60000U
static const uint8_t TASK1_DIRECT_QR[3]={3U,1U,2U};
/* Relative to the original PA0 physical zero; preserve the tested view. */
static const int32_t TASK1_DIRECT_VIEW_CDEG[3]=TASK1_TAUGHT_VIEW_CDEG;
#endif
