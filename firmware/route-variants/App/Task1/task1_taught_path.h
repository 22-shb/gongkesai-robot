#ifndef TASK1_TAUGHT_PATH_H
#define TASK1_TAUGHT_PATH_H
#include <stdbool.h>
#include <stdint.h>
#ifndef TASK1_TAUGHT_PATH_ENABLED
#define TASK1_TAUGHT_PATH_ENABLED 0
#endif
#define TASK1_TAUGHT_VIEW_M1_CDEG 26000L
#define TASK1_TAUGHT_VIEW_CDEG {TASK1_TAUGHT_VIEW_M1_CDEG,-15300L,37800L}
#define TASK1_TAUGHT_LOWER_STEPS 1U /* view -> final midpoint in ONE coordinated move */
#define TASK1_TAUGHT_LIFT_STEPS 1U  /* grasp -> view in ONE coordinated move */
#define TASK1_TAUGHT_BIN_STEPS 5U   /* raise, yaw, three bin lowering poses */
extern const int32_t TASK1_TAUGHT_VIEW[3];
extern const uint16_t TASK1_TAUGHT_RPM_LIMITS[3];
bool Task1Taught_LowerPose(const int32_t goal[3],uint8_t step,int32_t pose[3]);
bool Task1Taught_LiftPose(const int32_t goal[3],uint8_t step,int32_t pose[3]);
bool Task1Taught_BinPose(const int32_t goal[3],int32_t entry_yaw,uint8_t step,int32_t pose[3]);
#endif
