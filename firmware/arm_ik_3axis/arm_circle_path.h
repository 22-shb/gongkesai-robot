#ifndef ARM_CIRCLE_PATH_H
#define ARM_CIRCLE_PATH_H
#include <stdint.h>
#define ARM_CIRCLE_SEGMENTS (96U)
#define ARM_CIRCLE_PATH_COUNT (ARM_CIRCLE_SEGMENTS + 6U)
#define ARM_CIRCLE_RADIUS_MM (50.0f)
/* Relative MOTOR SHAFT centidegrees from a front-facing, AB vertical,
 * BC horizontal reference. Indices 0..3: front,left,right,front;
 * 4..100: closed circle; 101: reference. No I/O or motion. */
int ArmCirclePath_Get(unsigned index, int32_t motor_cdeg[3]);
/* Continuous circle phase in radians [0,2*pi], shaft degrees from front. */
int ArmCirclePath_Phase(float phase, float motor_deg[3]);
#endif
