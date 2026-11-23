#include "arm_ik.h"
#include <stdio.h>

int main(void)
{
    ArmIK_Config cfg;
    ArmIK_Result result;
    /* Example only: motors powered on AT the known reference pose:
     * base forward, AB vertical, BC horizontal outward; readings all zero.
     * Otherwise replace these zeros with readings captured at that pose. */
    if (ArmIK_Init(&cfg, 0.0f, 0.0f, 0.0f) != ARM_IK_OK) return 1;

    /* C target: 120 mm forward, 0 mm left, 120 mm BELOW A's height. */
    if (ArmIK_Solve(&cfg, 120.0f, 0.0f, -120.0f,
                    ARM_IK_ELBOW_NEGATIVE, &result) != ARM_IK_OK) {
        puts("No valid mathematical solution");
        return 1;
    }
    printf("Motor targets (deg): M1=%.2f M2=%.2f M3=%.2f\n",
           (double)result.motor_deg[0], (double)result.motor_deg[1],
           (double)result.motor_deg[2]);
    /* Expected: 0, -405, +405. No motor commands are sent here. */
    return 0;
}
