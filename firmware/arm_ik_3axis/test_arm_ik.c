#include "arm_ik.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void near_value(float a, float b)
{
    assert(fabsf(a-b) < 0.003f);
}

int main(void)
{
    ArmIK_Config c;
    ArmIK_Result q = {0}, saved;
    float xyz[3], zero[3] = {0,0,0};
    int cases = 0;
    assert(ArmIK_Init(&c, 0,0,0) == ARM_IK_OK);
    assert(ArmIK_Forward(&c, zero, xyz) == ARM_IK_OK);
    near_value(xyz[0],120); near_value(xyz[1],0); near_value(xyz[2],120);
    assert(ArmIK_Solve(&c,120,0,-120,ARM_IK_ELBOW_NEGATIVE,&q) == ARM_IK_OK);
    near_value(q.shoulder_deg,0); near_value(q.forearm_deg,-90);
    near_value(q.motor_deg[0],0); near_value(q.motor_deg[1],-405);
    near_value(q.motor_deg[2],405);
    assert(ArmIK_Solve(&c,0,120,120,-1,&q) == ARM_IK_OK);
    near_value(q.base_deg,90); near_value(q.motor_deg[0],405);

    /* Isolated arm_ik_probe: C drops 10 mm from the defined reference. */
    assert(ArmIK_Solve(&c,120,0,110,ARM_IK_ELBOW_NEGATIVE,&q) == ARM_IK_OK);
    near_value(q.motor_deg[0],0);
    near_value(q.motor_deg[1],-21.5093f);
    near_value(q.motor_deg[2],0.8967f);
    assert(ArmIK_Forward(&c,q.motor_deg,xyz) == ARM_IK_OK);
    near_value(xyz[0],120); near_value(xyz[1],0); near_value(xyz[2],110);

    /* Current taught shaft offsets select the positive elbow branch if the
     * physical zero really is the default reference pose. This is a model
     * consistency check, not a calibration of the assembled arm. */
    {
        const float taught[3] = {-140.0f, -88.0f, 556.0f};
        assert(ArmIK_Forward(&c,taught,xyz) == ARM_IK_OK);
        assert(ArmIK_Solve(&c,xyz[0],xyz[1],xyz[2],
                           ARM_IK_ELBOW_POSITIVE,&q) == ARM_IK_OK);
        near_value(q.motor_deg[0],taught[0]);
        near_value(q.motor_deg[1],taught[1]);
        near_value(q.motor_deg[2],taught[2]);
        assert(ArmIK_Solve(&c,xyz[0],xyz[1],xyz[2],
                           ARM_IK_ELBOW_NEGATIVE,&q) == ARM_IK_OK);
        assert(fabsf(q.motor_deg[1]-taught[1]) > 10.0f);
    }

    /* Nonzero encoder reference, and adjusted physical reference angles. */
    assert(ArmIK_Init(&c,100,-200,500) == ARM_IK_OK);
    c.base_ref_deg = 30; c.shoulder_ref_deg = 80; c.forearm_ref_deg = -10;
    assert(ArmIK_Solve(&c,120,0,-120,-1,&q) == ARM_IK_OK);
    near_value(q.motor_deg[0],-35); near_value(q.motor_deg[1],-560);
    near_value(q.motor_deg[2],860);
    assert(ArmIK_Forward(&c,q.motor_deg,xyz) == ARM_IK_OK);
    near_value(xyz[0],120); near_value(xyz[2],-120);

    assert(ArmIK_Init(&c,0,0,0) == ARM_IK_OK);
    c.shoulder_offset_mm = 20;
    assert(ArmIK_Forward(&c,zero,xyz) == ARM_IK_OK);
    near_value(xyz[0],140);
    assert(ArmIK_Solve(&c,140,0,120,-1,&q) == ARM_IK_OK);
    near_value(q.motor_deg[1],0); near_value(q.motor_deg[2],0);

    /* Known outer boundary accepted; actual mechanical limits are separate. */
    c.shoulder_offset_mm = 0;
    assert(ArmIK_Solve(&c,240,0,0,-1,&q) == ARM_IK_OK);
    near_value(q.shoulder_deg,0); near_value(q.forearm_deg,0);
    saved = q;
    assert(ArmIK_Solve(&c,240.1f,0,0,-1,&q) == ARM_IK_OUT_OF_REACH);
    assert(memcmp(&q,&saved,sizeof q) == 0);
    assert(ArmIK_Solve(&c,0,0,0,-1,&q) == ARM_IK_BASE_AXIS_UNDEFINED);
    assert(ArmIK_Solve(&c,NAN,0,0,-1,&q) == ARM_IK_INVALID_ARGUMENT);
    assert(ArmIK_Solve(&c,120,0,0,0,&q) == ARM_IK_INVALID_ARGUMENT);
    assert(ArmIK_Solve(NULL,120,0,0,-1,&q) == ARM_IK_INVALID_ARGUMENT);
    assert(ArmIK_Solve(&c,120,0,0,-1,NULL) == ARM_IK_INVALID_ARGUMENT);
    c.ratio = 0;
    assert(ArmIK_Solve(&c,120,0,0,-1,&q) == ARM_IK_INVALID_ARGUMENT);
    c.ratio = 4.5f;
    c.ab_mm = 100; c.bc_mm = 50;
    assert(ArmIK_Solve(&c,49,0,0,-1,&q) == ARM_IK_OUT_OF_REACH);
    assert(ArmIK_Init(&c,0,0,0) == ARM_IK_OK);

    /* Reachable 3D grid, both geometric branches and yaw quadrants. */
    for (int x=-180; x<=180; x+=30) {
        for (int y=-180; y<=180; y+=30) {
            for (int z=-180; z<=180; z+=30) {
                float dist = sqrtf((float)(x*x+y*y+z*z));
                if ((x==0 && y==0) || dist > 239 || dist < 1) continue;
                for (int branch=-1; branch<=1; branch+=2) {
                    assert(ArmIK_Solve(&c,(float)x,(float)y,(float)z,branch,&q) == ARM_IK_OK);
                    assert(ArmIK_Forward(&c,q.motor_deg,xyz) == ARM_IK_OK);
                    near_value(xyz[0],(float)x); near_value(xyz[1],(float)y);
                    near_value(xyz[2],(float)z);
                    ++cases;
                }
            }
        }
    }
    printf("PASS: known poses, references, offset, error cases; %d grid solutions\n",cases);
    return 0;
}
