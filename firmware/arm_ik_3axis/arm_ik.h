#ifndef ARM_IK_H
#define ARM_IK_H

#ifdef __cplusplus
extern "C" {
#endif

/* Pure C99 math. No HAL, allocation, serial access or motor commands. */
typedef enum {
    ARM_IK_OK = 0,
    ARM_IK_INVALID_ARGUMENT,
    ARM_IK_OUT_OF_REACH,
    ARM_IK_BASE_AXIS_UNDEFINED
} ArmIK_Status;

#define ARM_IK_ELBOW_NEGATIVE (-1)
#define ARM_IK_ELBOW_POSITIVE (+1)

typedef struct {
    float ab_mm;
    float bc_mm;
    float ratio;                  /* Motor degrees / output pulley degrees. */
    float shoulder_offset_mm;     /* A's outward radial offset from yaw axis. */
    float motor_ref_deg[3];        /* M1 base, M2 forearm, M3 shoulder. */
    float base_ref_deg;            /* CCW positive, viewed from above. */
    float shoulder_ref_deg;        /* A->B above outward horizontal. */
    float forearm_ref_deg;         /* B->C ABSOLUTE angle above horizontal. */
} ArmIK_Config;

typedef struct {
    float base_deg;
    float shoulder_deg;
    float forearm_deg;
    float motor_deg[3];            /* Absolute targets in SAME motor frame. */
} ArmIK_Result;

/* Capture supplied motor readings at a KNOWN physical reference pose:
 * base forward, AB vertical, BC outward-horizontal.
 * Defaults: AB=BC=120 mm, ratio=4.5, shoulder_offset=0 mm.
 * If reference geometry differs, set the three *_ref_deg fields accordingly.
 * Captured readings can be nonzero; recapture after power/reset/position clear.
 * All output objects remain unchanged on errors. */
ArmIK_Status ArmIK_Init(ArmIK_Config *cfg,
                        float m1_ref, float m2_ref, float m3_ref);

/* Target is point C, NOT gripper centre. Origin: yaw axis at A's height.
 * X forward, Y left, Z up; mm. Base angle is atan2(Y,X), [-180,180] deg.
 * Branch selects sign of forearm_deg - shoulder_deg, not a hardware limit.
 * Caller must select a mechanically valid branch and plan motion. */
ArmIK_Status ArmIK_Solve(const ArmIK_Config *cfg,
                         float x_mm, float y_mm, float z_mm,
                         int branch, ArmIK_Result *out);

/* Motor readings -> C XYZ in the same frame, for checking/calibration. */
ArmIK_Status ArmIK_Forward(const ArmIK_Config *cfg,
                           const float motor_deg[3], float xyz_mm[3]);

#ifdef __cplusplus
}
#endif
#endif
