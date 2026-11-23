#include "arm_ik.h"
#include <float.h>
#include <math.h>
#include <stddef.h>

#define IK_DEG_TO_RAD (0.01745329251994329577f)
#define IK_RAD_TO_DEG (57.29577951308232088f)
#define IK_COS_TOL (1.0e-5f)
#define IK_AXIS_EPS_MM (1.0e-6f)

/* C99 isfinite is not consistently exposed by older embedded C libraries. */
static int finite_float(float v) { return v <= FLT_MAX && v >= -FLT_MAX; }

static int valid_config(const ArmIK_Config *c)
{
    return c != NULL &&
           finite_float(c->ab_mm) && c->ab_mm > 0.0f &&
           finite_float(c->bc_mm) && c->bc_mm > 0.0f &&
           finite_float(c->ratio) && c->ratio > 0.0f &&
           finite_float(c->shoulder_offset_mm) &&
           finite_float(c->base_ref_deg) &&
           finite_float(c->shoulder_ref_deg) &&
           finite_float(c->forearm_ref_deg) &&
           finite_float(c->motor_ref_deg[0]) &&
           finite_float(c->motor_ref_deg[1]) &&
           finite_float(c->motor_ref_deg[2]);
}

ArmIK_Status ArmIK_Init(ArmIK_Config *cfg,
                        float m1_ref, float m2_ref, float m3_ref)
{
    ArmIK_Config c = {0};
    if (cfg == NULL || !finite_float(m1_ref) ||
        !finite_float(m2_ref) || !finite_float(m3_ref)) {
        return ARM_IK_INVALID_ARGUMENT;
    }
    c.ab_mm = 120.0f;
    c.bc_mm = 120.0f;
    c.ratio = 4.5f;
    c.motor_ref_deg[0] = m1_ref;
    c.motor_ref_deg[1] = m2_ref;
    c.motor_ref_deg[2] = m3_ref;
    c.shoulder_ref_deg = 90.0f;
    *cfg = c;
    return ARM_IK_OK;
}

ArmIK_Status ArmIK_Solve(const ArmIK_Config *cfg,
                         float x_mm, float y_mm, float z_mm,
                         int branch, ArmIK_Result *out)
{
    float radius, r, cosine, gamma, alpha, beta;
    ArmIK_Result result;
    if (!valid_config(cfg) || out == NULL ||
        !finite_float(x_mm) || !finite_float(y_mm) || !finite_float(z_mm) ||
        (branch != ARM_IK_ELBOW_NEGATIVE && branch != ARM_IK_ELBOW_POSITIVE)) {
        return ARM_IK_INVALID_ARGUMENT;
    }

    radius = hypotf(x_mm, y_mm);
    if (!finite_float(radius)) {
        return ARM_IK_INVALID_ARGUMENT;
    }
    if (radius < IK_AXIS_EPS_MM) {
        return ARM_IK_BASE_AXIS_UNDEFINED;
    }
    r = radius - cfg->shoulder_offset_mm;
    cosine = (r*r + z_mm*z_mm - cfg->ab_mm*cfg->ab_mm -
              cfg->bc_mm*cfg->bc_mm) / (2.0f*cfg->ab_mm*cfg->bc_mm);
    if (!finite_float(cosine)) {
        return ARM_IK_INVALID_ARGUMENT;
    }
    if (cosine < -1.0f - IK_COS_TOL || cosine > 1.0f + IK_COS_TOL) {
        return ARM_IK_OUT_OF_REACH;
    }
    /* Clamp only floating-point roundoff, never a truly unreachable target. */
    if (cosine > 1.0f) cosine = 1.0f;
    if (cosine < -1.0f) cosine = -1.0f;
    gamma = (float)branch * acosf(cosine);
    alpha = atan2f(z_mm, r) - atan2f(cfg->bc_mm*sinf(gamma),
                                   cfg->ab_mm + cfg->bc_mm*cosf(gamma));
    beta = alpha + gamma;

    result.base_deg = atan2f(y_mm, x_mm) * IK_RAD_TO_DEG;
    result.shoulder_deg = alpha * IK_RAD_TO_DEG;
    result.forearm_deg = beta * IK_RAD_TO_DEG;
    result.motor_deg[0] = cfg->motor_ref_deg[0] + cfg->ratio *
                         (result.base_deg - cfg->base_ref_deg);
    result.motor_deg[1] = cfg->motor_ref_deg[1] + cfg->ratio *
                         (result.forearm_deg - cfg->forearm_ref_deg);
    result.motor_deg[2] = cfg->motor_ref_deg[2] - cfg->ratio *
                         (result.shoulder_deg - cfg->shoulder_ref_deg);
    if (!finite_float(result.motor_deg[0]) || !finite_float(result.motor_deg[1]) ||
        !finite_float(result.motor_deg[2])) {
        return ARM_IK_INVALID_ARGUMENT;
    }
    *out = result;
    return ARM_IK_OK;
}

ArmIK_Status ArmIK_Forward(const ArmIK_Config *cfg,
                           const float motor_deg[3], float xyz_mm[3])
{
    float theta, alpha, beta, r, xyz[3];
    if (!valid_config(cfg) || motor_deg == NULL || xyz_mm == NULL ||
        !finite_float(motor_deg[0]) || !finite_float(motor_deg[1]) ||
        !finite_float(motor_deg[2])) {
        return ARM_IK_INVALID_ARGUMENT;
    }
    theta = (cfg->base_ref_deg + (motor_deg[0]-cfg->motor_ref_deg[0]) /
             cfg->ratio) * IK_DEG_TO_RAD;
    alpha = (cfg->shoulder_ref_deg - (motor_deg[2]-cfg->motor_ref_deg[2]) /
             cfg->ratio) * IK_DEG_TO_RAD;
    beta = (cfg->forearm_ref_deg + (motor_deg[1]-cfg->motor_ref_deg[1]) /
            cfg->ratio) * IK_DEG_TO_RAD;
    if (!finite_float(theta) || !finite_float(alpha) || !finite_float(beta)) {
        return ARM_IK_INVALID_ARGUMENT;
    }
    r = cfg->shoulder_offset_mm + cfg->ab_mm*cosf(alpha) + cfg->bc_mm*cosf(beta);
    xyz[0] = r*cosf(theta);
    xyz[1] = r*sinf(theta);
    xyz[2] = cfg->ab_mm*sinf(alpha) + cfg->bc_mm*sinf(beta);
    if (!finite_float(xyz[0]) || !finite_float(xyz[1]) || !finite_float(xyz[2])) {
        return ARM_IK_INVALID_ARGUMENT;
    }
    xyz_mm[0] = xyz[0];
    xyz_mm[1] = xyz[1];
    xyz_mm[2] = xyz[2];
    return ARM_IK_OK;
}
