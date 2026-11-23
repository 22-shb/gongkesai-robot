#ifndef TASK1_COMPLETE_CONFIG_H
#define TASK1_COMPLETE_CONFIG_H

#ifndef TASK1_COMPLETE_FLOW
#define TASK1_COMPLETE_FLOW 0
#endif
/* Use a separate handshake from the parked three-ball R4 camera. */
#define TASK1_SWEEP_START_COMMAND 0x76U
#define TASK1_SWEEP_LOOK_COMMAND 0x78U
#define TASK1_SWEEP_COMMIT_COMMAND 0x88U
#ifndef TASK1_FIXED_DROP
#define TASK1_FIXED_DROP 1
#endif
#define TASK1_RETURN_COMMAND 0x74U
#define TASK1_RETURN_STABLE_FRAMES 5U
#define TASK1_SINGLE_SWEEP_FAST_RPM 50.0f
#define TASK1_SINGLE_BALL_TRACK_RPM 30.0f
#define TASK1_RETURN_MAX_RPM TASK1_SINGLE_SWEEP_FAST_RPM
#define TASK1_RETURN_KP 0.60f /* RPM per pixel during visual return. */
#define TASK1_BIN_STABLE_FRAMES 1U /* One fresh sample; release still requires confirmed stop. */
#define TASK1_BIN_MIN_SCORE 60U
#define TASK1_COMPLETE_TIMEOUT_MS 300000U
#define TASK1_RETURN_TIMEOUT_MS 30000U
#define TASK1_BIN_OBSERVE_TIMEOUT_MS 30000U
#define TASK1_TRANSFER_ARM_TIMEOUT_MS 60000U
#ifndef TASK1_BIN_CLOSED_LOOP
#define TASK1_BIN_CLOSED_LOOP 0 /* Enabled in the paired R4 Keil target. */
#endif
#define TASK1_BIN_TOL_PX 2 /* Integer errors: |DX|<3 AND |DY|<3. */
#define TASK1_BIN_KP 0.15f
#define TASK1_BIN_KI 0.10f /* RPM/(pixel*s); integrate only fresh bucket samples. */
#define TASK1_BIN_KD 0.01f
#define TASK1_BIN_I_LIMIT_RPM 1.25f /* Let a persistent 3px error rise above 1RPM quantization. */
#define TASK1_BIN_D_FILTER_S 0.20f
#define TASK1_BIN_MIN_RPM 1.0f
#define TASK1_BIN_MAX_RPM 2.0f
/* Rear camera yaw differs by 180deg from the front ball observation. */
#define TASK1_BIN_FORWARD_SIGN (-1.0f)
#define TASK1_BIN_RIGHT_SIGN 1.0f
#define TASK1_BIN_MAX_WHEEL_MM 100.0f
#endif
