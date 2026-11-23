#ifndef MAP_CONFIG_H
#define MAP_CONFIG_H

/* Boot route prefix: 0 runs all fourteen steps; 1..14 stops at that step's end.
 * Calibrate map absolute 0 degrees after the fourth position move.
 * Run through 2950 mm at +89.5, right 30 mm, in-place turn to +178.75,
 * then the final 2550 mm straight and stop. Ground validation is pending.
 * Override on the compiler command line for commissioning/test builds. */
#ifndef PATH_COMMISSIONING_STEP_COUNT
#define PATH_COMMISSIONING_STEP_COUNT (14)
#endif
#if (PATH_COMMISSIONING_STEP_COUNT < 0) || (PATH_COMMISSIONING_STEP_COUNT > 14)
#error "PATH_COMMISSIONING_STEP_COUNT must be 0..14"
#endif

/* Existing, user-confirmed map values. Positive strafe/turn means left. */
#define PATH_FORWARD_MM     (650.0f)
#define PATH_STRAFE_MM      (550.0f) /* Step 2: 580 - 30 mm, user request. */
/* Corrected ground-test values: step 3 unchanged, step 4 = 870 mm,
 * step 5 = 845 mm (2026-10-06; reduced 25 mm from 870).
 * Diagonal distance is the vector length, not either axis component. */
#define PATH_DIAGONAL_MM    (200.0f)
#define PATH_FORWARD2_MM    (870.0f) /* Step 4: 890 - 20 mm. */
#define PATH_FORWARD2_RPM   (40U)
#define PATH_ZERO_ALIGN_RPM (5U)
/* Map headings set to +89.5 and +178.75 by user request;
 * derive its theoretical increment so heading error is not accumulated. */
#define PATH_ARC_RIGHT_DEG  (89.5f)
#define PATH_TURN1_RPM (110U)
#define PATH_TURN2_RPM (40U)
#define PATH_ARC2_TARGET_HEADING_DEG (178.75f)
/* Absolute map heading is distinct from a relative turn request (max 180). */
#define PATH_MAX_ABSOLUTE_HEADING_DEG (360.0f)
#define PATH_ARC_RIGHT2_DEG (PATH_ARC2_TARGET_HEADING_DEG - PATH_ARC_RIGHT_DEG)
/* X-mecanum geometry: half wheelbase (125 mm) + half track (125 mm). */
#define PATH_ARC_ROTATION_RADIUS_MM (250.0f)
/* Initial center-line radius. Tune this from the observed ground path. */
#define PATH_ARC_CENTER_RADIUS_MM   (425.0f)
#define PATH_ARC_OUTER_RPM          (45U)
#define PATH_STRAFE2_MM     (845.0f)
#define PATH_FORWARD3_MM    (930.0f) /* Task step 8: 950 - 20 mm. */
#define PATH_PRE_TURN_STRAFE_MM  (-30.0f) /* Step 8: vehicle-frame right. */
#define PATH_POST_TURN_STRAFE_MM (40.0f) /* Step 10: vehicle-frame left, 30 + 10 mm. */
#define PATH_FORWARD5_MM    (2950.0f) /* Step 11: previous 2975 - 25 mm. */
#define PATH_FORWARD5_RPM   (110U)
#define PATH_PRE_TURN2_STRAFE_MM (-30.0f) /* Step 12: vehicle-frame right. */
#define PATH_FORWARD6_MM    (2550.0f) /* Step 14: previous 2500 + 50 mm, heading +178.75. */
#define PATH_FORWARD6_RPM   (110U)
#define PATH_SPEED_RPM      (110U)

#endif /* MAP_CONFIG_H */
