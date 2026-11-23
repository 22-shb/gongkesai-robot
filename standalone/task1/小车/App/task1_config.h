#ifndef TASK1_CONFIG_H
#define TASK1_CONFIG_H
#include "vision_align.h"

/* Integer-RPM driver: preserve a nonzero correction at 1px error.
 * Peak-wheel floor only; preserves vector ratios before quantization.
 * Commissioning value, not a measured motor breakaway speed. */
#define TASK1_ALIGN_MIN_PEAK_RPM (1.0f)

/* COMMISSIONING DEFAULTS ONLY. Positive output uses the received dx/dy directly.
 * Camera image right -> chassis forward; image down -> chassis right.
 * Swap axes or signs HERE after low-speed tests in the fixed viewing pose.
 * Units: Kp rpm/px, Ki rpm/(px*s), Kd rpm*s/px; limits are wheel rpm. */
static const AlignConfig TASK1_ALIGN_CONFIG = {
  {0.30f, 0.0f, 0.0f, 20.0f, 0.08f},
  {0.30f, 0.0f, 0.0f, 20.0f, 0.08f},
  1.0f, 0.0f, 0.0f, -1.0f,
  12.0f, 30.0f, 0.0f, /* Match camera: dx==0 && dy==0, five frames then result. */
  300U, 60000U
};
#endif
