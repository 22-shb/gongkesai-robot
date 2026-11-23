#ifndef TASK1_PICK_PLACE_CONFIG_H
#define TASK1_PICK_PLACE_CONFIG_H
#include "task1_pick_place.h"
#include "task1_taught_path.h"

/* New photo1=common grab, photo2=bin. Relative to the original PA0 zero.
 * Motor-shaft centidegrees, preserve full signed turns; no modulo360. */
static const Task1PickConfig TASK1_PICK_PLACE_CONFIG = {
  {{TASK1_TAUGHT_VIEW_M1_CDEG,-54085L,69611L}, {TASK1_TAUGHT_VIEW_M1_CDEG,-54085L,69611L},
   {TASK1_TAUGHT_VIEW_M1_CDEG,-54085L,69611L}},
  {-55000L,-52572L,61815L},
  500U /* PWM has no arrival feedback; allow open/close time without blocking. */
};
#endif
