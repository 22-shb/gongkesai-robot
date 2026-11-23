#include "arm_button.h"

static bool candidate, stable, armed;
static uint32_t changed_tick;

void ArmButton_Init(bool pressed, uint32_t now_ms)
{
  candidate = stable = pressed;
  armed = false;
  changed_tick = now_ms;
}

bool ArmButton_Update(bool pressed, uint32_t now_ms)
{
  if (pressed != candidate)
  {
    candidate = pressed;
    changed_tick = now_ms;
  }
  if (now_ms - changed_tick < ARM_BUTTON_DEBOUNCE_MS) { return false; }
  if (!candidate)
  {
    stable = false;
    armed = true;
    return false;
  }
  if (!stable)
  {
    stable = true;
    if (armed) { armed = false; return true; }
  }
  return false;
}
