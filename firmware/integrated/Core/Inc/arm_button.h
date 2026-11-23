#ifndef ARM_BUTTON_H
#define ARM_BUTTON_H

#include <stdbool.h>
#include <stdint.h>

/* Common PA0/WK_UP wiring: press connects to 3.3 V; idle is pulled down.
 * Set to 0 for a button connecting PA0 to GND (input will use pull-up). */
#ifndef ARM_BUTTON_PRESSED_HIGH
#define ARM_BUTTON_PRESSED_HIGH (1)
#endif
#if (ARM_BUTTON_PRESSED_HIGH != 0) && (ARM_BUTTON_PRESSED_HIGH != 1)
#error "ARM_BUTTON_PRESSED_HIGH must be 0 or 1"
#endif
#define ARM_BUTTON_DEBOUNCE_MS (40U)

/* Main-loop edge filter. Boot-held button cannot trigger: a stable released
 * level is required before every press, including the first one. No repeat. */
void ArmButton_Init(bool pressed, uint32_t now_ms);
bool ArmButton_Update(bool pressed, uint32_t now_ms);

#endif
